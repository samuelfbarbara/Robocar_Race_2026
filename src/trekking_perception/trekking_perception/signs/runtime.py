"""YOLO + classificador de recortes, com os mesmos cálculos do modelo validado.

    Dependências de ML são importadas somente ao construir este runtime.
    O manifesto fixa classes, hashes, tamanho e limiar da versão aprovada.
"""
import hashlib
import json
from pathlib import Path

import numpy as np

from trekking_perception.image_input import require_bgr
from trekking_perception.signs.detector import LABEL_TO_ROUTE, Detection


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def overlap(box, others):
    others = np.asarray(others).reshape(-1, 4)
    intersection = np.maximum(np.minimum(box[2:], others[:, 2:])
                              - np.maximum(box[:2], others[:, :2]), 0).prod(1)
    area = np.maximum(box[2:] - box[:2], 0).prod()
    other_area = np.maximum(others[:, 2:] - others[:, :2], 0).prod(1)
    return intersection / np.maximum(area + other_area - intersection, 1e-9)


def suppress_duplicates(rows, threshold=0.5):
    order = np.argsort(-rows[:, 4], kind="stable")
    keep = []
    while len(order):
        index = int(order[0])
        keep.append(index)
        order = order[1:]
        order = order[overlap(rows[index, :4], rows[order, :4]) <= threshold]
    return rows[keep]


def valid_proposals(rows):
    """Clipping pode gerar caixas vazias; NaN/classes inválidas indicam falha do backend."""
    if rows.ndim != 2 or rows.shape[1] != 6 or not np.isfinite(rows).all():
        raise ValueError("Saída inválida do detector: formato ou valores não finitos")
    if (np.any((rows[:, 4] < 0) | (rows[:, 4] > 1))
            or np.any((rows[:, 5] < 0) | (rows[:, 5] >= 6) | (rows[:, 5] != np.floor(rows[:, 5])))):
        raise ValueError("Classe/score inválido na saída do detector")
    return rows[(rows[:, 2] > rows[:, 0]) & (rows[:, 3] > rows[:, 1])]


def resolve_device(device, cuda_available):
    value = str(device).strip().lower()
    if value == "auto":
        value = "0" if cuda_available else "cpu"
    if value == "cpu":
        return "cpu", "cpu"
    index = value.removeprefix("cuda:")
    if index.isdigit():
        if not cuda_available:
            raise ValueError("CUDA foi solicitada, mas não está disponível; use cpu ou auto")
        return index, f"cuda:{index}"
    raise ValueError("Dispositivo inválido; use auto, cpu ou um índice CUDA")


class TrainedSignRuntime:
    def __init__(self, manifest_path, device="auto", warmup=True):
        manifest_path = Path(manifest_path)
        self.manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        if self.manifest["classes"] != list(LABEL_TO_ROUTE):
            raise ValueError("Ordem/classes do manifesto incompatíveis com a navegação")
        root = manifest_path.parent.resolve()
        paths = {}
        for name in ("detector", "classifier"):
            spec = self.manifest[name]
            path = (root / spec["file"]).resolve()
            if root not in path.parents or not path.is_file():
                raise ValueError(f"Modelo ausente ou fora de models/: {name}")
            if sha256(path) != spec["sha256"]:
                raise ValueError(f"Hash do modelo não confere: {name}")
            paths[name] = path
        try:
            import torch
            from ultralytics import YOLO

            from trekking_perception.signs.network import SignClassifier
        except ImportError as exc:
            raise RuntimeError("Dependências de IA ausentes; consulte requirements-vision.txt") from exc
        self.torch = torch
        self.device, self.classifier_device = resolve_device(device, torch.cuda.is_available())
        self.detector = YOLO(str(paths["detector"]))
        names = [self.detector.names[i] for i in range(len(self.detector.names))]
        if names != self.manifest["classes"]:
            raise ValueError("Classes do detector diferem do manifesto")
        checkpoint = torch.load(paths["classifier"], map_location="cpu", weights_only=False)
        if checkpoint["classes"] != names + ["background"]:
            raise ValueError("Classes do classificador diferem do manifesto")
        self.classifier = SignClassifier().to(self.classifier_device).eval()
        self.classifier.load_state_dict(checkpoint["state_dict"])
        self.image_size = self.manifest["imgsz"]
        if warmup:
            self.detector.predict(np.zeros((480, 640, 3), dtype=np.uint8),
                                  imgsz=self.image_size, conf=0.01, device=self.device, verbose=False)
            with torch.inference_mode():
                self.classifier(torch.zeros(1, 3, 128, 128, device=self.classifier_device))

    def infer(self, image):
        require_bgr(image)
        from trekking_perception.signs.network import crop_face, tensor_patch
        torch = self.torch
        result = self.detector.predict(image, imgsz=self.image_size, conf=0.01,
                                       device=self.device, verbose=False)[0]
        rows = suppress_duplicates(valid_proposals(result.boxes.data.detach().cpu().numpy().copy()))
        patches, indices = [], []
        for index, row in enumerate(rows):
            if row[4] < 0.1 or index >= 20:
                continue
            patch, _ = crop_face(image, row[:4], multiple=1.7)
            patches.append(tensor_patch(patch))
            indices.append(index)
        with torch.inference_mode():
            for start in range(0, len(patches), 64):
                batch = torch.stack(patches[start:start + 64]).to(self.classifier_device)
                probabilities = self.classifier(batch).softmax(1).cpu().numpy()
                if not np.isfinite(probabilities).all():
                    raise ValueError("Classificador retornou scores não finitos")
                for scores, index in zip(probabilities, indices[start:start + 64]):
                    label = int(scores.argmax())
                    if label == 6:
                        rows[index, 4] = 0.0
                    else:
                        rows[index, 4:6] = [np.sqrt(rows[index, 4] * scores[label]), label]
        rows = rows[rows[:, 4] > 0]
        rows = rows[np.argsort(-rows[:, 4], kind="stable")]
        return [Detection(self.manifest["classes"][int(row[5])], float(row[4]),
                          tuple(float(v) for v in row[:4])) for row in rows]
