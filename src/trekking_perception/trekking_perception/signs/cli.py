"""Inspeção de placas em imagem/vídeo/câmera, sem ROS e sem comandos de movimento."""
import argparse
import dataclasses
import json
import os
import sys
import time
from pathlib import Path

import cv2
from trekking_core.settings import CONFIG_DIR, load_vision

from trekking_perception.signs.factory import build_sign_detector

FULL_FRAME_ROI = (0.0, 0.0, 1.0, 1.0)


def project_root(explicit=None):
    if explicit:
        return Path(explicit)
    return CONFIG_DIR.parent


def frames(source):
    path = Path(source)
    if path.is_file() and path.suffix.lower() in {".png", ".jpg", ".jpeg", ".bmp"}:
        image = cv2.imread(str(path))
        if image is None:
            raise ValueError(f"Imagem ilegível: {path}")
        yield image
        return
    if not source.isdigit() and not path.is_file():
        raise FileNotFoundError(source)
    if source.isdigit() and os.name == "nt":
        capture = cv2.VideoCapture(int(source), cv2.CAP_DSHOW)
    else:
        capture = cv2.VideoCapture(int(source) if source.isdigit() else source)
    if not capture.isOpened():
        capture.release()
        raise RuntimeError(f"Não foi possível abrir: {source}")
    try:
        while True:
            ok, image = capture.read()
            if not ok:
                if source.isdigit():
                    raise RuntimeError("A câmera parou de fornecer quadros")
                break
            yield image
    finally:
        capture.release()


def main(argv=None):
    # JSONL e ajuda mantêm UTF-8 também quando redirecionados no Windows.
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", required=True, help="Imagem, vídeo ou índice explícito da câmera (0, 1...)")
    parser.add_argument("--project-dir", type=Path)
    parser.add_argument("--device", default=None, help="auto, cpu ou 0 para CUDA")
    parser.add_argument("--output", type=Path, help="Arquivo JSONL de metadados; não grava imagens")
    parser.add_argument("--show", action="store_true")
    parser.add_argument("--full-frame", action="store_true", help="Ignora a ROI apenas neste diagnóstico")
    parser.add_argument("--max-frames", type=int, default=0, help="0 = até acabar ou pressionar q")
    args = parser.parse_args(argv)
    if args.max_frames < 0:
        parser.error("--max-frames deve ser maior ou igual a zero")
    root = project_root(args.project_dir)
    config = load_vision(root / "config/vision.json")
    if args.device:
        config = dataclasses.replace(config, sign_detector=dataclasses.replace(config.sign_detector,
                                                                                device=args.device))
    if args.full_frame:
        config = dataclasses.replace(config, sign_roi=FULL_FRAME_ROI)
    detector = build_sign_detector(config, root)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
    output = args.output.open("w", encoding="utf-8") if args.output else None
    single_image = Path(args.source).suffix.lower() in {".png", ".jpg", ".jpeg", ".bmp"}
    try:
        for index, image in enumerate(frames(args.source)):
            start = time.monotonic()
            observation = detector.detect(image)
            record = dict(observation.diagnostics(), frame=index,
                          processing_ms=(time.monotonic() - start) * 1000)
            line = json.dumps(record, ensure_ascii=False, allow_nan=False)
            print(line, flush=True)
            if output:
                output.write(line + "\n")
                output.flush()
            if args.show:
                display = image.copy()
                for detection in observation.detections:
                    x0, y0, x1, y1 = map(int, detection.box)
                    cv2.rectangle(display, (x0, y0), (x1, y1), (0, 200, 0), 1)
                    cv2.putText(display, f"{detection.label} {detection.score:.2f}",
                                (x0, max(14, y0 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 200, 0), 1)
                cv2.imshow("RoboCar - diagnostico de placas", display)
                if cv2.waitKey(0 if single_image else 1) & 255 in (27, ord("q")):
                    break
            if args.max_frames and index + 1 >= args.max_frames:
                break
    finally:
        if output:
            output.close()
        if args.show:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
