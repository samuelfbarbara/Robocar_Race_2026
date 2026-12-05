"""Contrato entre inferência visual e navegação. Não comanda atuadores."""
import math
from collections.abc import Sequence
from dataclasses import asdict, dataclass
from numbers import Real
from typing import Protocol

from trekking_core.route import Route

from trekking_perception.image_input import require_bgr


def finite_number(value):
    return isinstance(value, Real) and not isinstance(value, bool) and math.isfinite(value)


LABEL_TO_ROUTE = {
    "virar_direita": Route.RIGHT,
    "virar_esquerda": Route.LEFT,
    "seguir_em_frente": Route.STRAIGHT,
    "proibido_virar_direita": Route.NO_RIGHT,
    "proibido_virar_esquerda": Route.NO_LEFT,
    "proibido_seguir_em_frente": Route.NO_STRAIGHT,
}


@dataclass(frozen=True)
class Detection:
    label: str
    score: float
    box: tuple[float, float, float, float]

    def __post_init__(self):
        if not isinstance(self.label, str) or self.label not in LABEL_TO_ROUTE:
            raise ValueError(f"Classe desconhecida do modelo: {self.label}")
        if not finite_number(self.score) or not 0 <= self.score <= 1:
            raise ValueError("Score da placa deve ser finito e estar entre 0 e 1")
        if not isinstance(self.box, (tuple, list)) or len(self.box) != 4 or not all(finite_number(v) for v in self.box):
            raise ValueError("Caixa de placa inválida")
        x0, y0, x1, y1 = self.box
        if x0 >= x1 or y0 >= y1:
            raise ValueError("Caixa de placa sem área")
        object.__setattr__(self, "score", float(self.score))
        object.__setattr__(self, "box", tuple(float(v) for v in self.box))


class Runtime(Protocol):
    def infer(self, image) -> Sequence[Detection]:
        ...


@dataclass(frozen=True)
class SignObservation:
    route: Route | None
    score: float
    reason: str
    detections: tuple[Detection, ...] = ()
    selected_box: tuple[float, float, float, float] | None = None

    def diagnostics(self):
        result = asdict(self)
        result["total_detections"] = len(self.detections)
        result["detections"] = result["detections"][:20]  # Limita o tamanho do tópico de debug.
        return result


class SignDetector:
    """Seleciona placas relevantes; classes conflitantes geram ausência de leitura.

    A inferência usa a imagem inteira, como na validação. A ROI filtra o centro
    das caixas depois da inferência; não recorta a entrada da rede.
    """
    def __init__(self, runtime: Runtime, confidence=0.4, roi=(0.5, 0.0, 1.0, 0.75)):
        if not finite_number(confidence) or not 0 < confidence <= 1:
            raise ValueError("Limiar de placa inválido")
        if (not isinstance(roi, (list, tuple)) or len(roi) != 4 or not all(finite_number(v) for v in roi)
                or not 0 <= roi[0] < roi[2] <= 1 or not 0 <= roi[1] < roi[3] <= 1):
            raise ValueError("sign_roi deve ser [x0,y0,x1,y1], normalizado")
        self.runtime = runtime
        self.confidence = confidence
        self.roi = tuple(roi)

    def detect(self, image):
        require_bgr(image)
        detections = tuple(self.runtime.infer(image))
        if not detections:
            return SignObservation(None, 0.0, "no_detection")
        h, w = image.shape[:2]
        x0, y0, x1, y1 = self.roi
        relevant = [d for d in detections
                    if x0 <= (d.box[0] + d.box[2]) / (2 * w) <= x1
                    and y0 <= (d.box[1] + d.box[3]) / (2 * h) <= y1]
        if not relevant:
            return SignObservation(None, 0.0, "outside_roi", detections)
        accepted = [d for d in relevant if d.score >= self.confidence]
        if not accepted:
            return SignObservation(None, 0.0, "below_threshold", detections)
        routes = {LABEL_TO_ROUTE[d.label] for d in accepted}
        if len(routes) != 1:
            return SignObservation(None, 0.0, "ambiguous", detections)
        best = max(accepted, key=lambda d: d.score)
        return SignObservation(LABEL_TO_ROUTE[best.label], best.score, "accepted",
                               detections, best.box)
