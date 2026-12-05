"""Percepção da missão: lê o quadro mais recente e roda só o detector que o estado pede."""
from dataclasses import dataclass
from enum import Enum
from typing import Protocol

from trekking_core.settings import CameraConfig

from trekking_perception.camera.source import CameraSource, CameraTimeoutError, Frame, median_depth_m
from trekking_perception.signs.detector import LABEL_TO_ROUTE, Detection, SignDetector, SignObservation
from trekking_perception.traffic_light import StartLightState, TrafficLightDetector


class PerceptionMode(Enum):
    OFF = "off"
    TRAFFIC_LIGHT = "traffic_light"
    SIGNS = "signs"


@dataclass(frozen=True)
class PerceptionSample:
    """Resultado de um quadro novo. `stamp_s` é o instante do quadro (relógio injetado na câmera).

    `light`, `sign` e `sign_depth_m` vazios significam um quadro novo ainda não processado (batimento da câmera).
    """
    stamp_s: float
    light: StartLightState | None
    sign: SignObservation | None
    sign_depth_m: float | None


class Perception(Protocol):
    def step(self, mode: PerceptionMode, now_s: float) -> PerceptionSample | None:
        """Processa o quadro mais recente no modo pedido. `None` = sem quadro novo.

        `light` só vem em `TRAFFIC_LIGHT` e `sign` e `sign_depth_m` só em `SIGNS`.
        Levanta `CameraUnavailableError` se a câmera não existe ou foi fechada.
        """

    def invalidate(self) -> None:
        """Descarta pedidos e resultados pendentes: nenhum resultado anterior a esta chamada é devolvido."""


class FrameProcessor(Protocol):
    def process(self, frame: Frame, mode: PerceptionMode) -> PerceptionSample:
        """Roda só o detector que `mode` pede (`TRAFFIC_LIGHT` ou `SIGNS`) sobre o quadro."""


class DetectorProcessor:
    """`FrameProcessor` sobre os detectores reais de semáforo e de placas."""

    def __init__(self, light_detector: TrafficLightDetector, sign_detector: SignDetector,
                 camera_config: CameraConfig):
        self._light_detector = light_detector
        self._sign_detector = sign_detector
        self._camera_config = camera_config

    def process(self, frame: Frame, mode: PerceptionMode) -> PerceptionSample:
        """Levanta `ValueError` em `OFF`."""
        if mode is PerceptionMode.OFF:
            raise ValueError("DetectorProcessor.process não aceita o modo OFF")
        if mode is PerceptionMode.TRAFFIC_LIGHT:
            return PerceptionSample(frame.stamp_s, self._light_detector.update(frame.bgr, frame.stamp_s), None, None)
        observation = self._sign_detector.detect(frame.bgr)
        observation, depth_m = self._nearest_sign(frame, observation)
        return PerceptionSample(frame.stamp_s, None, observation, depth_m)

    def _nearest_sign(self, frame: Frame, observation: SignObservation) -> tuple[SignObservation, float | None]:
        """Entre as detecções aceitas na ROI, fica a placa mais próxima (D37).

        O `SignDetector` descarta o quadro (`ambiguous`) quando duas placas de rotas diferentes passam do limiar, e a
        placa da esquina seguinte, alinhada atrás da atual, divide os votos. Aqui vale a de menor profundidade mediana;
        sem profundidade válida em nenhuma, a de maior área de caixa; empate, a de maior score. Sem `roi`/`confidence`
        no detector (roteirizado) ou sem detecção aceita, devolve o que o detector deu.
        """
        roi = getattr(self._sign_detector, "roi", None)
        confidence = getattr(self._sign_detector, "confidence", None)
        if observation.reason not in ("accepted", "ambiguous") or roi is None or confidence is None:
            return observation, self._depth_m(frame, observation.selected_box)
        height, width = frame.bgr.shape[:2]
        accepted = [d for d in observation.detections
                    if d.score >= confidence
                    and roi[0] <= (d.box[0] + d.box[2]) / (2 * width) <= roi[2]
                    and roi[1] <= (d.box[1] + d.box[3]) / (2 * height) <= roi[3]]
        if not accepted:
            return observation, self._depth_m(frame, observation.selected_box)
        depths = [self._depth_m(frame, d.box) for d in accepted]
        best = min(range(len(accepted)), key=lambda i: _nearest_key(accepted[i], depths[i]))
        chosen = accepted[best]
        selected = SignObservation(LABEL_TO_ROUTE[chosen.label], chosen.score, "accepted", observation.detections,
                                   chosen.box)
        return selected, depths[best]

    def _depth_m(self, frame: Frame, box: tuple[float, float, float, float] | None) -> float | None:
        if box is None:
            return None
        return median_depth_m(frame, box, self._camera_config.depth_box_center_fraction,
                              self._camera_config.min_valid_depth_pixels)


def _nearest_key(detection: Detection, depth_m: float | None) -> tuple[int, float, float, float]:
    """Menor profundidade primeiro; sem profundidade, depois, maior área; empate, maior score."""
    x0, y0, x1, y1 = detection.box
    area = (x1 - x0) * (y1 - y0)
    if depth_m is None:
        return 1, 0.0, -area, -detection.score
    return 0, depth_m, 0.0, -detection.score


class InlinePerception:
    """`Perception` que lê a câmera e infere no próprio chamador (sem thread)."""

    def __init__(self, camera: CameraSource, light_detector: TrafficLightDetector,
                 sign_detector: SignDetector, camera_config: CameraConfig):
        self._camera = camera
        self._processor = DetectorProcessor(light_detector, sign_detector, camera_config)
        self._last_stamp_s: float | None = None

    def step(self, mode: PerceptionMode, now_s: float) -> PerceptionSample | None:
        """Levanta `ValueError` em `OFF`. Quadro repetido ou atrasado (`stamp_s` já visto) devolve `None`."""
        if mode is PerceptionMode.OFF:
            raise ValueError("InlinePerception.step não aceita o modo OFF")
        try:
            frame = self._camera.read()
        except CameraTimeoutError:
            return None
        if self._last_stamp_s is not None and frame.stamp_s <= self._last_stamp_s:
            return None
        self._last_stamp_s = frame.stamp_s
        return self._processor.process(frame, mode)

    def invalidate(self) -> None:
        """Não guarda pedidos nem resultados: nada a descartar."""
