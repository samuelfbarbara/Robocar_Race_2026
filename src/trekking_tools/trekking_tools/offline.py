"""Peças da missão offline: relógio simulado, câmera sintética e processador roteirizado de semáforo e placas.

Nada aqui abre hardware. O `ScenarioProcessor` lê o alvo e a pose de outra thread; isso só é aceitável
neste harness, onde `Pose` e `Corner` são imutáveis e trocados por atribuição.
"""
import math
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import Protocol

import numpy as np
from trekking_core.odometry import Pose
from trekking_core.settings import ConfigError, Corner, _open, _Section
from trekking_perception.camera.source import CameraTimeoutError, CameraUnavailableError, Frame
from trekking_perception.perception import PerceptionMode, PerceptionSample
from trekking_perception.signs.detector import Route, SignObservation
from trekking_perception.traffic_light import StartLightState, StartPhase

SIGN_BOX_PX = (0.0, 0.0, 10.0, 10.0)
CORNER_MATCH_TOLERANCE_M = 1e-6
CORNER_KEY_DECIMALS = 6


class TimeWaiter(Protocol):
    def wait_until(self, deadline_s: float, real_timeout_s: float) -> bool:
        """Espera até o relógio chegar a `deadline_s`, em no máximo `real_timeout_s` de tempo real. `False` se estourar."""


class SimClock:
    """Relógio simulado: só avança em `advance`, que acorda quem espera em `wait_until`."""

    def __init__(self) -> None:
        self._cond = threading.Condition()
        self._now_s = 0.0

    @property
    def now_s(self) -> float:
        return self._now_s

    def __call__(self) -> float:
        return self._now_s

    def advance(self, dt_s: float) -> None:
        if not (math.isfinite(dt_s) and dt_s >= 0):
            raise ValueError(f"dt_s deve ser finito e >= 0, recebeu {dt_s}")
        with self._cond:
            self._now_s += dt_s
            self._cond.notify_all()

    def wait_until(self, deadline_s: float, real_timeout_s: float) -> bool:
        with self._cond:
            return self._cond.wait_for(lambda: self._now_s >= deadline_s, real_timeout_s)


class RealTimeWait:
    """`TimeWaiter` em tempo real: `clock` é um relógio monotônico do sistema, com a mesma origem dos prazos."""

    def __init__(self, clock: Callable[[], float]):
        self._clock = clock

    def wait_until(self, deadline_s: float, real_timeout_s: float) -> bool:
        remaining_s = deadline_s - self._clock()
        if remaining_s > 0:
            time.sleep(min(remaining_s, real_timeout_s))
        return self._clock() >= deadline_s


class SyntheticCamera:
    """`CameraSource` que entrega quadros pretos a cada `frame_period_s` do relógio de `waiter`.

    `unavailable_at_s` simula a desconexão e `stall_at_s`, a câmera que para de entregar quadros
    (só estoura `frame_timeout_s`). O primeiro `read` não espera.
    """

    def __init__(self, clock: Callable[[], float], waiter: TimeWaiter, frame_period_s: float,
                 frame_timeout_s: float, width_px: int, height_px: int,
                 unavailable_at_s: float | None = None, stall_at_s: float | None = None):
        self._clock = clock
        self._waiter = waiter
        self._frame_period_s = frame_period_s
        self._frame_timeout_s = frame_timeout_s
        self._shape = (height_px, width_px, 3)
        self._unavailable_at_s = unavailable_at_s
        self._stall_at_s = stall_at_s
        self._last_stamp_s: float | None = None
        self._closed = False

    def read(self) -> Frame:
        """Levanta `CameraUnavailableError` fechada ou desconectada e `CameraTimeoutError` sem quadro a tempo."""
        if self._closed:
            raise CameraUnavailableError("Câmera fechada")
        if self._unavailable_at_s is not None and self._clock() >= self._unavailable_at_s:
            raise CameraUnavailableError("câmera sintética desconectada")
        if self._stall_at_s is not None and self._clock() >= self._stall_at_s:
            self._waiter.wait_until(math.inf, self._frame_timeout_s)
            raise CameraTimeoutError("câmera sintética parada")
        if self._last_stamp_s is not None and not self._waiter.wait_until(
                self._last_stamp_s + self._frame_period_s, self._frame_timeout_s):
            raise CameraTimeoutError(f"Nenhum quadro em {self._frame_timeout_s} s")
        self._last_stamp_s = self._clock()
        return Frame(np.zeros(self._shape, dtype=np.uint8), None, self._last_stamp_s)

    def close(self) -> None:
        self._closed = True


@dataclass(frozen=True)
class ScenarioSign:
    """Placa na esquina `(x_m, y_m)`, lida com `score` e `depth_m`; `visible_within_m` limita a distância de leitura."""
    x_m: float
    y_m: float
    route: Route
    score: float
    depth_m: float | None
    visible_within_m: float | None


@dataclass(frozen=True)
class ScenarioConfig:
    """Roteiro da missão offline. Tempos em s: `green_at_s` conta da largada e `max_duration_s` encerra a missão."""
    green_at_s: float
    inference_latency_s: float
    camera_unavailable_at_s: float | None
    camera_stall_at_s: float | None
    max_duration_s: float
    signs: tuple[ScenarioSign, ...]


def _optional_number(section: _Section, key: str, **limits: float) -> float | None:
    if section.raw(key) is None:
        return None
    return section.number(key, **limits)


def _corner_key(x_m: float, y_m: float) -> tuple[float, float]:
    return round(x_m, CORNER_KEY_DECIMALS), round(y_m, CORNER_KEY_DECIMALS)


def load_scenario(path: Path) -> ScenarioConfig:
    """Carrega e valida um roteiro; qualquer problema é um `ConfigError` com o nome do arquivo e da chave."""
    root = _open(path)
    signs = []
    for item in root.items("signs"):
        route_name = item.text("route")
        try:
            route = Route(route_name)
        except ValueError as exc:
            raise item._fail("route", f"deve ser um de {[route.value for route in Route]}, recebeu {route_name!r}") from exc
        signs.append(ScenarioSign(item.number("x_m"), item.number("y_m"), route, item.number("score", ge=0, le=1),
                                  _optional_number(item, "depth_m", gt=0),
                                  _optional_number(item, "visible_within_m", gt=0)))
        item.finish()
    corners = [_corner_key(sign.x_m, sign.y_m) for sign in signs]
    if len(set(corners)) != len(corners):
        raise ConfigError(f"{path.name}: chave 'signs' tem duas placas na mesma esquina")
    config = ScenarioConfig(
        green_at_s=root.number("green_at_s", ge=0),
        inference_latency_s=root.number("inference_latency_s", ge=0),
        camera_unavailable_at_s=_optional_number(root, "camera_unavailable_at_s", ge=0),
        camera_stall_at_s=_optional_number(root, "camera_stall_at_s", ge=0),
        max_duration_s=root.number("max_duration_s", gt=0),
        signs=tuple(signs),
    )
    root.finish()
    return config


class ScenarioProcessor:
    """`FrameProcessor` roteirizado: verde depois de `green_at_s` da largada e a placa da esquina-alvo."""

    def __init__(self, scenario: ScenarioConfig, start_s: float, target: Callable[[], Corner],
                 pose: Callable[[], Pose], sleep: Callable[[float], None]):
        self._scenario = scenario
        self._start_s = start_s
        self._target = target
        self._pose = pose
        self._sleep = sleep

    def process(self, frame: Frame, mode: PerceptionMode) -> PerceptionSample:
        """Levanta `ValueError` em `OFF`. Dorme `inference_latency_s` antes de responder."""
        if mode is PerceptionMode.OFF:
            raise ValueError("ScenarioProcessor.process não aceita o modo OFF")
        if self._scenario.inference_latency_s > 0:
            self._sleep(self._scenario.inference_latency_s)
        if mode is PerceptionMode.TRAFFIC_LIGHT:
            return PerceptionSample(frame.stamp_s, self._light_state(frame.stamp_s), None, None)
        sign = self._visible_sign()
        if sign is None:
            return PerceptionSample(frame.stamp_s, None, SignObservation(None, 0.0, "no_detection"), None)
        return PerceptionSample(frame.stamp_s, None,
                                SignObservation(sign.route, sign.score, "accepted", (), SIGN_BOX_PX), sign.depth_m)

    def _light_state(self, stamp_s: float) -> StartLightState:
        if stamp_s - self._start_s >= self._scenario.green_at_s:
            return StartLightState(StartPhase.START_AUTHORIZED, True, None, 0)
        return StartLightState(StartPhase.WAITING_RED, False, None, 0)

    def _visible_sign(self) -> ScenarioSign | None:
        target, pose = self._target(), self._pose()
        for sign in self._scenario.signs:
            if abs(sign.x_m - target.x_m) > CORNER_MATCH_TOLERANCE_M or abs(sign.y_m - target.y_m) > CORNER_MATCH_TOLERANCE_M:
                continue
            if sign.visible_within_m is None or math.hypot(pose.x_m - target.x_m, pose.y_m - target.y_m) <= sign.visible_within_m:
                return sign
        return None
