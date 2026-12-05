"""Detector do semáforo de largada: três lâmpadas verticais (vermelho, amarelo, verde) e a FSM da sequência.

Detector original de Vitor Augusto Tibério (RoboCar Race 2026), padronizado com tipos, parâmetros em
`config/traffic_light.json`, relógio injetado e logging. A autorização é só lógica: nenhum motor é acionado.
Os HSV precisam ser validados com a câmera que vai no robô (checklist de pista).
"""
import logging
import math
from dataclasses import dataclass
from enum import Enum

import cv2
import numpy as np
from trekking_core.settings import ColorTriplet, TrafficLightConfig

from trekking_perception.image_input import require_bgr

LOGGER = logging.getLogger(__name__)


class LampColor(Enum):
    RED = "red"
    YELLOW = "yellow"
    GREEN = "green"


class StartPhase(Enum):
    WAITING_RED = "waiting_red"
    WAITING_YELLOW = "waiting_yellow"
    WAITING_GREEN = "waiting_green"
    START_AUTHORIZED = "start_authorized"


@dataclass(frozen=True)
class Region:
    """Lâmpada candidata. `bbox_px` é `(x, y, largura, altura)`; `diameter_px` é a média dos lados (>= 1)."""
    center_px: tuple[float, float]
    diameter_px: float
    bbox_px: tuple[int, int, int, int]
    area_px2: float


type LampDetections = ColorTriplet[tuple[Region, ...]]

NO_LAMPS: LampDetections = ColorTriplet((), (), ())


@dataclass(frozen=True)
class StartLightState:
    """Resultado de um quadro. `confirmed_frames` conta quadros consecutivos válidos da fase atual."""
    phase: StartPhase
    start_authorized: bool
    selected_region: Region | None
    confirmed_frames: int


def _for_color[T](values: ColorTriplet[T], color: LampColor) -> T:
    match color:
        case LampColor.RED:
            return values.red
        case LampColor.YELLOW:
            return values.yellow
        case LampColor.GREEN:
            return values.green


def detect_regions(hsv: np.ndarray, color: LampColor, config: TrafficLightConfig) -> list[Region]:
    """Regiões circulares da cor pedida, da maior para a menor área.

    Segmenta por faixas HSV, aplica abertura e fechamento morfológicos e filtra os contornos por
    área, circularidade e proporção largura/altura.
    """
    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
    for hsv_range in _for_color(config.hsv_ranges, color):
        mask = cv2.bitwise_or(mask, cv2.inRange(hsv, np.array(hsv_range.low), np.array(hsv_range.high)))
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (config.morph_kernel_px, config.morph_kernel_px))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    min_aspect, max_aspect = config.aspect_ratio
    regions = []
    for contour in contours:
        area = cv2.contourArea(contour)
        if area < _for_color(config.min_area_px2, color):
            continue
        perimeter = cv2.arcLength(contour, True)
        if perimeter <= 0:
            continue
        circularity = 4 * math.pi * area / perimeter ** 2
        x, y, width, height = cv2.boundingRect(contour)
        if circularity < _for_color(config.min_circularity, color) or not min_aspect <= width / height <= max_aspect:
            continue
        regions.append(Region((x + width / 2, y + height / 2), (width + height) / 2, (x, y, width, height), area))
    regions.sort(key=lambda region: region.area_px2, reverse=True)
    return regions


def detect_lamps(bgr: np.ndarray, config: TrafficLightConfig) -> LampDetections:
    """Regiões candidatas das três cores em um quadro BGR."""
    require_bgr(bgr)
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    return ColorTriplet(*(tuple(detect_regions(hsv, color, config)) for color in LampColor))


def _center_distance_px(first: Region, second: Region) -> float:
    return math.hypot(second.center_px[0] - first.center_px[0], second.center_px[1] - first.center_px[1])


def find_nearby_region(regions, reference: Region, config: TrafficLightConfig) -> Region | None:
    """Região mais próxima de `reference` com deslocamento e diâmetro compatíveis: acompanha a mesma lâmpada."""
    tolerance_px = max(config.tracking_min_tolerance_px, config.tracking_tolerance_factor * reference.diameter_px)
    low_ratio, high_ratio = config.tracking_diameter_ratio
    candidates = [
        (distance, region) for region in regions
        if (distance := _center_distance_px(region, reference)) <= tolerance_px
        and low_ratio <= region.diameter_px / reference.diameter_px <= high_ratio
    ]
    return min(candidates, key=lambda item: item[0])[1] if candidates else None


def find_region_below(regions, reference: Region, config: TrafficLightConfig,
                      expected_spacing_px: float | None = None) -> Region | None:
    """Região aproximadamente abaixo de `reference`, a mais compatível em alinhamento e espaçamento.

    Sem `expected_spacing_px` aceita espaçamentos amplos, em diâmetros de `reference`; com ele, exige
    um espaçamento próximo do observado entre as lâmpadas anteriores.
    """
    if expected_spacing_px is not None and expected_spacing_px <= 0:
        return None
    ref_x, ref_y = reference.center_px
    ref_diameter = reference.diameter_px
    low_ratio, high_ratio = config.below_diameter_ratio
    if expected_spacing_px is None:
        low_px, high_px = (factor * ref_diameter for factor in config.below_spacing_diameters)
        target_px, error_scale_px = config.below_nominal_spacing_diameters * ref_diameter, ref_diameter
    else:
        low_px, high_px = (factor * expected_spacing_px for factor in config.below_expected_distance_ratio)
        target_px = error_scale_px = expected_spacing_px
    best_error, best_region = math.inf, None
    for region in regions:
        offset_x = abs(region.center_px[0] - ref_x)
        offset_y = region.center_px[1] - ref_y
        if offset_y <= 0 or offset_x > max(config.below_min_dx_px, ref_diameter):
            continue
        if not low_ratio <= region.diameter_px / ref_diameter <= high_ratio:
            continue
        if not low_px <= offset_y <= high_px:
            continue
        error = offset_x / ref_diameter + abs(offset_y - target_px) / error_scale_px
        if error < best_error:
            best_error, best_region = error, region
    return best_region


class StartLightFsm:
    """FSM da largada: vermelho, amarelo e verde confirmados em quadros consecutivos e na posição esperada.

    Com `require_full_sequence`, o verde só autoriza depois de vermelho e amarelo, e a sequência reinicia se
    uma transição levar mais de `transition_timeout_s`. Sem ele, `confirm_frames.green` quadros verdes
    consecutivos e estáveis em posição autorizam a partir de qualquer fase. Depois de autorizada, a FSM
    só volta ao início com `reset`.
    """

    def __init__(self, config: TrafficLightConfig):
        self._config = config
        self._phase_entered_s = 0.0
        self._clear()

    def reset(self, now_s: float) -> None:
        """Descarta referências e contadores e recomeça a observar o semáforo em `now_s`."""
        self._clear()
        self._phase_entered_s = now_s
        LOGGER.info("Detector de semáforo reiniciado; aguardando novo ciclo")

    def update(self, detections: LampDetections, now_s: float) -> StartLightState:
        """Avança a FSM com as regiões de um quadro, observadas no instante `now_s` (s)."""
        if self._authorized:
            return self._state()
        self._selected = None
        if self._config.require_full_sequence:
            self._update_full_sequence(detections, now_s)
        else:
            self._update_green_only(detections.green)
        LOGGER.debug("fase=%s vermelhos=%d amarelos=%d verdes=%d contador=%d", self._phase.name,
                     len(detections.red), len(detections.yellow), len(detections.green), self._count)
        return self._state()

    def _update_full_sequence(self, detections: LampDetections, now_s: float) -> None:
        timed_out = now_s - self._phase_entered_s > self._config.transition_timeout_s
        if self._phase is StartPhase.WAITING_RED:
            self._update_red(detections.red, now_s)
        elif timed_out:
            LOGGER.warning("Tempo máximo entre transições excedido (%.1f s)", self._config.transition_timeout_s)
            self.reset(now_s)
        elif self._phase is StartPhase.WAITING_YELLOW:
            self._update_yellow(detections.yellow, now_s)
        else:
            self._update_green(detections.green)

    def _clear(self) -> None:
        self._phase = StartPhase.WAITING_RED if self._config.require_full_sequence else StartPhase.WAITING_GREEN
        self._count = 0
        self._red: Region | None = None
        self._yellow: Region | None = None
        self._green: Region | None = None
        self._selected: Region | None = None
        self._authorized = False

    def _state(self) -> StartLightState:
        return StartLightState(self._phase, self._authorized, self._selected, self._count)

    def _advance(self, phase: StartPhase, now_s: float) -> None:
        self._phase = phase
        self._count = 0
        self._phase_entered_s = now_s

    def _authorize(self) -> None:
        self._authorized = True
        self._phase = StartPhase.START_AUTHORIZED
        LOGGER.info("Verde confirmado: largada autorizada")

    def _update_red(self, reds: tuple[Region, ...], now_s: float) -> None:
        if self._red is None:
            candidate = reds[0] if reds else None
        else:
            candidate = find_nearby_region(reds, self._red, self._config)
        if candidate is None:
            self._count = 0
            self._red = None
        else:
            self._red = self._selected = candidate
            self._count += 1
        if self._count >= self._config.confirm_frames.red:
            LOGGER.info("Vermelho confirmado; aguardando amarelo")
            self._advance(StartPhase.WAITING_YELLOW, now_s)

    def _update_yellow(self, yellows: tuple[Region, ...], now_s: float) -> None:
        candidate = find_region_below(yellows, self._red, self._config)
        if candidate is None:
            self._count = 0
            if yellows:
                LOGGER.debug("Amarelo encontrado, mas fora da geometria esperada")
        else:
            self._yellow = self._selected = candidate
            self._count += 1
        if self._count >= self._config.confirm_frames.yellow:
            LOGGER.info("Amarelo confirmado; aguardando verde")
            self._advance(StartPhase.WAITING_GREEN, now_s)

    def _update_green(self, greens: tuple[Region, ...]) -> None:
        spacing_px = self._yellow.center_px[1] - self._red.center_px[1]
        candidate = find_region_below(greens, self._yellow, self._config, expected_spacing_px=spacing_px)
        if candidate is None:
            self._count = 0
            self._green = None
            if greens:
                LOGGER.debug("Verde encontrado, mas fora da geometria esperada")
        else:
            if self._green is not None and find_nearby_region([candidate], self._green, self._config) is None:
                self._count = 0
            self._green = self._selected = candidate
            self._count += 1
        if self._count >= self._config.confirm_frames.green:
            self._authorize()

    def _update_green_only(self, greens: tuple[Region, ...]) -> None:
        tracked = find_nearby_region(greens, self._green, self._config) if self._green is not None else None
        if tracked is not None:
            self._count += 1
        else:
            tracked = greens[0] if greens else None
            self._count = 1 if tracked is not None else 0
        self._green = self._selected = tracked
        if self._count >= self._config.confirm_frames.green:
            self._authorize()


class TrafficLightDetector:
    """Quadro BGR para estado da largada: detecta as três cores e alimenta a `StartLightFsm`."""

    def __init__(self, config: TrafficLightConfig):
        self._config = config
        self._fsm = StartLightFsm(config)
        self._last_lamps: LampDetections = NO_LAMPS

    @property
    def last_lamps(self) -> LampDetections:
        """Candidatas do último quadro processado, para visualização."""
        return self._last_lamps

    def reset(self, now_s: float) -> None:
        self._fsm.reset(now_s)

    def update(self, bgr: np.ndarray, now_s: float) -> StartLightState:
        """Processa um quadro BGR `uint8` observado em `now_s` (s)."""
        self._last_lamps = detect_lamps(bgr, self._config)
        return self._fsm.update(self._last_lamps, now_s)
