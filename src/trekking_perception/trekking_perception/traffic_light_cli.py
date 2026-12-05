"""Diagnóstico do semáforo de largada com webcam USB: mostra as candidatas e a fase da FSM.

Teclas: R reinicia a sequência e Q sai. Nenhum motor é acionado.
"""
import argparse
import dataclasses
import logging
import time
from collections.abc import Sequence

import cv2
from trekking_core.settings import (
    CONFIG_DIR,
    ColorTriplet,
    TrafficLightConfig,
    load_camera,
    load_traffic_light,
)

from trekking_perception.traffic_light import LampColor, StartLightState, StartPhase, TrafficLightDetector

LOGGER = logging.getLogger(__name__)

WINDOW_TITLE = "RoboCar - Detector de Semaforo"
LAMP_BGR = {LampColor.RED: (0, 0, 255), LampColor.YELLOW: (0, 255, 255), LampColor.GREEN: (0, 255, 0)}
SELECTED_BGR = (255, 255, 255)
PANEL_BGR = (30, 30, 30)
TEXT_BGR = (255, 255, 255)
SUBTEXT_BGR = (200, 200, 200)
AUTHORIZED_BGR = (0, 255, 0)
BLOCKED_BGR = (0, 0, 255)
PANEL_HEIGHT_PX = 100
FPS_SMOOTHING = 0.9
FONT = cv2.FONT_HERSHEY_SIMPLEX
QUIT_KEY = ord("q")
RESET_KEY = ord("r")
KEY_MASK = 0xFF


def frames_required(state: StartLightState, detector_config: TrafficLightConfig) -> int:
    match state.phase:
        case StartPhase.WAITING_RED:
            return detector_config.confirm_frames.red
        case StartPhase.WAITING_YELLOW:
            return detector_config.confirm_frames.yellow
        case StartPhase.WAITING_GREEN:
            return detector_config.confirm_frames.green
        case StartPhase.START_AUTHORIZED:
            return 0


def draw_overlay(frame, detector: TrafficLightDetector, state: StartLightState, required: int, fps: float) -> None:
    lamps = detector.last_lamps
    for color, regions in ((LampColor.RED, lamps.red), (LampColor.YELLOW, lamps.yellow),
                           (LampColor.GREEN, lamps.green)):
        for region in regions:
            x, y, width, height = region.bbox_px
            cv2.rectangle(frame, (x, y), (x + width, y + height), LAMP_BGR[color], 1)
    if state.selected_region is not None:
        x, y, width, height = state.selected_region.bbox_px
        cv2.rectangle(frame, (x, y), (x + width, y + height), SELECTED_BGR, 3)
    cv2.rectangle(frame, (0, 0), (frame.shape[1], PANEL_HEIGHT_PX), PANEL_BGR, -1)
    cv2.putText(frame, state.phase.name, (12, 26), FONT, 0.58, TEXT_BGR, 2)
    cv2.putText(frame, f"Confirmacao: {state.confirmed_frames}/{required}", (12, 50), FONT, 0.45, SUBTEXT_BGR, 1)
    cv2.putText(frame, f"FPS: {fps:.1f}", (frame.shape[1] - 120, 50), FONT, 0.45, SUBTEXT_BGR, 1)
    message, message_bgr = ("LARGADA AUTORIZADA!", AUTHORIZED_BGR) if state.start_authorized else (
        "MOTORES BLOQUEADOS", BLOCKED_BGR)
    cv2.putText(frame, message, (12, 76), FONT, 0.55, message_bgr, 2)


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Detector de semáforo - RoboCar Race 2026")
    parser.add_argument("--camera-index", type=int, default=0, help="Índice da webcam USB")
    parser.add_argument("--min-area-px2", type=float, help="Substitui min_area_px2 das 3 cores em config/traffic_light.json")
    args = parser.parse_args(argv)
    if args.min_area_px2 is not None and args.min_area_px2 <= 0:
        parser.error("--min-area-px2 deve ser maior que zero")
    logging.basicConfig(level=logging.INFO, format="[%(levelname)s] %(message)s")

    config = load_traffic_light(CONFIG_DIR / "traffic_light.json")
    if args.min_area_px2 is not None:
        config = dataclasses.replace(config, min_area_px2=ColorTriplet(args.min_area_px2, args.min_area_px2,
                                                                         args.min_area_px2))
    camera_config = load_camera(CONFIG_DIR / "camera.json")
    capture = cv2.VideoCapture(args.camera_index)
    if not capture.isOpened():
        LOGGER.error("Não foi possível abrir a webcam %d", args.camera_index)
        return 1
    capture.set(cv2.CAP_PROP_FRAME_WIDTH, camera_config.width_px)
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, camera_config.height_px)

    detector = TrafficLightDetector(config)
    detector.reset(time.monotonic())
    LOGGER.info("Webcam iniciada. R reinicia, Q sai.")
    previous_s = time.monotonic()
    fps = 0.0
    try:
        while True:
            ok, frame = capture.read()
            if not ok:
                LOGGER.error("Falha ao capturar imagem")
                return 1
            now_s = time.monotonic()
            if now_s > previous_s:
                instant_fps = 1 / (now_s - previous_s)
                fps = instant_fps if fps == 0 else FPS_SMOOTHING * fps + (1 - FPS_SMOOTHING) * instant_fps
            previous_s = now_s
            state = detector.update(frame, now_s)
            draw_overlay(frame, detector, state, frames_required(state, config), fps)
            cv2.imshow(WINDOW_TITLE, frame)
            key = cv2.waitKey(1) & KEY_MASK
            if key == QUIT_KEY:
                return 0
            if key == RESET_KEY:
                detector.reset(time.monotonic())
    finally:
        capture.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    raise SystemExit(main())
