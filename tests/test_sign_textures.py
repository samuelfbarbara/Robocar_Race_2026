"""Barreira das texturas de placa: o detector treinado real precisa ler cada textura em 3 escalas de perspectiva."""
import cv2
import numpy as np
import pytest
from trekking_core.settings import CONFIG_DIR, load_vision
from trekking_perception.signs.detector import Route
from trekking_perception.signs.factory import build_sign_detector
from trekking_tools.gazebo_harness import make_sign_texture

IMAGE_SIZE_PX = (640, 480)
SIDES_PX = (40, 70, 110)
CENTER_PX = (470, 200)
BACKGROUND_BGR = 220
PERSPECTIVE_SKEW_PX = 0.04


@pytest.fixture(scope="module")
def detector():
    return build_sign_detector(load_vision(CONFIG_DIR / "vision.json"), CONFIG_DIR.parent)


def scene_with(texture, side_px):
    scene = np.full((IMAGE_SIZE_PX[1], IMAGE_SIZE_PX[0], 3), BACKGROUND_BGR, np.uint8)
    resized = cv2.resize(texture, (side_px, side_px), interpolation=cv2.INTER_AREA)
    corners = np.float32([[0, 0], [side_px, 0], [side_px, side_px], [0, side_px]])
    skew = side_px * PERSPECTIVE_SKEW_PX
    target = corners + np.float32([[CENTER_PX[0] - side_px / 2, CENTER_PX[1] - side_px / 2 + offset]
                                   for offset in (skew, -skew, skew, -skew)])
    matrix = cv2.getPerspectiveTransform(corners, target)
    cv2.warpPerspective(resized, matrix, IMAGE_SIZE_PX, dst=scene, borderMode=cv2.BORDER_TRANSPARENT)
    return scene


@pytest.mark.parametrize("route", list(Route))
def test_detector_reads_the_texture_at_three_scales(detector, route):
    texture = make_sign_texture(route)
    reads = [detector.detect(scene_with(texture, side_px)).route for side_px in SIDES_PX]
    assert reads == [route] * len(SIDES_PX)
