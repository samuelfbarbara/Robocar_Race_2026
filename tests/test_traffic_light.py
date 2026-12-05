import dataclasses

import cv2
import numpy as np
import pytest
from trekking_core.settings import CONFIG_DIR, ColorTriplet, HsvRange, load_traffic_light
from trekking_perception.traffic_light import (
    LampColor,
    StartLightFsm,
    StartPhase,
    TrafficLightDetector,
    detect_lamps,
    detect_regions,
)

from trekking_perception import traffic_light_cli

FRAME_SIZE_HW = (480, 640)
LAMP_RADIUS_PX = 20
LAMP_CENTER_X_PX = 320
LAMP_Y_PX = {LampColor.RED: 100, LampColor.YELLOW: 160, LampColor.GREEN: 220}
LAMP_BGR = {LampColor.RED: (0, 0, 255), LampColor.YELLOW: (0, 255, 255), LampColor.GREEN: (0, 255, 0)}
FRAME_PERIOD_S = 0.033
TIMEOUT_S = 30.0


@pytest.fixture
def config():
    return load_traffic_light(CONFIG_DIR / "traffic_light.json")


def lamp_frame(color, center_x=LAMP_CENTER_X_PX):
    frame = np.zeros((*FRAME_SIZE_HW, 3), dtype=np.uint8)
    cv2.circle(frame, (center_x, LAMP_Y_PX[color]), LAMP_RADIUS_PX, LAMP_BGR[color], -1)
    return frame


def feed(fsm, config, color, frames, start_s=0.0, center_x=LAMP_CENTER_X_PX):
    detections = detect_lamps(lamp_frame(color, center_x), config)
    state = None
    for index in range(frames):
        state = fsm.update(detections, start_s + index * FRAME_PERIOD_S)
    return state


def test_synthetic_lamp_is_detected_in_its_own_color_only(config):
    detections = detect_lamps(lamp_frame(LampColor.GREEN), config)
    assert len(detections.green) == 1
    assert detections.red == () and detections.yellow == ()


def test_detected_region_geometry_matches_the_drawn_lamp(config):
    hsv = cv2.cvtColor(lamp_frame(LampColor.RED), cv2.COLOR_BGR2HSV)
    (region,) = detect_regions(hsv, LampColor.RED, config)
    assert region.center_px == pytest.approx((LAMP_CENTER_X_PX, LAMP_Y_PX[LampColor.RED]), abs=1)
    assert region.diameter_px == pytest.approx(2 * LAMP_RADIUS_PX, abs=2)


def test_full_sequence_authorizes_only_after_required_green_frames(config):
    fsm = StartLightFsm(config)
    feed(fsm, config, LampColor.RED, config.confirm_frames.red)
    feed(fsm, config, LampColor.YELLOW, config.confirm_frames.yellow)
    state = feed(fsm, config, LampColor.GREEN, config.confirm_frames.green - 1)
    assert not state.start_authorized
    assert state.phase is StartPhase.WAITING_GREEN
    state = feed(fsm, config, LampColor.GREEN, 1)
    assert state.start_authorized
    assert state.phase is StartPhase.START_AUTHORIZED


def test_green_alone_never_authorizes(config):
    fsm = StartLightFsm(config)
    state = feed(fsm, config, LampColor.GREEN, 3 * config.confirm_frames.green)
    assert not state.start_authorized
    assert state.phase is StartPhase.WAITING_RED


def test_green_without_yellow_after_red_does_not_authorize(config):
    fsm = StartLightFsm(config)
    feed(fsm, config, LampColor.RED, config.confirm_frames.red)
    state = feed(fsm, config, LampColor.GREEN, 3 * config.confirm_frames.green)
    assert not state.start_authorized
    assert state.phase is StartPhase.WAITING_YELLOW


def test_detector_runs_the_full_sequence_from_bgr_frames(config):
    detector = TrafficLightDetector(config)
    now_s = 0.0
    state = None
    for color, frames in ((LampColor.RED, config.confirm_frames.red), (LampColor.YELLOW, config.confirm_frames.yellow),
                          (LampColor.GREEN, config.confirm_frames.green)):
        for _ in range(frames):
            state = detector.update(lamp_frame(color), now_s)
            now_s += FRAME_PERIOD_S
    assert state.start_authorized
    assert len(detector.last_lamps.green) == 1


def test_values_in_config_equal_the_original_constants(config):
    assert config.require_full_sequence is True
    assert (config.confirm_frames.red, config.confirm_frames.yellow, config.confirm_frames.green) == (5, 1, 3)
    assert config.transition_timeout_s == 30.0
    assert config.hsv_ranges.red == (HsvRange((0, 120, 130), (10, 255, 255)), HsvRange((170, 120, 130), (179, 255, 255)))
    assert config.hsv_ranges.yellow == (HsvRange((16, 120, 130), (35, 255, 255)),)
    assert config.hsv_ranges.green == (HsvRange((41, 38, 100), (90, 255, 255)),)
    assert config.morph_kernel_px == 5
    assert config.min_area_px2 == ColorTriplet(150, 150, 68)
    assert config.min_circularity == ColorTriplet(0.65, 0.65, 0.44)
    assert config.aspect_ratio == (0.70, 1.40)
    assert (config.tracking_tolerance_factor, config.tracking_min_tolerance_px) == (0.75, 8)
    assert config.tracking_diameter_ratio == (0.6, 1.6)
    assert config.below_min_dx_px == 15
    assert config.below_diameter_ratio == (0.4, 2.5)
    assert config.below_spacing_diameters == (0.6, 6.0)
    assert config.below_nominal_spacing_diameters == 2.0
    assert config.below_expected_distance_ratio == (0.5, 1.5)


def test_transition_timeout_restarts_the_sequence_with_injected_clock(config):
    fsm = StartLightFsm(config)
    feed(fsm, config, LampColor.RED, config.confirm_frames.red, start_s=0.0)
    state = feed(fsm, config, LampColor.YELLOW, 1, start_s=TIMEOUT_S + 0.5)
    assert state.phase is StartPhase.WAITING_RED
    assert state.confirmed_frames == 0
    assert not state.start_authorized


def test_transition_inside_the_timeout_is_kept(config):
    fsm = StartLightFsm(config)
    feed(fsm, config, LampColor.RED, config.confirm_frames.red, start_s=0.0)
    state = feed(fsm, config, LampColor.YELLOW, 1, start_s=TIMEOUT_S - 0.5)
    assert state.phase is StartPhase.WAITING_GREEN


def test_reset_returns_to_waiting_red_after_authorization(config):
    fsm = StartLightFsm(config)
    feed(fsm, config, LampColor.RED, config.confirm_frames.red)
    feed(fsm, config, LampColor.YELLOW, config.confirm_frames.yellow)
    assert feed(fsm, config, LampColor.GREEN, config.confirm_frames.green).start_authorized
    fsm.reset(100.0)
    assert feed(fsm, config, LampColor.RED, 1, start_s=100.0).phase is StartPhase.WAITING_RED


def test_green_alone_authorizes_when_full_sequence_is_not_required(config):
    relaxed = dataclasses.replace(config, require_full_sequence=False)
    fsm = StartLightFsm(relaxed)
    assert not feed(fsm, relaxed, LampColor.GREEN, relaxed.confirm_frames.green - 1).start_authorized
    assert feed(fsm, relaxed, LampColor.GREEN, 1).start_authorized


def test_relaxed_green_that_jumps_in_position_restarts_its_count(config):
    relaxed = dataclasses.replace(config, require_full_sequence=False)
    fsm = StartLightFsm(relaxed)
    feed(fsm, relaxed, LampColor.GREEN, relaxed.confirm_frames.green - 1)
    moved = feed(fsm, relaxed, LampColor.GREEN, 1, center_x=LAMP_CENTER_X_PX + 120)
    assert not moved.start_authorized
    assert moved.confirmed_frames == 1


def tinted_frame(center_xy, radius_px, hsv):
    frame = np.zeros((*FRAME_SIZE_HW, 3), dtype=np.uint8)
    bgr = cv2.cvtColor(np.uint8([[hsv]]), cv2.COLOR_HSV2BGR)[0, 0]
    cv2.circle(frame, center_xy, radius_px, tuple(int(channel) for channel in bgr), -1)
    return frame


def test_dim_bluish_green_led_with_a_seven_pixel_radius_is_detected(config):
    frame = tinted_frame((LAMP_CENTER_X_PX, LAMP_Y_PX[LampColor.GREEN]), 7, (75, 60, 230))
    assert len(detect_lamps(frame, config).green) == 1


def test_grayish_green_blob_without_red_and_yellow_never_authorizes_the_start(config):
    detector = TrafficLightDetector(config)
    blob = tinted_frame((LAMP_CENTER_X_PX, LAMP_Y_PX[LampColor.GREEN]), 12, (70, 45, 180))
    assert len(detect_lamps(blob, config).green) == 1
    for index in range(10 * config.confirm_frames.green):
        state = detector.update(blob, index * FRAME_PERIOD_S)
        assert not state.start_authorized
    assert state.phase is StartPhase.WAITING_RED


def test_the_relaxed_green_thresholds_do_not_apply_to_red_and_yellow(config):
    small_red = tinted_frame((LAMP_CENTER_X_PX, LAMP_Y_PX[LampColor.RED]), 6, (0, 255, 255))
    small_yellow = tinted_frame((LAMP_CENTER_X_PX, LAMP_Y_PX[LampColor.YELLOW]), 6, (25, 255, 255))
    small_green = tinted_frame((LAMP_CENTER_X_PX, LAMP_Y_PX[LampColor.GREEN]), 6, (60, 255, 255))
    assert detect_lamps(small_red, config).red == ()
    assert detect_lamps(small_yellow, config).yellow == ()
    assert len(detect_lamps(small_green, config).green) == 1


def test_the_cli_min_area_override_applies_to_the_three_colors(monkeypatch):
    seen = []

    class SpyDetector:
        def __init__(self, config):
            seen.append(config)
            raise SystemExit(0)

    class OpenCapture:
        def __init__(self, index):
            pass

        def isOpened(self):
            return True

        def set(self, prop, value):
            pass

    monkeypatch.setattr(traffic_light_cli, "TrafficLightDetector", SpyDetector)
    monkeypatch.setattr(traffic_light_cli.cv2, "VideoCapture", OpenCapture)
    with pytest.raises(SystemExit):
        traffic_light_cli.main(["--min-area-px2", "99"])
    assert seen[0].min_area_px2 == ColorTriplet(99, 99, 99)
    assert seen[0].min_circularity == ColorTriplet(0.65, 0.65, 0.44)
