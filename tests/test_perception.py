import numpy as np
import pytest
from trekking_core.settings import CONFIG_DIR, load_traffic_light
from trekking_perception.camera.source import CameraUnavailableError, Frame, FrameSequenceCamera
from trekking_perception.perception import InlinePerception, PerceptionMode
from trekking_perception.signs.detector import Detection, Route, SignDetector
from trekking_perception.traffic_light import StartLightState, StartPhase, TrafficLightDetector

HEIGHT_PX, WIDTH_PX = 480, 640
SIGN_BOX_PX = (400.0, 100.0, 500.0, 200.0)
SIGN_DEPTH_M = 1.5
LEFT_SIGN = (Detection("virar_esquerda", 0.9, SIGN_BOX_PX),)


class SpyLightDetector:
    def __init__(self):
        self.calls = []

    def update(self, bgr, now_s):
        self.calls.append(now_s)
        return StartLightState(StartPhase.WAITING_RED, False, None, 0)


class CountingRuntime:
    def __init__(self, detections):
        self.detections = detections
        self.calls = 0

    def infer(self, image):
        self.calls += 1
        return self.detections


def frame(stamp_s, depth_m=SIGN_DEPTH_M):
    depth = None if depth_m is None else np.full((HEIGHT_PX, WIDTH_PX), depth_m, dtype=np.float32)
    return Frame(np.zeros((HEIGHT_PX, WIDTH_PX, 3), dtype=np.uint8), depth, stamp_s)


def build(frames, camera_config, detections=LEFT_SIGN):
    camera = FrameSequenceCamera(frames)
    light = SpyLightDetector()
    runtime = CountingRuntime(detections)
    return InlinePerception(camera, light, SignDetector(runtime), camera_config), camera, light, runtime


def test_traffic_light_mode_never_calls_the_sign_runtime(camera_config):
    perception, _, light, runtime = build([frame(0.1)], camera_config)
    sample = perception.step(PerceptionMode.TRAFFIC_LIGHT, 0.2)
    assert sample.stamp_s == 0.1 and sample.light.phase is StartPhase.WAITING_RED
    assert sample.sign is None and sample.sign_depth_m is None
    assert light.calls == [0.1] and runtime.calls == 0


def test_signs_mode_reports_the_median_depth_of_the_selected_box(camera_config):
    perception, _, light, runtime = build([frame(0.1)], camera_config)
    sample = perception.step(PerceptionMode.SIGNS, 0.2)
    assert sample.sign.route is Route.LEFT and sample.light is None
    assert sample.sign_depth_m == pytest.approx(SIGN_DEPTH_M)
    assert light.calls == [] and runtime.calls == 1


def test_signs_mode_without_depth_reports_none(camera_config):
    perception, *_ = build([frame(0.1, depth_m=None)], camera_config)
    sample = perception.step(PerceptionMode.SIGNS, 0.2)
    assert sample.sign.route is Route.LEFT and sample.sign_depth_m is None


def test_signs_mode_without_a_detection_reports_no_depth(camera_config):
    perception, *_ = build([frame(0.1)], camera_config, detections=())
    sample = perception.step(PerceptionMode.SIGNS, 0.2)
    assert sample.sign.route is None and sample.sign_depth_m is None


def test_camera_timeout_gives_no_sample(camera_config):
    perception, *_ = build([], camera_config)
    assert perception.step(PerceptionMode.SIGNS, 0.0) is None


def test_a_repeated_or_older_stamp_gives_no_sample_and_is_not_processed(camera_config):
    perception, _, _, runtime = build([frame(0.1), frame(0.1), frame(0.05), frame(0.2)], camera_config)
    results = [perception.step(PerceptionMode.SIGNS, 0.3) for _ in range(4)]
    assert [result is not None for result in results] == [True, False, False, True]
    assert runtime.calls == 2


def test_closed_camera_raises_unavailable(camera_config):
    perception, camera, *_ = build([frame(0.1)], camera_config)
    camera.close()
    with pytest.raises(CameraUnavailableError):
        perception.step(PerceptionMode.SIGNS, 0.0)


def test_off_mode_is_rejected_without_reading_the_camera(camera_config):
    perception, *_ = build([frame(0.1)], camera_config)
    with pytest.raises(ValueError, match="OFF"):
        perception.step(PerceptionMode.OFF, 0.0)
    assert perception.step(PerceptionMode.SIGNS, 0.0) is not None


def test_real_traffic_light_detector_is_accepted_as_the_light_detector(camera_config):
    detector = TrafficLightDetector(load_traffic_light(CONFIG_DIR / "traffic_light.json"))
    perception = InlinePerception(FrameSequenceCamera([frame(0.1)]), detector,
                                  SignDetector(CountingRuntime(())), camera_config)
    assert perception.step(PerceptionMode.TRAFFIC_LIGHT, 0.2).light.start_authorized is False


NEAR_BOX_PX = (420.0, 150.0, 480.0, 210.0)
FAR_BOX_PX = (360.0, 215.0, 380.0, 235.0)


def frame_with_depths(near_depth_m, far_depth_m, stamp_s=0.1):
    """Quadro com a placa próxima em `NEAR_BOX_PX` e a distante, alinhada atrás, em `FAR_BOX_PX`."""
    depth = np.full((HEIGHT_PX, WIDTH_PX), np.nan, dtype=np.float32)
    for box, value in ((NEAR_BOX_PX, near_depth_m), (FAR_BOX_PX, far_depth_m)):
        if value is not None:
            depth[int(box[1]):int(box[3]), int(box[0]):int(box[2])] = value
    return Frame(np.zeros((HEIGHT_PX, WIDTH_PX, 3), dtype=np.uint8), depth, stamp_s)


def test_the_nearest_sign_wins_even_with_a_lower_score_and_the_far_one_does_not_make_it_ambiguous(camera_config):
    detections = (Detection("proibido_virar_direita", 0.80, FAR_BOX_PX),
                  Detection("proibido_virar_esquerda", 0.55, NEAR_BOX_PX))
    perception, *_ = build([frame_with_depths(1.6, 3.6)], camera_config, detections)
    sample = perception.step(PerceptionMode.SIGNS, 0.2)
    assert sample.sign.route is Route.NO_LEFT and sample.sign.reason == "accepted"
    assert sample.sign.score == pytest.approx(0.55) and sample.sign.selected_box == NEAR_BOX_PX
    assert sample.sign_depth_m == pytest.approx(1.6)
    assert len(sample.sign.detections) == 2


def test_without_valid_depth_the_largest_box_wins(camera_config):
    detections = (Detection("virar_direita", 0.95, FAR_BOX_PX), Detection("virar_esquerda", 0.60, NEAR_BOX_PX))
    perception, *_ = build([frame_with_depths(None, None)], camera_config, detections)
    sample = perception.step(PerceptionMode.SIGNS, 0.2)
    assert sample.sign.route is Route.LEFT and sample.sign_depth_m is None


def test_a_detection_below_the_threshold_is_not_a_candidate(camera_config):
    detections = (Detection("virar_direita", 0.30, NEAR_BOX_PX), Detection("virar_esquerda", 0.60, FAR_BOX_PX))
    perception, *_ = build([frame_with_depths(1.0, 3.0)], camera_config, detections)
    sample = perception.step(PerceptionMode.SIGNS, 0.2)
    assert sample.sign.route is Route.LEFT and sample.sign_depth_m == pytest.approx(3.0)


def test_equal_depths_fall_back_to_the_higher_score(camera_config):
    detections = (Detection("virar_direita", 0.60, FAR_BOX_PX), Detection("virar_esquerda", 0.90, NEAR_BOX_PX))
    perception, *_ = build([frame_with_depths(2.0, 2.0)], camera_config, detections)
    assert perception.step(PerceptionMode.SIGNS, 0.2).sign.route is Route.LEFT


def test_a_single_detection_behaves_as_before(camera_config):
    perception, *_ = build([frame(0.1)], camera_config)
    sample = perception.step(PerceptionMode.SIGNS, 0.2)
    assert sample.sign.route is Route.LEFT and sample.sign.score == pytest.approx(0.9)
    assert sample.sign.selected_box == SIGN_BOX_PX and sample.sign_depth_m == pytest.approx(SIGN_DEPTH_M)
