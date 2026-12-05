import dataclasses
import json
import math
import threading
from time import monotonic

import numpy as np
import pytest
from trekking_core.odometry import Pose
from trekking_core.settings import CONFIG_DIR, ConfigError, Corner
from trekking_perception.camera.source import CameraTimeoutError, CameraUnavailableError, Frame
from trekking_perception.perception import PerceptionMode
from trekking_perception.signs.detector import Route
from trekking_perception.traffic_light import StartPhase
from trekking_tools.offline import RealTimeWait, ScenarioProcessor, SimClock, SyntheticCamera, load_scenario

SCENARIO_PATH = CONFIG_DIR / "scenarios" / "mock_default.json"
FRAME_PERIOD_S = 0.1
FRAME_TIMEOUT_S = 0.02
GENEROUS_WAIT_S = 2.0
ORIGIN = Pose(0.0, 0.0, 0.0)


def synthetic_camera(clock, **kwargs):
    return SyntheticCamera(clock, clock, FRAME_PERIOD_S, FRAME_TIMEOUT_S, 8, 6, **kwargs)


def test_sim_clock_starts_at_zero_and_advances_only_on_request():
    clock = SimClock()
    assert clock() == 0.0 and clock.now_s == 0.0
    clock.advance(0.25)
    clock.advance(0.0)
    assert clock() == 0.25


@pytest.mark.parametrize("dt_s", [-0.1, math.nan, math.inf])
def test_sim_clock_rejects_negative_and_non_finite_steps(dt_s):
    with pytest.raises(ValueError, match="dt_s"):
        SimClock().advance(dt_s)


def test_sim_clock_wait_until_wakes_when_another_thread_advances_the_clock():
    clock = SimClock()
    waiting = threading.Event()
    outcome = []

    def waiter():
        waiting.set()
        outcome.append(clock.wait_until(1.0, GENEROUS_WAIT_S))

    thread = threading.Thread(target=waiter)
    thread.start()
    waiting.wait(GENEROUS_WAIT_S)
    clock.advance(1.0)
    thread.join(GENEROUS_WAIT_S)
    assert outcome == [True]


def test_sim_clock_wait_until_gives_up_after_the_real_timeout():
    assert SimClock().wait_until(1.0, 0.01) is False
    assert SimClock().wait_until(0.0, 0.01) is True


def test_real_time_wait_returns_at_once_for_a_past_deadline_and_false_when_the_timeout_is_shorter():
    waiter = RealTimeWait(monotonic)
    assert waiter.wait_until(monotonic() - 1.0, GENEROUS_WAIT_S) is True
    assert waiter.wait_until(monotonic() + 10.0, 0.01) is False
    assert waiter.wait_until(monotonic() + 0.02, GENEROUS_WAIT_S) is True


def test_synthetic_camera_first_read_is_immediate_and_the_next_waits_one_period():
    clock = SimClock()
    camera = synthetic_camera(clock)
    first = camera.read()
    assert first.bgr.shape == (6, 8, 3) and first.bgr.dtype == np.uint8 and first.stamp_s == 0.0
    with pytest.raises(CameraTimeoutError):
        camera.read()
    clock.advance(FRAME_PERIOD_S)
    assert camera.read().stamp_s == FRAME_PERIOD_S


def test_synthetic_camera_raises_unavailable_from_the_disconnect_instant_and_after_close():
    clock = SimClock()
    camera = synthetic_camera(clock, unavailable_at_s=1.0)
    camera.read()
    clock.advance(1.0)
    with pytest.raises(CameraUnavailableError, match="desconectada"):
        camera.read()
    closed = synthetic_camera(SimClock())
    closed.close()
    with pytest.raises(CameraUnavailableError, match="fechada"):
        closed.read()


def test_synthetic_camera_stall_keeps_timing_out_even_when_the_clock_runs():
    clock = SimClock()
    camera = synthetic_camera(clock, stall_at_s=1.0)
    camera.read()
    clock.advance(5.0)
    for _ in range(2):
        with pytest.raises(CameraTimeoutError, match="parada"):
            camera.read()


def test_the_default_scenario_has_ten_signs_and_no_faults():
    scenario = load_scenario(SCENARIO_PATH)
    assert len(scenario.signs) == 10
    assert scenario.green_at_s == 1.0 and scenario.inference_latency_s == 0.0
    assert scenario.camera_unavailable_at_s is None and scenario.camera_stall_at_s is None
    assert scenario.signs[1].route is Route.RIGHT and scenario.signs[0].visible_within_m is None


def write_scenario(tmp_path, change):
    data = json.loads(SCENARIO_PATH.read_text(encoding="utf-8"))
    change(data)
    path = tmp_path / "scenario.json"
    path.write_text(json.dumps(data), encoding="utf-8")
    return path


def set_sign(index, key, value):
    return lambda data: data["signs"][index].update({key: value})


@pytest.mark.parametrize("key, change", [
    ("green_at_s", lambda data: data.update(green_at_s=-1)),
    ("inference_latency_s", lambda data: data.update(inference_latency_s=-0.1)),
    ("max_duration_s", lambda data: data.update(max_duration_s=0)),
    ("camera_unavailable_at_s", lambda data: data.update(camera_unavailable_at_s=-1)),
    ("camera_stall_at_s", lambda data: data.update(camera_stall_at_s=-1)),
    ("route", set_sign(0, "route", "u_turn")),
    ("score", set_sign(0, "score", 1.5)),
    ("depth_m", set_sign(0, "depth_m", 0)),
    ("visible_within_m", set_sign(0, "visible_within_m", 0)),
    ("signs", lambda data: data.update(signs=[])),
    ("surprise", lambda data: data.update(surprise=1)),
    ("max_duration_s", lambda data: data.pop("max_duration_s")),
])
def test_scenario_rule_violations_name_the_key(tmp_path, key, change):
    with pytest.raises(ConfigError, match=key):
        load_scenario(write_scenario(tmp_path, change))


def test_two_signs_at_the_same_corner_are_rejected(tmp_path):
    path = write_scenario(tmp_path, lambda data: data["signs"][1].update(x_m=1.0, y_m=4.0))
    with pytest.raises(ConfigError, match="mesma esquina"):
        load_scenario(path)


class Rig:
    def __init__(self, scenario, target, pose=ORIGIN, start_s=10.0):
        self.target = target
        self.pose = pose
        self.sleeps = []
        self.processor = ScenarioProcessor(scenario, start_s, lambda: self.target, lambda: self.pose,
                                           self.sleeps.append)

    def process(self, mode, stamp_s=10.0):
        return self.processor.process(Frame(np.zeros((6, 8, 3), dtype=np.uint8), None, stamp_s), mode)


FIRST_CORNER = Corner("esquina_1", 1.0, 4.0)
UNSIGNED_CORNER = Corner("esquina_sem_placa", 3.0, 1.1)


@pytest.fixture
def scenario():
    return load_scenario(SCENARIO_PATH)


def test_the_light_is_red_until_green_at_s_after_the_start_and_green_from_then_on(scenario):
    rig = Rig(scenario, FIRST_CORNER, start_s=10.0)
    red = rig.process(PerceptionMode.TRAFFIC_LIGHT, stamp_s=10.99).light
    green = rig.process(PerceptionMode.TRAFFIC_LIGHT, stamp_s=11.0).light
    assert (red.phase, red.start_authorized) == (StartPhase.WAITING_RED, False)
    assert (green.phase, green.start_authorized) == (StartPhase.START_AUTHORIZED, True)
    assert rig.process(PerceptionMode.TRAFFIC_LIGHT).sign is None


def test_the_sign_is_the_one_of_the_current_target_corner(scenario):
    rig = Rig(scenario, FIRST_CORNER)
    sample = rig.process(PerceptionMode.SIGNS)
    assert sample.sign.route is Route.NO_STRAIGHT and sample.sign.score == 0.9 and sample.sign_depth_m == 1.5
    assert sample.sign.selected_box is not None and sample.light is None
    rig.target = Corner("esquina_x", 1.0, 1.1)
    assert rig.process(PerceptionMode.SIGNS).sign.route is Route.RIGHT


def test_a_corner_without_a_sign_reads_no_detection(scenario):
    sample = Rig(scenario, UNSIGNED_CORNER).process(PerceptionMode.SIGNS)
    assert sample.sign.route is None and sample.sign.reason == "no_detection" and sample.sign_depth_m is None


def test_visible_within_m_hides_the_sign_until_the_car_is_close_enough(scenario):
    near_only = dataclasses.replace(scenario, signs=(dataclasses.replace(scenario.signs[0], visible_within_m=0.4),))
    rig = Rig(near_only, FIRST_CORNER, pose=Pose(1.0, 3.0, 0.0))
    assert rig.process(PerceptionMode.SIGNS).sign.route is None
    rig.pose = Pose(1.0, 3.7, 0.0)
    assert rig.process(PerceptionMode.SIGNS).sign.route is Route.NO_STRAIGHT


def test_the_inference_latency_calls_the_injected_sleep_before_answering(scenario):
    rig = Rig(dataclasses.replace(scenario, inference_latency_s=0.3), FIRST_CORNER)
    rig.process(PerceptionMode.SIGNS)
    rig.process(PerceptionMode.TRAFFIC_LIGHT)
    assert rig.sleeps == [0.3, 0.3]
    assert Rig(scenario, FIRST_CORNER).sleeps == []


def test_off_is_rejected(scenario):
    with pytest.raises(ValueError, match="OFF"):
        Rig(scenario, FIRST_CORNER).process(PerceptionMode.OFF)
