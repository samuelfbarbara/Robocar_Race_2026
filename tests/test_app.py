import json
import shutil
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from trekking_core.backend import OdomSample
from trekking_core.protocol import DriveMode, decode_command
from trekking_core.settings import CONFIG_DIR, ConfigError, VisionConfig, load_vision
from trekking_perception.camera.source import CameraUnavailableError, Frame
from trekking_perception.signs.factory import resolve_detector_confidence
from trekking_tools.app import (
    EXIT_ABORTED,
    EXIT_FAILSAFE,
    EXIT_FINISHED,
    EXIT_INTERNAL_ERROR,
    build_esp32_app,
    build_gazebo_app,
    build_mock_app,
    build_ros2_app,
    check_config,
    run_app,
)
from trekking_tools.offline import ScenarioProcessor
from trekking_transport.ros2 import OdomReading, Ros2Backend

from trekking_mission import EventKind, FailsafeReason, MissionState

PROJECT_DIR = CONFIG_DIR.parent
DEFAULT_SCENARIO = CONFIG_DIR / "scenarios" / "mock_default.json"
LIMIT_CONFIG_KEYS = ("max_speed_m_s", "max_wheel_rad_s", "encoder_ticks_per_rev")


def write_scenario(tmp_path, change=None):
    data = json.loads(DEFAULT_SCENARIO.read_text(encoding="utf-8"))
    if change is not None:
        change(data)
    path = tmp_path / "scenario.json"
    path.write_text(json.dumps(data), encoding="utf-8")
    return path


def without_sign_at(x_m, y_m):
    return lambda data: data.update(signs=[sign for sign in data["signs"] if (sign["x_m"], sign["y_m"]) != (x_m, y_m)])


def build(tmp_path, monkeypatch, change=None):
    app = build_mock_app(CONFIG_DIR, write_scenario(tmp_path, change), "sim", threading.Event())
    written = []
    original_write = app.device.write

    def recording_write(address, data):
        written.append(bytes(data))
        original_write(address, data)

    monkeypatch.setattr(app.device, "write", recording_write)
    return app, written


def run(tmp_path, monkeypatch, change=None, should_stop=lambda: None):
    app, written = build(tmp_path, monkeypatch, change)
    return app, run_app(app, should_stop), written


def assert_every_packet_decodes_and_the_last_is_the_emergency_stop(written):
    packets = [decode_command(raw) for raw in written]
    assert packets and packets[-1].mode is DriveMode.STOP_ESTOP


def events_of(app, kind):
    return [dict(event.fields) for event in app.manager.events if event.kind is kind]


def test_the_default_scenario_finishes_the_ten_corners_and_leaves_the_esp32_stopped(tmp_path, monkeypatch):
    app, summary, written = run(tmp_path, monkeypatch)
    assert summary.state is MissionState.FINISHED and summary.failsafe_reason is None
    assert summary.exit_code == EXIT_FINISHED and summary.corners_passed == 10
    assert summary.esp32_mode == "STOP_ESTOP" and 30 < summary.elapsed_s < 120
    assert not app.perception.alive
    assert_every_packet_decodes_and_the_last_is_the_emergency_stop(written)


def test_two_simulated_runs_produce_the_same_event_log(tmp_path, monkeypatch):
    first, _, _ = run(tmp_path, monkeypatch)
    second, _, _ = run(tmp_path, monkeypatch)
    assert first.manager.events == second.manager.events


def test_a_prohibition_sign_skips_the_exit_outside_the_grid(tmp_path, monkeypatch):
    app, summary, written = run(tmp_path, monkeypatch)
    confirmed = events_of(app, EventKind.SIGN_CONFIRMED)[0]
    assert confirmed["route"] == "no_straight"
    assert (confirmed["next_x_m"], confirmed["next_y_m"]) == (1.0, 1.1)
    assert summary.state is MissionState.FINISHED
    assert_every_packet_decodes_and_the_last_is_the_emergency_stop(written)


def test_no_left_sends_the_car_straight_toward_the_next_waypoint(tmp_path, monkeypatch):
    def prohibit(data):
        data["signs"][1]["route"] = "no_left"
        data["max_duration_s"] = 20.0

    app, summary, written = run(tmp_path, monkeypatch, prohibit)
    confirmed = events_of(app, EventKind.SIGN_CONFIRMED)[1]
    assert confirmed["route"] == "no_left"
    assert (confirmed["next_x_m"], confirmed["next_y_m"]) == (1.0, -1.1)
    assert summary.exit_code == EXIT_ABORTED and events_of(app, EventKind.FAILSAFE)[0]["detail"] == "max_duration"
    assert_every_packet_decodes_and_the_last_is_the_emergency_stop(written)


def test_a_sign_seen_only_at_the_corner_is_recovered_in_corner_wait_sign(tmp_path, monkeypatch):
    app, summary, written = run(tmp_path, monkeypatch, lambda data: data["signs"][0].update(visible_within_m=0.4))
    reasons = [dict(event.fields)["reason"] for event in app.manager.events if event.kind is EventKind.TRANSITION]
    assert "corner_reached_without_sign" in reasons
    assert summary.state is MissionState.FINISHED and summary.exit_code == EXIT_FINISHED
    assert_every_packet_decodes_and_the_last_is_the_emergency_stop(written)


def test_a_corner_that_never_shows_its_sign_trips_the_sign_timeout(tmp_path, monkeypatch):
    _, summary, written = run(tmp_path, monkeypatch, without_sign_at(1.0, 4.0))
    assert summary.state is MissionState.FAILSAFE and summary.failsafe_reason is FailsafeReason.SIGN_TIMEOUT
    assert summary.exit_code == EXIT_FAILSAFE
    assert_every_packet_decodes_and_the_last_is_the_emergency_stop(written)


def test_a_camera_that_disconnects_mid_route_trips_camera_unavailable(tmp_path, monkeypatch):
    app, summary, written = run(tmp_path, monkeypatch, lambda data: data.update(camera_unavailable_at_s=5.0))
    assert summary.failsafe_reason is FailsafeReason.CAMERA_UNAVAILABLE and summary.exit_code == EXIT_FAILSAFE
    assert 5.0 < summary.elapsed_s < 20.0
    assert not app.perception.alive
    assert_every_packet_decodes_and_the_last_is_the_emergency_stop(written)


def test_an_internal_processor_error_exits_with_4_stops_the_car_and_ends_the_thread(tmp_path, monkeypatch):
    def broken(self, frame, mode):
        raise ZeroDivisionError("bug do processador")

    monkeypatch.setattr(ScenarioProcessor, "process", broken)
    app, summary, written = run(tmp_path, monkeypatch)
    assert summary.exit_code == EXIT_INTERNAL_ERROR
    assert summary.failsafe_reason is FailsafeReason.UNEXPECTED_ERROR
    assert not app.perception.alive
    assert_every_packet_decodes_and_the_last_is_the_emergency_stop(written)


def test_an_external_stop_request_aborts_with_exit_3_and_stops_the_car(tmp_path, monkeypatch):
    app, summary, written = run(tmp_path, monkeypatch, should_stop=lambda: "SIGINT")
    assert summary.failsafe_reason is FailsafeReason.ABORTED and summary.exit_code == EXIT_ABORTED
    assert events_of(app, EventKind.FAILSAFE)[0]["detail"] == "SIGINT"
    assert_every_packet_decodes_and_the_last_is_the_emergency_stop(written)


def test_the_scenario_time_limit_aborts_with_max_duration(tmp_path, monkeypatch):
    app, summary, _ = run(tmp_path, monkeypatch, lambda data: data.update(max_duration_s=2.0))
    assert summary.exit_code == EXIT_ABORTED and events_of(app, EventKind.FAILSAFE)[0]["detail"] == "max_duration"
    assert 2.0 <= summary.elapsed_s < 2.1


def test_the_max_duration_argument_overrides_the_scenario(tmp_path):
    app = build_mock_app(CONFIG_DIR, DEFAULT_SCENARIO, "sim", threading.Event(), max_duration_s=1.5)
    assert app.max_duration_s == 1.5
    assert build_mock_app(CONFIG_DIR, DEFAULT_SCENARIO, "sim", threading.Event()).max_duration_s == 240.0


def test_cleanup_steps_all_run_even_when_the_first_fails(tmp_path, monkeypatch):
    app, _ = build(tmp_path, monkeypatch)
    calls = []

    def failing_stop():
        calls.append("stop")
        raise OSError("barramento caiu")

    close = app.backend.close
    monkeypatch.setattr(app.backend, "stop", failing_stop)
    monkeypatch.setattr(app.backend, "close", lambda: (calls.append("close"), close()))
    summary = run_app(app, lambda: "SIGTERM")
    assert "stop" in calls and calls[-1] == "close" and not app.perception.alive
    assert summary.exit_code in (EXIT_ABORTED, EXIT_FAILSAFE)


@pytest.mark.parametrize("change, key", [
    (lambda data: data.update(inference_latency_s=0.2), "inference_latency_s"),
    (lambda data: data.update(camera_stall_at_s=1.0), "camera_stall_at_s"),
])
def test_simulated_time_refuses_scenarios_that_depend_on_real_time(tmp_path, change, key):
    with pytest.raises(ConfigError, match=key):
        build_mock_app(CONFIG_DIR, write_scenario(tmp_path, change), "sim", threading.Event())


def test_check_config_mock_lists_every_validated_file_without_importing_torch():
    lines = check_config("mock", CONFIG_DIR, PROJECT_DIR)
    assert "vehicle_sim.json OK" in lines and "mission.json OK" in lines and "scenarios/mock_default.json OK" in lines
    assert "vehicle.json OK" not in lines


def test_check_config_esp32_with_pending_vehicle_values_names_the_three_keys(config_dir_with_pending_vehicle):
    with pytest.raises(ConfigError) as caught:
        check_config("esp32", config_dir_with_pending_vehicle, PROJECT_DIR)
    assert all(key in str(caught.value) for key in LIMIT_CONFIG_KEYS)


def test_check_config_esp32_with_the_real_vehicle_lists_vehicle_json_ok():
    assert "vehicle.json OK" in check_config("esp32", CONFIG_DIR, PROJECT_DIR)


def test_check_config_rejects_a_sign_confidence_below_the_detector_threshold(tmp_path):
    config_dir = tmp_path / "config"
    shutil.copytree(CONFIG_DIR, config_dir)
    mission_path = config_dir / "mission.json"
    mission = json.loads(mission_path.read_text(encoding="utf-8"))
    mission["sign_min_confidence"] = 0.3
    mission_path.write_text(json.dumps(mission), encoding="utf-8")
    with pytest.raises(ConfigError, match="sign_min_confidence"):
        check_config("mock", config_dir, PROJECT_DIR)


def test_building_the_esp32_app_stops_at_the_config_error_before_opening_any_hardware(tmp_path):
    config_dir = tmp_path / "config"
    shutil.copytree(CONFIG_DIR, config_dir)
    vehicle_path = config_dir / "vehicle.json"
    vehicle = json.loads(vehicle_path.read_text(encoding="utf-8"))
    vehicle["max_speed_m_s"]["value"] = None
    vehicle_path.write_text(json.dumps(vehicle), encoding="utf-8")
    with pytest.raises(ConfigError, match="max_speed_m_s"):
        build_esp32_app(config_dir, PROJECT_DIR, threading.Event())


def test_the_detector_confidence_comes_from_the_config_or_else_from_the_manifest_without_torch(tmp_path):
    vision = load_vision(CONFIG_DIR / "vision.json")
    assert resolve_detector_confidence(vision, PROJECT_DIR) == 0.4
    manifest = json.loads((PROJECT_DIR / vision.sign_detector.manifest).read_text(encoding="utf-8"))
    manifest["confidence"] = 0.55
    manifest_path = Path(tmp_path) / "manifest.json"
    manifest_path.write_text(json.dumps(manifest), encoding="utf-8")
    detector = vision.sign_detector.__class__(vision.sign_detector.backend, "manifest.json", "cpu", None)
    from_manifest = VisionConfig(vision.sign_roi, detector)
    assert resolve_detector_confidence(from_manifest, tmp_path) == 0.55


GAZEBO_SCENARIO = CONFIG_DIR / "scenarios" / "gazebo_default.json"


def test_check_config_gazebo_without_rclpy_raises_with_the_source_hint(monkeypatch):
    monkeypatch.setitem(sys.modules, "rclpy", None)
    with pytest.raises(ConfigError, match="source /opt/ros/jazzy/setup.bash"):
        check_config("gazebo", CONFIG_DIR, PROJECT_DIR)


def test_check_config_gazebo_lists_files_and_library_locations_when_rclpy_exists(monkeypatch):
    monkeypatch.setitem(sys.modules, "rclpy", SimpleNamespace(__file__="/opt/ros/rclpy/__init__.py"))
    lines = check_config("gazebo", CONFIG_DIR, PROJECT_DIR)
    assert "gazebo.json OK" in lines and "scenarios/gazebo_default.json OK" in lines
    assert [line.split()[0] for line in lines[-3:]] == ["numpy", "torch", "rclpy"]
    assert lines[-1] == "rclpy /opt/ros/rclpy/__init__.py"


def test_check_config_gazebo_rejects_numpy_shadowed_outside_the_virtualenv(monkeypatch, tmp_path):
    monkeypatch.setitem(sys.modules, "rclpy", SimpleNamespace(__file__="/opt/ros/rclpy/__init__.py"))
    monkeypatch.setattr(sys, "prefix", str(tmp_path))
    with pytest.raises(ConfigError, match="sombreando"):
        check_config("gazebo", CONFIG_DIR, PROJECT_DIR)


class FakeGazeboTransport:
    def __init__(self, ready_error=None):
        self.closed = False
        self.ready_error = ready_error

    def wait_ready(self, timeout_real_s):
        if self.ready_error:
            raise self.ready_error

    def now_s(self):
        return 0.0

    def wait_until(self, deadline_s, real_timeout_s):
        return True

    def close(self):
        self.closed = True


@pytest.fixture
def fake_transport(monkeypatch):
    transport = FakeGazeboTransport()
    monkeypatch.setattr("trekking_tools.app.RclpyTransport", lambda link, sim: transport)
    return transport


def test_build_gazebo_app_wires_the_scenario_limit_and_the_sequencer_hooks(fake_transport):
    app = build_gazebo_app(CONFIG_DIR, PROJECT_DIR, GAZEBO_SCENARIO, threading.Event())
    assert app.max_duration_s == 240.0 and app.device is None
    assert app.on_start is not None and app.on_stop is not None
    assert build_gazebo_app(CONFIG_DIR, PROJECT_DIR, GAZEBO_SCENARIO, threading.Event(), 12.0).max_duration_s == 12.0


def test_build_gazebo_app_closes_the_transport_when_the_gazebo_does_not_answer(fake_transport):
    fake_transport.ready_error = RuntimeError("Gazebo não respondeu")
    with pytest.raises(RuntimeError, match="Gazebo"):
        build_gazebo_app(CONFIG_DIR, PROJECT_DIR, GAZEBO_SCENARIO, threading.Event())
    assert fake_transport.closed


def test_build_gazebo_app_without_rclpy_raises_config_error(monkeypatch):
    monkeypatch.setitem(sys.modules, "rclpy", None)
    with pytest.raises(ConfigError, match="rclpy"):
        build_gazebo_app(CONFIG_DIR, PROJECT_DIR, GAZEBO_SCENARIO, threading.Event())


def test_check_config_ros2_without_rclpy_raises_with_the_source_hint(monkeypatch):
    monkeypatch.setitem(sys.modules, "rclpy", None)
    with pytest.raises(ConfigError, match="source /opt/ros/jazzy/setup.bash"):
        check_config("ros2", CONFIG_DIR, PROJECT_DIR)


def test_check_config_ros2_lists_the_vehicle_and_ros2_files_when_rclpy_exists(monkeypatch):
    monkeypatch.setitem(sys.modules, "rclpy", SimpleNamespace(__file__="/opt/ros/rclpy/__init__.py"))
    lines = check_config("ros2", CONFIG_DIR, PROJECT_DIR)
    assert "vehicle.json OK" in lines and "ros2.json OK" in lines
    assert lines[-1] == "rclpy /opt/ros/rclpy/__init__.py"


ROS2_RUN_S = 0.3


class FakeRos2Transport:
    """`Ros2Transport` em tempo real com `/odom` vivo, que pode ficar mudo ou falhar depois do `trigger`."""

    def __init__(self, ready_error=None):
        self.events = []
        self.ready_error = ready_error
        self.silent = False
        self.broken = False
        self.silent_reading = None

    def wait_ready(self, timeout_real_s):
        if self.ready_error:
            raise self.ready_error

    def publish_cmd(self, linear_m_s, angular_rad_s):
        self.events.append((linear_m_s, angular_rad_s))

    def latest_odom(self):
        if self.broken:
            raise RuntimeError("falha inesperada do transporte")
        if self.silent:
            return self.silent_reading
        now_s = time.monotonic()
        self.silent_reading = OdomReading(OdomSample(0.0, 0.0, 0.0, now_s), now_s, now_s)
        return self.silent_reading

    def now_s(self):
        return time.monotonic()

    def close(self):
        self.events.append("closed")


class FakeRealSense:
    def __init__(self, config, clock):
        self._clock = clock
        self._closed = False

    def read(self):
        if self._closed:
            raise CameraUnavailableError("Câmera fechada")
        time.sleep(0.02)
        return Frame(np.zeros((480, 640, 3), np.uint8), None, self._clock())

    def close(self):
        self._closed = True


@pytest.fixture
def ros2_transport(monkeypatch):
    transport = FakeRos2Transport()
    monkeypatch.setattr("trekking_tools.app.RclpyTransport", lambda link, sim: transport)
    monkeypatch.setattr("trekking_perception.camera.realsense.RealSenseCamera", FakeRealSense)
    monkeypatch.setattr("trekking_tools.app.build_sign_detector", lambda vision, project_dir: SimpleNamespace(confidence=0.4))
    return transport


def test_build_ros2_app_wires_the_ros2_backend_on_the_real_clock_without_simulator_hooks(ros2_transport):
    app = build_ros2_app(CONFIG_DIR, PROJECT_DIR, threading.Event(), 12.0)
    assert isinstance(app.backend, Ros2Backend)
    assert app.max_duration_s == 12.0 and app.device is None
    assert app.on_start is None and app.on_stop is None


def test_build_ros2_app_closes_the_transport_when_the_odom_does_not_arrive(ros2_transport):
    ros2_transport.ready_error = RuntimeError("sem /odom")
    with pytest.raises(RuntimeError, match="odom"):
        build_ros2_app(CONFIG_DIR, PROJECT_DIR, threading.Event())
    assert ros2_transport.events == ["closed"]


def test_build_ros2_app_without_rclpy_raises_config_error(monkeypatch):
    monkeypatch.setitem(sys.modules, "rclpy", None)
    with pytest.raises(ConfigError, match="rclpy"):
        build_ros2_app(CONFIG_DIR, PROJECT_DIR, threading.Event())


def test_building_the_ros2_app_stops_at_the_config_error_before_opening_anything(config_dir_with_pending_vehicle):
    with pytest.raises(ConfigError, match="max_speed_m_s"):
        build_ros2_app(config_dir_with_pending_vehicle, PROJECT_DIR, threading.Event())


def run_ros2_until(ros2_transport, trigger):
    """Roda o app `ros2` e dispara `trigger(transport)` quando passam `ROS2_RUN_S` s; devolve o resumo."""
    app = build_ros2_app(CONFIG_DIR, PROJECT_DIR, threading.Event())
    started_s = time.monotonic()
    fired = []

    def should_stop():
        if not fired and time.monotonic() - started_s > ROS2_RUN_S:
            fired.append(True)
            return trigger(ros2_transport)
        return None

    return run_app(app, should_stop)


def make_silent(transport):
    transport.silent = True


def make_broken(transport):
    transport.broken = True


@pytest.mark.parametrize("trigger, exit_code", [
    (lambda transport: "SIGINT", EXIT_ABORTED),
    (lambda transport: "SIGTERM", EXIT_ABORTED),
    (make_silent, EXIT_FAILSAFE),
    (make_broken, EXIT_INTERNAL_ERROR),
])
def test_the_ros2_app_publishes_zero_velocity_before_closing_the_transport_on_every_exit(ros2_transport, trigger,
                                                                                         exit_code):
    summary = run_ros2_until(ros2_transport, trigger)
    assert summary.exit_code == exit_code
    assert ros2_transport.events[-2:] == [(0.0, 0.0), "closed"]
