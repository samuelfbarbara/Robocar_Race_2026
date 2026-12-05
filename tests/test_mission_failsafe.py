import dataclasses
import math
from types import SimpleNamespace

import pytest
from trekking_core.backend import LinkLostError, RobotStatus
from trekking_core.odometry import Pose, WheelOdometry
from trekking_core.protocol import StatusFlags
from trekking_core.settings import CONFIG_DIR, Corner, load_mission, load_navigation
from trekking_navigation.navigator import CircuitNavigator
from trekking_perception.camera.source import CameraUnavailableError
from trekking_perception.signs.detector import Route, SignObservation
from trekking_perception.traffic_light import StartLightState, StartPhase
from trekking_tools.mock_esp32 import MockEsp32Backend

from trekking_mission import (
    EventKind,
    FailsafeReason,
    MissionManager,
    MissionState,
    PerceptionMode,
    PerceptionSample,
)

CONTROL_PERIOD_S = 0.02
MAX_SIM_TIME_S = 60.0
SIGN_BOX_PX = (400.0, 100.0, 500.0, 200.0)
FIRST_CORNER_XY = (1.0, 4.0)
FAR_START_X_M = 5.0


class RecordingBackend:
    """Delega ao backend interno e grava a ordem das chamadas de `send` e `stop`."""

    def __init__(self, inner):
        self.inner = inner
        self.calls = []

    def __getattr__(self, name):
        return getattr(self.inner, name)

    def send(self, command):
        self.calls.append("send")
        self.inner.send(command)

    def stop(self):
        self.calls.append("stop")
        self.inner.stop()

    def read_status(self):
        return self.inner.read_status()


class ScriptedBackend:
    """Backend falso: status com as flags do teste e erros injetáveis em cada chamada."""

    def __init__(self):
        self.flags = StatusFlags(0)
        self.read_error = None
        self.send_error = None
        self.stop_error = None
        self.seq = 0

    def read_status(self):
        if self.read_error is not None:
            raise self.read_error
        self.seq += 1
        return RobotStatus(self.seq, self.flags, 0, 0, 0.0)

    def send(self, command):
        if self.send_error is not None:
            raise self.send_error

    def stop(self):
        if self.stop_error is not None:
            raise self.stop_error

    def close(self):
        pass


class ScriptedPerception:
    def __init__(self, green_at_s=0.0):
        self.green_at_s = green_at_s
        self.sign_for = lambda now_s: None
        self.silent_signs = False
        self.error = None

    def invalidate(self):
        pass

    def step(self, mode, now_s):
        if self.error is not None:
            raise self.error
        if mode is PerceptionMode.TRAFFIC_LIGHT:
            authorized = now_s >= self.green_at_s
            phase = StartPhase.START_AUTHORIZED if authorized else StartPhase.WAITING_RED
            return PerceptionSample(now_s, StartLightState(phase, authorized, None, 0), None, None)
        if self.silent_signs:
            return None
        route = self.sign_for(now_s)
        if route is None:
            return PerceptionSample(now_s, None, SignObservation(None, 0.0, "no_detection"), None)
        return PerceptionSample(now_s, None, SignObservation(route, 0.9, "accepted", (), SIGN_BOX_PX), 1.5)


def build_rig(backend, vehicle, clock_holder, navigation=None, advance=None, perception=None):
    mission = load_mission(CONFIG_DIR / "mission.json")
    navigation = navigation or load_navigation(CONFIG_DIR / "navigation.json")
    start = navigation.start_finish
    odometry = WheelOdometry(vehicle, Pose(start.x_m, start.y_m, start.yaw_rad))
    navigator = CircuitNavigator(navigation, vehicle)
    perception = perception or ScriptedPerception()
    manager = MissionManager(mission, backend, odometry, navigator, perception, start, CONTROL_PERIOD_S)
    rig = SimpleNamespace(manager=manager, backend=backend, clock=clock_holder, perception=perception,
                          navigator=navigator, mission=mission, history=[])

    def step():
        result = manager.tick(clock_holder.now_s)
        if advance is not None:
            advance()
        clock_holder.now_s += CONTROL_PERIOD_S
        rig.history.append(result)
        return result

    def run_until(condition, max_time_s=MAX_SIM_TIME_S):
        deadline_s = clock_holder.now_s + max_time_s
        while not condition():
            if clock_holder.now_s > deadline_s:
                pytest.fail(f"condição não alcançada em {max_time_s} s simulados; estado={manager.state}")
            step()

    rig.step = step
    rig.run_until = run_until
    return rig


class SimClock:
    def __init__(self):
        self.now_s = 0.0

    def __call__(self):
        return self.now_s


@pytest.fixture
def scripted(vehicle):
    backend = RecordingBackend(ScriptedBackend())
    return build_rig(backend, vehicle, SimClock())


@pytest.fixture
def mock_rig_factory(bridge, vehicle):
    def factory(navigation=None):
        clock = SimClock()
        backend = RecordingBackend(MockEsp32Backend(bridge, vehicle, clock))
        return build_rig(backend, vehicle, clock, navigation, advance=lambda: backend.device.advance(CONTROL_PERIOD_S))
    return factory


def failsafe_events(manager):
    return [dict(event.fields) for event in manager.events if event.kind is EventKind.FAILSAFE]


def assert_failsafe_is_final(rig, reason):
    manager, backend = rig.manager, rig.backend
    assert manager.state is MissionState.FAILSAFE and manager.failsafe_reason is reason
    assert backend.calls[-1] == "stop"
    events = failsafe_events(manager)
    assert len(events) == 1 and events[0]["reason"] == reason.value
    calls_at_failsafe = len(backend.calls)
    for _ in range(5):
        result = rig.step()
        assert result.state is MissionState.FAILSAFE and result.command is None
    assert backend.calls[calls_at_failsafe:] == ["stop"] * 5
    assert len(failsafe_events(manager)) == 1
    assert manager.failsafe_reason is reason


def run_until_failsafe(rig):
    rig.run_until(lambda: rig.manager.state is MissionState.FAILSAFE)


def test_frozen_seq_trips_link_lost(mock_rig_factory):
    rig = mock_rig_factory()
    rig.manager.start(0.0)
    for _ in range(5):
        rig.step()
    rig.backend.device.freeze_seq()
    run_until_failsafe(rig)
    assert_failsafe_is_final(rig, FailsafeReason.LINK_LOST)


def test_three_consecutive_bad_crcs_trip_link_lost(mock_rig_factory):
    rig = mock_rig_factory()
    rig.manager.start(0.0)
    for _ in range(3):
        rig.backend.device.corrupt_next_status()
        rig.step()
    assert_failsafe_is_final(rig, FailsafeReason.LINK_LOST)


def test_an_isolated_bad_crc_only_counts_and_the_tick_still_sends_a_command(mock_rig_factory):
    rig = mock_rig_factory()
    rig.perception.green_at_s = math.inf
    rig.manager.start(0.0)
    rig.step()
    rig.backend.device.corrupt_next_status()
    result = rig.step()
    rig.step()
    assert rig.manager.crc_errors == 1
    assert result.command is not None and rig.manager.state is MissionState.WAIT_TRAFFIC_LIGHT
    assert rig.backend.calls == ["send"] * 3


@pytest.mark.parametrize("flag, reason", [
    (StatusFlags.ESTOP_ACTIVE, FailsafeReason.ESTOP_ACTIVE),
    (StatusFlags.WATCHDOG_TRIPPED, FailsafeReason.WATCHDOG_TRIPPED),
    (StatusFlags.ENCODER_FAULT, FailsafeReason.ENCODER_FAULT),
])
def test_critical_flags_trip_failsafe_during_a_tick(scripted, flag, reason):
    scripted.manager.start(0.0)
    scripted.step()
    scripted.backend.inner.flags = flag | StatusFlags.MOTOR_ENABLED
    scripted.step()
    assert_failsafe_is_final(scripted, reason)


@pytest.mark.parametrize("flag, reason", [
    (StatusFlags.ESTOP_ACTIVE, FailsafeReason.ESTOP_ACTIVE),
    (StatusFlags.WATCHDOG_TRIPPED, FailsafeReason.WATCHDOG_TRIPPED),
    (StatusFlags.ENCODER_FAULT, FailsafeReason.ENCODER_FAULT),
])
def test_critical_flags_trip_failsafe_at_start(scripted, flag, reason):
    scripted.backend.inner.flags = flag
    scripted.manager.start(0.0)
    assert_failsafe_is_final(scripted, reason)


def test_the_first_critical_flag_in_priority_order_defines_the_reason(scripted):
    scripted.backend.inner.flags = StatusFlags.ENCODER_FAULT | StatusFlags.WATCHDOG_TRIPPED
    scripted.manager.start(0.0)
    assert scripted.manager.failsafe_reason is FailsafeReason.WATCHDOG_TRIPPED


def test_motor_enabled_and_esp32_crc_flags_do_not_trip_failsafe(scripted):
    scripted.perception.green_at_s = math.inf
    scripted.manager.start(0.0)
    scripted.backend.inner.flags = StatusFlags.MOTOR_ENABLED | StatusFlags.CRC_ERROR_LAST_RX
    for _ in range(3):
        scripted.step()
    assert scripted.manager.state is MissionState.WAIT_TRAFFIC_LIGHT
    assert scripted.manager.esp32_crc_errors == 3


def test_oserror_on_read_trips_i2c_error(scripted):
    scripted.manager.start(0.0)
    scripted.backend.inner.read_error = OSError("Sem ACK")
    scripted.step()
    assert_failsafe_is_final(scripted, FailsafeReason.I2C_ERROR)


@pytest.mark.parametrize("error, reason", [
    (OSError("barramento"), FailsafeReason.I2C_ERROR),
    (LinkLostError("enlace"), FailsafeReason.LINK_LOST),
])
def test_errors_on_send_trip_failsafe(scripted, error, reason):
    scripted.manager.start(0.0)
    scripted.backend.inner.send_error = error
    scripted.step()
    assert_failsafe_is_final(scripted, reason)


def test_a_failing_stop_does_not_propagate_and_is_recorded(scripted):
    scripted.manager.start(0.0)
    scripted.backend.inner.stop_error = OSError("barramento")
    scripted.backend.inner.flags = StatusFlags.ESTOP_ACTIVE
    scripted.step()
    assert scripted.manager.state is MissionState.FAILSAFE
    assert failsafe_events(scripted.manager)[0]["stop_failed"] == 1
    scripted.step()
    assert scripted.backend.calls == ["stop", "stop"]


def test_camera_unavailable_trips_failsafe(scripted):
    scripted.manager.start(0.0)
    scripted.perception.error = CameraUnavailableError("fechada")
    scripted.step()
    assert_failsafe_is_final(scripted, FailsafeReason.CAMERA_UNAVAILABLE)


def test_a_silent_camera_trips_stale_after_the_timeout_and_not_before(scripted):
    scripted.perception.green_at_s = math.inf
    scripted.perception.step = lambda mode, now_s: None
    scripted.manager.start(0.0)
    scripted.run_until(lambda: scripted.manager.state is MissionState.FAILSAFE)
    trip_s = scripted.clock.now_s - CONTROL_PERIOD_S
    assert scripted.mission.camera_stale_timeout_s < trip_s <= scripted.mission.camera_stale_timeout_s + 0.1 + 1e-6
    assert_failsafe_is_final(scripted, FailsafeReason.CAMERA_STALE)


def window_entry_time_s(rig):
    return next(event.t_s for event in rig.manager.events if dict(event.fields).get("reason") == "sign_window_entered")


def test_long_off_period_then_entering_window_does_not_trip_camera_stale(mock_rig_factory):
    navigation = load_navigation(CONFIG_DIR / "navigation.json")
    far_start = dataclasses.replace(navigation, start_finish=dataclasses.replace(navigation.start_finish,
                                                                                x_m=FAR_START_X_M))
    rig = mock_rig_factory(far_start)
    rig.perception.green_at_s = 0.0
    rig.perception.silent_signs = True
    rig.manager.start(0.0)
    rig.run_until(lambda: rig.manager.state is MissionState.DETECT_CORNER_SIGN)
    entry_s = window_entry_time_s(rig)
    assert entry_s > 2.0
    rig.run_until(lambda: rig.manager.state is MissionState.FAILSAFE or rig.clock.now_s > entry_s + 0.4)
    assert rig.manager.state is MissionState.DETECT_CORNER_SIGN


def test_camera_stale_counts_from_the_window_entry_and_trips_on_the_first_perception_tick_past_the_timeout(
        mock_rig_factory):
    rig = mock_rig_factory()
    rig.perception.silent_signs = True
    rig.manager.start(0.0)
    run_until_failsafe(rig)
    entry_s = window_entry_time_s(rig)
    trip_s = rig.manager.events[-1].t_s
    timeout_s = rig.mission.camera_stale_timeout_s
    assert timeout_s < trip_s - entry_s <= timeout_s + rig.mission.perception_period_s + 1e-6
    assert_failsafe_is_final(rig, FailsafeReason.CAMERA_STALE)


def test_right_sign_at_the_first_corner_has_no_valid_exit(mock_rig_factory):
    rig = mock_rig_factory()
    rig.perception.sign_for = lambda now_s: Route.RIGHT
    rig.manager.start(0.0)
    run_until_failsafe(rig)
    assert (rig.navigator.target.x_m, rig.navigator.target.y_m) == FIRST_CORNER_XY
    assert_failsafe_is_final(rig, FailsafeReason.NO_VALID_EXIT)


def test_waiting_for_a_sign_longer_than_the_timeout_trips_failsafe(mock_rig_factory):
    rig = mock_rig_factory()
    rig.manager.start(0.0)
    rig.run_until(lambda: rig.manager.state is MissionState.CORNER_WAIT_SIGN)
    wait_start_s = rig.manager.events[-1].t_s
    run_until_failsafe(rig)
    waited_s = rig.manager.events[-1].t_s - wait_start_s
    assert rig.mission.sign_wait_timeout_s < waited_s <= rig.mission.sign_wait_timeout_s + 2 * CONTROL_PERIOD_S
    assert_failsafe_is_final(rig, FailsafeReason.SIGN_TIMEOUT)


def test_route_that_ends_before_the_minimum_corners_trips_failsafe(mock_rig_factory):
    navigation = load_navigation(CONFIG_DIR / "navigation.json")
    short_route = dataclasses.replace(navigation, waypoints=(Corner("only", *FIRST_CORNER_XY),))
    rig = mock_rig_factory(short_route)
    rig.manager.start(0.0)
    run_until_failsafe(rig)
    assert rig.manager.corners_passed == 0
    assert_failsafe_is_final(rig, FailsafeReason.ROUTE_ENDED_EARLY)


def test_an_unexpected_exception_stops_the_car_and_is_reraised(scripted):
    scripted.manager.start(0.0)
    scripted.perception.error = ZeroDivisionError("bug")
    with pytest.raises(ZeroDivisionError):
        scripted.step()
    assert scripted.backend.calls[-1] == "stop"
    scripted.perception.error = None
    scripted.clock.now_s += CONTROL_PERIOD_S
    assert_failsafe_is_final(scripted, FailsafeReason.UNEXPECTED_ERROR)


def test_abort_in_an_active_state_stops_the_car_and_records_the_detail(scripted):
    scripted.manager.start(0.0)
    scripted.step()
    scripted.manager.abort(scripted.clock.now_s, "SIGTERM")
    assert scripted.manager.state is MissionState.FAILSAFE
    assert failsafe_events(scripted.manager)[0]["detail"] == "SIGTERM"
    assert_failsafe_is_final(scripted, FailsafeReason.ABORTED)


def test_abort_in_a_terminal_state_does_nothing(scripted):
    scripted.manager.start(0.0)
    scripted.perception.error = None
    scripted.manager.abort(0.0, "first")
    scripted.manager.abort(1.0, "second")
    assert len(failsafe_events(scripted.manager)) == 1
    assert failsafe_events(scripted.manager)[0]["detail"] == "first"


def test_abort_before_start_is_a_usage_error(scripted):
    with pytest.raises(RuntimeError, match="start"):
        scripted.manager.abort(0.0, "too early")
