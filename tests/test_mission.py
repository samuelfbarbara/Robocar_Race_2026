import dataclasses
import logging
import math
from types import SimpleNamespace

import pytest
from trekking_core.backend import DriveCommand, RobotStatus
from trekking_core.odometry import Pose, WheelOdometry
from trekking_core.protocol import DriveMode, StatusFlags
from trekking_core.settings import (
    CONFIG_DIR,
    ConfigError,
    check_mission_compatibility,
    load_mission,
    load_navigation,
)
from trekking_navigation.navigator import CircuitNavigator, NavState
from trekking_perception.signs.detector import Route, SignObservation
from trekking_perception.traffic_light import StartLightState, StartPhase
from trekking_tools.mock_esp32 import MockEsp32Backend

from trekking_mission import (
    EventKind,
    MissionManager,
    MissionState,
    PerceptionMode,
    PerceptionSample,
)

SIGN_BOX_PX = (400.0, 100.0, 500.0, 200.0)
SIGN_DEPTH_M = 1.5
STOP_COMMAND = DriveCommand(0.0, 0.0)
MAX_SIM_TIME_S = 120.0
FIRST_CORNER_NAME = "corner_x2_y3"
FIRST_CORNER_XY = (1.0, 4.0)
ROUTE_AT_TARGET_XY = {
    (1.0, 4.0): Route.NO_STRAIGHT, (1.0, 1.1): Route.RIGHT, (-1.0, 1.1): Route.STRAIGHT, (-6.0, 1.1): Route.LEFT,
    (-6.0, -1.1): Route.NO_STRAIGHT, (-1.0, -1.1): Route.NO_RIGHT, (1.0, -1.1): Route.NO_LEFT,
    (6.0, -1.1): Route.LEFT, (6.0, 1.1): Route.STRAIGHT, (6.0, 4.0): Route.LEFT,
}
LEFT_EXIT_XY = (1.0, 1.1)


class SimClock:
    def __init__(self):
        self.now_s = 0.0

    def __call__(self):
        return self.now_s


class ScriptedPerception:
    """Percepção roteirizada: verde em `green_at_s`; no modo de placas devolve `sign_for(now_s)`."""

    def __init__(self, green_at_s):
        self.green_at_s = green_at_s
        self.sign_for = lambda now_s: None
        self.calls = []
        self.invalidations = 0

    def invalidate(self):
        self.invalidations += 1

    def step(self, mode, now_s):
        self.calls.append((mode, now_s))
        if mode is PerceptionMode.TRAFFIC_LIGHT:
            authorized = now_s >= self.green_at_s
            phase = StartPhase.START_AUTHORIZED if authorized else StartPhase.WAITING_RED
            return PerceptionSample(now_s, StartLightState(phase, authorized, None, 0), None, None)
        route = self.sign_for(now_s)
        if route is None:
            return PerceptionSample(now_s, None, SignObservation(None, 0.0, "no_detection"), None)
        return PerceptionSample(now_s, None, SignObservation(route, 0.9, "accepted", (), SIGN_BOX_PX), SIGN_DEPTH_M)


class SetSignSpy:
    def __init__(self, navigator):
        self.calls = []
        self._real = navigator.set_sign
        navigator.set_sign = self

    def __call__(self, route):
        self.calls.append(route)
        return self._real(route)


def build_rig(bridge, vehicle, *, green_at_s=1.0, mission_changes=None):
    mission = dataclasses.replace(load_mission(CONFIG_DIR / "mission.json"), **(mission_changes or {}))
    navigation = load_navigation(CONFIG_DIR / "navigation.json")
    clock = SimClock()
    backend = MockEsp32Backend(bridge, vehicle, clock)
    start = navigation.start_finish
    odometry = WheelOdometry(vehicle, Pose(start.x_m, start.y_m, start.yaw_rad))
    navigator = CircuitNavigator(navigation, vehicle)
    perception = ScriptedPerception(green_at_s)
    period_s = backend.command_period_s
    manager = MissionManager(mission, backend, odometry, navigator, perception, start, period_s)
    rig = SimpleNamespace(manager=manager, backend=backend, clock=clock, odometry=odometry, navigator=navigator,
                          perception=perception, mission=mission, period_s=period_s, history=[], set_sign=SetSignSpy(navigator))

    def step():
        calls_before = len(perception.calls)
        result = manager.tick(clock.now_s)
        backend.device.advance(period_s)
        clock.now_s += period_s
        rig.history.append(SimpleNamespace(result=result, perception_calls=len(perception.calls) - calls_before))
        return result

    def run_until(condition, max_time_s=MAX_SIM_TIME_S):
        deadline_s = clock.now_s + max_time_s
        while not condition():
            if clock.now_s > deadline_s:
                pytest.fail(f"condição não alcançada em {max_time_s} s simulados; estado={manager.state}")
            step()

    rig.step = step
    rig.run_until = run_until
    return rig


@pytest.fixture
def rig(bridge, vehicle):
    rig = build_rig(bridge, vehicle)
    rig.manager.start(0.0)
    return rig


def sign_by_target(rig):
    return lambda now_s: ROUTE_AT_TARGET_XY.get((rig.navigator.target.x_m, rig.navigator.target.y_m))


def transitions(manager):
    return [dict(event.fields) for event in manager.events if event.kind is EventKind.TRANSITION]


def reasons(manager):
    return [fields["reason"] for fields in transitions(manager)]


def test_constructor_validates_the_control_period(bridge, vehicle):
    rig = build_rig(bridge, vehicle)
    args = (rig.mission, rig.backend, rig.odometry, rig.navigator, rig.perception, rig.navigator.config.start_finish)
    with pytest.raises(ValueError, match="control_period_s"):
        MissionManager(*args, 0.0)
    with pytest.raises(ValueError, match="perception_period_s"):
        MissionManager(*args, rig.mission.perception_period_s * 2)


def test_constructor_rejects_incompatible_configs(bridge, vehicle):
    rig = build_rig(bridge, vehicle)
    incompatible = dataclasses.replace(rig.mission, sign_window_min_m=0.1)
    with pytest.raises(ConfigError, match="sign_window_min_m"):
        MissionManager(incompatible, rig.backend, rig.odometry, rig.navigator, rig.perception,
                       rig.navigator.config.start_finish, rig.period_s)


def test_start_twice_and_tick_before_start_are_errors(bridge, vehicle):
    rig = build_rig(bridge, vehicle)
    with pytest.raises(RuntimeError, match="start"):
        rig.manager.tick(0.0)
    with pytest.raises(RuntimeError, match="start"):
        rig.manager.state  # noqa: B018
    rig.manager.start(0.0)
    with pytest.raises(RuntimeError, match="start"):
        rig.manager.start(0.0)


def test_waiting_for_the_light_sends_zero_speed_every_tick_and_reads_only_the_light(rig):
    rig.perception.green_at_s = math.inf
    for _ in range(100):
        rig.step()
    assert rig.manager.state is MissionState.WAIT_TRAFFIC_LIGHT
    assert all(item.result.command == STOP_COMMAND for item in rig.history)
    assert {mode for mode, _ in rig.perception.calls} == {PerceptionMode.TRAFFIC_LIGHT}
    assert rig.backend.device.mode is DriveMode.WHEEL_SPEEDS_AND_STEER


def test_thirty_simulated_seconds_of_waiting_do_not_trip_the_esp32_watchdog(rig):
    rig.perception.green_at_s = math.inf
    for _ in range(round(30.0 / rig.period_s)):
        rig.step()
        assert StatusFlags.WATCHDOG_TRIPPED not in rig.backend.read_status().flags
    assert rig.manager.state is MissionState.WAIT_TRAFFIC_LIGHT


def test_perception_runs_exactly_every_fifth_tick(rig):
    rig.perception.green_at_s = math.inf
    for _ in range(50):
        rig.step()
    assert [item.perception_calls for item in rig.history] == [1, 0, 0, 0, 0] * 10


def test_green_starts_the_navigator_and_drives_in_the_same_tick(rig):
    rig.run_until(lambda: rig.manager.state is not MissionState.WAIT_TRAFFIC_LIGHT)
    assert rig.navigator.state is NavState.DRIVING
    assert rig.history[-1].result.command.speed_m_s > 0
    assert reasons(rig.manager) == ["mission_started", "green_confirmed", "sign_window_entered"]


def test_starting_on_the_finish_line_before_enough_corners_does_not_finish(rig):
    rig.run_until(lambda: rig.manager.state is MissionState.NAVIGATE_TO_WAYPOINT)
    for _ in range(10):
        rig.step()
    assert rig.manager.state is MissionState.NAVIGATE_TO_WAYPOINT and rig.manager.corners_passed == 0


def test_window_opens_and_closes_without_a_sign_and_the_car_waits_at_the_corner(rig):
    rig.run_until(lambda: rig.manager.state is MissionState.CORNER_WAIT_SIGN)
    assert reasons(rig.manager)[2:] == ["sign_window_entered", "sign_window_left", "corner_reached_without_sign"]
    assert rig.history[-1].result.command == STOP_COMMAND
    assert rig.set_sign.calls == []
    green_tick = next(index for index, item in enumerate(rig.history)
                      if item.result.state is MissionState.NAVIGATE_TO_WAYPOINT)
    after_green = [item for item in rig.history[green_tick + 1:]
                   if item.result.state is MissionState.NAVIGATE_TO_WAYPOINT]
    assert after_green and all(item.perception_calls == 0 for item in after_green)
    detect_ticks = [item for item in rig.history if item.result.state is MissionState.DETECT_CORNER_SIGN]
    assert detect_ticks and sum(item.perception_calls for item in detect_ticks) in range(
        len(detect_ticks) // 5, len(detect_ticks) // 5 + 2)


def test_a_confirmed_sign_is_applied_once_per_corner_and_the_window_rearms_after_the_corner(rig):
    readings = iter([Route.LEFT] * 3)
    rig.perception.sign_for = lambda now_s: next(readings, Route.RIGHT)
    rig.run_until(lambda: rig.manager.corners_passed == 1)
    assert rig.set_sign.calls == [Route.LEFT]
    confirmed = [dict(event.fields) for event in rig.manager.events if event.kind is EventKind.SIGN_CONFIRMED]
    assert [item["corner"] for item in confirmed] == [FIRST_CORNER_NAME]
    assert confirmed[0]["route"] == "left" and confirmed[0]["votes"] == 3 and confirmed[0]["depth_m"] == SIGN_DEPTH_M
    assert (confirmed[0]["next_x_m"], confirmed[0]["next_y_m"]) == LEFT_EXIT_XY
    ticks_after_latch = len(rig.history)
    rig.run_until(lambda: rig.manager.state is MissionState.DETECT_CORNER_SIGN)
    assert rig.manager.corners_passed == 1
    assert all(item.perception_calls == 0 for item in rig.history[ticks_after_latch:-1])
    rig.run_until(lambda: rig.manager.corners_passed == 2)
    assert rig.set_sign.calls == [Route.LEFT, Route.RIGHT]


def test_sign_confirmed_inside_the_window_ends_the_detection_state(rig):
    rig.perception.sign_for = lambda now_s: Route.LEFT
    rig.run_until(lambda: rig.manager.state is MissionState.DETECT_CORNER_SIGN)
    rig.run_until(lambda: rig.set_sign.calls)
    assert rig.manager.state is MissionState.NAVIGATE_TO_WAYPOINT
    assert reasons(rig.manager)[-1] == "sign_confirmed"


def test_a_sign_confirmed_while_waiting_at_the_corner_lets_the_car_continue(rig):
    rig.perception.sign_for = lambda now_s: Route.LEFT if rig.manager.state is MissionState.CORNER_WAIT_SIGN else None
    rig.run_until(lambda: rig.manager.state is MissionState.CORNER_WAIT_SIGN)
    rig.run_until(lambda: rig.manager.state is MissionState.NAVIGATE_TO_WAYPOINT)
    assert rig.history[-1].result.command == STOP_COMMAND
    rig.run_until(lambda: rig.manager.corners_passed == 1)
    assert rig.history[-1].result.command.speed_m_s > 0
    assert (rig.navigator.target.x_m, rig.navigator.target.y_m) == LEFT_EXIT_XY


def test_finish_is_detected_after_the_sign_window_closes(bridge, vehicle):
    # `finish_radius_m` (0,18) não passa de `sign_window_min_m`: a chegada é reconhecida já fora da janela de placa.
    rig = build_rig(bridge, vehicle)
    rig.manager.start(0.0)
    rig.perception.sign_for = sign_by_target(rig)
    rig.run_until(lambda: rig.manager.state is MissionState.FINISHED)
    finish = transitions(rig.manager)[-1]
    assert finish["reason"] == "finish_reached" and finish["from"] == "NAVIGATE_TO_WAYPOINT"
    assert rig.manager.corners_passed >= rig.mission.min_corners_before_finish


class ScriptedEncoderBackend:
    """Backend falso: o status só muda quando o teste avança as rodas em linha reta."""

    def __init__(self, vehicle):
        self._rad_per_tick = 2 * math.pi / vehicle.encoder_ticks_per_rev
        self._wheel_radius_m = vehicle.wheel_radius_m
        self._ticks = 0
        self._seq = 0
        self.sent = []

    def advance_straight_m(self, distance_m):
        self._ticks += round(distance_m / (self._wheel_radius_m * self._rad_per_tick))

    def send(self, command):
        self.sent.append(command)

    def stop(self):
        self.sent.append(None)

    def read_status(self):
        self._seq += 1
        return RobotStatus(self._seq, StatusFlags(0), self._ticks, self._ticks, 0.0)

    def close(self):
        pass


def test_reaching_the_corner_inside_the_window_goes_straight_to_corner_wait_sign(vehicle):
    mission = dataclasses.replace(load_mission(CONFIG_DIR / "mission.json"), sign_window_max_m=2.0)
    navigation = load_navigation(CONFIG_DIR / "navigation.json")
    backend = ScriptedEncoderBackend(vehicle)
    start = navigation.start_finish
    odometry = WheelOdometry(vehicle, Pose(start.x_m, start.y_m, start.yaw_rad))
    perception = ScriptedPerception(green_at_s=0.0)
    manager = MissionManager(mission, backend, odometry, CircuitNavigator(navigation, vehicle), perception, start, 0.02)
    manager.start(0.0)
    manager.tick(0.0)
    assert manager.state is MissionState.NAVIGATE_TO_WAYPOINT
    backend.advance_straight_m(start.x_m - FIRST_CORNER_XY[0] - 1.0)
    manager.tick(0.02)
    assert manager.state is MissionState.DETECT_CORNER_SIGN
    backend.advance_straight_m(1.0 - navigation.corner_turn_radius_m + 0.03)
    result = manager.tick(0.04)
    assert result.state is MissionState.CORNER_WAIT_SIGN and result.command == STOP_COMMAND
    assert transitions(manager)[-1]["from"] == "DETECT_CORNER_SIGN"
    assert transitions(manager)[-1]["reason"] == "corner_reached_without_sign"


def test_events_carry_the_documented_fields_in_order(rig):
    rig.perception.sign_for = sign_by_target(rig)
    rig.run_until(lambda: rig.manager.corners_passed == 1)
    by_kind = {event.kind: [key for key, _ in event.fields] for event in rig.manager.events}
    assert by_kind[EventKind.TRANSITION] == ["from", "to", "reason", "leg", "corners_passed", "x_m", "y_m"]
    assert by_kind[EventKind.SIGN_CONFIRMED] == ["corner", "route", "votes", "best_score", "depth_m", "next_corner",
                                                 "next_x_m", "next_y_m"]
    assert by_kind[EventKind.CORNER_PASSED] == ["corner", "corners_passed", "x_m", "y_m"]
    assert all(event.t_s >= 0 for event in rig.manager.events)


def test_the_log_has_one_line_per_event_and_nothing_per_cycle(rig, caplog):
    rig.perception.sign_for = sign_by_target(rig)
    events_before = len(rig.manager.events)
    with caplog.at_level(logging.INFO, logger="trekking_mission"):
        rig.run_until(lambda: rig.manager.corners_passed == 1)
    records = [record for record in caplog.records if record.name == "trekking_mission"]
    assert len(records) == len(rig.manager.events) - events_before
    assert all(record.getMessage().startswith("event=") for record in records)
    assert "state=DETECT_CORNER_SIGN" in " ".join(record.getMessage() for record in records)


def test_debug_log_has_one_line_per_sign_vote_with_stamp_route_score_and_depth(rig, caplog):
    rig.perception.sign_for = sign_by_target(rig)
    with caplog.at_level(logging.DEBUG, logger="trekking_mission"):
        rig.run_until(lambda: rig.manager.corners_passed == 1)
    votes = [r.getMessage() for r in caplog.records if r.name == "trekking_mission" and r.levelno == logging.DEBUG
             and r.getMessage().startswith("sign_vote ")]
    assert len(votes) >= rig.mission.sign_confirm_count
    assert all("stamp_s=" in v and "route=" in v and "score=" in v and "depth_m=" in v for v in votes)
    info = [r for r in caplog.records if r.name == "trekking_mission" and r.levelno >= logging.INFO]
    assert all(r.getMessage().startswith("event=") for r in info)


def test_the_real_configs_pass_the_compatibility_check_with_the_navigator_config(rig):
    check_mission_compatibility(rig.mission, rig.navigator.config)


def test_the_manager_invalidates_the_perception_at_every_perception_mode_change(rig):
    assert rig.perception.invalidations == 1
    rig.perception.sign_for = sign_by_target(rig)
    rig.run_until(lambda: rig.manager.corners_passed == 1)
    assert rig.perception.invalidations == 4
