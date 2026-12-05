import logging
import math

import pytest
from trekking_core.backend import DriveCommand
from trekking_core.odometry import Pose, WheelOdometry
from trekking_core.protocol import DriveMode, StatusFlags
from trekking_core.settings import CONFIG_DIR, load_mission, load_navigation
from trekking_navigation.navigator import CircuitNavigator
from trekking_perception.signs.detector import Route, SignObservation
from trekking_perception.traffic_light import StartLightState, StartPhase
from trekking_tools.mock_esp32 import MockEsp32Backend

from trekking_mission import EventKind, MissionManager, MissionState, PerceptionMode, PerceptionSample

GREEN_AT_S = 1.0
MAX_MISSION_TIME_S = 120.0
SIGN_BOX_PX = (400.0, 100.0, 500.0, 200.0)
SIGN_DEPTH_M = 1.5
SIGN_SCORE = 0.9
ROUTE_AT_TARGET_XY = {
    (1.0, 4.0): Route.NO_STRAIGHT, (1.0, 1.1): Route.RIGHT, (-1.0, 1.1): Route.STRAIGHT, (-6.0, 1.1): Route.LEFT,
    (-6.0, -1.1): Route.NO_STRAIGHT, (-1.0, -1.1): Route.NO_RIGHT, (1.0, -1.1): Route.NO_LEFT,
    (6.0, -1.1): Route.LEFT, (6.0, 1.1): Route.STRAIGHT, (6.0, 4.0): Route.LEFT,
}
CORNERS_WITH_SIGN = 10
EXPECTED_EVENTS = [
    (EventKind.TRANSITION, "mission_started"),
    (EventKind.TRANSITION, "green_confirmed"),
    *[(EventKind.TRANSITION, "sign_window_entered"), (EventKind.SIGN_CONFIRMED, None),
      (EventKind.TRANSITION, "sign_confirmed"), (EventKind.CORNER_PASSED, None)] * CORNERS_WITH_SIGN,
    (EventKind.TRANSITION, "sign_window_entered"),
    (EventKind.TRANSITION, "sign_window_left"),
    (EventKind.TRANSITION, "finish_reached"),
]


class SimClock:
    def __init__(self):
        self.now_s = 0.0

    def __call__(self):
        return self.now_s


class ScriptedPerception:
    """Verde em `GREEN_AT_S`; no modo de placas, a rota que o mapa dá para a esquina-alvo do navegador."""

    def __init__(self, navigator):
        self._navigator = navigator

    def invalidate(self):
        pass

    def step(self, mode, now_s):
        if mode is PerceptionMode.TRAFFIC_LIGHT:
            authorized = now_s >= GREEN_AT_S
            phase = StartPhase.START_AUTHORIZED if authorized else StartPhase.WAITING_RED
            return PerceptionSample(now_s, StartLightState(phase, authorized, None, 0), None, None)
        target = self._navigator.target
        route = ROUTE_AT_TARGET_XY.get((target.x_m, target.y_m))
        if route is None:
            return PerceptionSample(now_s, None, SignObservation(None, 0.0, "no_detection"), None)
        return PerceptionSample(now_s, None, SignObservation(route, SIGN_SCORE, "accepted", (), SIGN_BOX_PX),
                                SIGN_DEPTH_M)


def run_mission(bridge, vehicle):
    mission = load_mission(CONFIG_DIR / "mission.json")
    navigation = load_navigation(CONFIG_DIR / "navigation.json")
    clock = SimClock()
    backend = MockEsp32Backend(bridge, vehicle, clock)
    start = navigation.start_finish
    odometry = WheelOdometry(vehicle, Pose(start.x_m, start.y_m, start.yaw_rad))
    navigator = CircuitNavigator(navigation, vehicle)
    period_s = backend.command_period_s
    manager = MissionManager(mission, backend, odometry, navigator, ScriptedPerception(navigator), start, period_s)
    results, flags = [], []
    manager.start(clock.now_s)
    while manager.state not in (MissionState.FINISHED, MissionState.FAILSAFE):
        if clock.now_s > MAX_MISSION_TIME_S:
            pytest.fail(f"missão não terminou em {MAX_MISSION_TIME_S} s simulados; estado={manager.state}")
        results.append(manager.tick(clock.now_s))
        backend.device.advance(period_s)
        clock.now_s += period_s
        flags.append(backend.read_status().flags)
    return manager, backend, results, flags, clock.now_s, navigation, mission


@pytest.fixture
def mission_run(bridge, vehicle, caplog):
    with caplog.at_level(logging.DEBUG, logger="trekking_mission"):
        run = run_mission(bridge, vehicle)
    return run


def test_the_whole_mission_finishes_at_the_start_line_after_ten_corners_in_under_two_minutes(mission_run):
    manager, _, _, _, elapsed_s, navigation, mission = mission_run
    finish = dict(manager.events[-1].fields)
    start = navigation.start_finish
    assert manager.state is MissionState.FINISHED
    assert manager.corners_passed == CORNERS_WITH_SIGN
    assert math.hypot(finish["x_m"] - start.x_m, finish["y_m"] - start.y_m) <= mission.finish_radius_m
    assert elapsed_s < MAX_MISSION_TIME_S
    assert finish["from"] == "NAVIGATE_TO_WAYPOINT"


def test_the_car_never_stops_between_the_green_light_and_the_finish(mission_run):
    manager, _, results, _, _, _, _ = mission_run
    green_s = next(event.t_s for event in manager.events if dict(event.fields).get("reason") == "green_confirmed")
    finish_s = manager.events[-1].t_s
    driving = [result for index, result in enumerate(results) if green_s <= index * 0.02 <= finish_s - 0.02]
    assert len(driving) > 1000
    assert all(isinstance(result.command, DriveCommand) and result.command.speed_m_s > 0 for result in driving)


def test_the_esp32_watchdog_never_trips_and_the_car_ends_stopped(mission_run):
    _, backend, _, flags, _, _, _ = mission_run
    assert all(StatusFlags.WATCHDOG_TRIPPED not in item for item in flags)
    assert backend.device.mode is DriveMode.STOP_ESTOP


def test_events_follow_the_expected_order(mission_run):
    manager, *_ = mission_run
    signature = [(event.kind, dict(event.fields).get("reason") if event.kind is EventKind.TRANSITION else None)
                 for event in manager.events]
    assert signature == EXPECTED_EVENTS


def test_info_logs_are_exactly_the_events_with_no_per_cycle_logging(mission_run, caplog):
    manager, *_ = mission_run
    records = [record for record in caplog.get_records("setup") if record.name == "trekking_mission"
               and record.levelno >= logging.INFO]
    assert [record.getMessage().split()[0] for record in records] == [f"event={event.kind.value}"
                                                                      for event in manager.events]
