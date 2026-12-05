import math
from types import SimpleNamespace

import pytest
from trekking_core.backend import OdomSample
from trekking_core.odometry import Pose
from trekking_core.settings import CONFIG_DIR, load_mission, load_navigation
from trekking_navigation.navigator import CircuitNavigator
from trekking_navigation.pose import OdomPose
from trekking_perception.signs.detector import SignObservation
from trekking_perception.traffic_light import StartLightState, StartPhase
from trekking_transport.ros2 import OdomReading, Ros2Backend

from trekking_mission import FailsafeReason, MissionManager, MissionState, PerceptionMode, PerceptionSample

ODOM_ORIGIN = (2.0, -1.0, 0.7)
MAX_TIME_S = 120.0
TIME_EPSILON_S = 1e-9


class FakeOdomTransport:
    """`Ros2Transport` cujo `/odom` integra o último comando por um modelo de bicicleta (`ω` já vem no comando)."""

    def __init__(self):
        self.now = 0.0
        self.command = (0.0, 0.0)
        self.pose = ODOM_ORIGIN
        self.reading = None
        self.deliver(self.now)

    def publish_cmd(self, linear_m_s, angular_rad_s):
        self.command = (linear_m_s, angular_rad_s)

    def latest_odom(self):
        return self.reading

    def now_s(self):
        return self.now

    def close(self):
        pass

    def deliver(self, stamp_s):
        x_m, y_m, yaw_rad = self.pose
        self.reading = OdomReading(OdomSample(x_m, y_m, yaw_rad, stamp_s), self.now, self.now)

    def advance(self, dt_s):
        linear_m_s, angular_rad_s = self.command
        x_m, y_m, yaw_rad = self.pose
        mid_yaw_rad = yaw_rad + angular_rad_s * dt_s / 2
        self.pose = (x_m + linear_m_s * math.cos(mid_yaw_rad) * dt_s, y_m + linear_m_s * math.sin(mid_yaw_rad) * dt_s,
                     yaw_rad + angular_rad_s * dt_s)
        self.now += dt_s


class NoSignPerception:
    """Semáforo sem verde antes de `green_at_s` e nenhuma placa depois."""

    def __init__(self, green_at_s):
        self.green_at_s = green_at_s

    def invalidate(self):
        pass

    def step(self, mode, now_s):
        if mode is PerceptionMode.TRAFFIC_LIGHT:
            authorized = now_s >= self.green_at_s
            phase = StartPhase.START_AUTHORIZED if authorized else StartPhase.WAITING_RED
            return PerceptionSample(now_s, StartLightState(phase, authorized, None, 0), None, None)
        return PerceptionSample(now_s, None, SignObservation(None, 0.0, "no_detection"), None)


def build_rig(bridge, vehicle, green_at_s):
    mission = load_mission(CONFIG_DIR / "mission.json")
    navigation = load_navigation(CONFIG_DIR / "navigation.json")
    transport = FakeOdomTransport()
    backend = Ros2Backend(transport, bridge, vehicle, lambda: transport.now, None)
    start = navigation.start_finish
    pose_source = OdomPose(Pose(start.x_m, start.y_m, start.yaw_rad))
    manager = MissionManager(mission, backend, pose_source, CircuitNavigator(navigation, vehicle),
                             NoSignPerception(green_at_s), start, backend.command_period_s)
    manager.start(transport.now)
    rig = SimpleNamespace(manager=manager, transport=transport, mission=mission, period_s=backend.command_period_s,
                          link_timeout_s=bridge.link_timeout_s)

    def step(publish=True):
        result = manager.tick(transport.now)
        if publish:
            transport.advance(rig.period_s)
            transport.deliver(transport.now)
        else:
            transport.now += rig.period_s
        return result

    def run_for(duration_s):
        end_s = transport.now + duration_s
        while transport.now < end_s - TIME_EPSILON_S:
            step()

    def run_until(condition):
        end_s = transport.now + MAX_TIME_S
        while not condition():
            assert transport.now < end_s, f"condição não alcançada; estado={manager.state}"
            step()

    rig.step, rig.run_for, rig.run_until = step, run_for, run_until
    return rig


def test_stopped_car_with_advancing_stamps_never_trips_the_failsafe_while_waiting_for_the_light(bridge, vehicle):
    rig = build_rig(bridge, vehicle, green_at_s=math.inf)
    start_pose = rig.manager.tick(0.0).pose
    rig.run_for(10.0)
    assert rig.manager.state is MissionState.WAIT_TRAFFIC_LIGHT
    assert rig.manager.failsafe_reason is None
    assert rig.manager.tick(rig.transport.now).pose == start_pose


def test_stopped_car_with_advancing_stamps_waits_for_the_sign_until_the_sign_timeout_and_never_link_lost(bridge,
                                                                                                         vehicle):
    rig = build_rig(bridge, vehicle, green_at_s=1.0)
    rig.run_until(lambda: rig.manager.state is MissionState.CORNER_WAIT_SIGN)
    parked_pose = rig.manager.tick(rig.transport.now).pose
    rig.run_for(rig.mission.sign_wait_timeout_s - 0.5)
    assert rig.manager.state is MissionState.CORNER_WAIT_SIGN
    assert rig.manager.tick(rig.transport.now).pose == parked_pose
    rig.run_until(lambda: rig.manager.state is MissionState.FAILSAFE)
    assert rig.manager.failsafe_reason is FailsafeReason.SIGN_TIMEOUT


def test_frozen_stamp_trips_link_lost_within_the_timeout_plus_one_period(bridge, vehicle):
    rig = build_rig(bridge, vehicle, green_at_s=math.inf)
    rig.run_for(1.0)
    frozen_since_s = rig.transport.now
    while rig.manager.state is not MissionState.FAILSAFE:
        assert rig.transport.now - frozen_since_s <= rig.link_timeout_s + rig.period_s + TIME_EPSILON_S
        rig.step(publish=False)
        stamp_s = rig.transport.reading.sample.stamp_s
        rig.transport.reading = OdomReading(OdomSample(*rig.transport.pose, stamp_s), rig.transport.now,
                                            rig.transport.now)
    assert rig.manager.failsafe_reason is FailsafeReason.LINK_LOST
    assert rig.transport.now - frozen_since_s <= rig.link_timeout_s + 2 * rig.period_s + TIME_EPSILON_S


def test_no_new_messages_trips_link_lost_within_the_timeout_plus_one_period(bridge, vehicle):
    rig = build_rig(bridge, vehicle, green_at_s=math.inf)
    rig.run_for(1.0)
    silent_since_s = rig.transport.now
    while rig.manager.state is not MissionState.FAILSAFE:
        assert rig.transport.now - silent_since_s <= rig.link_timeout_s + rig.period_s + TIME_EPSILON_S
        rig.step(publish=False)
    assert rig.manager.failsafe_reason is FailsafeReason.LINK_LOST
    assert rig.transport.now - silent_since_s <= rig.link_timeout_s + 2 * rig.period_s + TIME_EPSILON_S


def test_moving_one_meter_in_odom_moves_the_arena_pose_one_meter_along_the_start_heading(bridge, vehicle):
    rig = build_rig(bridge, vehicle, green_at_s=1.0)
    rig.run_until(lambda: rig.manager.state is not MissionState.WAIT_TRAFFIC_LIGHT)
    first_pose = rig.manager.tick(rig.transport.now).pose
    odom_start = rig.transport.pose
    rig.run_until(lambda: math.hypot(rig.transport.pose[0] - odom_start[0], rig.transport.pose[1] - odom_start[1]) >= 1.0)
    pose = rig.manager.tick(rig.transport.now).pose
    assert math.hypot(pose.x_m - first_pose.x_m, pose.y_m - first_pose.y_m) == pytest.approx(1.0, abs=0.05)
    assert pose.x_m < first_pose.x_m
