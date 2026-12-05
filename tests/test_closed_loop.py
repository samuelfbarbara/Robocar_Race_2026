import math

import pytest
from trekking_core.odometry import Pose, WheelOdometry
from trekking_core.settings import CONFIG_DIR, load_navigation
from trekking_navigation.navigator import CircuitNavigator, NavState
from trekking_perception.signs.detector import Route
from trekking_tools.mock_esp32 import MockEsp32Backend

MAX_SIM_TIME_S = 20.0
FIRST_CORNER_XY = (1.0, 4.0)
LEFT_EXIT_XY = (1.0, 1.1)


class SimClock:
    def __init__(self):
        self.now_s = 0.0

    def __call__(self):
        return self.now_s


class ClosedLoop:
    """Navegador, backend (bytes reais sobre o ESP32 simulado) e odometria no mesmo relógio simulado."""

    def __init__(self, bridge, vehicle):
        self.config = load_navigation(CONFIG_DIR / "navigation.json")
        self.clock = SimClock()
        self.backend = MockEsp32Backend(bridge, vehicle, self.clock)
        start = self.config.start_finish
        self.start_pose = Pose(start.x_m, start.y_m, start.yaw_rad)
        self.odometry = WheelOdometry(vehicle, self.start_pose)
        self.navigator = CircuitNavigator(self.config, vehicle)
        status = self.backend.read_status()
        self.odometry.update(status.enc_left_ticks, status.enc_right_ticks)
        self.navigator.start(self.start_pose)

    def run_until_corner(self, max_time_s):
        """Roda a 50 Hz até `CORNER_REACHED`; devolve o passo e o tempo simulado gasto."""
        period_s = self.backend.command_period_s
        start_s = self.clock.now_s
        while self.clock.now_s - start_s < max_time_s:
            step = self.navigator.update(self.odometry.pose)
            if step.state is NavState.CORNER_REACHED:
                return step, self.clock.now_s - start_s
            self.backend.send(step.command)
            self.backend.device.advance(period_s)
            status = self.backend.read_status()
            self.odometry.update(status.enc_left_ticks, status.enc_right_ticks)
            self.clock.now_s += period_s
        pytest.fail(f"Esquina não alcançada em {max_time_s} s simulados; pose={self.odometry.pose}")


def test_car_drives_from_start_to_corner_one_in_under_20_simulated_seconds(bridge, vehicle):
    loop = ClosedLoop(bridge, vehicle)
    step, elapsed_s = loop.run_until_corner(MAX_SIM_TIME_S)
    pose = loop.odometry.pose
    assert (step.target.x_m, step.target.y_m) == FIRST_CORNER_XY
    aim_x, aim_y = loop.navigator.aim_point
    assert (aim_x, aim_y) == pytest.approx((1.0, 4.25))    # faixa da direita de quem vai a oeste
    assert math.hypot(pose.x_m - aim_x, pose.y_m - aim_y) < loop.config.corner_turn_radius_m
    assert elapsed_s < MAX_SIM_TIME_S


def test_left_sign_at_corner_one_sends_the_car_to_the_next_corner(bridge, vehicle):
    loop = ClosedLoop(bridge, vehicle)
    loop.run_until_corner(MAX_SIM_TIME_S)
    exit_corner = loop.navigator.set_sign(Route.LEFT)
    assert (exit_corner.x_m, exit_corner.y_m) == LEFT_EXIT_XY
    step, _ = loop.run_until_corner(MAX_SIM_TIME_S)
    pose = loop.odometry.pose
    assert (step.target.x_m, step.target.y_m) == LEFT_EXIT_XY
    aim_x, aim_y = loop.navigator.aim_point
    assert (aim_x, aim_y) == pytest.approx((0.75, 1.1))    # faixa da direita de quem vai ao sul pela rua x=1
    assert math.hypot(pose.x_m - aim_x, pose.y_m - aim_y) < loop.config.corner_turn_radius_m
