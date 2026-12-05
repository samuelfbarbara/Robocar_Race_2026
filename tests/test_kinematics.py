import math

import pytest
from trekking_core.kinematics import body_motion_from_rear_wheels, rear_wheel_speeds_rad_s


@pytest.mark.parametrize("speed_m_s, steer_rad", [(0.5, 0.0), (0.45, 0.3), (-0.2, -0.4), (1.0, 0.5236)])
def test_round_trip_recovers_speed_and_yaw_rate(vehicle, speed_m_s, steer_rad):
    left, right = rear_wheel_speeds_rad_s(speed_m_s, steer_rad, vehicle)
    speed, yaw_rate = body_motion_from_rear_wheels(left, right, vehicle)
    assert speed == pytest.approx(speed_m_s)
    assert yaw_rate == pytest.approx(speed_m_s * math.tan(steer_rad) / vehicle.wheelbase_m)


def test_straight_line_gives_equal_wheels(vehicle):
    left, right = rear_wheel_speeds_rad_s(0.5, 0.0, vehicle)
    assert left == right == pytest.approx(0.5 / vehicle.wheel_radius_m)


def test_left_turn_spins_right_wheel_faster_and_yaw_positive(vehicle):
    left, right = rear_wheel_speeds_rad_s(0.5, 0.3, vehicle)
    assert right > left
    assert body_motion_from_rear_wheels(left, right, vehicle).yaw_rate_rad_s > 0


def test_right_turn_spins_left_wheel_faster_and_yaw_negative(vehicle):
    left, right = rear_wheel_speeds_rad_s(0.5, -0.3, vehicle)
    assert left > right
    assert body_motion_from_rear_wheels(left, right, vehicle).yaw_rate_rad_s < 0
