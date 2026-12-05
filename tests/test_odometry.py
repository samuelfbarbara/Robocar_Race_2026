import dataclasses
import math
from pathlib import Path

import pytest
from trekking_core.kinematics import rear_wheel_speeds_rad_s
from trekking_core.odometry import Pose, WheelOdometry, normalize_angle_rad, wrapped_tick_delta

ARC_TOLERANCE_RAD = 1e-3
ARC_TOLERANCE_M = 2e-3
TWO_POW_31 = 2 ** 31


def ticks_for(rad, vehicle):
    return round(rad * vehicle.encoder_ticks_per_rev / (2 * math.pi))


def test_first_update_only_records_without_jump(vehicle):
    odometry = WheelOdometry(vehicle, Pose(1.0, 2.0, 0.5))
    assert odometry.update(123_456, -98_765) == Pose(1.0, 2.0, 0.5)


def test_straight_line_distance_is_radius_times_wheel_angle(vehicle):
    odometry = WheelOdometry(vehicle, Pose(0.0, 0.0, 0.0))
    odometry.update(0, 0)
    pose = odometry.update(1000, 1000)
    assert pose.x_m == pytest.approx(vehicle.wheel_radius_m * 2 * math.pi)
    assert pose.y_m == pytest.approx(0.0)
    assert pose.yaw_rad == pytest.approx(0.0)


def test_straight_line_follows_initial_yaw(vehicle):
    odometry = WheelOdometry(vehicle, Pose(0.0, 0.0, math.pi / 2))
    odometry.update(0, 0)
    pose = odometry.update(500, 500)
    assert pose.x_m == pytest.approx(0.0, abs=1e-12)
    assert pose.y_m == pytest.approx(vehicle.wheel_radius_m * math.pi)


def test_arc_yaw_rate_matches_v_tan_delta_over_wheelbase(vehicle):
    # A cinemática é geométrica; a ida e volta só fecha com a bitola efetiva igual à geométrica.
    vehicle = dataclasses.replace(vehicle, odom_track_width_m=vehicle.track_width_rear_m)
    speed_m_s, steer_rad, dt_s, steps = 0.5, 0.3, 0.02, 50
    left_rad_s, right_rad_s = rear_wheel_speeds_rad_s(speed_m_s, steer_rad, vehicle)
    odometry = WheelOdometry(vehicle, Pose(0.0, 0.0, 0.0))
    odometry.update(0, 0)
    for step in range(1, steps + 1):
        pose = odometry.update(ticks_for(left_rad_s * dt_s * step, vehicle),
                               ticks_for(right_rad_s * dt_s * step, vehicle))
    elapsed_s = steps * dt_s
    expected_yaw = speed_m_s * math.tan(steer_rad) / vehicle.wheelbase_m * elapsed_s
    assert pose.yaw_rad == pytest.approx(normalize_angle_rad(expected_yaw), abs=ARC_TOLERANCE_RAD)
    radius_m = vehicle.wheelbase_m / math.tan(steer_rad)
    assert pose.x_m == pytest.approx(radius_m * math.sin(expected_yaw), abs=ARC_TOLERANCE_M)
    assert pose.y_m == pytest.approx(radius_m * (1 - math.cos(expected_yaw)), abs=ARC_TOLERANCE_M)


def test_crossing_int32_boundary_does_not_jump(vehicle):
    odometry = WheelOdometry(vehicle, Pose(0.0, 0.0, 0.0))
    odometry.update(TWO_POW_31 - 5, -TWO_POW_31 + 5)
    pose = odometry.update(-TWO_POW_31 + 5, -TWO_POW_31 + 15)
    wheel_rad = 10 * 2 * math.pi / vehicle.encoder_ticks_per_rev
    assert pose.x_m == pytest.approx(vehicle.wheel_radius_m * wheel_rad)
    assert pose.y_m == pytest.approx(0.0)
    assert pose.yaw_rad == pytest.approx(0.0)


def test_wrapped_tick_delta_in_both_directions():
    assert wrapped_tick_delta(-TWO_POW_31 + 5, TWO_POW_31 - 5) == 10
    assert wrapped_tick_delta(TWO_POW_31 - 5, -TWO_POW_31 + 5) == -10
    assert wrapped_tick_delta(7, 3) == 4


def test_reset_sets_pose_and_next_update_is_a_baseline(vehicle):
    odometry = WheelOdometry(vehicle, Pose(0.0, 0.0, 0.0))
    odometry.update(0, 0)
    odometry.update(1000, 1000)
    odometry.reset(Pose(5.0, 5.0, 1.0))
    assert odometry.update(50_000, 50_000) == Pose(5.0, 5.0, 1.0)


def test_yaw_follows_the_effective_track_width_not_the_geometric_one(vehicle):
    effective = dataclasses.replace(vehicle, odom_track_width_m=vehicle.track_width_rear_m * 1.05)
    left_rad, right_rad = 10.0, 20.0
    odometry = WheelOdometry(effective, Pose(0.0, 0.0, 0.0))
    odometry.update(0, 0)
    pose = odometry.update(ticks_for(left_rad, vehicle), ticks_for(right_rad, vehicle))
    delta_m = vehicle.wheel_radius_m * (right_rad - left_rad)
    assert pose.yaw_rad == pytest.approx(delta_m / effective.odom_track_width_m, abs=1e-3)
    assert abs(pose.yaw_rad - delta_m / vehicle.track_width_rear_m) > 1e-2


def test_only_the_odometry_and_the_encoder_node_read_the_effective_track_width():
    src = Path(__file__).resolve().parents[1] / "src"
    assert "odom_track_width_m" in (src / "trekking_core/trekking_core/odometry.py").read_text(encoding="utf-8")
    for name in ("trekking_core/trekking_core/kinematics.py", "trekking_tools/trekking_tools/gazebo_truth.py"):
        text = (src / name).read_text(encoding="utf-8")
        assert "odom_track_width_m" not in text and "track_width_rear_m" in text
