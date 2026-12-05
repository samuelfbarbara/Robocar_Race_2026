import math

import pytest
from trekking_core.backend import OdomSample, RobotStatus
from trekking_core.odometry import Pose, WheelOdometry
from trekking_core.protocol import StatusFlags
from trekking_navigation.pose import OdomPose

START = Pose(3.5, 4.0, math.pi)
TOLERANCE = 1e-9


def status(x_m: float, y_m: float, yaw_rad: float, ticks: int = 0) -> RobotStatus:
    return RobotStatus(0, StatusFlags(0), ticks, ticks, 0.0, odom=OdomSample(x_m, y_m, yaw_rad, 0.0))


def anchored(start: Pose, odom_start: tuple[float, float, float]) -> OdomPose:
    odom_pose = OdomPose(start)
    odom_pose.reset(start)
    assert odom_pose.update_from_status(status(*odom_start)) == start
    return odom_pose


def assert_pose(pose: Pose, x_m: float, y_m: float, yaw_rad: float) -> None:
    assert pose.x_m == pytest.approx(x_m, abs=TOLERANCE)
    assert pose.y_m == pytest.approx(y_m, abs=TOLERANCE)
    assert pose.yaw_rad == pytest.approx(yaw_rad, abs=TOLERANCE)


def test_first_reading_after_reset_returns_the_start_pose_exactly():
    odom_pose = OdomPose(Pose(0.0, 0.0, 0.0))
    odom_pose.reset(START)
    assert odom_pose.update_from_status(status(7.0, -2.0, 1.2)) == START


def test_forward_meter_in_odom_is_a_meter_west_when_starting_facing_west():
    odom_pose = anchored(START, (0.0, 0.0, 0.0))
    assert_pose(odom_pose.update_from_status(status(1.0, 0.0, 0.0)), 2.5, 4.0, math.pi)


def test_left_meter_in_odom_is_a_meter_south_when_starting_facing_west():
    odom_pose = anchored(START, (0.0, 0.0, 0.0))
    assert_pose(odom_pose.update_from_status(status(0.0, 1.0, 0.0)), 3.5, 3.0, math.pi)


def test_odom_origin_not_at_zero_is_cancelled_by_the_anchor():
    odom_pose = anchored(START, (2.0, 1.0, math.pi / 2))
    assert_pose(odom_pose.update_from_status(status(2.0, 2.0, math.pi / 2)), 2.5, 4.0, math.pi)


def test_left_quarter_turn_in_odom_rotates_the_arena_pose_the_same_amount():
    odom_pose = anchored(START, (0.0, 0.0, 0.0))
    assert_pose(odom_pose.update_from_status(status(1.0, 1.0, math.pi / 2)), 2.5, 3.0, -math.pi / 2)


def test_yaw_is_normalized_to_minus_pi_pi():
    odom_pose = anchored(Pose(0.0, 0.0, 3.0), (0.0, 0.0, 0.0))
    pose = odom_pose.update_from_status(status(0.0, 0.0, 1.0))
    assert pose.yaw_rad == pytest.approx(4.0 - 2 * math.pi)


def test_reset_drops_the_anchor():
    odom_pose = anchored(START, (0.0, 0.0, 0.0))
    odom_pose.update_from_status(status(1.0, 0.0, 0.0))
    new_start = Pose(1.0, 1.0, 0.0)
    odom_pose.reset(new_start)
    assert odom_pose.pose == new_start
    assert odom_pose.update_from_status(status(5.0, 5.0, 0.0)) == new_start
    assert_pose(odom_pose.update_from_status(status(6.0, 5.0, 0.0)), 2.0, 1.0, 0.0)


def test_status_without_odom_raises_value_error():
    odom_pose = OdomPose(START)
    with pytest.raises(ValueError, match="odom"):
        odom_pose.update_from_status(RobotStatus(0, StatusFlags(0), 0, 0, 0.0))


def test_wheel_odometry_update_from_status_equals_update_with_ticks(vehicle):
    by_status = WheelOdometry(vehicle, START)
    by_ticks = WheelOdometry(vehicle, START)
    for ticks in (0, 400, 900):
        assert by_status.update_from_status(status(0.0, 0.0, 0.0, ticks=ticks)) == by_ticks.update(ticks, ticks)
