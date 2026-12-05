import dataclasses
import importlib.util
import math
import os
import subprocess
import sys
from pathlib import Path

import pytest

NODE_PATH = Path(__file__).resolve().parents[1] / "tools" / "encoder_odom_node.py"
LEFT = "junta_roda_traseira_esquerda"
RIGHT = "junta_roda_traseira_direita"
OTHER = "junta_roda_dianteira_esquerda"


@pytest.fixture(scope="module")
def node_module():
    spec = importlib.util.spec_from_file_location("encoder_odom_node", NODE_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def encoders(node_module, vehicle):
    return node_module.JointEncoderOdometry(vehicle, LEFT, RIGHT)


def wheel_rad(vehicle, arc_m: float) -> float:
    return arc_m / vehicle.wheel_radius_m


def test_straight_travel_gives_the_arc_length_along_x(encoders, vehicle):
    encoders.update([LEFT, RIGHT], [0.0, 0.0])
    pose = encoders.update([LEFT, RIGHT], [wheel_rad(vehicle, 2.0), wheel_rad(vehicle, 2.0)])
    assert pose.x_m == pytest.approx(2.0, abs=1e-3)
    assert pose.y_m == pytest.approx(0.0, abs=1e-3)
    assert pose.yaw_rad == pytest.approx(0.0, abs=1e-3)


def test_wheel_difference_turns_the_yaw_by_radius_times_difference_over_track(encoders, vehicle):
    encoders.update([LEFT, RIGHT], [0.0, 0.0])
    left_m, right_m = 0.10, 0.20
    pose = encoders.update([LEFT, RIGHT], [wheel_rad(vehicle, left_m), wheel_rad(vehicle, right_m)])
    assert pose.yaw_rad == pytest.approx((right_m - left_m) / vehicle.odom_track_width_m, abs=1e-2)


def test_first_message_only_anchors_at_the_origin(encoders, vehicle):
    pose = encoders.update([LEFT, RIGHT], [5.0, 7.0])
    assert (pose.x_m, pose.y_m, pose.yaw_rad) == (0.0, 0.0, 0.0)


def test_a_missing_joint_returns_none_without_raising(encoders):
    assert encoders.update([LEFT, OTHER], [1.0, 1.0]) is None
    assert encoders.update([], []) is None


def test_joint_order_in_the_message_does_not_matter(node_module, vehicle):
    forward = node_module.JointEncoderOdometry(vehicle, LEFT, RIGHT)
    shuffled = node_module.JointEncoderOdometry(vehicle, LEFT, RIGHT)
    forward.update([LEFT, RIGHT, OTHER], [0.0, 0.0, 0.0])
    shuffled.update([OTHER, RIGHT, LEFT], [9.0, 0.0, 0.0])
    left, right = wheel_rad(vehicle, 0.3), wheel_rad(vehicle, 0.5)
    assert forward.update([LEFT, RIGHT, OTHER], [left, right, 1.0]) == shuffled.update(
        [OTHER, RIGHT, LEFT], [2.0, right, left])


def test_twist_reports_speed_and_yaw_rate_of_the_last_step(encoders, vehicle):
    encoders.update([LEFT, RIGHT], [0.0, 0.0])
    encoders.update([LEFT, RIGHT], [wheel_rad(vehicle, 0.02), wheel_rad(vehicle, 0.02)])
    linear_m_s, angular_rad_s = encoders.twist(0.1)
    assert linear_m_s == pytest.approx(0.2, abs=1e-3)
    assert angular_rad_s == pytest.approx(0.0, abs=1e-3)


def test_twist_is_negative_when_reversing(encoders, vehicle):
    encoders.update([LEFT, RIGHT], [0.0, 0.0])
    encoders.update([LEFT, RIGHT], [-wheel_rad(vehicle, 0.02), -wheel_rad(vehicle, 0.02)])
    assert encoders.twist(0.1)[0] == pytest.approx(-0.2, abs=1e-3)


def test_twist_rejects_a_non_positive_interval(encoders):
    with pytest.raises(ValueError, match="dt_s"):
        encoders.twist(0.0)


def test_importing_the_node_does_not_import_rclpy():
    code = (f"import importlib.util, sys; s = importlib.util.spec_from_file_location('n', {str(NODE_PATH)!r}); "
            "m = importlib.util.module_from_spec(s); s.loader.exec_module(m); "
            "sys.exit(int('rclpy' in sys.modules))")
    environment = {**os.environ, "PYTHONPATH": os.pathsep.join(str(p) for p in sorted((NODE_PATH.parents[1] / "src").iterdir()))}
    assert subprocess.run([sys.executable, "-c", code], env=environment, check=False).returncode == 0


def test_arc_in_a_full_circle_returns_near_the_start(encoders, vehicle):
    encoders.update([LEFT, RIGHT], [0.0, 0.0])
    circle_radius_m = 0.3
    track_m = vehicle.odom_track_width_m
    steps = 400
    pose = None
    for step in range(1, steps + 1):
        fraction = step / steps
        left_m = 2 * math.pi * (circle_radius_m - track_m / 2) * fraction
        right_m = 2 * math.pi * (circle_radius_m + track_m / 2) * fraction
        pose = encoders.update([LEFT, RIGHT], [wheel_rad(vehicle, left_m), wheel_rad(vehicle, right_m)])
    assert math.hypot(pose.x_m, pose.y_m) < 0.01


def test_publish_gate_lets_one_in_twenty_one_millisecond_messages_through(node_module, encoders, vehicle):
    gate = node_module.PublishGate(node_module.PUBLISH_PERIOD_S)
    encoders.update([LEFT, RIGHT], [0.0, 0.0])
    published = []
    for step in range(1, 101):
        pose = encoders.update([LEFT, RIGHT], [wheel_rad(vehicle, 0.0002 * step)] * 2)
        if gate.ready(step * 0.001):
            published.append((step, pose))
    assert [step for step, _ in published] == [1, 21, 41, 61, 81]
    assert published[-1][1].x_m == pytest.approx(0.0002 * 81, abs=1e-3)


def test_twist_spans_every_message_integrated_since_the_last_call(encoders, vehicle):
    encoders.update([LEFT, RIGHT], [0.0, 0.0])
    for step in range(1, 21):
        encoders.update([LEFT, RIGHT], [wheel_rad(vehicle, 0.0002 * step)] * 2)
    assert encoders.twist(0.02)[0] == pytest.approx(0.2, abs=0.02)


def test_node_yaw_follows_the_effective_track_not_the_geometric_one(node_module, vehicle):
    effective = dataclasses.replace(vehicle, odom_track_width_m=vehicle.track_width_rear_m * 1.1)
    encoders = node_module.JointEncoderOdometry(effective, LEFT, RIGHT)
    encoders.update([LEFT, RIGHT], [0.0, 0.0])
    pose = encoders.update([LEFT, RIGHT], [wheel_rad(vehicle, 0.10), wheel_rad(vehicle, 0.20)])
    assert pose.yaw_rad == pytest.approx(0.10 / effective.odom_track_width_m, abs=1e-3)
