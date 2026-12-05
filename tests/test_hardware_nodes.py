"""Regressões numéricas da camada física ROS, sem acessar I2C."""
import math

import pytest
from trekking_core.protocol import INT32_MAX, INT32_MIN
from trekking_hardware.ackermann import ZERO, translate
from trekking_hardware.encoder_estimate import EncoderEstimate


def test_twist_conversion_recovers_steering_and_limits_the_outside_wheel(vehicle):
    steer = 0.52
    speed = vehicle.max_speed_m_s
    result = translate(speed, speed * math.tan(steer) / vehicle.wheelbase_m, vehicle)
    assert result.steer_rad == pytest.approx(steer)
    assert 0 < result.left_rad_s < result.right_rad_s <= vehicle.max_wheel_rad_s + 1e-12
    assert result.speed_m_s < speed


def test_twist_conversion_handles_reverse_saturation_and_zero(vehicle):
    assert translate(0, 5, vehicle) == ZERO
    reverse = translate(-0.2, 5, vehicle)
    assert reverse.steer_rad == pytest.approx(-vehicle.max_steer_rad)
    assert reverse.left_rad_s < reverse.right_rad_s < 0
    with pytest.raises(ValueError):
        translate(float("nan"), 0, vehicle)


def test_encoder_integration_rejects_old_samples_and_handles_wrap(vehicle):
    odom = EncoderEstimate(vehicle)
    initial = odom.update(INT32_MAX, INT32_MAX, 1_000_000_000)
    assert initial.pose.x_m == 0
    assert odom.update(0, 0, 999_999_999) is None
    result = odom.update(INT32_MIN, INT32_MIN, 1_100_000_000)
    step_m = math.tau * vehicle.wheel_radius_m / vehicle.encoder_ticks_per_rev
    assert result.pose.x_m == pytest.approx(step_m)
    assert result.speed_m_s == pytest.approx(step_m / 0.1)
    assert result.yaw_rate_rad_s == 0
    idle = odom.update(INT32_MIN, INT32_MIN, 1_200_000_000)
    assert idle.speed_m_s == 0
