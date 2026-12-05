"""Odometria por ticks acumulados e velocidades entre amostras novas."""
from math import cos, sin
from typing import NamedTuple

from trekking_core.odometry import Pose, WheelOdometry, normalize_angle_rad


class Estimate(NamedTuple):
    pose: Pose
    speed_m_s: float
    yaw_rate_rad_s: float


class EncoderEstimate:
    def __init__(self, vehicle):
        self._integrator = WheelOdometry(vehicle, Pose(0.0, 0.0, 0.0))
        self._stamp_ns = None

    def update(self, left_ticks, right_ticks, sample_ns):
        if sample_ns <= 0 or (self._stamp_ns is not None and sample_ns <= self._stamp_ns):
            return None
        before = self._integrator.pose
        after = self._integrator.update(left_ticks, right_ticks)
        previous = self._stamp_ns
        self._stamp_ns = sample_ns
        if previous is None:
            return Estimate(after, 0.0, 0.0)
        dt = (sample_ns - previous) * 1e-9
        delta_yaw = normalize_angle_rad(after.yaw_rad - before.yaw_rad)
        heading = before.yaw_rad + delta_yaw / 2
        distance = (after.x_m - before.x_m) * cos(heading) + (after.y_m - before.y_m) * sin(heading)
        return Estimate(after, distance / dt, delta_yaw / dt)
