"""Conversão de Twist no eixo traseiro para esterço e referências de roda em SI."""
import math
from typing import NamedTuple

from trekking_core.kinematics import rear_wheel_speeds_rad_s
from trekking_core.settings import VehicleConfig

MIN_LINEAR_M_S = 1e-6


class Setpoint(NamedTuple):
    speed_m_s: float
    steer_rad: float
    left_rad_s: float
    right_rad_s: float


ZERO = Setpoint(0.0, 0.0, 0.0, 0.0)


def translate(speed_m_s: float, yaw_rate_rad_s: float, vehicle: VehicleConfig) -> Setpoint:
    if not math.isfinite(speed_m_s) or not math.isfinite(yaw_rate_rad_s):
        raise ValueError("Twist deve ser finito")
    if abs(speed_m_s) < MIN_LINEAR_M_S:
        return ZERO
    steer = math.atan(vehicle.wheelbase_m * (yaw_rate_rad_s / speed_m_s))
    return setpoint_from_steering(speed_m_s, steer, vehicle)


def setpoint_from_steering(speed_m_s: float, steer_rad: float, vehicle: VehicleConfig) -> Setpoint:
    """Limita as referências preservando a curvatura quando a roda externa atinge o limite."""
    steer = max(-vehicle.max_steer_rad, min(vehicle.max_steer_rad, steer_rad))
    speed = math.copysign(min(abs(speed_m_s), vehicle.max_speed_m_s), speed_m_s)
    left, right = rear_wheel_speeds_rad_s(speed, steer, vehicle)
    peak = max(abs(left), abs(right))
    if peak > vehicle.max_wheel_rad_s:
        speed *= vehicle.max_wheel_rad_s / peak
        left, right = rear_wheel_speeds_rad_s(speed, steer, vehicle)
    return Setpoint(speed, steer, left, right)
