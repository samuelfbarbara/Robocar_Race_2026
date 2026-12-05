"""Cinemática Ackermann entre `(v, δ)` e as rodas traseiras. Fonte única da convenção de sinais.

Convenção (REP-103), válida em todo o projeto:

- `+x` aponta para a frente do carro, `+y` para a esquerda e `+yaw_rad` é anti-horário.
  Na arena, x aponta para leste e y para norte (`PROJECT.md` 6.3).
- `steer_rad > 0` vira à esquerda. Nessa curva a roda direita gira mais rápido que a esquerda.
- Os encoders ficam nas rodas traseiras, então toda conta usa `track_width_rear_m`:
  `ω_L = v/r·(1 − track·tan δ/(2L))`, `ω_R = v/r·(1 + track·tan δ/(2L))` e
  `yaw_rate = r·(ω_R − ω_L)/track`.
"""
import math
from typing import NamedTuple

from trekking_core.settings import VehicleConfig


class WheelSpeeds(NamedTuple):
    left_rad_s: float
    right_rad_s: float


class BodyMotion(NamedTuple):
    speed_m_s: float
    yaw_rate_rad_s: float


def rear_wheel_speeds_rad_s(speed_m_s: float, steer_rad: float, vehicle: VehicleConfig) -> WheelSpeeds:
    """Velocidades angulares das rodas traseiras para `speed_m_s` no eixo traseiro e esterço `steer_rad`."""
    track_ratio = vehicle.track_width_rear_m * math.tan(steer_rad) / (2 * vehicle.wheelbase_m)
    base_rad_s = speed_m_s / vehicle.wheel_radius_m
    return WheelSpeeds(base_rad_s * (1 - track_ratio), base_rad_s * (1 + track_ratio))


def body_motion_from_rear_wheels(left_rad_s: float, right_rad_s: float, vehicle: VehicleConfig) -> BodyMotion:
    """Velocidade linear (m/s) e taxa de yaw (rad/s) a partir das rodas traseiras."""
    speed_m_s = vehicle.wheel_radius_m * (left_rad_s + right_rad_s) / 2
    yaw_rate_rad_s = vehicle.wheel_radius_m * (right_rad_s - left_rad_s) / vehicle.track_width_rear_m
    return BodyMotion(speed_m_s, yaw_rate_rad_s)
