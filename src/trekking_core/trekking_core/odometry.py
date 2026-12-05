"""Odometria por encoders das rodas traseiras. Convenção de sinais em `trekking_core.kinematics`."""
import math
from dataclasses import dataclass
from typing import Protocol

from trekking_core.protocol import wrap_int32
from trekking_core.settings import VehicleConfig


@dataclass(frozen=True)
class Pose:
    """Pose do carro no frame da arena: posição em m e yaw em rad anti-horário, em [-π, π]."""
    x_m: float
    y_m: float
    yaw_rad: float


def normalize_angle_rad(angle_rad: float) -> float:
    """Reduz um ângulo ao intervalo [-π, π]."""
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def wrapped_tick_delta(new_ticks: int, old_ticks: int) -> int:
    """Diferença `new - old` de contadores `int32` que dão a volta em ±2³¹."""
    return wrap_int32(new_ticks - old_ticks)


class TickStatus(Protocol):
    enc_left_ticks: int
    enc_right_ticks: int


class WheelOdometry:
    """Integra ticks acumulados `int32` dos encoders em uma `Pose`, no ponto médio de cada passo.

    O rumo usa a bitola efetiva `odom_track_width_m` (calibração D36), não a geométrica.
    A primeira chamada de `update` (e a primeira depois de `reset`) só registra os contadores,
    sem mover a pose.
    """

    def __init__(self, vehicle: VehicleConfig, initial_pose: Pose):
        self._vehicle = vehicle
        self._rad_per_tick = 2 * math.pi / vehicle.encoder_ticks_per_rev
        self._pose = initial_pose
        self._last_ticks: tuple[int, int] | None = None

    @property
    def pose(self) -> Pose:
        return self._pose

    def reset(self, pose: Pose) -> None:
        self._pose = pose
        self._last_ticks = None

    def update(self, enc_left_ticks: int, enc_right_ticks: int) -> Pose:
        last_ticks = self._last_ticks
        self._last_ticks = (enc_left_ticks, enc_right_ticks)
        if last_ticks is None:
            return self._pose
        left_rad = wrapped_tick_delta(enc_left_ticks, last_ticks[0]) * self._rad_per_tick
        right_rad = wrapped_tick_delta(enc_right_ticks, last_ticks[1]) * self._rad_per_tick
        radius_m = self._vehicle.wheel_radius_m
        distance_m = radius_m * (left_rad + right_rad) / 2
        yaw_change_rad = radius_m * (right_rad - left_rad) / self._vehicle.odom_track_width_m
        mid_yaw_rad = self._pose.yaw_rad + yaw_change_rad / 2
        self._pose = Pose(
            self._pose.x_m + distance_m * math.cos(mid_yaw_rad),
            self._pose.y_m + distance_m * math.sin(mid_yaw_rad),
            normalize_angle_rad(self._pose.yaw_rad + yaw_change_rad),
        )
        return self._pose

    def update_from_status(self, status: TickStatus) -> Pose:
        return self.update(status.enc_left_ticks, status.enc_right_ticks)
