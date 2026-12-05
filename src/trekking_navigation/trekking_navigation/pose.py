"""Fonte de pose da missão: ticks de encoder (`WheelOdometry`) ou `/odom` ancorado na largada (`OdomPose`)."""
import math
from typing import Protocol

from trekking_core.backend import OdomSample, RobotStatus
from trekking_core.odometry import Pose, normalize_angle_rad


class PoseProvider(Protocol):
    @property
    def pose(self) -> Pose: ...

    def reset(self, pose: Pose) -> None: ...

    def update_from_status(self, status: RobotStatus) -> Pose: ...


class OdomPose:
    """Pose da arena a partir do `/odom`, ancorada por uma transformação SE(2) completa.

    A primeira leitura depois de `reset(pose)` fixa a âncora: o `/odom` daquele instante passa a valer `pose`.
    As seguintes giram o deslocamento do `/odom` por `Δψ = yaw_arena − yaw_odom` e somam à `pose` de largada.
    Não deriva nem filtra: o ponto de referência (centro do eixo traseiro) é do publicador.
    """

    def __init__(self, initial_pose: Pose):
        self._pose = initial_pose
        self._anchor: tuple[Pose, OdomSample] | None = None

    @property
    def pose(self) -> Pose:
        return self._pose

    def reset(self, pose: Pose) -> None:
        self._pose = pose
        self._anchor = None

    def update_from_status(self, status: RobotStatus) -> Pose:
        odom = status.odom
        if odom is None:
            raise ValueError("RobotStatus sem odom: OdomPose exige um backend que publique /odom")
        if self._anchor is None:
            self._anchor = (self._pose, odom)
            return self._pose
        arena0, odom0 = self._anchor
        rotation_rad = arena0.yaw_rad - odom0.yaw_rad
        dx_m = odom.x_m - odom0.x_m
        dy_m = odom.y_m - odom0.y_m
        cos_r, sin_r = math.cos(rotation_rad), math.sin(rotation_rad)
        self._pose = Pose(
            arena0.x_m + cos_r * dx_m - sin_r * dy_m,
            arena0.y_m + sin_r * dx_m + cos_r * dy_m,
            normalize_angle_rad(arena0.yaw_rad + odom.yaw_rad - odom0.yaw_rad),
        )
        return self._pose
