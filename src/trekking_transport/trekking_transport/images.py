"""Fronteira de imagens e relógio simulado do Gazebo Sim, usada pela `GazeboCamera` e pelo sequenciador do semáforo.

A implementação é o `RclpyTransport` de `bridge/ros2.py` com `sim` definido; o comando e a pose seguem o contrato
ROS 2 do `Ros2Backend`.
"""
from dataclasses import dataclass
from typing import Protocol


@dataclass(frozen=True)
class ImageSample:
    """Imagem crua de `sensor_msgs/Image`: `step` é o número de bytes por linha."""
    stamp_s: float
    width: int
    height: int
    encoding: str
    step: int
    data: bytes


class GazeboTransport(Protocol):
    """Os tempos `_s` são simulados (`/clock`) e os `real_` são do relógio do sistema."""

    def latest_images(self, require_depth: bool = True) -> tuple[ImageSample | None, ImageSample | None]:
        """`(cor, profundidade)` do mesmo `stamp_s` mais novo (com `require_depth`, só pares completos; sem par, os
        mais recentes de cada tópico)."""

    def wait_for_images(self, after_stamp_s: float, real_timeout_s: float, require_depth: bool) -> bool:
        """Espera uma imagem de cor com `stamp_s > after_stamp_s` (e a profundidade do mesmo `stamp_s`, se pedida)."""

    def now_s(self) -> float: ...

    def wait_until(self, deadline_s: float, real_timeout_s: float) -> bool:
        """Espera o tempo simulado chegar a `deadline_s`, em no máximo `real_timeout_s` reais. `False` se estourar."""
