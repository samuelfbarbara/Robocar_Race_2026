"""Contrato de câmera RGB-D, quadro tipado e fonte sintética para testes."""
import math
from collections.abc import Sequence
from dataclasses import dataclass
from typing import Protocol

import numpy as np

from trekking_perception.image_input import require_bgr

BoxPx = tuple[float, float, float, float]


class CameraUnavailableError(RuntimeError):
    """A câmera não pôde ser aberta, não está instalada ou já foi fechada."""


class CameraTimeoutError(RuntimeError):
    """A câmera não entregou um quadro dentro do prazo."""


@dataclass(frozen=True)
class Frame:
    """Quadro BGR `uint8` (altura × largura × 3), profundidade opcional em m (altura × largura) e instante.

    `depth_m` vale 0 ou não finito onde não há medida. `stamp_s` é do relógio injetado na fonte.
    """
    bgr: np.ndarray
    depth_m: np.ndarray | None
    stamp_s: float

    def __post_init__(self):
        require_bgr(self.bgr)
        if self.depth_m is not None and self.depth_m.shape != self.bgr.shape[:2]:
            raise ValueError(f"depth_m {self.depth_m.shape} deve ter a forma da imagem {self.bgr.shape[:2]}")
        if not math.isfinite(self.stamp_s):
            raise ValueError("stamp_s deve ser finito")


class CameraSource(Protocol):
    def read(self) -> Frame:
        """Próximo quadro. Levanta `CameraTimeoutError` se não chegar a tempo."""

    def close(self) -> None:
        """Libera a câmera. Depois disso `read` levanta `CameraUnavailableError`."""


class FrameSequenceCamera:
    """`CameraSource` que reproduz quadros prontos, para testes offline."""

    def __init__(self, frames: Sequence[Frame]):
        self._frames = iter(tuple(frames))
        self._closed = False

    def read(self) -> Frame:
        """Próximo quadro; sequência esgotada equivale a um quadro que não chega (`CameraTimeoutError`)."""
        if self._closed:
            raise CameraUnavailableError("Câmera fechada")
        try:
            return next(self._frames)
        except StopIteration as exc:
            raise CameraTimeoutError("Sequência de quadros esgotada") from exc

    def close(self) -> None:
        self._closed = True


def median_depth_m(frame: Frame, box: BoxPx, center_fraction: float, min_valid_pixels: int) -> float | None:
    """Mediana da profundidade (m) no miolo da caixa `(x0, y0, x1, y1)` em px.

    Amostra só o retângulo central com largura e altura multiplicadas por `center_fraction`,
    descarta pixels não positivos ou não finitos e devolve `None` sem profundidade no quadro ou
    com menos de `min_valid_pixels` pixels válidos.
    """
    if frame.depth_m is None:
        return None
    x0, y0, x1, y1 = box
    center_x, center_y = (x0 + x1) / 2, (y0 + y1) / 2
    half_width, half_height = (x1 - x0) * center_fraction / 2, (y1 - y0) * center_fraction / 2
    height, width = frame.depth_m.shape
    left, right = max(0, math.floor(center_x - half_width)), min(width, math.ceil(center_x + half_width))
    top, bottom = max(0, math.floor(center_y - half_height)), min(height, math.ceil(center_y + half_height))
    core = frame.depth_m[top:bottom, left:right]
    valid = core[np.isfinite(core) & (core > 0)]
    if valid.size < min_valid_pixels:
        return None
    return float(np.median(valid))
