"""Câmera RGB-D do Gazebo: converte as imagens ROS 2 do transporte em `Frame`, só com numpy (sem `cv_bridge`)."""
import numpy as np
from trekking_core.settings import CameraConfig
from trekking_transport.images import GazeboTransport, ImageSample

from trekking_perception.camera.source import CameraTimeoutError, CameraUnavailableError, Frame

MM_TO_M = 0.001
BYTES_PER_PIXEL_RGB = 3


class GazeboCamera:
    """`CameraSource` sobre um `GazeboTransport`. O `stamp_s` do quadro é o tempo simulado da imagem de cor."""

    def __init__(self, transport: GazeboTransport, camera: CameraConfig):
        self._transport = transport
        self._camera = camera
        self._last_stamp_s = float("-inf")
        self._closed = False

    def read(self) -> Frame:
        """Próximo quadro. Levanta `CameraUnavailableError` fechada, `CameraTimeoutError` sem par cor/profundidade
        a tempo (`frame_timeout_s`, em tempo real) e `ValueError` com encoding desconhecido.
        """
        if self._closed:
            raise CameraUnavailableError("Câmera fechada")
        enable_depth = self._camera.enable_depth
        if not self._transport.wait_for_images(self._last_stamp_s, self._camera.frame_timeout_s, enable_depth):
            raise CameraTimeoutError(f"Nenhum quadro do Gazebo em {self._camera.frame_timeout_s} s")
        color, depth = self._transport.latest_images(enable_depth)
        if color is None or color.stamp_s <= self._last_stamp_s:
            raise CameraTimeoutError("Nenhum quadro novo de cor")
        if enable_depth and (depth is None or depth.stamp_s != color.stamp_s):
            raise CameraTimeoutError("Cor e profundidade sem o mesmo stamp")
        frame = Frame(_to_bgr(color), _to_meters(depth) if enable_depth else None, color.stamp_s)
        self._last_stamp_s = color.stamp_s
        return frame

    def close(self) -> None:
        self._closed = True


def _rows(sample: ImageSample, dtype: type[np.generic], channels: int) -> np.ndarray:
    itemsize = np.dtype(dtype).itemsize
    row_bytes = sample.width * channels * itemsize
    if sample.step < row_bytes or len(sample.data) < sample.step * sample.height:
        raise ValueError(f"imagem {sample.encoding} {sample.width}x{sample.height} com step={sample.step} "
                         f"e {len(sample.data)} bytes é inconsistente")
    raw = np.frombuffer(sample.data, dtype=np.uint8, count=sample.step * sample.height).reshape(sample.height, -1)
    packed = np.ascontiguousarray(raw[:, :row_bytes])
    return packed.view(dtype).reshape(sample.height, sample.width, channels)


def _to_bgr(sample: ImageSample) -> np.ndarray:
    if sample.encoding == "rgb8":
        return np.ascontiguousarray(_rows(sample, np.uint8, BYTES_PER_PIXEL_RGB)[..., ::-1])
    if sample.encoding == "bgr8":
        return _rows(sample, np.uint8, BYTES_PER_PIXEL_RGB)
    raise ValueError(f"encoding de cor desconhecido: {sample.encoding!r}")


def _to_meters(sample: ImageSample) -> np.ndarray:
    if sample.encoding == "32FC1":
        return _rows(sample, np.float32, 1)[..., 0]
    if sample.encoding == "16UC1":
        return _rows(sample, np.uint16, 1)[..., 0].astype(np.float32) * MM_TO_M
    raise ValueError(f"encoding de profundidade desconhecido: {sample.encoding!r}")
