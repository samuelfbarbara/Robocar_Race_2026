"""Câmera Intel RealSense (cor BGR8 e profundidade Z16 alinhada à cor). Único módulo que importa `pyrealsense2`."""
from collections.abc import Callable

import numpy as np
from trekking_core.settings import CameraConfig

from trekking_perception.camera.source import CameraTimeoutError, CameraUnavailableError, Frame

MS_PER_S = 1000


class RealSenseCamera:
    """`CameraSource` sobre `pyrealsense2`. Não há troca silenciosa de câmera: sem o pacote, levanta erro."""

    def __init__(self, config: CameraConfig, clock: Callable[[], float]):
        try:
            import pyrealsense2 as rs
        except ImportError as exc:
            raise CameraUnavailableError(
                "pyrealsense2 não está instalado; instale-o na Raspberry Pi 5 e, na máquina de "
                "desenvolvimento, use FrameSequenceCamera") from exc
        self._rs = rs
        self._clock = clock
        self._timeout_ms = int(config.frame_timeout_s * MS_PER_S)
        self._pipeline = rs.pipeline()
        stream_config = rs.config()
        size_and_rate = (config.width_px, config.height_px)
        stream_config.enable_stream(rs.stream.color, *size_and_rate, rs.format.bgr8, config.fps)
        if config.enable_depth:
            stream_config.enable_stream(rs.stream.depth, *size_and_rate, rs.format.z16, config.fps)
        try:
            profile = self._pipeline.start(stream_config)
        except RuntimeError as exc:
            raise CameraUnavailableError(f"Não foi possível abrir a RealSense: {exc}") from exc
        self._depth_scale_m: float | None = None
        self._align = None
        if config.enable_depth:
            self._depth_scale_m = profile.get_device().first_depth_sensor().get_depth_scale()
            self._align = rs.align(rs.stream.color)
        self._closed = False

    def read(self) -> Frame:
        """Quadro mais recente, com profundidade em m. Levanta `CameraTimeoutError` se estourar `frame_timeout_s`."""
        if self._closed:
            raise CameraUnavailableError("Câmera fechada")
        try:
            frames = self._pipeline.wait_for_frames(self._timeout_ms)
        except RuntimeError as exc:
            raise CameraTimeoutError(f"Nenhum quadro em {self._timeout_ms} ms") from exc
        while newer := self._pipeline.poll_for_frames():
            frames = newer
        stamp_s = self._clock()
        depth_m = None
        if self._align is not None:
            frames = self._align.process(frames)
            depth_raw = np.asanyarray(frames.get_depth_frame().get_data())
            depth_m = depth_raw.astype(np.float32) * self._depth_scale_m
        bgr = np.asanyarray(frames.get_color_frame().get_data())
        return Frame(bgr, depth_m, stamp_s)

    def close(self) -> None:
        if not self._closed:
            self._pipeline.stop()
            self._closed = True
