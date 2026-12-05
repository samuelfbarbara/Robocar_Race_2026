import builtins
import dataclasses
import sys
from types import SimpleNamespace

import numpy as np
import pytest
from trekking_perception.camera.realsense import RealSenseCamera
from trekking_perception.camera.source import (
    CameraTimeoutError,
    CameraUnavailableError,
    Frame,
    FrameSequenceCamera,
    median_depth_m,
)

FRAME_SIZE_HW = (60, 80)
CENTER_FRACTION = 0.5
MIN_VALID_PIXELS = 20
BOX = (20.0, 10.0, 60.0, 50.0)
NEAR_DEPTH_M = 1.5
FAR_DEPTH_M = 4.0


def blank_frame(depth=None, stamp_s=0.0):
    return Frame(np.zeros((*FRAME_SIZE_HW, 3), dtype=np.uint8), depth, stamp_s)


def depth_with_near_core():
    depth = np.full(FRAME_SIZE_HW, FAR_DEPTH_M, dtype=np.float32)
    depth[20:40, 30:50] = NEAR_DEPTH_M
    return depth


def test_realsense_without_package_raises_actionable_error(monkeypatch, camera_config):
    monkeypatch.delitem(sys.modules, "pyrealsense2", raising=False)
    real_import = builtins.__import__

    def blocked_import(name, *args, **kwargs):
        if name == "pyrealsense2":
            raise ImportError("blocked")
        return real_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", blocked_import)
    with pytest.raises(CameraUnavailableError, match="FrameSequenceCamera"):
        RealSenseCamera(camera_config, clock=lambda: 0.0)


def test_sequence_camera_replays_frames_then_times_out():
    first, second = blank_frame(stamp_s=1.0), blank_frame(stamp_s=2.0)
    camera = FrameSequenceCamera([first, second])
    assert camera.read() is first
    assert camera.read() is second
    with pytest.raises(CameraTimeoutError):
        camera.read()


def test_sequence_camera_read_after_close_is_unavailable():
    camera = FrameSequenceCamera([blank_frame()])
    camera.close()
    with pytest.raises(CameraUnavailableError):
        camera.read()


def test_frame_rejects_depth_with_wrong_shape_and_bad_image():
    with pytest.raises(ValueError, match="depth_m"):
        blank_frame(depth=np.zeros((5, 5), dtype=np.float32))
    with pytest.raises(ValueError):
        Frame(np.zeros((4, 4), dtype=np.uint8), None, 0.0)


def test_median_depth_is_none_without_depth():
    assert median_depth_m(blank_frame(), BOX, CENTER_FRACTION, MIN_VALID_PIXELS) is None


def test_median_depth_ignores_far_background_at_box_borders():
    frame = blank_frame(depth_with_near_core())
    assert median_depth_m(frame, BOX, CENTER_FRACTION, MIN_VALID_PIXELS) == pytest.approx(NEAR_DEPTH_M)


def test_median_depth_ignores_nan_zero_and_infinite_pixels():
    depth = depth_with_near_core()
    depth[25:28, 35:45] = np.nan
    depth[30:33, 35:45] = 0.0
    depth[35:37, 35:45] = np.inf
    frame = blank_frame(depth)
    assert median_depth_m(frame, BOX, CENTER_FRACTION, MIN_VALID_PIXELS) == pytest.approx(NEAR_DEPTH_M)


def test_median_depth_is_none_with_too_few_valid_pixels():
    depth = np.zeros(FRAME_SIZE_HW, dtype=np.float32)
    depth[25:29, 35:39] = NEAR_DEPTH_M
    assert median_depth_m(blank_frame(depth), BOX, CENTER_FRACTION, MIN_VALID_PIXELS) is None


def test_median_depth_clips_box_to_image():
    frame = blank_frame(np.full(FRAME_SIZE_HW, NEAR_DEPTH_M, dtype=np.float32))
    assert median_depth_m(frame, (-50.0, -50.0, 200.0, 200.0), 1.0, MIN_VALID_PIXELS) == pytest.approx(NEAR_DEPTH_M)


class FakeFrameSet:
    def __init__(self, label):
        self.label = label

    def get_color_frame(self):
        return SimpleNamespace(get_data=lambda: np.full((*FRAME_SIZE_HW, 3), self.label, dtype=np.uint8))


class FakePipeline:
    def __init__(self, waited, polled):
        self.waited = waited
        self.polled = list(polled)
        self.stopped = False

    def start(self, stream_config):
        return SimpleNamespace()

    def wait_for_frames(self, timeout_ms):
        return self.waited

    def poll_for_frames(self):
        return self.polled.pop(0) if self.polled else None

    def stop(self):
        self.stopped = True


def install_fake_realsense(monkeypatch, pipeline):
    fake = SimpleNamespace(
        pipeline=lambda: pipeline,
        config=lambda: SimpleNamespace(enable_stream=lambda *args: None),
        stream=SimpleNamespace(color="color", depth="depth"),
        format=SimpleNamespace(bgr8="bgr8", z16="z16"),
    )
    monkeypatch.setitem(sys.modules, "pyrealsense2", fake)


def test_realsense_read_returns_the_most_recent_frame_after_draining_the_queue(monkeypatch, camera_config):
    pipeline = FakePipeline(FakeFrameSet(1), [FakeFrameSet(2), FakeFrameSet(3)])
    install_fake_realsense(monkeypatch, pipeline)
    camera = RealSenseCamera(dataclasses.replace(camera_config, enable_depth=False), clock=lambda: 7.0)
    frame = camera.read()
    assert frame.bgr[0, 0, 0] == 3 and frame.stamp_s == 7.0
    assert pipeline.polled == []


def test_realsense_read_without_queued_frames_returns_the_waited_one(monkeypatch, camera_config):
    install_fake_realsense(monkeypatch, FakePipeline(FakeFrameSet(1), []))
    camera = RealSenseCamera(dataclasses.replace(camera_config, enable_depth=False), clock=lambda: 0.0)
    assert camera.read().bgr[0, 0, 0] == 1
