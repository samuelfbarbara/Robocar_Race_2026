from dataclasses import replace

import numpy as np
import pytest
from trekking_perception.camera.gazebo import GazeboCamera
from trekking_perception.camera.source import CameraTimeoutError, CameraUnavailableError
from trekking_transport.images import ImageSample

WIDTH, HEIGHT = 4, 3


class FakeTransport:
    def __init__(self):
        self.color = None
        self.depth = None
        self.ready = True
        self.waits = []

    def latest_images(self, require_depth=True):
        return self.color, self.depth

    def wait_for_images(self, after_stamp_s, real_timeout_s, require_depth):
        self.waits.append((after_stamp_s, real_timeout_s, require_depth))
        return self.ready


def rgb_sample(stamp_s, pixels, padding=0):
    rows = [row.tobytes() + bytes(padding) for row in pixels]
    return ImageSample(stamp_s, WIDTH, HEIGHT, "rgb8", WIDTH * 3 + padding, b"".join(rows))


def depth_sample(stamp_s, values, encoding="32FC1"):
    dtype = np.float32 if encoding == "32FC1" else np.uint16
    data = np.asarray(values, dtype=dtype)
    return ImageSample(stamp_s, WIDTH, HEIGHT, encoding, WIDTH * data.itemsize, data.tobytes())


@pytest.fixture
def transport():
    return FakeTransport()


@pytest.fixture
def camera(transport, camera_config):
    return GazeboCamera(transport, camera_config)


def test_rgb8_becomes_bgr_and_32fc1_stays_in_meters(camera, transport):
    rgb = np.arange(HEIGHT * WIDTH * 3, dtype=np.uint8).reshape(HEIGHT, WIDTH, 3)
    meters = np.linspace(0.5, 3.0, HEIGHT * WIDTH, dtype=np.float32).reshape(HEIGHT, WIDTH)
    transport.color, transport.depth = rgb_sample(1.0, rgb), depth_sample(1.0, meters)
    frame = camera.read()
    assert frame.bgr.flags.c_contiguous
    assert np.array_equal(frame.bgr, rgb[..., ::-1])
    assert np.array_equal(frame.depth_m, meters)
    assert frame.stamp_s == 1.0


def test_row_padding_in_step_is_discarded(camera, transport):
    rgb = np.arange(HEIGHT * WIDTH * 3, dtype=np.uint8).reshape(HEIGHT, WIDTH, 3)
    transport.color = rgb_sample(1.0, rgb, padding=5)
    transport.depth = depth_sample(1.0, np.ones((HEIGHT, WIDTH)))
    assert np.array_equal(camera.read().bgr, rgb[..., ::-1])


def test_16uc1_millimeters_become_meters(camera, transport):
    transport.color = rgb_sample(1.0, np.zeros((HEIGHT, WIDTH, 3), np.uint8))
    transport.depth = depth_sample(1.0, np.full((HEIGHT, WIDTH), 1500), encoding="16UC1")
    assert camera.read().depth_m == pytest.approx(np.full((HEIGHT, WIDTH), 1.5))


def test_color_and_depth_with_different_stamps_time_out(camera, transport):
    transport.color = rgb_sample(2.0, np.zeros((HEIGHT, WIDTH, 3), np.uint8))
    transport.depth = depth_sample(1.9, np.ones((HEIGHT, WIDTH)))
    with pytest.raises(CameraTimeoutError, match="stamp"):
        camera.read()


def test_no_new_frame_in_time_raises_timeout_with_the_configured_wait(camera, transport, camera_config):
    transport.ready = False
    with pytest.raises(CameraTimeoutError):
        camera.read()
    assert transport.waits == [(float("-inf"), camera_config.frame_timeout_s, camera_config.enable_depth)]


def test_next_read_waits_for_a_frame_newer_than_the_last(camera, transport):
    transport.color = rgb_sample(1.0, np.zeros((HEIGHT, WIDTH, 3), np.uint8))
    transport.depth = depth_sample(1.0, np.ones((HEIGHT, WIDTH)))
    camera.read()
    with pytest.raises(CameraTimeoutError):
        camera.read()
    assert transport.waits[1][0] == 1.0


def test_unknown_encodings_raise_value_error(camera, transport):
    transport.color = ImageSample(1.0, WIDTH, HEIGHT, "mono8", WIDTH, bytes(WIDTH * HEIGHT))
    transport.depth = depth_sample(1.0, np.ones((HEIGHT, WIDTH)))
    with pytest.raises(ValueError, match="mono8"):
        camera.read()
    transport.color = rgb_sample(1.0, np.zeros((HEIGHT, WIDTH, 3), np.uint8))
    transport.depth = ImageSample(1.0, WIDTH, HEIGHT, "8UC1", WIDTH, bytes(WIDTH * HEIGHT))
    with pytest.raises(ValueError, match="8UC1"):
        camera.read()


def test_truncated_image_data_raises_value_error(camera, transport):
    transport.color = ImageSample(1.0, WIDTH, HEIGHT, "rgb8", WIDTH * 3, bytes(5))
    transport.depth = depth_sample(1.0, np.ones((HEIGHT, WIDTH)))
    with pytest.raises(ValueError, match="inconsistente"):
        camera.read()


def test_read_after_close_raises_unavailable(camera):
    camera.close()
    with pytest.raises(CameraUnavailableError):
        camera.read()


def test_without_depth_the_frame_has_no_depth_and_the_wait_does_not_require_it(transport, camera_config):
    camera = GazeboCamera(transport, replace(camera_config, enable_depth=False))
    transport.color = rgb_sample(1.0, np.zeros((HEIGHT, WIDTH, 3), np.uint8))
    assert camera.read().depth_m is None
    assert transport.waits[0][2] is False
