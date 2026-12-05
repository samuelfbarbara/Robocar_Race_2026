import pytest
from trekking_core.backend import LinkLostError, OdomSample
from trekking_transport.ros2 import OdomReading, Ros2Backend


class FakeTransport:
    def __init__(self):
        self.reading = None
        self.now = 0.0

    def publish_cmd(self, linear_m_s, angular_rad_s):
        pass

    def latest_odom(self):
        return self.reading

    def now_s(self):
        return self.now

    def close(self):
        pass

    def deliver(self, stamp_s, real_s=0.0):
        self.reading = OdomReading(OdomSample(0.0, 0.0, 0.0, stamp_s), stamp_s, real_s)
        self.now = stamp_s


class RealClock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now


@pytest.fixture
def transport():
    return FakeTransport()


@pytest.fixture
def real_clock():
    return RealClock()


@pytest.fixture
def backend(transport, gazebo_config, bridge, vehicle, real_clock):
    return Ros2Backend(transport, bridge, vehicle, real_clock, gazebo_config.link_timeout_real_s)


def test_simulated_time_without_new_samples_raises_link_lost(backend, transport, bridge):
    transport.deliver(1.0)
    transport.now = 1.0 + bridge.link_timeout_s + 0.01
    with pytest.raises(LinkLostError, match="parado"):
        backend.read_status()


def test_real_time_without_new_samples_raises_link_lost_while_the_clock_is_frozen(backend, transport, real_clock,
                                                                                  gazebo_config):
    transport.deliver(1.0, real_s=10.0)
    real_clock.now = 10.0 + gazebo_config.link_timeout_real_s + 0.01
    with pytest.raises(LinkLostError, match="reais"):
        backend.read_status()


def test_sample_within_both_limits_is_accepted(backend, transport, real_clock, bridge, gazebo_config):
    transport.deliver(1.0, real_s=10.0)
    transport.now = 1.0 + bridge.link_timeout_s
    real_clock.now = 10.0 + gazebo_config.link_timeout_real_s
    assert backend.read_status().seq == 1
