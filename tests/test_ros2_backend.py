import math

import pytest
from trekking_core.backend import DriveCommand, LinkLostError, OdomSample
from trekking_core.protocol import StatusFlags
from trekking_transport.ros2 import OdomReading, Ros2Backend


class FakeTransport:
    def __init__(self):
        self.commands = []
        self.reading = None
        self.now = 0.0

    def publish_cmd(self, linear_m_s, angular_rad_s):
        self.commands.append((linear_m_s, angular_rad_s))

    def latest_odom(self):
        return self.reading

    def now_s(self):
        return self.now

    def close(self):
        self.commands.append("closed")

    def deliver(self, stamp_s, x_m=0.0, y_m=0.0, yaw_rad=0.0, received_s=None, received_real_s=0.0):
        self.now = stamp_s if received_s is None else received_s
        self.reading = OdomReading(OdomSample(x_m, y_m, yaw_rad, stamp_s), self.now if received_s is None
                                   else received_s, received_real_s)


@pytest.fixture
def transport():
    return FakeTransport()


@pytest.fixture
def backend(transport, bridge, vehicle):
    return Ros2Backend(transport, bridge, vehicle, lambda: 0.0, None)


def test_send_publishes_speed_and_yaw_rate_from_the_bicycle_model(backend, transport, vehicle):
    backend.send(DriveCommand(0.2, 0.3))
    linear, angular = transport.commands[0]
    assert linear == 0.2
    assert angular == pytest.approx(0.2 * math.tan(0.3) / vehicle.wheelbase_m)


def test_left_steer_is_positive_yaw_rate_and_right_steer_negative(backend, transport, vehicle):
    backend.send(DriveCommand(0.3, vehicle.max_steer_rad))
    backend.send(DriveCommand(0.3, -vehicle.max_steer_rad))
    assert transport.commands[0][1] > 0 > transport.commands[1][1]
    assert transport.commands[0][1] == pytest.approx(-transport.commands[1][1])


def test_zero_speed_publishes_zero_yaw_rate_even_with_steer(backend, transport):
    backend.send(DriveCommand(0.0, 0.4))
    assert transport.commands == [(0.0, 0.0)]


@pytest.mark.parametrize("command", [DriveCommand(1.01, 0.0), DriveCommand(0.5, 0.53), DriveCommand(math.nan, 0.0),
                                     DriveCommand(0.5, -math.inf), DriveCommand(0.5, math.nan)])
def test_send_rejects_commands_outside_the_vehicle_limits_without_publishing(backend, transport, command):
    with pytest.raises(ValueError):
        backend.send(command)
    assert transport.commands == []


def test_stop_publishes_zero(backend, transport):
    backend.send(DriveCommand(0.3, 0.1))
    backend.stop()
    assert transport.commands[-1] == (0.0, 0.0)


def test_close_publishes_zero_before_closing_the_transport(backend, transport):
    backend.close()
    assert transport.commands == [(0.0, 0.0), "closed"]


def test_command_period_follows_the_bridge_rate(backend, bridge):
    assert backend.command_period_s == pytest.approx(1 / bridge.command_rate_hz)


def test_status_carries_the_odom_sample_and_zero_ticks(backend, transport):
    transport.deliver(1.0, x_m=2.0, y_m=-1.0, yaw_rad=0.5)
    status = backend.read_status()
    assert status.odom == OdomSample(2.0, -1.0, 0.5, 1.0)
    assert (status.enc_left_ticks, status.enc_right_ticks, status.stamp_s) == (0, 0, 1.0)


def test_seq_advances_only_with_a_new_sample_stamp(backend, transport):
    transport.deliver(1.0)
    first = backend.read_status().seq
    assert backend.read_status().seq == first
    transport.deliver(1.001)
    assert backend.read_status().seq == (first + 1) % 256


def test_seq_wraps_modulo_256(backend, transport):
    for index in range(1, 258):
        transport.deliver(index * 0.001)
        status = backend.read_status()
    assert status.seq == 257 % 256


def test_motor_enabled_flag_follows_the_last_command(backend, transport):
    transport.deliver(1.0)
    assert backend.read_status().flags == StatusFlags(0)
    backend.send(DriveCommand(0.3, 0.0))
    assert backend.read_status().flags == StatusFlags.MOTOR_ENABLED
    backend.stop()
    assert backend.read_status().flags == StatusFlags(0)


def test_no_odom_raises_link_lost(backend):
    with pytest.raises(LinkLostError, match="nenhuma /odom"):
        backend.read_status()


def test_silence_beyond_the_link_timeout_raises_link_lost(backend, transport, bridge):
    transport.deliver(1.0)
    transport.now = 1.0 + bridge.link_timeout_s + 0.01
    with pytest.raises(LinkLostError, match="parado"):
        backend.read_status()


def test_silence_within_the_link_timeout_is_accepted(backend, transport, bridge):
    transport.deliver(1.0)
    transport.now = 1.0 + bridge.link_timeout_s
    assert backend.read_status().seq == 1


def test_frozen_stamp_redelivered_as_new_messages_raises_link_lost(backend, transport, bridge):
    transport.deliver(1.0)
    backend.read_status()
    now = 1.0
    with pytest.raises(LinkLostError, match="stamp congelado"):
        while now < 1.0 + bridge.link_timeout_s + 0.1:
            now += 0.02
            transport.reading = OdomReading(OdomSample(0.0, 0.0, 0.0, 1.0), now, 0.0)
            transport.now = now
            backend.read_status()
    assert now - 1.0 <= bridge.link_timeout_s + 0.02 + 1e-9


@pytest.mark.parametrize("pose", [(math.nan, 0.0, 0.0), (0.0, math.inf, 0.0), (0.0, 0.0, -math.inf)])
def test_non_finite_pose_raises_link_lost(backend, transport, pose):
    transport.deliver(1.0, *pose)
    with pytest.raises(LinkLostError, match="não finita"):
        backend.read_status()


def test_identical_poses_with_new_stamps_are_a_healthy_link(backend, transport, bridge):
    for index in range(1, 200):
        transport.deliver(index * 0.02, x_m=1.0, y_m=2.0, yaw_rad=0.3)
        assert backend.read_status().odom.x_m == 1.0
    assert index * 0.02 > 10 * bridge.link_timeout_s


def test_real_time_guard_raises_when_the_simulated_clock_is_frozen(transport, bridge, vehicle):
    real_now = [10.0]
    backend = Ros2Backend(transport, bridge, vehicle, lambda: real_now[0], 2.0)
    transport.deliver(1.0, received_real_s=10.0)
    real_now[0] = 12.0
    assert backend.read_status().seq == 1
    real_now[0] = 12.01
    with pytest.raises(LinkLostError, match="reais"):
        backend.read_status()


def _image(stamp_s):
    from trekking_transport.images import ImageSample
    return ImageSample(stamp_s, 1, 1, "rgb8", 3, b"abc")


def test_image_buffer_pairs_out_of_order_arrival():
    from trekking_transport.ros2 import ImageBuffer

    buffer = ImageBuffer()
    buffer.add_color(_image(1.0))
    assert not buffer.ready(0.0, True)
    buffer.add_color(_image(1.1))
    buffer.add_depth(_image(1.0))
    assert buffer.ready(0.0, True)
    color, depth = buffer.latest(True)
    assert (color.stamp_s, depth.stamp_s) == (1.0, 1.0)
    assert not buffer.ready(1.0, True)
    buffer.add_depth(_image(1.1))
    assert buffer.ready(1.0, True)
    color, depth = buffer.latest(True)
    assert (color.stamp_s, depth.stamp_s) == (1.1, 1.1)


def test_image_buffer_without_common_stamp_has_no_pair():
    from trekking_transport.ros2 import ImageBuffer

    buffer = ImageBuffer()
    buffer.add_color(_image(1.0))
    buffer.add_depth(_image(1.05))
    assert not buffer.ready(0.0, True)
    color, depth = buffer.latest(True)
    assert (color.stamp_s, depth.stamp_s) == (1.0, 1.05)
    assert buffer.ready(0.0, False)


def test_image_buffer_color_only_returns_the_newest_color():
    from trekking_transport.ros2 import ImageBuffer

    buffer = ImageBuffer()
    buffer.add_color(_image(1.0))
    buffer.add_depth(_image(1.0))
    buffer.add_color(_image(1.1))
    color, depth = buffer.latest(False)
    assert color.stamp_s == 1.1 and depth is None
    assert not buffer.ready(1.1, False)


def test_image_buffer_drops_old_samples():
    from trekking_transport.ros2 import ImageBuffer

    buffer = ImageBuffer(size=2)
    for stamp in (1.0, 2.0, 3.0):
        buffer.add_color(_image(stamp))
    buffer.add_depth(_image(1.0))
    assert not buffer.ready(0.0, True)


# --- TransportState: prontidão e ordem /clock x /odom (L-023, sem ROS) ---

def _sample(stamp_s, x_m=0.0):
    return OdomSample(x_m, 0.0, 0.0, stamp_s)


def _image(stamp_s):
    from trekking_transport.images import ImageSample
    return ImageSample(stamp_s, 2, 2, "rgb8", 6, bytes(12))


def test_odom_before_the_first_clock_is_dropped_in_sim():
    from trekking_transport.ros2 import TransportState
    state = TransportState(True)
    state.on_odom(_sample(6.0))
    assert state.latest_odom() is None


def test_odom_after_the_clock_is_stamped_with_the_clock_time():
    from trekking_transport.ros2 import TransportState
    state = TransportState(True)
    state.on_odom(_sample(6.0))
    state.on_clock(6.4)
    state.on_odom(_sample(6.4))
    assert state.latest_odom().received_s == 6.4


def test_sim_is_not_ready_with_only_the_stale_odom_that_preceded_the_clock():
    """O caso do link_lost na largada: 12 /odom antes do 1º /clock, que pula de 0 para 6,4 s."""
    from trekking_transport.ros2 import TransportState
    state = TransportState(True)
    for index in range(12):
        state.on_odom(_sample(5.0 + index * 0.02))
    state.on_color(_image(6.4))
    state.on_clock(6.4)
    assert not state.ready()
    assert state.wait_ready(0.01) is False


def test_sim_is_ready_after_enough_odom_following_clock_and_color():
    from trekking_transport.ros2 import READY_ODOM_COUNT, TransportState
    state = TransportState(True)
    state.on_clock(6.4)
    state.on_color(_image(6.4))
    for index in range(READY_ODOM_COUNT - 1):
        state.on_odom(_sample(6.4 + index * 0.02))
    assert not state.ready()
    state.on_odom(_sample(6.5))
    assert state.ready()
    assert state.wait_ready(0.01) is True
    reading = state.latest_odom()
    assert state.now_s() - reading.received_s < 0.25


def test_sim_needs_the_color_image_even_with_clock_and_odom():
    from trekking_transport.ros2 import READY_ODOM_COUNT, TransportState
    state = TransportState(True)
    state.on_clock(1.0)
    for index in range(READY_ODOM_COUNT):
        state.on_odom(_sample(1.0 + index * 0.02))
    assert not state.ready()
    state.on_color(_image(1.0))
    assert state.ready()


def test_real_car_needs_only_the_odom_count_and_uses_the_real_clock():
    from trekking_transport.ros2 import READY_ODOM_COUNT, TransportState
    now = [100.0]
    state = TransportState(False, lambda: now[0])
    for index in range(READY_ODOM_COUNT):
        assert not state.ready()
        state.on_odom(_sample(index * 0.02))
    assert state.ready()
    assert state.latest_odom().received_s == 100.0
    now[0] = 101.5
    assert state.now_s() == 101.5


def test_wait_ready_unblocks_from_another_thread():
    import threading

    from trekking_transport.ros2 import READY_ODOM_COUNT, TransportState
    state = TransportState(True)

    def feed():
        state.on_clock(2.0)
        state.on_color(_image(2.0))
        for index in range(READY_ODOM_COUNT):
            state.on_odom(_sample(2.0 + index * 0.02))

    thread = threading.Thread(target=feed)
    thread.start()
    assert state.wait_ready(5.0) is True
    thread.join()


def test_backend_reads_fresh_status_right_after_wait_ready_in_the_failing_order(bridge, vehicle):
    """Reprodução do L-023 com o `Ros2Backend` real sobre o `TransportState`: ordem odom, odom, clock pulando."""
    from trekking_transport.ros2 import READY_ODOM_COUNT, TransportState

    class StateTransport:
        def __init__(self, state):
            self.state = state

        def publish_cmd(self, linear_m_s, angular_rad_s):
            pass

        def latest_odom(self):
            return self.state.latest_odom()

        def now_s(self):
            return self.state.now_s()

        def close(self):
            pass

    state = TransportState(True)
    for index in range(5):
        state.on_odom(_sample(6.0 + index * 0.02))
    state.on_color(_image(6.4))
    state.on_clock(6.4)
    assert not state.ready()
    for index in range(READY_ODOM_COUNT):
        state.on_clock(6.4 + (index + 1) * 0.02)
        state.on_odom(_sample(6.4 + (index + 1) * 0.02))
    assert state.ready()
    backend = Ros2Backend(StateTransport(state), bridge, vehicle, lambda: 0.0, None)
    assert backend.read_status().odom is not None
