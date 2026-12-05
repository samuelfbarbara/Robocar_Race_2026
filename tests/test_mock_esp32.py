import math
import struct

import pytest
from trekking_core.backend import DriveCommand, LinkLostError
from trekking_core.kinematics import rear_wheel_speeds_rad_s
from trekking_core.protocol import (
    CommandPacket,
    CrcMismatchError,
    DriveMode,
    ProtocolError,
    StatusFlags,
    crc8_smbus,
    decode_status,
    encode_command,
)
from trekking_tools.mock_esp32 import FreeRunningMockEsp32Backend, MockEsp32Backend, MockEsp32Device

STEP_S = 0.02
WATCHDOG_BELOW_S = 0.24
WATCHDOG_ABOVE_S = 0.26


class FakeClock:
    def __init__(self):
        self.now_s = 0.0

    def __call__(self):
        return self.now_s


@pytest.fixture
def clock():
    return FakeClock()


@pytest.fixture
def device(bridge, vehicle, clock):
    return MockEsp32Device(bridge, vehicle, clock)


def read(device, bridge):
    return decode_status(device.write_read(bridge.i2c_address, b"\x01", 13))


def command(device, bridge, left_rad_s, right_rad_s, steer_rad=0.0):
    packet = CommandPacket(DriveMode.WHEEL_SPEEDS_AND_STEER, left_rad_s, right_rad_s, steer_rad)
    device.write(bridge.i2c_address, encode_command(packet))


def test_watchdog_does_not_trip_at_0_24_s_without_command(device, bridge, clock):
    command(device, bridge, 10.0, 10.0)
    clock.now_s = WATCHDOG_BELOW_S
    device.advance(STEP_S)
    status = read(device, bridge)
    assert not status.flags & StatusFlags.WATCHDOG_TRIPPED
    assert status.flags & StatusFlags.MOTOR_ENABLED
    assert device.mode is DriveMode.WHEEL_SPEEDS_AND_STEER


def test_watchdog_trips_at_0_26_s_and_zeroes_actuators(device, bridge, clock):
    command(device, bridge, 10.0, 10.0)
    clock.now_s = WATCHDOG_ABOVE_S
    device.advance(STEP_S)
    before = read(device, bridge)
    device.advance(STEP_S)
    after = read(device, bridge)
    assert after.flags & StatusFlags.WATCHDOG_TRIPPED
    assert not after.flags & StatusFlags.MOTOR_ENABLED
    assert device.mode is DriveMode.STOP_ESTOP
    assert (after.enc_left_ticks, after.enc_right_ticks) == (before.enc_left_ticks, before.enc_right_ticks)


def test_watchdog_clears_on_next_valid_command(device, bridge, clock):
    command(device, bridge, 10.0, 10.0)
    clock.now_s = WATCHDOG_ABOVE_S
    device.advance(STEP_S)
    command(device, bridge, 10.0, 10.0)
    device.advance(STEP_S)
    status = read(device, bridge)
    assert not status.flags & StatusFlags.WATCHDOG_TRIPPED
    assert status.flags & StatusFlags.MOTOR_ENABLED


def test_no_command_yet_is_stopped_without_watchdog_flag(device, bridge, clock):
    clock.now_s = 10.0
    device.advance(STEP_S)
    status = read(device, bridge)
    assert status.flags == StatusFlags.THREE_AXIS_COMMAND


def test_bad_crc_command_sets_bit3_and_is_ignored(device, bridge):
    raw = encode_command(CommandPacket(DriveMode.WHEEL_SPEEDS_AND_STEER, 10.0, 10.0, 0.0))
    device.write(bridge.i2c_address, raw[:-1] + bytes([raw[-1] ^ 0xFF]))
    device.advance(STEP_S)
    status = read(device, bridge)
    assert status.flags & StatusFlags.CRC_ERROR_LAST_RX
    assert device.mode is DriveMode.STOP_ESTOP
    assert (status.enc_left_ticks, status.enc_right_ticks) == (0, 0)


def test_valid_command_clears_crc_flag(device, bridge):
    raw = encode_command(CommandPacket(DriveMode.WHEEL_SPEEDS_AND_STEER, 10.0, 10.0, 0.0))
    device.write(bridge.i2c_address, raw[:-1] + bytes([raw[-1] ^ 0xFF]))
    device.write(bridge.i2c_address, raw)
    assert not read(device, bridge).flags & StatusFlags.CRC_ERROR_LAST_RX


def test_malformed_write_that_is_not_a_crc_failure_raises(device, bridge):
    body = struct.pack("<BBfff", 0x11, 0, 0.0, 0.0, 0.0)
    with pytest.raises(ProtocolError):
        device.write(bridge.i2c_address, body + bytes([crc8_smbus(body)]))


def test_wrong_address_is_not_acknowledged(device, bridge):
    with pytest.raises(OSError):
        device.write(bridge.i2c_address + 1, encode_command(CommandPacket(DriveMode.STOP_ESTOP, 0.0, 0.0, 0.0)))


def run_straight(device, bridge, clock, wheel_rad_s, seconds):
    steps = round(seconds / STEP_S)
    for _ in range(steps):
        command(device, bridge, wheel_rad_s, wheel_rad_s)
        device.advance(STEP_S)
        clock.now_s += STEP_S


def test_straight_ticks_in_one_second_follow_v_over_2pi_r_times_ticks_per_rev(device, bridge, vehicle, clock):
    run_straight(device, bridge, clock, 0.5 / vehicle.wheel_radius_m, 1.0)
    status = read(device, bridge)
    expected = 0.5 / (2 * math.pi * vehicle.wheel_radius_m) * vehicle.encoder_ticks_per_rev
    assert status.enc_left_ticks == status.enc_right_ticks
    assert status.enc_left_ticks == pytest.approx(expected, abs=1)


def test_left_turn_makes_right_wheel_tick_more(device, bridge, vehicle, clock):
    left, right = rear_wheel_speeds_rad_s(0.5, 0.3, vehicle)
    for _ in range(25):
        command(device, bridge, left, right, 0.3)
        device.advance(STEP_S)
        clock.now_s += STEP_S
    status = read(device, bridge)
    assert status.enc_right_ticks > status.enc_left_ticks > 0


def test_mock_applies_wheel_rad_s_directly(device, bridge, vehicle, clock):
    for _ in range(50):
        command(device, bridge, 10.0, -10.0)
        device.advance(STEP_S)
        clock.now_s += STEP_S
    status = read(device, bridge)
    expected = 10.0 * vehicle.encoder_ticks_per_rev / (2 * math.pi)
    assert status.enc_left_ticks == pytest.approx(expected, abs=1)
    assert status.enc_right_ticks == pytest.approx(-expected, abs=1)


def test_seq_increments_per_advance_and_wraps_mod_256(device, bridge):
    assert read(device, bridge).seq == 0
    for _ in range(255):
        device.advance(STEP_S)
    assert read(device, bridge).seq == 255
    device.advance(STEP_S)
    assert read(device, bridge).seq == 0


def test_freeze_seq_stops_incrementing(device, bridge):
    device.advance(STEP_S)
    device.freeze_seq()
    device.advance(STEP_S)
    assert read(device, bridge).seq == 1


def test_encoder_ticks_wrap_around_int32_without_losing_count(bridge, vehicle, clock):
    start_ticks = 2 ** 31 - 10
    device = MockEsp32Device(bridge, vehicle, clock, initial_enc_ticks=(start_ticks, 0))
    wheel_rad_s = 1.0 / vehicle.wheel_radius_m
    for _ in range(10):
        command(device, bridge, wheel_rad_s, wheel_rad_s)
        device.advance(STEP_S)
        clock.now_s += STEP_S
    status = read(device, bridge)
    expected_delta = 1.0 / (2 * math.pi * vehicle.wheel_radius_m) * vehicle.encoder_ticks_per_rev * 10 * STEP_S
    assert status.enc_left_ticks < 0
    assert status.enc_left_ticks + 2 ** 32 - start_ticks == pytest.approx(expected_delta, abs=1)
    assert status.enc_right_ticks == pytest.approx(expected_delta, abs=1)


def test_corrupt_next_status_flips_crc_once(device, bridge):
    device.corrupt_next_status()
    with pytest.raises(CrcMismatchError):
        read(device, bridge)
    read(device, bridge)


def test_mock_backend_uses_real_backend_through_device_bytes(bridge, vehicle, clock):
    backend = MockEsp32Backend(bridge, vehicle, clock)
    backend.send(DriveCommand(0.4, 0.0))
    backend.device.advance(STEP_S)
    status = backend.read_status()
    assert backend.device.mode is DriveMode.WHEEL_SPEEDS_AND_STEER
    assert status.flags & StatusFlags.MOTOR_ENABLED
    assert status.enc_left_ticks > 0


def test_mock_backend_stop_sets_stop_mode(bridge, vehicle, clock):
    backend = MockEsp32Backend(bridge, vehicle, clock)
    backend.send(DriveCommand(0.4, 0.0))
    backend.stop()
    assert backend.device.mode is DriveMode.STOP_ESTOP


def test_frozen_seq_on_mock_backend_ends_in_link_lost(bridge, vehicle, clock):
    backend = MockEsp32Backend(bridge, vehicle, clock)
    backend.device.advance(STEP_S)
    backend.read_status()
    backend.device.freeze_seq()
    clock.now_s += bridge.link_timeout_s + STEP_S
    backend.device.advance(STEP_S)
    with pytest.raises(LinkLostError):
        backend.read_status()


def test_free_running_backend_advances_the_physics_by_the_clock_on_each_status_read(bridge, vehicle, clock):
    backend = FreeRunningMockEsp32Backend(bridge, vehicle, clock)
    speed_m_s, steps = 0.4, 25
    first = backend.read_status()
    for _ in range(steps):
        backend.send(DriveCommand(speed_m_s, 0.0))
        clock.now_s += STEP_S
        last = backend.read_status()
    rad_per_tick = 2 * math.pi / vehicle.encoder_ticks_per_rev
    traveled_m = (last.enc_left_ticks - first.enc_left_ticks) * rad_per_tick * vehicle.wheel_radius_m
    assert traveled_m == pytest.approx(speed_m_s * steps * STEP_S, rel=0.02)
    assert last.seq != first.seq and StatusFlags.WATCHDOG_TRIPPED not in last.flags


def test_free_running_backend_trips_the_watchdog_when_commands_stop_while_the_clock_runs(bridge, vehicle, clock):
    backend = FreeRunningMockEsp32Backend(bridge, vehicle, clock)
    backend.read_status()
    backend.send(DriveCommand(0.4, 0.0))
    clock.now_s += WATCHDOG_ABOVE_S
    assert StatusFlags.WATCHDOG_TRIPPED in backend.read_status().flags


def test_mock_wheel_difference_follows_the_effective_track_so_the_odometry_keeps_the_yaw(bridge, vehicle, clock):
    import dataclasses

    from trekking_core.odometry import Pose, WheelOdometry

    calibrated = dataclasses.replace(vehicle, odom_track_width_m=vehicle.track_width_rear_m * 0.90)
    backend = FreeRunningMockEsp32Backend(bridge, calibrated, clock)
    odometry = WheelOdometry(calibrated, Pose(0.0, 0.0, 0.0))
    speed_m_s, steer_rad, steps = 0.3, 0.3, 100
    odometry.update_from_status(backend.read_status())
    for _ in range(steps):
        backend.send(DriveCommand(speed_m_s, steer_rad))
        clock.now_s += STEP_S
        pose = odometry.update_from_status(backend.read_status())
    expected_yaw = speed_m_s * math.tan(steer_rad) / calibrated.wheelbase_m * steps * STEP_S
    assert pose.yaw_rad == pytest.approx(expected_yaw, rel=0.03)
