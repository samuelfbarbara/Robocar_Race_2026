import math
import struct
import sys
import types
from dataclasses import replace

import pytest
from trekking_core.backend import DriveCommand, LinkLostError
from trekking_core.kinematics import rear_wheel_speeds_rad_s
from trekking_core.protocol import (
    CommandPacket,
    CrcMismatchError,
    DriveMode,
    StatusFlags,
    StatusPacket,
    crc8_smbus,
    encode_command,
    encode_status,
)
from trekking_hardware.esp32_i2c import Esp32I2cBackend, SmbusI2cBus

NO_FLAGS = StatusFlags(0)


class FakeClock:
    def __init__(self):
        self.now_s = 0.0

    def __call__(self):
        return self.now_s


class FakeBus:
    """Barramento falso: grava escritas e devolve os status enfileirados."""

    def __init__(self):
        self.writes: list[tuple[int, bytes]] = []
        self.read_requests: list[tuple[int, bytes, int]] = []
        self.status_replies: list[bytes] = []
        self.closed = False

    def write(self, address, data):
        self.writes.append((address, data))

    def write_read(self, address, data, read_size):
        self.read_requests.append((address, data, read_size))
        return self.status_replies.pop(0)

    def close(self):
        self.closed = True


def status_bytes(seq, flags=NO_FLAGS, left=0, right=0):
    return encode_status(StatusPacket(seq, flags | StatusFlags.THREE_AXIS_COMMAND, left, right))


def bad_crc(raw):
    return raw[:-1] + bytes([raw[-1] ^ 0x5A])


@pytest.fixture
def clock():
    return FakeClock()


@pytest.fixture
def bus():
    return FakeBus()


@pytest.fixture
def backend(bus, bridge, vehicle, clock):
    return Esp32I2cBackend(bus, bridge, vehicle, clock)


def test_send_targets_writes_exact_bytes_to_configured_address(backend, bus, bridge):
    backend.send_targets(3.0, -4.0, -0.25)
    expected_body = struct.pack("<BBfff", 0x10, 4, 3.0, -4.0, -0.25)
    assert bus.writes == [(bridge.i2c_address, expected_body + bytes([crc8_smbus(expected_body)]))]


def test_stop_sends_mode_zero_with_zeros(backend, bus, bridge):
    backend.stop()
    stop = CommandPacket(DriveMode.STOP_ESTOP, 0.0, 0.0, 0.0)
    assert bus.writes == [(bridge.i2c_address, encode_command(stop))]
    assert bus.writes[0][1][1] == 0


def test_send_converts_internal_speed_and_steer_to_three_references(backend, bus, vehicle):
    backend.send(DriveCommand(0.5, 0.3))
    left, right = rear_wheel_speeds_rad_s(0.5, 0.3, vehicle)
    assert bus.writes[0][1] == encode_command(CommandPacket(DriveMode.WHEEL_SPEEDS_AND_STEER, left, right, 0.3))
    assert right > left


def test_send_targets_rejects_wheel_speed_above_limit(bus, bridge, vehicle, clock):
    bench = Esp32I2cBackend(bus, bridge, replace(vehicle, max_wheel_rad_s=10.0), clock)
    with pytest.raises(ValueError, match="max_wheel_rad_s"):
        bench.send_targets(0.5, 10.1, 0.0)
    assert bus.writes == []


@pytest.mark.parametrize("command", [
    DriveCommand(1.01, 0.0),
    DriveCommand(-1.01, 0.0),
    DriveCommand(0.5, 0.53),
    DriveCommand(0.5, -0.53),
    DriveCommand(math.nan, 0.0),
    DriveCommand(0.5, math.inf),
])
def test_command_above_vehicle_limits_raises_and_writes_nothing(backend, bus, command):
    with pytest.raises(ValueError):
        backend.send(command)
    assert bus.writes == []


def test_command_exactly_at_limits_is_accepted(backend, bus, vehicle):
    backend.send(DriveCommand(vehicle.max_speed_m_s, -vehicle.max_steer_rad))
    assert len(bus.writes) == 1


def test_read_status_requests_register_one_and_13_bytes(backend, bus, bridge, clock):
    bus.status_replies.append(status_bytes(4, StatusFlags.MOTOR_ENABLED, -7, 9))
    clock.now_s = 12.5
    status = backend.read_status()
    assert bus.read_requests == [(bridge.i2c_address, b"\x01", 13)]
    assert (status.seq, status.flags, status.enc_left_ticks, status.enc_right_ticks, status.stamp_s) == (
        4, StatusFlags.MOTOR_ENABLED | StatusFlags.THREE_AXIS_COMMAND, -7, 9, 12.5)


def test_watchdog_and_estop_flags_are_passed_through_without_raising(backend, bus):
    flags = StatusFlags.WATCHDOG_TRIPPED | StatusFlags.ESTOP_ACTIVE
    bus.status_replies.append(status_bytes(1, flags))
    assert backend.read_status().flags == flags | StatusFlags.THREE_AXIS_COMMAND


def test_old_firmware_status_is_rejected(backend, bus):
    bus.status_replies.append(encode_status(StatusPacket(1, StatusFlags(0), 0, 0)))
    with pytest.raises(LinkLostError, match="Firmware ESP32 incompatível"):
        backend.read_status()


def test_two_bad_crcs_raise_crc_error_but_not_link_lost(backend, bus):
    for seq in (1, 2):
        bus.status_replies.append(bad_crc(status_bytes(seq)))
    for _ in range(2):
        with pytest.raises(CrcMismatchError):
            backend.read_status()


def test_three_consecutive_bad_crcs_raise_link_lost(backend, bus):
    bus.status_replies.extend(bad_crc(status_bytes(seq)) for seq in (1, 2, 3))
    for _ in range(2):
        with pytest.raises(CrcMismatchError):
            backend.read_status()
    with pytest.raises(LinkLostError):
        backend.read_status()


def test_valid_status_resets_the_crc_counter(backend, bus):
    bus.status_replies.extend([bad_crc(status_bytes(1)), bad_crc(status_bytes(2)), status_bytes(3),
                               bad_crc(status_bytes(4)), bad_crc(status_bytes(5))])
    for _ in range(2):
        with pytest.raises(CrcMismatchError):
            backend.read_status()
    backend.read_status()
    for _ in range(2):
        with pytest.raises(CrcMismatchError):
            backend.read_status()


def test_frozen_seq_beyond_link_timeout_raises_link_lost(backend, bus, bridge, clock):
    bus.status_replies.extend(status_bytes(9) for _ in range(5))
    backend.read_status()
    clock.now_s = bridge.link_timeout_s - 0.01
    backend.read_status()
    clock.now_s = bridge.link_timeout_s + 0.01
    with pytest.raises(LinkLostError, match="seq"):
        backend.read_status()


def test_changing_seq_keeps_link_alive_past_timeout(backend, bus, bridge, clock):
    bus.status_replies.extend(status_bytes(seq) for seq in (255, 0, 1))
    for _ in range(3):
        backend.read_status()
        clock.now_s += bridge.link_timeout_s * 0.9


def test_command_period_is_inverse_of_rate(backend, bridge):
    assert backend.command_period_s == pytest.approx(1 / bridge.command_rate_hz)


def test_close_closes_the_bus(backend, bus):
    backend.close()
    assert bus.closed


class FakeI2cMessage:
    def __init__(self, address, data=b"", length=0, is_read=False):
        self.address = address
        self.data = bytes(data)
        self.length = length
        self.is_read = is_read
        self.filled = b""

    def __len__(self):
        return self.length if self.is_read else len(self.data)

    def __bytes__(self):
        return self.filled


def install_fake_smbus2(monkeypatch, status_reply):
    record = types.SimpleNamespace(opened=[], rdwr_calls=[], other_calls=[], closed=False)

    class FakeSMBus:
        def __init__(self, bus_number):
            record.opened.append(bus_number)

        def i2c_rdwr(self, *messages):
            record.rdwr_calls.append(messages)
            for message in messages:
                if message.is_read:
                    message.filled = status_reply

        def close(self):
            record.closed = True

        def __getattr__(self, name):
            record.other_calls.append(name)
            raise AttributeError(name)

    fake_module = types.ModuleType("smbus2")
    fake_module.SMBus = FakeSMBus
    fake_module.i2c_msg = types.SimpleNamespace(
        write=lambda address, data: FakeI2cMessage(address, data),
        read=lambda address, length: FakeI2cMessage(address, length=length, is_read=True),
    )
    monkeypatch.setitem(sys.modules, "smbus2", fake_module)
    return record


def test_smbus_bus_sends_one_raw_write_of_15_bytes_starting_with_register(monkeypatch, bridge, vehicle, clock):
    record = install_fake_smbus2(monkeypatch, status_bytes(1))
    backend = Esp32I2cBackend(SmbusI2cBus("/dev/i2c-1"), bridge, vehicle, clock)
    backend.send(DriveCommand(0.5, 0.1))
    assert record.opened == [1]
    assert len(record.rdwr_calls) == 1 and len(record.rdwr_calls[0]) == 1
    message = record.rdwr_calls[0][0]
    assert not message.is_read and message.address == bridge.i2c_address
    assert len(message.data) == 15 and message.data[0] == 0x10
    assert record.other_calls == []


def test_smbus_bus_waits_after_status_register_before_reading_13_bytes(monkeypatch, bridge, vehicle, clock):
    reply = status_bytes(3, StatusFlags.MOTOR_ENABLED, 10, 20)
    record = install_fake_smbus2(monkeypatch, reply)
    def check_delay(duration_s):
        assert len(record.rdwr_calls) == 1
        assert duration_s == bridge.i2c_status_prepare_s

    monkeypatch.setattr("trekking_hardware.esp32_i2c.sleep", check_delay)
    backend = Esp32I2cBackend(SmbusI2cBus("/dev/i2c-1", bridge.i2c_status_prepare_s), bridge, vehicle, clock)
    status = backend.read_status()
    (write_message,), (read_message,) = record.rdwr_calls
    assert not write_message.is_read and write_message.data == b"\x01"
    assert read_message.is_read and read_message.length == 13
    assert read_message.filled[0] == 0x01
    assert (status.seq, status.enc_left_ticks, status.enc_right_ticks) == (3, 10, 20)
    assert record.other_calls == []


def test_smbus_bus_never_touches_block_data_methods(monkeypatch, bridge, vehicle, clock):
    record = install_fake_smbus2(monkeypatch, status_bytes(1))
    backend = Esp32I2cBackend(SmbusI2cBus("/dev/i2c-1"), bridge, vehicle, clock)
    backend.send(DriveCommand(0.1, 0.0))
    backend.stop()
    backend.read_status()
    backend.close()
    assert [name for name in record.other_calls if name.endswith("_block_data")] == []
    assert record.other_calls == [] and record.closed


def test_smbus_bus_rejects_malformed_path(monkeypatch):
    install_fake_smbus2(monkeypatch, b"")
    with pytest.raises(ValueError, match="i2c_bus_path"):
        SmbusI2cBus("/dev/ttyUSB0")
