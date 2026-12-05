import math
import struct

import pytest
from trekking_core.protocol import (
    COMMAND_SIZE_BYTES,
    STATUS_SIZE_BYTES,
    CommandPacket,
    CrcMismatchError,
    DriveMode,
    ProtocolError,
    StatusFlags,
    StatusPacket,
    crc8_smbus,
    decode_command,
    decode_status,
    encode_command,
    encode_status,
)

CRC8_SMBUS_CHECK_VALUE = 0xF4


def corrupt_last_byte(raw: bytes) -> bytes:
    return raw[:-1] + bytes([raw[-1] ^ 0xFF])


def test_crc8_smbus_matches_standard_check_value():
    assert crc8_smbus(b"123456789") == CRC8_SMBUS_CHECK_VALUE


def test_command_is_15_bytes_matching_struct_layout_and_crc():
    raw = encode_command(CommandPacket(DriveMode.WHEEL_SPEEDS_AND_STEER, 3.0, -4.0, -0.25))
    body = struct.pack("<BBfff", 0x10, 4, 3.0, -4.0, -0.25)
    assert len(raw) == COMMAND_SIZE_BYTES == 15
    assert raw == body + bytes([crc8_smbus(body)])
    assert raw[0] == 0x10 and raw[1] == 4


def test_status_is_13_bytes_matching_struct_layout_and_crc():
    packet = StatusPacket(7, StatusFlags.MOTOR_ENABLED | StatusFlags.CRC_ERROR_LAST_RX, -5, 123456)
    raw = encode_status(packet)
    body = struct.pack("<BBHii", 0x01, 7, 0b1001, -5, 123456)
    assert len(raw) == STATUS_SIZE_BYTES == 13
    assert raw == body + bytes([crc8_smbus(body)])
    assert raw[0] == 0x01 and raw[1] == 7


def test_command_round_trip():
    packet = CommandPacket(DriveMode.WHEEL_SPEEDS_AND_STEER, 12.5, -3.0, 0.125)
    assert decode_command(encode_command(packet)) == packet


def test_status_round_trip_at_int32_extremes():
    for ticks in (-(2 ** 31), 2 ** 31 - 1, 0):
        packet = StatusPacket(255, StatusFlags(0), ticks, -ticks - 1 if ticks < 2 ** 31 - 1 else ticks)
        assert decode_status(encode_status(packet)) == packet


def test_status_rejects_ticks_outside_int32():
    with pytest.raises(ProtocolError):
        encode_status(StatusPacket(0, StatusFlags(0), 2 ** 31, 0))


def test_status_rejects_seq_outside_byte():
    with pytest.raises(ProtocolError):
        encode_status(StatusPacket(256, StatusFlags(0), 0, 0))


def test_wrong_crc_raises_crc_mismatch_for_both_packets():
    command = corrupt_last_byte(encode_command(CommandPacket(DriveMode.STOP_ESTOP, 0.0, 0.0, 0.0)))
    status = corrupt_last_byte(encode_status(StatusPacket(1, StatusFlags(0), 0, 0)))
    with pytest.raises(CrcMismatchError):
        decode_command(command)
    with pytest.raises(CrcMismatchError):
        decode_status(status)


def test_wrong_register_is_rejected_even_with_valid_crc():
    body = struct.pack("<BBfff", 0x11, 0, 0.0, 0.0, 0.0)
    with pytest.raises(ProtocolError, match="Registrador"):
        decode_command(body + bytes([crc8_smbus(body)]))
    status_body = struct.pack("<BBHii", 0x10, 0, 0, 0, 0)
    with pytest.raises(ProtocolError, match="Registrador"):
        decode_status(status_body + bytes([crc8_smbus(status_body)]))


@pytest.mark.parametrize("size", [0, 11, 14, 16])
def test_wrong_size_is_rejected(size):
    raw = encode_command(CommandPacket(DriveMode.STOP_ESTOP, 0.0, 0.0, 0.0))
    with pytest.raises(ProtocolError, match="bytes"):
        decode_command((raw + bytes(2))[:size])


def test_status_wrong_size_is_rejected():
    raw = encode_status(StatusPacket(1, StatusFlags(0), 0, 0))
    with pytest.raises(ProtocolError, match="bytes"):
        decode_status(raw[:-1])
    with pytest.raises(ProtocolError, match="bytes"):
        decode_status(raw + b"\x00")


@pytest.mark.parametrize("value", [math.nan, math.inf, -math.inf])
@pytest.mark.parametrize("index", range(3))
def test_encode_command_rejects_non_finite_fields(value, index):
    targets = [0.0, 0.0, 0.0]
    targets[index] = value
    with pytest.raises(ProtocolError):
        encode_command(CommandPacket(DriveMode.WHEEL_SPEEDS_AND_STEER, *targets))


def test_decode_command_rejects_non_finite_fields_with_valid_crc():
    body = struct.pack("<BBfff", 0x10, 4, 0.0, 0.0, math.nan)
    with pytest.raises(ProtocolError, match="finitos"):
        decode_command(body + bytes([crc8_smbus(body)]))


@pytest.mark.parametrize("mode", [1, 2, 3, 9])
def test_decode_command_rejects_old_or_unknown_mode(mode):
    body = struct.pack("<BBfff", 0x10, mode, 0.0, 0.0, 0.0)
    with pytest.raises(ProtocolError, match="Modo"):
        decode_command(body + bytes([crc8_smbus(body)]))


def test_decode_status_rejects_reserved_flag_bits():
    body = struct.pack("<BBHii", 0x01, 0, 0b1000000, 0, 0)
    with pytest.raises(ProtocolError, match="reservados"):
        decode_status(body + bytes([crc8_smbus(body)]))
