"""Codec binário do contrato I2C entre a ESP32 e a Raspberry Pi 5.

Little-endian. O primeiro byte de cada pacote é o registrador e entra no CRC-8/SMBUS,
que cobre todos os bytes anteriores a ele. Este módulo é a única implementação do
formato: o backend real e o dispositivo simulado usam as mesmas funções.
"""
import math
import struct
from dataclasses import dataclass
from enum import IntEnum, IntFlag

COMMAND_REGISTER = 0x10
STATUS_REGISTER = 0x01
COMMAND_SIZE_BYTES = 15
STATUS_SIZE_BYTES = 13
CRC8_POLYNOMIAL = 0x07
INT32_HALF_SPAN = 2 ** 31
INT32_MIN = -INT32_HALF_SPAN
INT32_MAX = INT32_HALF_SPAN - 1

_COMMAND_BODY = struct.Struct("<BBfff")
_STATUS_BODY = struct.Struct("<BBHii")


class DriveMode(IntEnum):
    STOP_ESTOP = 0
    WHEEL_SPEEDS_AND_STEER = 4


class StatusFlags(IntFlag):
    MOTOR_ENABLED = 1
    WATCHDOG_TRIPPED = 2
    ESTOP_ACTIVE = 4
    CRC_ERROR_LAST_RX = 8
    ENCODER_FAULT = 16
    THREE_AXIS_COMMAND = 32


_KNOWN_FLAGS_MASK = sum(StatusFlags)


class ProtocolError(ValueError):
    """Pacote com tamanho, registrador, campo ou bits reservados inválidos."""


class CrcMismatchError(ProtocolError):
    """O CRC-8 recebido não confere com o calculado sobre o corpo do pacote."""


@dataclass(frozen=True)
class CommandPacket:
    """Referências de roda em rad/s e de esterço em rad no mesmo pacote."""
    mode: DriveMode
    left_rad_s: float
    right_rad_s: float
    steer_rad: float


@dataclass(frozen=True)
class StatusPacket:
    """Status do ESP32: `seq` de 0 a 255, encoders em ticks acumulados `int32`."""
    seq: int
    flags: StatusFlags
    enc_left_ticks: int
    enc_right_ticks: int


def wrap_int32(value: int) -> int:
    """Reduz um inteiro ao intervalo `int32` com wrap-around em complemento de dois."""
    return (value + INT32_HALF_SPAN) % (2 * INT32_HALF_SPAN) - INT32_HALF_SPAN


def crc8_smbus(data: bytes) -> int:
    """CRC-8/SMBUS: polinômio 0x07, valor inicial 0, sem reflexão e sem xorout."""
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ CRC8_POLYNOMIAL) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def _check_frame(raw: bytes, size: int, register: int) -> None:
    if len(raw) != size:
        raise ProtocolError(f"Pacote deve ter {size} bytes, recebeu {len(raw)}")
    if raw[0] != register:
        raise ProtocolError(f"Registrador esperado {register:#04x}, recebeu {raw[0]:#04x}")
    expected = crc8_smbus(raw[:-1])
    if raw[-1] != expected:
        raise CrcMismatchError(f"CRC esperado {expected:#04x}, recebeu {raw[-1]:#04x}")


def encode_command(packet: CommandPacket) -> bytes:
    """Serializa o comando em 15 bytes após validar as três referências."""
    targets = packet.left_rad_s, packet.right_rad_s, packet.steer_rad
    if not all(math.isfinite(value) for value in targets):
        raise ProtocolError(f"left_rad_s, right_rad_s e steer_rad devem ser finitos, recebeu {targets}")
    body = _COMMAND_BODY.pack(COMMAND_REGISTER, int(packet.mode), *targets)
    return body + bytes([crc8_smbus(body)])


def decode_command(raw: bytes) -> CommandPacket:
    """Valida tamanho, registrador, CRC, modo e os três valores de um comando."""
    _check_frame(raw, COMMAND_SIZE_BYTES, COMMAND_REGISTER)
    _, mode, left_rad_s, right_rad_s, steer_rad = _COMMAND_BODY.unpack(raw[:-1])
    if not all(math.isfinite(value) for value in (left_rad_s, right_rad_s, steer_rad)):
        raise ProtocolError("left_rad_s, right_rad_s e steer_rad devem ser finitos")
    try:
        drive_mode = DriveMode(mode)
    except ValueError as exc:
        raise ProtocolError(f"Modo desconhecido: {mode}") from exc
    return CommandPacket(drive_mode, left_rad_s, right_rad_s, steer_rad)


def encode_status(packet: StatusPacket) -> bytes:
    """Serializa o status em 13 bytes. Levanta `ProtocolError` para campo fora da faixa do formato."""
    if not 0 <= packet.seq <= 0xFF:
        raise ProtocolError(f"seq fora de 0..255: {packet.seq}")
    for ticks in (packet.enc_left_ticks, packet.enc_right_ticks):
        if not INT32_MIN <= ticks <= INT32_MAX:
            raise ProtocolError(f"Ticks fora de int32: {ticks}")
    body = _STATUS_BODY.pack(STATUS_REGISTER, packet.seq, int(packet.flags),
                             packet.enc_left_ticks, packet.enc_right_ticks)
    return body + bytes([crc8_smbus(body)])


def decode_status(raw: bytes) -> StatusPacket:
    """Valida tamanho, registrador, CRC e bits reservados de um status de 13 bytes."""
    _check_frame(raw, STATUS_SIZE_BYTES, STATUS_REGISTER)
    _, seq, flags, enc_left, enc_right = _STATUS_BODY.unpack(raw[:-1])
    reserved = flags & ~_KNOWN_FLAGS_MASK
    if reserved:
        raise ProtocolError(f"Bits reservados de flags devem ser 0, recebeu {reserved:#06x}")
    return StatusPacket(seq, StatusFlags(flags), enc_left, enc_right)
