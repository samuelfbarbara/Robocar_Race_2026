"""Backend I2C do ESP32: converte `DriveCommand` em bytes do contrato e lê o status.

Este é o único módulo que importa `smbus2`. O laço de 50 Hz não vive aqui: o chamador
envia a cada `command_period_s`.
"""
import math
import re
from collections.abc import Callable
from time import sleep

from trekking_core.backend import DriveCommand, I2cBus, LinkLostError, RobotStatus
from trekking_core.protocol import (
    STATUS_REGISTER,
    STATUS_SIZE_BYTES,
    CommandPacket,
    CrcMismatchError,
    DriveMode,
    StatusFlags,
    decode_status,
    encode_command,
)
from trekking_core.settings import I2C_STATUS_PREPARE_S, BridgeConfig, VehicleConfig

from .ackermann import setpoint_from_steering

I2C_BUS_PATH_PATTERN = re.compile(r"/dev/i2c-(\d+)")


class Esp32I2cBackend:
    """`RobotBackend` sobre um `I2cBus`. Não tem thread nem relógio próprio: `clock` devolve segundos."""

    def __init__(self, bus: I2cBus, bridge: BridgeConfig, vehicle: VehicleConfig,
                 clock: Callable[[], float]):
        self._bus = bus
        self._bridge = bridge
        self._vehicle = vehicle
        self._clock = clock
        self._consecutive_crc_errors = 0
        self._last_seq: int | None = None
        self._last_seq_change_s = 0.0

    @property
    def command_period_s(self) -> float:
        return 1 / self._bridge.command_rate_hz

    def send(self, command: DriveCommand) -> None:
        """Converte o comando interno em referências e aplica os limites do veículo."""
        if not abs(command.speed_m_s) <= self._vehicle.max_speed_m_s:
            raise ValueError(f"speed_m_s={command.speed_m_s} excede max_speed_m_s={self._vehicle.max_speed_m_s}")
        if not abs(command.steer_rad) <= self._vehicle.max_steer_rad:
            raise ValueError(f"steer_rad={command.steer_rad} excede max_steer_rad={self._vehicle.max_steer_rad}")
        targets = setpoint_from_steering(command.speed_m_s, command.steer_rad, self._vehicle)
        self.send_targets(targets.left_rad_s, targets.right_rad_s, targets.steer_rad)

    def send_targets(self, left_rad_s: float, right_rad_s: float, steer_rad: float) -> None:
        """Envia as três referências juntas, preservando os valores já calculados pelo ROS."""
        if not all(math.isfinite(value) for value in (left_rad_s, right_rad_s, steer_rad)):
            raise ValueError("Referências das rodas e do esterço devem ser finitas")
        if max(abs(left_rad_s), abs(right_rad_s)) > self._vehicle.max_wheel_rad_s + 1e-9:
            raise ValueError(f"Referências excedem max_wheel_rad_s={self._vehicle.max_wheel_rad_s}")
        if abs(steer_rad) > self._vehicle.max_steer_rad:
            raise ValueError(f"steer_rad={steer_rad} excede max_steer_rad={self._vehicle.max_steer_rad}")
        packet = CommandPacket(self._bridge.drive_mode, left_rad_s, right_rad_s, steer_rad)
        self._bus.write(self._bridge.i2c_address, encode_command(packet))

    def stop(self) -> None:
        packet = CommandPacket(DriveMode.STOP_ESTOP, 0.0, 0.0, 0.0)
        self._bus.write(self._bridge.i2c_address, encode_command(packet))

    def read_status(self) -> RobotStatus:
        """Lê e decodifica o status.

        Um CRC inválido levanta `CrcMismatchError`; ao chegar a `max_consecutive_crc_errors` seguidos,
        `LinkLostError`. `seq` sem mudar por mais de `link_timeout_s` também levanta `LinkLostError`.
        """
        raw = self._bus.write_read(self._bridge.i2c_address, bytes([STATUS_REGISTER]), STATUS_SIZE_BYTES)
        now_s = self._clock()
        try:
            packet = decode_status(raw)
        except CrcMismatchError as exc:
            self._consecutive_crc_errors += 1
            if self._consecutive_crc_errors >= self._bridge.max_consecutive_crc_errors:
                raise LinkLostError(f"{self._consecutive_crc_errors} CRCs inválidos seguidos") from exc
            raise
        self._consecutive_crc_errors = 0
        if StatusFlags.THREE_AXIS_COMMAND not in packet.flags:
            raise LinkLostError("Firmware ESP32 incompatível: falta suporte ao comando I²C com três referências")
        if packet.seq != self._last_seq:
            self._last_seq = packet.seq
            self._last_seq_change_s = now_s
        elif now_s - self._last_seq_change_s > self._bridge.link_timeout_s:
            raise LinkLostError(f"seq={packet.seq} parado há {now_s - self._last_seq_change_s:.3f} s "
                                f"(link_timeout_s={self._bridge.link_timeout_s})")
        return RobotStatus(packet.seq, packet.flags, packet.enc_left_ticks, packet.enc_right_ticks, now_s)

    def close(self) -> None:
        self._bus.close()


class SmbusI2cBus:
    """`I2cBus` real sobre `/dev/i2c-N`, só com mensagens cruas de `i2c_rdwr`.

    Os métodos SMBus de bloco acrescentam um byte de comando e deslocariam o registrador
    do contrato, então não são usados.
    """

    def __init__(self, path: str, status_prepare_s: float = I2C_STATUS_PREPARE_S):
        match = I2C_BUS_PATH_PATTERN.fullmatch(path)
        if match is None:
            raise ValueError(f"i2c_bus_path deve ter a forma /dev/i2c-N, recebeu {path!r}")
        import smbus2
        self._i2c_msg = smbus2.i2c_msg
        self._bus = smbus2.SMBus(int(match.group(1)))
        self._status_prepare_s = status_prepare_s

    def write(self, address: int, data: bytes) -> None:
        self._bus.i2c_rdwr(self._i2c_msg.write(address, data))

    def write_read(self, address: int, data: bytes, read_size: int) -> bytes:
        write_message = self._i2c_msg.write(address, data)
        read_message = self._i2c_msg.read(address, read_size)
        if self._status_prepare_s > 0:
            # O callback do alvo processa a escrita ao receber STOP.
            self._bus.i2c_rdwr(write_message)
            sleep(self._status_prepare_s)
            self._bus.i2c_rdwr(read_message)
        else:
            self._bus.i2c_rdwr(write_message, read_message)
        return bytes(read_message)

    def close(self) -> None:
        self._bus.close()
