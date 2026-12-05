"""ESP32 simulado byte a byte e o backend que fala com ele pelo código de produção.

`MockEsp32Device` implementa `I2cBus`: decodifica os comandos com o mesmo codec, aplica o
watchdog e gera ticks de encoder pela cinemática Ackermann. `MockEsp32Backend` é o
`Esp32I2cBackend` real ligado a esse dispositivo. A flag `ESTOP_ACTIVE` não é simulada,
porque o contrato não define quando ela acende.
"""
import dataclasses
import errno
import math
from collections.abc import Callable

from trekking_core.backend import RobotStatus
from trekking_core.kinematics import rear_wheel_speeds_rad_s
from trekking_core.protocol import (
    COMMAND_REGISTER,
    STATUS_REGISTER,
    STATUS_SIZE_BYTES,
    CrcMismatchError,
    DriveMode,
    ProtocolError,
    StatusFlags,
    StatusPacket,
    decode_command,
    encode_status,
    wrap_int32,
)
from trekking_core.settings import BridgeConfig, VehicleConfig
from trekking_hardware.esp32_i2c import Esp32I2cBackend

SEQ_MODULUS = 256
ENABLED_MODES = (DriveMode.VELOCITY_DIFF_RAD_S, DriveMode.ACKERMANN_V_STEER)


class MockEsp32Device:
    """Dispositivo I2C simulado. O tempo físico só avança em `advance`; o watchdog usa `clock`.

    Antes do primeiro comando válido o dispositivo fica em `STOP_ESTOP` sem acionar o watchdog.
    Escritas malformadas que não sejam falha de CRC levantam `ProtocolError`, para expor bugs
    do chamador; falha de CRC acende `CRC_ERROR_LAST_RX` e o comando é ignorado.
    """

    def __init__(self, bridge: BridgeConfig, vehicle: VehicleConfig, clock: Callable[[], float],
                 initial_enc_ticks: tuple[int, int] = (0, 0)):
        self._bridge = bridge
        self._vehicle = vehicle
        # O mock representa um carro já calibrado: a diferença das rodas segue a bitola efetiva da odometria.
        self._calibrated_vehicle = dataclasses.replace(vehicle, track_width_rear_m=vehicle.odom_track_width_m)
        self._clock = clock
        self._mode = DriveMode.STOP_ESTOP
        self._a = 0.0
        self._b = 0.0
        self._last_valid_command_s: float | None = None
        self._watchdog_tripped = False
        self._crc_error_last_rx = False
        self._seq = 0
        self._seq_frozen = False
        self._corrupt_next_status = False
        self._enc_ticks = list(initial_enc_ticks)
        self._tick_remainders = [0.0, 0.0]

    @property
    def mode(self) -> DriveMode:
        return self._mode

    def corrupt_next_status(self) -> None:
        """Faz o próximo status lido sair com o CRC errado."""
        self._corrupt_next_status = True

    def freeze_seq(self) -> None:
        """Para de incrementar `seq`, como num ESP32 travado."""
        self._seq_frozen = True

    def write(self, address: int, data: bytes) -> None:
        self._check_address(address)
        if len(data) > 0 and data[0] != COMMAND_REGISTER:
            raise ProtocolError(f"Registrador de escrita desconhecido: {data[0]:#04x}")
        try:
            packet = decode_command(data)
        except CrcMismatchError:
            self._crc_error_last_rx = True
            return
        self._crc_error_last_rx = False
        self._watchdog_tripped = False
        self._mode, self._a, self._b = packet.mode, packet.a, packet.b
        self._last_valid_command_s = self._clock()

    def write_read(self, address: int, data: bytes, read_size: int) -> bytes:
        self._check_address(address)
        if data != bytes([STATUS_REGISTER]) or read_size != STATUS_SIZE_BYTES:
            raise ProtocolError(f"Leitura esperada: registrador {STATUS_REGISTER:#04x} e {STATUS_SIZE_BYTES} bytes")
        raw = encode_status(StatusPacket(self._seq, self._flags(), self._enc_ticks[0], self._enc_ticks[1]))
        if self._corrupt_next_status:
            self._corrupt_next_status = False
            return raw[:-1] + bytes([raw[-1] ^ 0xFF])
        return raw

    def close(self) -> None:
        pass

    def advance(self, dt_s: float) -> None:
        """Avança a física e o firmware por `dt_s` segundos: watchdog, ticks de encoder e `seq`."""
        if not (math.isfinite(dt_s) and dt_s > 0):
            raise ValueError(f"dt_s deve ser finito e positivo, recebeu {dt_s}")
        self._apply_watchdog()
        wheels_rad_s = self._wheel_speeds_rad_s()
        ticks_per_rad = self._vehicle.encoder_ticks_per_rev / (2 * math.pi)
        for side, wheel_rad_s in enumerate(wheels_rad_s):
            exact_ticks = self._tick_remainders[side] + wheel_rad_s * dt_s * ticks_per_rad
            whole_ticks = round(exact_ticks)
            self._tick_remainders[side] = exact_ticks - whole_ticks
            self._enc_ticks[side] = wrap_int32(self._enc_ticks[side] + whole_ticks)
        if not self._seq_frozen:
            self._seq = (self._seq + 1) % SEQ_MODULUS

    def _check_address(self, address: int) -> None:
        if address != self._bridge.i2c_address:
            raise OSError(errno.ENXIO, f"Sem ACK no endereço {address:#04x}")

    def _apply_watchdog(self) -> None:
        if self._last_valid_command_s is None:
            return
        if self._clock() - self._last_valid_command_s > self._bridge.esp32_watchdog_timeout_s:
            self._watchdog_tripped = True
            self._mode, self._a, self._b = DriveMode.STOP_ESTOP, 0.0, 0.0

    def _wheel_speeds_rad_s(self) -> tuple[float, float]:
        if self._mode is DriveMode.ACKERMANN_V_STEER:
            return tuple(rear_wheel_speeds_rad_s(self._a, self._b, self._calibrated_vehicle))
        if self._mode is DriveMode.VELOCITY_DIFF_RAD_S:
            return self._a, self._b
        return 0.0, 0.0

    def _flags(self) -> StatusFlags:
        flags = StatusFlags(0)
        if self._mode in ENABLED_MODES:
            flags |= StatusFlags.MOTOR_ENABLED
        if self._watchdog_tripped:
            flags |= StatusFlags.WATCHDOG_TRIPPED
        if self._crc_error_last_rx:
            flags |= StatusFlags.CRC_ERROR_LAST_RX
        return flags


class MockEsp32Backend(Esp32I2cBackend):
    """`Esp32I2cBackend` real sobre um `MockEsp32Device`, exposto em `device`."""

    def __init__(self, bridge: BridgeConfig, vehicle: VehicleConfig, clock: Callable[[], float]):
        self.device = MockEsp32Device(bridge, vehicle, clock)
        super().__init__(self.device, bridge, vehicle, clock)


class FreeRunningMockEsp32Backend(MockEsp32Backend):
    """`MockEsp32Backend` cuja física avança sozinha: cada `read_status` avança o tempo desde a leitura anterior."""

    def __init__(self, bridge: BridgeConfig, vehicle: VehicleConfig, clock: Callable[[], float]):
        super().__init__(bridge, vehicle, clock)
        self._last_advance_s: float | None = None

    def read_status(self) -> RobotStatus:
        now_s = self._clock()
        if self._last_advance_s is not None and now_s > self._last_advance_s:
            self.device.advance(now_s - self._last_advance_s)
        self._last_advance_s = now_s
        return super().read_status()
