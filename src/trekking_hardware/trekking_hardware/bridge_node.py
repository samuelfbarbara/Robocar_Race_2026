"""Ponte Raspberry Pi para a ESP32 pelo contrato I2C do Trekking."""
import math
from time import monotonic

from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from trekking_core.backend import DriveCommand, LinkLostError
from trekking_core.protocol import CrcMismatchError, ProtocolError, StatusFlags
from trekking_core.settings import CONFIG_DIR, load_bridge, load_vehicle
from trekking_transport.node_runtime import NS_PER_S, run_node, stamp_ns

from trekking_interfaces.msg import AckermannSetpoint, EncoderStatus

from .esp32_i2c import Esp32I2cBackend, SmbusI2cBus

STOP = DriveCommand(0.0, 0.0)
CRITICAL = StatusFlags.WATCHDOG_TRIPPED | StatusFlags.ESTOP_ACTIVE | StatusFlags.ENCODER_FAULT


class Esp32Bridge(Node):
    def __init__(self):
        super().__init__("esp32_bridge")
        if not self.declare_parameter("enable_motion", False).value:
            raise ValueError("Habilite a ponte I2C explicitamente com enable_motion:=true")
        config = load_bridge(CONFIG_DIR / self.declare_parameter("bridge_file", "bridge.json").value)
        vehicle = load_vehicle(CONFIG_DIR / "vehicle.json")
        bus_path = self.declare_parameter("bus_path", config.i2c_bus_path).value
        self._timeout_s = config.esp32_watchdog_timeout_s
        self._command = None
        self._last_received_s = None
        self._inhibited = False
        self._last_stamp_ns = 0
        self._last_seq = None
        self._publisher = self.create_publisher(EncoderStatus, "hardware/encoder_status", 10)
        self.create_subscription(AckermannSetpoint, "drive/ackermann", self._on_command, 1)
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1 / config.command_rate_hz, self._tick, clock=self._steady_clock)
        bus = SmbusI2cBus(bus_path, config.i2c_status_prepare_s)
        self._backend = Esp32I2cBackend(bus, config, vehicle, monotonic)

    def _on_command(self, message):
        source_ns = stamp_ns(message.header.stamp)
        age_s = (self.get_clock().now().nanoseconds - source_ns) / NS_PER_S
        if source_ns <= self._last_stamp_ns or not 0 <= age_s <= self._timeout_s:
            return
        if not all(math.isfinite(x) for x in (message.speed_m_s, message.steer_rad)):
            return
        self._last_stamp_ns = source_ns
        self._command = DriveCommand(message.speed_m_s, message.steer_rad)
        self._last_received_s = monotonic()

    def _tick(self):
        if self._inhibited:
            self._write_stop()
            return
        try:
            status = self._backend.read_status()
        except CrcMismatchError:
            self._send(STOP)
            return
        except (OSError, ProtocolError, LinkLostError) as exc:
            self._trip(str(exc))
            return
        if status.seq != self._last_seq:
            self._last_seq = status.seq
            message = EncoderStatus(sequence=status.seq, flags=int(status.flags),
                                    left_ticks=status.enc_left_ticks, right_ticks=status.enc_right_ticks)
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = "rear_axle"
            self._publisher.publish(message)
        if status.flags & CRITICAL:
            self._trip(f"Flags críticas recebidas: {status.flags!s}")
            return
        if self._last_received_s is not None and monotonic() - self._last_received_s > self._timeout_s:
            self._trip("Tempo limite sem setpoint Ackermann")
            return
        self._send(self._command or STOP)

    def _send(self, command):
        if self._inhibited:
            self._write_stop()
            return
        try:
            self._backend.send(command)
        except (OSError, ValueError) as exc:
            self._trip(str(exc))

    def _trip(self, reason):
        if not self._inhibited:
            self.get_logger().error(f"Ponte inibida até reiniciar: {reason}")
        self._inhibited = True
        self._write_stop()

    def _write_stop(self):
        try:
            self._backend.stop()
        except OSError as exc:
            self.get_logger().error(f"Falha enviando STOP_ESTOP: {exc}", throttle_duration_sec=1.0)

    def stop(self):
        self._write_stop()
        self._backend.close()


def main(args=None):
    run_node(Esp32Bridge, args)
