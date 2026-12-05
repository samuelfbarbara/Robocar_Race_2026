"""Backend ROS 2 do carro: `/cmd_vel` para a base e `/odom` como fonte de pose (`docs/contrato-ros2.md`).

`Ros2Backend` só conhece o `Ros2Transport`; `RclpyTransport` é o único código do projeto que importa ROS
(`rclpy` e as mensagens), e só dentro de `__init__`. O mesmo backend serve ao `gazebo` (relógio `/clock`, imagens
do simulador) e ao `ros2` (relógio real, `hardware_interface` da equipe). O comando `(v, δ)` vira
`linear.x = v` e `angular.z = v·tan(δ)/L` (REP-103).

O enlace é julgado só pela chegada das mensagens e pelo avanço de `header.stamp`; a mudança de pose nunca conta,
porque um carro parado continua publicando o `/odom`.
"""
import logging
import math
import threading
import time
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass
from typing import Protocol

from trekking_core.backend import DriveCommand, LinkLostError, OdomSample, RobotStatus
from trekking_core.protocol import StatusFlags
from trekking_core.settings import BridgeConfig, CmdVelType, GazeboConfig, Ros2Config, VehicleConfig

from trekking_transport.images import ImageSample

SEQ_MODULUS = 256
IMAGE_BUFFER_SIZE = 10
NS_PER_S = 1e-9
CMD_VEL_FRAME_ID = "base_link"
GAZEBO_ONLY = "só no modo gazebo"
DIAG_PERIOD_S = 1.0
READY_ODOM_COUNT = 3
LOGGER = logging.getLogger(__name__)


@dataclass(frozen=True)
class OdomReading:
    """Última amostra do `/odom`. `received_s` é a hora de chegada no relógio do modo (`/clock` no gazebo,
    `time.monotonic` no ros2) e `received_real_s` a mesma hora em `time.monotonic`.
    """
    sample: OdomSample
    received_s: float
    received_real_s: float


class Ros2Transport(Protocol):
    def publish_cmd(self, linear_m_s: float, angular_rad_s: float) -> None: ...

    def latest_odom(self) -> OdomReading | None: ...

    def now_s(self) -> float:
        """Hora no relógio do modo."""

    def close(self) -> None: ...


class Ros2Backend:
    """`RobotBackend` sobre um `Ros2Transport`. `real_clock` é monotônico.

    `link_timeout_real_s` liga a guarda contra o Gazebo parado (silêncio em tempo real com o `/clock` congelado);
    no robô é `None`, porque o relógio do modo já é o real.
    """

    def __init__(self, transport: Ros2Transport, bridge: BridgeConfig, vehicle: VehicleConfig,
                 real_clock: Callable[[], float], link_timeout_real_s: float | None):
        self._transport = transport
        self._bridge = bridge
        self._vehicle = vehicle
        self._real_clock = real_clock
        self._link_timeout_real_s = link_timeout_real_s
        self._last_stamp_s: float | None = None
        self._stamp_changed_s = 0.0
        self._seq = 0
        self._moving = False

    @property
    def command_period_s(self) -> float:
        return 1 / self._bridge.command_rate_hz

    def send(self, command: DriveCommand) -> None:
        """Publica `linear = v` e `angular = v·tan(δ)/L` (`+` à esquerda). Levanta `ValueError` fora dos limites."""
        if not abs(command.speed_m_s) <= self._vehicle.max_speed_m_s:
            raise ValueError(f"speed_m_s={command.speed_m_s} excede max_speed_m_s={self._vehicle.max_speed_m_s}")
        if not abs(command.steer_rad) <= self._vehicle.max_steer_rad:
            raise ValueError(f"steer_rad={command.steer_rad} excede max_steer_rad={self._vehicle.max_steer_rad}")
        yaw_rate_rad_s = command.speed_m_s * math.tan(command.steer_rad) / self._vehicle.wheelbase_m
        self._moving = command.speed_m_s != 0
        self._transport.publish_cmd(command.speed_m_s, yaw_rate_rad_s)

    def stop(self) -> None:
        self._moving = False
        self._transport.publish_cmd(0.0, 0.0)

    def read_status(self) -> RobotStatus:
        """Status com `odom` preenchido e ticks em 0.

        Levanta `LinkLostError` sem `/odom`, com silêncio acima de `link_timeout_s` (relógio do modo) ou de
        `link_timeout_real_s` (relógio real, se definido), com `header.stamp` parado por `link_timeout_s` ou com
        pose não finita.
        """
        reading = self._transport.latest_odom()
        if reading is None:
            raise LinkLostError("nenhuma /odom recebida")
        if self._link_timeout_real_s is not None:
            silence_real_s = self._real_clock() - reading.received_real_s
            if silence_real_s > self._link_timeout_real_s:
                raise LinkLostError(f"/odom parado há {silence_real_s:.2f} s reais "
                                    f"(link_timeout_real_s={self._link_timeout_real_s})")
        now_s = self._transport.now_s()
        silence_s = now_s - reading.received_s
        if silence_s > self._bridge.link_timeout_s:
            raise LinkLostError(f"/odom parado há {silence_s:.3f} s (link_timeout_s={self._bridge.link_timeout_s})")
        sample = reading.sample
        if sample.stamp_s != self._last_stamp_s:
            self._last_stamp_s = sample.stamp_s
            self._stamp_changed_s = reading.received_s
            self._seq = (self._seq + 1) % SEQ_MODULUS
        elif now_s - self._stamp_changed_s > self._bridge.link_timeout_s:
            raise LinkLostError(f"/odom com stamp congelado há {now_s - self._stamp_changed_s:.3f} s "
                                f"(link_timeout_s={self._bridge.link_timeout_s})")
        if not all(math.isfinite(value) for value in (sample.x_m, sample.y_m, sample.yaw_rad)):
            raise LinkLostError(f"/odom com pose não finita: {sample}")
        flags = StatusFlags.MOTOR_ENABLED if self._moving else StatusFlags(0)
        return RobotStatus(self._seq, flags, 0, 0, now_s, odom=sample)

    def close(self) -> None:
        """Publica `(0, 0)` e encerra o transporte."""
        self._transport.publish_cmd(0.0, 0.0)
        self._transport.close()


class ImageBuffer:
    """Últimas `size` imagens de cor e de profundidade, por `stamp_s`. Sem trava: o dono sincroniza.

    Sob carga (GUI) a cor e a profundidade do mesmo quadro chegam fora de ordem; o par é sempre o do mesmo stamp
    exato, nunca o par das duas mais recentes.
    """

    def __init__(self, size: int = IMAGE_BUFFER_SIZE):
        self._color: deque[ImageSample] = deque(maxlen=size)
        self._depth: deque[ImageSample] = deque(maxlen=size)

    def add_color(self, sample: ImageSample) -> None:
        self._color.append(sample)

    def add_depth(self, sample: ImageSample) -> None:
        self._depth.append(sample)

    @property
    def has_color(self) -> bool:
        return bool(self._color)

    def ready(self, after_stamp_s: float, require_depth: bool) -> bool:
        """Há cor com `stamp_s > after_stamp_s` (e, se pedida, a profundidade do mesmo `stamp_s`)."""
        return self._newest_pair(after_stamp_s, require_depth) is not None

    def latest(self, require_depth: bool) -> tuple[ImageSample | None, ImageSample | None]:
        """O par mais novo (cor e profundidade de mesmo stamp). Sem par, a cor e a profundidade mais recentes."""
        pair = self._newest_pair(float("-inf"), require_depth)
        if pair is not None:
            return pair
        return (self._color[-1] if self._color else None, self._depth[-1] if self._depth else None)

    def _newest_pair(self, after_stamp_s: float, require_depth: bool) -> tuple[ImageSample, ImageSample | None] | None:
        depths = {sample.stamp_s: sample for sample in self._depth}
        for color in reversed(self._color):
            if color.stamp_s <= after_stamp_s:
                return None
            if not require_depth:
                return color, depths.get(color.stamp_s)
            if color.stamp_s in depths:
                return color, depths[color.stamp_s]
        return None


class TransportState:
    """Último valor de cada tópico e a prontidão da largada, sem ROS: o `RclpyTransport` só converte mensagens.

    `sim` liga o relógio `/clock` (gazebo); sem ele o relógio do modo é `real_clock` (ros2, `time.monotonic`).
    Um `/odom` que chega antes do primeiro `/clock` não tem hora no relógio do modo (`now_s` ainda é 0) e é
    descartado: se fosse guardado com `received_s = 0`, o primeiro `/clock` (que pula direto para a hora do
    simulador) o faria parecer parado há `now_s` segundos e a primeira leitura do `Ros2Backend` levantaria
    `LinkLostError` (L-023). A largada só vale com `READY_ODOM_COUNT` `/odom` recebidos depois do `/clock`.
    """

    def __init__(self, sim: bool, real_clock: Callable[[], float] = time.monotonic):
        self.cond = threading.Condition()
        self._sim = sim
        self._real_clock = real_clock
        self._now_s = 0.0
        self._clock_seen = False
        self._odom: OdomReading | None = None
        self._odom_fresh = 0
        self._odom_dropped = 0
        self.images = ImageBuffer()
        self._counts = {"clock": 0, "odom": 0, "color": 0, "depth": 0}
        self._diag_real_s = real_clock()

    def on_clock(self, now_s: float) -> None:
        with self.cond:
            self._count("clock")
            self._now_s = now_s
            self._clock_seen = True
            self.cond.notify_all()

    def on_odom(self, sample: OdomSample) -> None:
        received_real_s = self._real_clock()
        with self.cond:
            self._count("odom")
            if self._sim and not self._clock_seen:
                self._odom_dropped += 1
                return
            received_s = self._now_s if self._sim else received_real_s
            self._odom = OdomReading(sample, received_s, received_real_s)
            self._odom_fresh += 1
            self.cond.notify_all()

    def on_color(self, sample: ImageSample) -> None:
        with self.cond:
            self._count("color")
            self.images.add_color(sample)
            self.cond.notify_all()

    def on_depth(self, sample: ImageSample) -> None:
        with self.cond:
            self._count("depth")
            self.images.add_depth(sample)
            self.cond.notify_all()

    def ready(self) -> bool:
        """Com `sim`, `/clock` visto e a primeira imagem de cor; sempre `READY_ODOM_COUNT` `/odom` com hora válida."""
        if self._odom_fresh < READY_ODOM_COUNT:
            return False
        return not self._sim or (self._clock_seen and self.images.has_color)

    def wait_ready(self, timeout_real_s: float) -> bool:
        with self.cond:
            if not self.cond.wait_for(self.ready, timeout_real_s):
                return False
            assert self._odom is not None
            LOGGER.debug("event=ros2_ready now_s=%.3f odom_received_s=%.3f odom_dropped_before_clock=%d %s",
                         self._now_s, self._odom.received_s, self._odom_dropped, self._counts)
            return True

    def latest_odom(self) -> OdomReading | None:
        with self.cond:
            return self._odom

    def now_s(self) -> float:
        with self.cond:
            return self._now_s if self._sim else self._real_clock()

    def now_s_locked(self) -> float:
        """`/clock` atual; chamar com `cond` (predicados de espera)."""
        return self._now_s

    def _count(self, kind: str) -> None:
        """Conta o callback e, no máximo 1 vez por segundo real, loga as contagens (DEBUG). Chamar com `cond`."""
        self._counts[kind] += 1
        real_s = self._real_clock()
        if real_s - self._diag_real_s >= DIAG_PERIOD_S and LOGGER.isEnabledFor(logging.DEBUG):
            self._diag_real_s = real_s
            LOGGER.debug("event=ros2_callbacks now_s=%.3f dropped_odom=%d %s", self._now_s, self._odom_dropped,
                         " ".join(f"{name}={count}" for name, count in self._counts.items()))


class RclpyTransport:
    """`Ros2Transport` sobre `rclpy`: um nó, um executor numa thread daemon e o último valor de cada tópico.

    Com `sim` (modo gazebo) também assina `/clock` e as imagens, e o relógio do modo é o `/clock`. Sem `sim` (modo
    ros2) o relógio é `time.monotonic`. Levanta `ImportError` se o ROS 2 não foi carregado
    (`source /opt/ros/jazzy/setup.bash`). Não instala tratadores de sinal: `SIGINT` e `SIGTERM` continuam da CLI.
    O estado e a regra de prontidão ficam no `TransportState`.
    """

    def __init__(self, link: Ros2Config, sim: GazeboConfig | None):
        import rclpy
        from geometry_msgs.msg import Twist, TwistStamped
        from nav_msgs.msg import Odometry
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import Image

        self._link = link
        self._sim = sim
        self._rclpy = rclpy
        self._state = TransportState(sim is not None)
        self._closed = False
        self._stamped = link.cmd_vel_type is CmdVelType.TWIST_STAMPED
        self._cmd_type = TwistStamped if self._stamped else Twist
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        try:
            self._node = rclpy.create_node("robocar_mission")
            self._publisher = self._node.create_publisher(self._cmd_type, link.cmd_vel_topic, 10)
            self._node.create_subscription(Odometry, link.odom_topic, self._on_odom, qos_profile_sensor_data)
            if sim is not None:
                self._node.create_subscription(Clock, sim.clock_topic, self._on_clock, 10)
                self._node.create_subscription(Image, sim.color_topic, self._on_color, qos_profile_sensor_data)
                self._node.create_subscription(Image, sim.depth_topic, self._on_depth, qos_profile_sensor_data)
            self._executor = SingleThreadedExecutor()
            self._executor.add_node(self._node)
        except Exception:
            rclpy.shutdown()
            raise
        self._thread = threading.Thread(target=self._executor.spin, name="ros-executor", daemon=True)
        self._thread.start()

    def wait_ready(self, timeout_real_s: float) -> None:
        """Espera `READY_ODOM_COUNT` `/odom` (e, no gazebo, depois do `/clock`, mais a primeira imagem de cor).

        Levanta `LinkLostError` se o publicador não responder no prazo.
        """
        if not self._state.wait_ready(timeout_real_s):
            what = "/odom" if self._sim is None else "/clock, /odom e câmera"
            raise LinkLostError(f"nenhuma resposta em {timeout_real_s} s ({what})")

    def publish_cmd(self, linear_m_s: float, angular_rad_s: float) -> None:
        message = self._cmd_type()
        twist = message
        if self._stamped:
            message.header.stamp = self._node.get_clock().now().to_msg()
            message.header.frame_id = CMD_VEL_FRAME_ID
            twist = message.twist
        twist.linear.x = linear_m_s
        twist.angular.z = angular_rad_s
        self._publisher.publish(message)

    def latest_odom(self) -> OdomReading | None:
        return self._state.latest_odom()

    def latest_images(self, require_depth: bool = True) -> tuple[ImageSample | None, ImageSample | None]:
        if self._sim is None:
            raise RuntimeError(GAZEBO_ONLY)
        with self._state.cond:
            return self._state.images.latest(require_depth)

    def wait_for_images(self, after_stamp_s: float, real_timeout_s: float, require_depth: bool) -> bool:
        if self._sim is None:
            raise RuntimeError(GAZEBO_ONLY)
        state = self._state
        with state.cond:
            return state.cond.wait_for(lambda: state.images.ready(after_stamp_s, require_depth), real_timeout_s)

    def now_s(self) -> float:
        return self._state.now_s()

    def wait_until(self, deadline_s: float, real_timeout_s: float) -> bool:
        if self._sim is None:
            raise RuntimeError(GAZEBO_ONLY)
        state = self._state
        with state.cond:
            return state.cond.wait_for(lambda: state.now_s_locked() >= deadline_s, real_timeout_s)

    def close(self) -> None:
        """Publica velocidade zero, espera `flush_real_s` para a mensagem sair e encerra o ROS 2. Idempotente."""
        if self._closed:
            return
        self._closed = True
        self.publish_cmd(0.0, 0.0)
        time.sleep(self._link.flush_real_s)
        self._executor.shutdown()
        self._thread.join()
        self._node.destroy_node()
        self._rclpy.shutdown()

    def _on_clock(self, message) -> None:
        self._state.on_clock(message.clock.sec + message.clock.nanosec * NS_PER_S)

    def _on_odom(self, message) -> None:
        pose = message.pose.pose
        orientation = pose.orientation
        yaw_rad = math.atan2(2 * (orientation.w * orientation.z + orientation.x * orientation.y),
                             1 - 2 * (orientation.y ** 2 + orientation.z ** 2))
        self._state.on_odom(OdomSample(pose.position.x, pose.position.y, yaw_rad, _stamp_s(message)))

    def _on_color(self, message) -> None:
        self._state.on_color(_image_sample(message))

    def _on_depth(self, message) -> None:
        self._state.on_depth(_image_sample(message))


def _stamp_s(message) -> float:
    return message.header.stamp.sec + message.header.stamp.nanosec * NS_PER_S


def _image_sample(message) -> ImageSample:
    return ImageSample(_stamp_s(message), message.width, message.height, message.encoding, message.step,
                       bytes(message.data))
