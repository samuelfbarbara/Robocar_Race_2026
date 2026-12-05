"""Nó de encoders do Gazebo: publica o `nav_msgs/Odometry` que a `hardware_interface` publica no robô real.

Lê as juntas das rodas traseiras de `/joint_states`, converte a posição em ticks de encoder e integra a pose do
eixo traseiro com a `WheelOdometry` da missão. Ao contrário do `/odom` do plugin `AckermannSteering`, que é
cinemático, a diferença das rodas traseiras enxerga o escorregamento em curva fechada
(`docs/contrato-ros2.md`, seção "No Gazebo").

Uso: `PYTHONPATH=src python tools/encoder_odom_node.py` com o ROS 2 carregado.
"""
import argparse
import math
import signal
import sys
from collections.abc import Sequence
from pathlib import Path

from trekking_core.odometry import Pose, WheelOdometry, normalize_angle_rad
from trekking_core.settings import CONFIG_DIR, VehicleConfig, load_vehicle

NS_PER_S = 1e-9
NODE_NAME = "encoder_odom"
ODOM_FRAME_ID = "odom"
BASE_FRAME_ID = "base_link"
QOS_DEPTH = 10
ORIGIN = Pose(0.0, 0.0, 0.0)
PUBLISH_PERIOD_S = 0.02
TIME_EPSILON_S = 1e-9


class JointEncoderOdometry:
    """Pose do eixo traseiro, no frame de largada `(0, 0, 0)`, a partir das posições das juntas das rodas traseiras."""

    def __init__(self, vehicle: VehicleConfig, left_joint: str, right_joint: str):
        self._ticks_per_rad = vehicle.encoder_ticks_per_rev / (2 * math.pi)
        self._wheel_radius_m = vehicle.wheel_radius_m
        self._left_joint = left_joint
        self._right_joint = right_joint
        self._odometry = WheelOdometry(vehicle, ORIGIN)
        self._step_m = 0.0
        self._yaw_step_rad = 0.0

    def update(self, names: Sequence[str], positions_rad: Sequence[float]) -> Pose | None:
        """Devolve a pose depois desta mensagem, ou `None` se alguma das duas juntas não está em `names`.

        A primeira mensagem completa só ancora os contadores e devolve a origem.
        """
        if self._left_joint not in names or self._right_joint not in names:
            return None
        left_rad = positions_rad[names.index(self._left_joint)]
        right_rad = positions_rad[names.index(self._right_joint)]
        previous = self._odometry.pose
        pose = self._odometry.update(round(left_rad * self._ticks_per_rad), round(right_rad * self._ticks_per_rad))
        yaw_step_rad = normalize_angle_rad(pose.yaw_rad - previous.yaw_rad)
        mid_yaw_rad = previous.yaw_rad + yaw_step_rad / 2
        step_m = ((pose.x_m - previous.x_m) * math.cos(mid_yaw_rad)
                  + (pose.y_m - previous.y_m) * math.sin(mid_yaw_rad))
        self._step_m += step_m
        self._yaw_step_rad += yaw_step_rad
        return pose

    def twist(self, dt_s: float) -> tuple[float, float]:
        """`(v em m/s, ω em rad/s)` da variação acumulada desde a chamada anterior, que durou `dt_s`."""
        if dt_s <= 0:
            raise ValueError(f"dt_s deve ser positivo, recebi {dt_s}")
        step_m, yaw_step_rad = self._step_m, self._yaw_step_rad
        self._step_m = self._yaw_step_rad = 0.0
        return step_m / dt_s, yaw_step_rad / dt_s


class PublishGate:
    """Deixa passar no máximo uma publicação a cada `period_s` de tempo simulado; a primeira sempre passa."""

    def __init__(self, period_s: float):
        self._period_s = period_s
        self._last_s: float | None = None

    def ready(self, stamp_s: float) -> bool:
        if self._last_s is not None and stamp_s - self._last_s < self._period_s - TIME_EPSILON_S:
            return False
        self._last_s = stamp_s
        return True


def _parse_args(argv: Sequence[str] | None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--vehicle", type=Path, default=CONFIG_DIR / "vehicle_sim.json")
    parser.add_argument("--left-joint", default="junta_roda_traseira_esquerda")
    parser.add_argument("--right-joint", default="junta_roda_traseira_direita")
    parser.add_argument("--joint-states", default="/joint_states")
    parser.add_argument("--odom", default="/wheel_odom")
    return parser.parse_args(argv)


def main(argv: Sequence[str] | None = None) -> int:
    args = _parse_args(argv)
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import JointState

    encoders = JointEncoderOdometry(load_vehicle(args.vehicle), args.left_joint, args.right_joint)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node(NODE_NAME, parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    publisher = node.create_publisher(
        Odometry, args.odom,
        QoSProfile(depth=QOS_DEPTH, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE))
    gate = PublishGate(PUBLISH_PERIOD_S)
    last_published_s: list[float] = []

    def on_joints(message) -> None:
        pose = encoders.update(message.name, message.position)
        if pose is None:
            return
        stamp_s = message.header.stamp.sec + message.header.stamp.nanosec * NS_PER_S
        if not gate.ready(stamp_s):
            return
        odometry = Odometry()
        odometry.header.stamp = message.header.stamp
        odometry.header.frame_id = ODOM_FRAME_ID
        odometry.child_frame_id = BASE_FRAME_ID
        odometry.pose.pose.position.x = pose.x_m
        odometry.pose.pose.position.y = pose.y_m
        odometry.pose.pose.orientation.z = math.sin(pose.yaw_rad / 2)
        odometry.pose.pose.orientation.w = math.cos(pose.yaw_rad / 2)
        if last_published_s:
            odometry.twist.twist.linear.x, odometry.twist.twist.angular.z = encoders.twist(
                stamp_s - last_published_s[0])
        last_published_s[:] = [stamp_s]
        publisher.publish(odometry)

    node.create_subscription(JointState, args.joint_states, on_joints, qos_profile_sensor_data)
    for signal_number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signal_number, lambda *_: rclpy.try_shutdown())
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
