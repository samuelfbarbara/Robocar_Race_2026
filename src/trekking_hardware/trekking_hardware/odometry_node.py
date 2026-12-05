"""Publica Odometry e opcionalmente TF para o centro do eixo traseiro."""
import math

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster
from trekking_core.protocol import StatusFlags, wrap_int32
from trekking_core.settings import CONFIG_DIR, load_bridge, load_vehicle
from trekking_transport.node_runtime import run_node, stamp_ns

from trekking_interfaces.msg import EncoderStatus

from .encoder_estimate import EncoderEstimate


class EncoderOdometry(Node):
    def __init__(self):
        super().__init__("encoder_odometry")
        source = self.declare_parameter("source", "esp32").value
        if source not in ("esp32", "joint_states"):
            raise ValueError("source deve ser esp32 ou joint_states")
        self._simulation = source == "joint_states"
        file = self.declare_parameter("vehicle_file", "vehicle.json").value
        vehicle = load_vehicle(CONFIG_DIR / file)
        self._odom_frame = self.declare_parameter("odom_frame", "odom").value
        self._child_frame = self.declare_parameter("base_frame", "rear_axle").value
        self._tf = TransformBroadcaster(self) if self.declare_parameter("publish_tf", True).value else None
        self._publisher = self.create_publisher(Odometry, "/odom", 10)
        self._estimate = EncoderEstimate(vehicle)
        self._ticks_per_rad = vehicle.encoder_ticks_per_rev / math.tau
        self._left_joint = self.declare_parameter("left_joint", "junta_roda_traseira_esquerda").value
        self._right_joint = self.declare_parameter("right_joint", "junta_roda_traseira_direita").value
        if source == "esp32":
            self.create_subscription(EncoderStatus, "hardware/encoder_status", self._on_encoders, 10)
        else:
            self.create_subscription(JointState, "/joint_states", self._on_joints, qos_profile_sensor_data)
        self._publish_period_ns = round(1e9 / load_bridge(CONFIG_DIR / "bridge.json").command_rate_hz)
        self._last_publish_ns = 0

    def _on_encoders(self, message):
        if message.flags & int(StatusFlags.ENCODER_FAULT):
            return
        self._update(message.header.stamp, message.left_ticks, message.right_ticks)

    def _on_joints(self, message):
        positions = dict(zip(message.name, message.position))
        left, right = positions.get(self._left_joint), positions.get(self._right_joint)
        if left is not None and right is not None and math.isfinite(left) and math.isfinite(right):
            self._update(message.header.stamp, wrap_int32(round(left * self._ticks_per_rad)),
                         wrap_int32(round(right * self._ticks_per_rad)))

    def _update(self, stamp, left, right):
        ns = stamp_ns(stamp)
        estimate = self._estimate.update(left, right, ns)
        if estimate is None:
            return
        if self._simulation and self._last_publish_ns and ns - self._last_publish_ns < self._publish_period_ns - 1:
            return
        self._last_publish_ns = ns
        pose, speed, yaw_rate = estimate
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self._odom_frame
        msg.child_frame_id = self._child_frame
        msg.pose.pose.position.x = pose.x_m
        msg.pose.pose.position.y = pose.y_m
        msg.pose.pose.orientation.z = math.sin(pose.yaw_rad / 2)
        msg.pose.pose.orientation.w = math.cos(pose.yaw_rad / 2)
        msg.twist.twist.linear.x = speed
        msg.twist.twist.angular.z = yaw_rate
        self._publisher.publish(msg)
        if self._tf is not None:
            tf = TransformStamped(header=msg.header, child_frame_id=msg.child_frame_id)
            tf.transform.translation.x = pose.x_m
            tf.transform.translation.y = pose.y_m
            tf.transform.rotation = msg.pose.pose.orientation
            self._tf.sendTransform(tf)


def main(args=None):
    run_node(EncoderOdometry, args)
