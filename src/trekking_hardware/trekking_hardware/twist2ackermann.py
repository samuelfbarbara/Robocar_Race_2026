"""Assina cmd_vel e publica um setpoint Ackermann atômico."""
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node
from trekking_core.settings import CONFIG_DIR, CmdVelType, load_ros2, load_vehicle
from trekking_transport.node_runtime import run_node, stamp_ns

from trekking_interfaces.msg import AckermannSetpoint

from .ackermann import translate


class Twist2Ackermann(Node):
    def __init__(self):
        super().__init__("twist2ackermann")
        directory = CONFIG_DIR
        self._vehicle = load_vehicle(directory / self.declare_parameter("vehicle_file", "vehicle.json").value)
        link = load_ros2(directory / "ros2.json")
        self._publisher = self.create_publisher(AckermannSetpoint, "drive/ackermann", 1)
        stamped = link.cmd_vel_type is CmdVelType.TWIST_STAMPED
        self.create_subscription(TwistStamped if stamped else Twist, link.cmd_vel_topic,
                                 self._on_stamped if stamped else self._on_twist, 1)

    def _on_stamped(self, message):
        self._on_twist(message.twist, message.header.stamp)

    def _on_twist(self, message, source_stamp=None):
        try:
            speed, steer, left, right = translate(message.linear.x, message.angular.z, self._vehicle)
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=1.0)
            return
        out = AckermannSetpoint(speed_m_s=speed, steer_rad=steer, left_rad_s=left, right_rad_s=right)
        out.header.stamp = self.get_clock().now().to_msg()
        if source_stamp is not None:
            if not 0 < stamp_ns(source_stamp) <= stamp_ns(out.header.stamp):
                return
            out.header.stamp = source_stamp
        out.header.frame_id = "rear_axle"
        self._publisher.publish(out)


def main(args=None):
    run_node(Twist2Ackermann, args)
