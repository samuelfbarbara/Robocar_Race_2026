"""`RclpyTransport` contra um nó de teste em ROS 2 real. Opcional: `ROBOCAR_ROS2=1`, ROS 2 carregado e `ROS_DOMAIN_ID` isolado."""
import dataclasses
import importlib.util
import math
import os
import threading
import time

import pytest
from trekking_core.settings import CmdVelType
from trekking_transport.ros2 import RclpyTransport

pytestmark = pytest.mark.skipif(
    os.environ.get("ROBOCAR_ROS2") != "1" or importlib.util.find_spec("rclpy") is None,
    reason="defina ROBOCAR_ROS2=1, ROS_DOMAIN_ID isolado e carregue /opt/ros/jazzy/setup.bash")

CMD_TOPIC = "/robocar_test/cmd_vel"
ODOM_TOPIC = "/robocar_test/odom"
WAIT_S = 10.0
ODOM_PERIOD_S = 0.02
YAW_TOLERANCE_RAD = 1e-6
STAMP_TOLERANCE_S = 5.0
POSE = (1.5, -2.0, 0.7)


class TestNode:
    """Nó em contexto próprio: publica `/odom` e grava os `/cmd_vel` recebidos, no tipo pedido."""

    __test__ = False

    def __init__(self, cmd_type):
        import rclpy
        from nav_msgs.msg import Odometry
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor

        self._odometry_type = Odometry
        self._context = Context()
        self._context.init()
        self._node = rclpy.create_node("robocar_integration_test", context=self._context)
        self.commands = []
        self._publisher = self._node.create_publisher(Odometry, ODOM_TOPIC, 10)
        self._node.create_subscription(cmd_type, CMD_TOPIC, self.commands.append, 10)
        self._executor = SingleThreadedExecutor(context=self._context)
        self._executor.add_node(self._node)
        self._thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._thread.start()

    def publish_odom(self, x_m, y_m, yaw_rad):
        message = self._odometry_type()
        message.header.stamp = self._node.get_clock().now().to_msg()
        message.pose.pose.position.x = x_m
        message.pose.pose.position.y = y_m
        message.pose.pose.orientation.z = math.sin(yaw_rad / 2)
        message.pose.pose.orientation.w = math.cos(yaw_rad / 2)
        self._publisher.publish(message)

    def publish_odom_until(self, condition):
        deadline_s = time.monotonic() + WAIT_S
        while not condition():
            assert time.monotonic() < deadline_s, "condição não alcançada a tempo"
            self.publish_odom(*POSE)
            time.sleep(ODOM_PERIOD_S)

    def wait_for_command(self, condition):
        deadline_s = time.monotonic() + WAIT_S
        while not any(condition(command) for command in list(self.commands)):
            assert time.monotonic() < deadline_s, "comando não chegou a tempo"
            time.sleep(ODOM_PERIOD_S)

    def close(self):
        self._executor.shutdown()
        self._thread.join()
        self._node.destroy_node()
        self._context.try_shutdown()


@pytest.fixture(params=[CmdVelType.TWIST, CmdVelType.TWIST_STAMPED])
def rig(request, ros2_config):
    from geometry_msgs.msg import Twist, TwistStamped

    link = dataclasses.replace(ros2_config, cmd_vel_topic=CMD_TOPIC, odom_topic=ODOM_TOPIC, cmd_vel_type=request.param)
    node = TestNode(TwistStamped if request.param is CmdVelType.TWIST_STAMPED else Twist)
    transport = RclpyTransport(link, None)
    yield node, transport, request.param
    transport.close()
    node.close()


def twist_of(message):
    return message.twist if hasattr(message, "twist") else message


def test_odom_arrives_with_the_yaw_from_the_quaternion(rig):
    node, transport, _ = rig
    node.publish_odom_until(lambda: transport.latest_odom() is not None)
    sample = transport.latest_odom().sample
    assert (sample.x_m, sample.y_m) == pytest.approx(POSE[:2])
    assert sample.yaw_rad == pytest.approx(POSE[2], abs=YAW_TOLERANCE_RAD)


def test_commands_are_delivered_in_the_configured_type_and_close_publishes_zero(rig):
    node, transport, cmd_vel_type = rig
    node.publish_odom_until(lambda: transport.latest_odom() is not None)
    transport.publish_cmd(0.3, 0.2)
    node.wait_for_command(lambda message: twist_of(message).linear.x == pytest.approx(0.3))
    command = next(message for message in node.commands if twist_of(message).linear.x == pytest.approx(0.3))
    assert twist_of(command).angular.z == pytest.approx(0.2)
    if cmd_vel_type is CmdVelType.TWIST_STAMPED:
        assert command.header.frame_id == "base_link"
        stamp_s = command.header.stamp.sec + command.header.stamp.nanosec * 1e-9
        assert abs(time.time() - stamp_s) < STAMP_TOLERANCE_S
    transport.close()
    node.wait_for_command(lambda message: twist_of(message).linear.x == 0.0 and twist_of(message).angular.z == 0.0)
    assert twist_of(node.commands[-1]).linear.x == 0.0 and twist_of(node.commands[-1]).angular.z == 0.0
