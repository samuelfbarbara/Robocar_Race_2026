"""Zera o comando no Gazebo se o publicador de cmd_vel deixar de atualizar."""
import math
from time import monotonic

from geometry_msgs.msg import Twist, TwistStamped
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from trekking_core.settings import CONFIG_DIR, CmdVelType, load_bridge, load_ros2
from trekking_transport.node_runtime import NS_PER_S, run_node, stamp_ns


class SimulationWatchdog(Node):
    def __init__(self):
        super().__init__("simulation_watchdog")
        config = load_bridge(CONFIG_DIR / "bridge.json")
        link = load_ros2(CONFIG_DIR / "ros2.json")
        self._timeout = config.esp32_watchdog_timeout_s
        self._command = Twist()
        self._last = float("-inf")
        self._publisher = self.create_publisher(Twist, "/simulation/cmd_vel", 1)
        stamped = link.cmd_vel_type is CmdVelType.TWIST_STAMPED
        self.create_subscription(TwistStamped if stamped else Twist, link.cmd_vel_topic,
                                 self._on_stamped if stamped else self._on_command, 1)
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1 / config.command_rate_hz, self._tick, clock=self._steady_clock)

    def _on_stamped(self, msg):
        age = (self.get_clock().now().nanoseconds - stamp_ns(msg.header.stamp)) / NS_PER_S
        if 0 <= age <= self._timeout:
            self._on_command(msg.twist)

    def _on_command(self, msg):
        if math.isfinite(msg.linear.x) and math.isfinite(msg.angular.z):
            self._command = msg
            self._last = monotonic()

    def _tick(self):
        self._publisher.publish(self._command if monotonic() - self._last <= self._timeout else Twist())

    def stop(self):
        self._publisher.publish(Twist())


def main(args=None):
    run_node(SimulationWatchdog, args)
