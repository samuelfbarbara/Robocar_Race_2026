"""Missão ROS 2 com entradas de odometria, telemetria e visão."""
import logging
import math
from dataclasses import replace
from time import monotonic, sleep

from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool, String
from trekking_core.backend import LinkLostError, OdomSample
from trekking_core.odometry import Pose
from trekking_core.protocol import StatusFlags
from trekking_core.settings import (
    CONFIG_DIR,
    CmdVelType,
    load_bridge,
    load_gazebo,
    load_mission,
    load_navigation,
    load_ros2,
    load_vehicle,
)
from trekking_navigation.navigator import CircuitNavigator
from trekking_navigation.pose import OdomPose
from trekking_transport.node_runtime import NS_PER_S, now_s, run_node, stamp_ns
from trekking_transport.ros2 import READY_ODOM_COUNT, OdomReading, Ros2Backend

from trekking_interfaces.msg import EncoderStatus, PerceptionRequest, PerceptionResult

from .manager import TERMINAL_STATES, MissionManager
from .remote_perception import RemotePerception


class TopicTransport:
    def __init__(self, node, link, clock, real_timeout_s):
        self._node = node
        self._clock = clock
        self._real_timeout_s = real_timeout_s
        self._odom = None
        self._streak = 0
        self._stamped = link.cmd_vel_type is CmdVelType.TWIST_STAMPED
        self._cmd = node.create_publisher(TwistStamped if self._stamped else Twist, link.cmd_vel_topic, 1)
        node.create_subscription(Odometry, link.odom_topic, self._on_odom, qos_profile_sensor_data)

    def _on_odom(self, message):
        current_s = self.now_s()
        if current_s <= 0:
            return
        if message.child_frame_id != "rear_axle":
            self._node.get_logger().warning("Odometria esperada no frame rear_axle",
                                            throttle_duration_sec=2.0)
            return
        pose = message.pose.pose
        q = pose.orientation
        ns = stamp_ns(message.header.stamp)
        if ns <= 0 or (self._odom is not None and ns / NS_PER_S <= self._odom.sample.stamp_s):
            return
        if not math.isclose(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w, 1.0, abs_tol=0.01):
            return
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        sample = OdomSample(pose.position.x, pose.position.y, yaw, ns / NS_PER_S)
        real_s = monotonic()
        if self._odom is None or real_s - self._odom.received_real_s > self._real_timeout_s:
            self._streak = 0
        self._streak += 1
        self._odom = OdomReading(sample, current_s, real_s)

    def odom_ready(self, interval_s):
        return (self._streak >= READY_ODOM_COUNT and self.now_s() - self._odom.received_s <= interval_s
                and monotonic() - self._odom.received_real_s <= self._real_timeout_s)

    def publish_cmd(self, linear_m_s, angular_rad_s):
        twist = Twist()
        twist.linear.x = linear_m_s
        twist.angular.z = angular_rad_s
        if self._stamped:
            message = TwistStamped(twist=twist)
            message.header.stamp = self._node.get_clock().now().to_msg()
            message.header.frame_id = "rear_axle"
            self._cmd.publish(message)
        else:
            self._cmd.publish(twist)

    def latest_odom(self):
        return self._odom

    def now_s(self):
        return self._clock()

    def close(self):
        pass


class MissionBackend(Ros2Backend):
    def __init__(self, transport, bridge, vehicle, sim_timeout, require_status):
        super().__init__(transport, bridge, vehicle, monotonic, sim_timeout)
        self._status_timeout = bridge.link_timeout_s
        self._require_status = require_status
        self._reported = None

    def report(self, message):
        self._reported = monotonic(), StatusFlags(message.flags)

    @property
    def status_ready(self):
        return not self._require_status or (
            self._reported is not None and monotonic() - self._reported[0] <= self._status_timeout)

    def read_status(self):
        status = super().read_status()
        if not self.status_ready:
            raise LinkLostError("Sem status novo da ESP32")
        return replace(status, flags=self._reported[1]) if self._require_status else status


class MissionNode(Node):
    def __init__(self):
        super().__init__("mission")
        sim = self.get_parameter("use_sim_time").value
        self._mission_clock = (lambda: now_s(self)) if sim else monotonic
        self._last_tick = None
        self._last_advance_real = monotonic()
        self._sim_timeout = load_gazebo(CONFIG_DIR / "gazebo.json").link_timeout_real_s if sim else None
        bridge = load_bridge(CONFIG_DIR / "bridge.json")
        vehicle = load_vehicle(CONFIG_DIR / ("vehicle_sim.json" if sim else "vehicle.json"))
        nav = load_navigation(CONFIG_DIR / "navigation.json")
        config = load_mission(CONFIG_DIR / "mission.json")
        link = load_ros2(CONFIG_DIR / "ros2.json")
        self._period = 1 / bridge.command_rate_hz
        self._transport = TopicTransport(self, link, self._mission_clock, self._sim_timeout or bridge.link_timeout_s)
        self._backend = MissionBackend(self._transport, bridge, vehicle, self._sim_timeout,
                                       self.declare_parameter("require_hardware_status", not sim).value)
        self.create_subscription(EncoderStatus, "hardware/encoder_status", self._backend.report, 10)
        transient = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._state_pub = self.create_publisher(String, "mission/state", transient)
        request = self.create_publisher(PerceptionRequest, "perception/request", 1)
        self._perception = RemotePerception(request.publish, lambda: now_s(self),
                                            config.camera_stale_timeout_s, config.sign_vote_window_s)
        self.create_subscription(PerceptionResult, "perception/result", self._perception.accept, 10)
        self.create_subscription(Bool, "perception/ready", self._on_perception_ready, transient)
        start = nav.start_finish
        self._mission = MissionManager(config, self._backend, OdomPose(Pose(start.x_m, start.y_m, start.yaw_rad)),
                                       CircuitNavigator(nav, vehicle), self._perception, start, self._period)
        self._started = False
        self._perception_ready = False
        self._state = ""
        self._started_wait_s = monotonic()
        self._startup_timeout = self.declare_parameter("startup_timeout_s", 90.0).value
        self._max_duration = self.declare_parameter("max_duration_s", 0.0).value
        self._start_s = None
        self._flush_s = link.flush_real_s
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(self._period, self._tick, clock=self._steady_clock)
        self._publish_state("initializing")

    def _on_perception_ready(self, msg):
        self._perception_ready = msg.data

    def _tick(self):
        clock_s = self._mission_clock()
        if not self._started:
            self._backend.stop()
            if (self._transport.odom_ready(self._period * 4)
                    and self._backend.status_ready and self._perception_ready):
                self._mission.start(clock_s)
                self._started = True
                self._start_s = clock_s
                self._publish_state(self._mission.state.value)
            elif monotonic() - self._started_wait_s > self._startup_timeout:
                self._publish_state("failsafe")
                raise RuntimeError("Tempo limite de partida: confira odometria, visão e status da ESP32")
            return
        if self._mission.state in TERMINAL_STATES:
            self._perception_off()
            self._backend.stop()
            return
        if self._last_tick is not None and clock_s - self._last_tick < self._period * 0.9:
            if self._sim_timeout is not None and monotonic() - self._last_advance_real > self._sim_timeout:
                self._mission.abort(clock_s, "Relógio do Gazebo parou ou voltou")
                self._publish_state(self._mission.state.value)
            return
        self._last_tick = clock_s
        self._last_advance_real = monotonic()
        if self._max_duration > 0 and clock_s - self._start_s >= self._max_duration:
            self._mission.abort(clock_s, "Duração máxima da missão")
        else:
            self._mission.tick(clock_s)
        self._publish_state(self._mission.state.value)

    def _perception_off(self):
        if self._perception_ready:
            self._perception.invalidate()
            self._perception_ready = False

    def _publish_state(self, state):
        if state != self._state:
            self._state_pub.publish(String(data=state))
            self._state = state

    def stop(self):
        if self._started:
            self._mission.abort(self._mission_clock(), "Missão encerrada pelo operador")
            self._publish_state(self._mission.state.value)
        self._perception.invalidate()
        self._backend.stop()
        sleep(self._flush_s)


def main(args=None):
    logging.basicConfig(level=logging.INFO)
    run_node(MissionNode, args)
