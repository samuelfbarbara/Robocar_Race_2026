"""Integração por DDS com telemetria e visão simuladas, sem comunicação com hardware."""
import os
from time import monotonic

import pytest

if os.environ.get("TREKKING_ROS_TEST") != "1":
    pytest.skip("Carregue o overlay e rode com TREKKING_ROS_TEST=1", allow_module_level=True)

def test_green_controls_drive_and_hardware_fault_stops_it(caplog):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import Bool, String
    from trekking_hardware.odometry_node import EncoderOdometry
    from trekking_hardware.twist2ackermann import Twist2Ackermann
    from trekking_mission.node import MissionNode

    from trekking_interfaces.msg import AckermannSetpoint, EncoderStatus, PerceptionRequest, PerceptionResult

    rclpy.init()
    executor = SingleThreadedExecutor()
    fake = Node("trekking_test_io")
    mission = MissionNode()
    odometry = EncoderOdometry()
    translator = Twist2Ackermann()
    nodes = (fake, mission, odometry, translator)
    for node in nodes:
        executor.add_node(node)
    transient = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    ready = fake.create_publisher(Bool, "perception/ready", transient)
    results = fake.create_publisher(PerceptionResult, "perception/result", 10)
    telem = fake.create_publisher(EncoderStatus, "hardware/encoder_status", 10)
    received = {"states": [], "odom": [], "setpoints": []}
    fake.create_subscription(String, "mission/state", lambda m: received["states"].append(m.data), transient)
    fake.create_subscription(Odometry, "/odom", received["odom"].append, 10)
    fake.create_subscription(AckermannSetpoint, "drive/ackermann", received["setpoints"].append, 10)
    green = False
    flags = 0
    sequence = 0

    def perception(request):
        if request.mode == PerceptionRequest.OFF:
            return
        msg = PerceptionResult(token=request.token, mode=request.mode,
                               has_light=request.mode == PerceptionRequest.TRAFFIC_LIGHT, start_authorized=green)
        msg.header.stamp = fake.get_clock().now().to_msg()
        results.publish(msg)

    def status():
        nonlocal sequence
        sequence = (sequence + 1) % 256
        msg = EncoderStatus(sequence=sequence, flags=flags)
        msg.header.stamp = fake.get_clock().now().to_msg()
        telem.publish(msg)

    def spin_until(predicate):
        deadline = monotonic() + 8
        while not predicate() and monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
        assert predicate(), received["states"]

    fake.create_subscription(PerceptionRequest, "perception/request", perception, 10)
    fake.create_timer(0.02, status)
    ready.publish(Bool(data=True))
    try:
        spin_until(lambda: "wait_traffic_light" in received["states"] and received["setpoints"] and received["odom"])
        assert received["odom"][-1].child_frame_id == "rear_axle"
        assert all(msg.speed_m_s == 0 for msg in received["setpoints"])
        green = True
        spin_until(lambda: any(msg.speed_m_s > 0 for msg in received["setpoints"]))
        flags = EncoderStatus.ENCODER_FAULT
        spin_until(lambda: "failsafe" in received["states"] and received["setpoints"][-1].speed_m_s == 0)
        assert "reason=encoder_fault" in caplog.text
    finally:
        for node in nodes:
            executor.remove_node(node)
            node.destroy_node()
        executor.shutdown()
        rclpy.try_shutdown()


def test_delayed_sign_is_kept_within_vote_window_but_previous_request_is_discarded():
    from trekking_mission.remote_perception import RemotePerception
    from trekking_perception.perception import PerceptionMode

    from trekking_interfaces.msg import PerceptionResult

    requests = []
    client = RemotePerception(requests.append, lambda: 10.0, heartbeat_age_s=0.5, observation_age_s=2.0)
    assert client.step(PerceptionMode.SIGNS, 10.0) is None
    request = requests[-1]
    result = PerceptionResult(token=request.token, mode=request.mode, has_sign=True,
                              route="left", confidence=0.95, reason="accepted")
    result.header.stamp.sec = 9
    client.accept(result)
    assert client.step(PerceptionMode.SIGNS, 10.0).sign.route.value == "left"
    client.invalidate()
    client.step(PerceptionMode.SIGNS, 10.0)
    result.header.stamp.nanosec = 200_000_000
    client.accept(result)
    assert client.step(PerceptionMode.SIGNS, 10.0) is None


def test_bridge_forwards_the_three_ros_targets_to_the_same_i2c_packet(monkeypatch):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from trekking_core.protocol import DriveMode, StatusFlags, StatusPacket, decode_command, encode_status
    from trekking_hardware.bridge_node import Esp32Bridge

    from trekking_interfaces.msg import AckermannSetpoint

    writes = []

    class SimulatedBus:
        sequence = 0

        def write(self, address, data):
            writes.append((address, data))

        def write_read(self, address, data, read_size):
            assert (address, data, read_size) == (0x42, b"\x01", 13)
            self.sequence = (self.sequence + 1) % 256
            return encode_status(StatusPacket(self.sequence, StatusFlags.THREE_AXIS_COMMAND, 0, 0))

        def close(self):
            pass

    monkeypatch.setattr("trekking_hardware.bridge_node.SmbusI2cBus", lambda *_: SimulatedBus())
    rclpy.init(args=["--ros-args", "-p", "enable_motion:=true"])
    executor = SingleThreadedExecutor()
    publisher_node = rclpy.create_node("trekking_test_setpoint")
    bridge = Esp32Bridge()
    executor.add_node(publisher_node)
    executor.add_node(bridge)
    publisher = publisher_node.create_publisher(AckermannSetpoint, "/drive/ackermann", 1)
    msg = AckermannSetpoint(speed_m_s=0.63, left_rad_s=3.25, right_rad_s=6.5, steer_rad=-0.2)
    try:
        deadline = monotonic() + 5
        while monotonic() < deadline:
            msg.header.stamp = publisher_node.get_clock().now().to_msg()
            publisher.publish(msg)
            executor.spin_once(timeout_sec=0.02)
            if writes and decode_command(writes[-1][1]).left_rad_s == msg.left_rad_s:
                break
        assert writes
        address, payload = writes[-1]
        command = decode_command(payload)
        assert (address, len(payload), command.mode) == (0x42, 15, DriveMode.WHEEL_SPEEDS_AND_STEER)
        assert (command.left_rad_s, command.right_rad_s, command.steer_rad) == pytest.approx(
            (msg.left_rad_s, msg.right_rad_s, msg.steer_rad))
    finally:
        bridge.stop()
        for node in (bridge, publisher_node):
            executor.remove_node(node)
            node.destroy_node()
        executor.shutdown()
        rclpy.try_shutdown()
