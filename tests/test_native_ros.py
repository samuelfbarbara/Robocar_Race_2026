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
