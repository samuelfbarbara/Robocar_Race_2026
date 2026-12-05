"""Processa o detector requisitado pela missão e devolve leituras correlacionadas."""
from logging import INFO, basicConfig

from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool
from trekking_core.settings import (
    CONFIG_DIR,
    check_mission_compatibility,
    load_camera,
    load_mission,
    load_navigation,
    load_traffic_light,
    load_vision,
)
from trekking_transport.node_runtime import NS_PER_S, now_s, run_node

from trekking_interfaces.msg import PerceptionRequest, PerceptionResult

from .camera.realsense import RealSenseCamera
from .perception import DetectorProcessor, PerceptionMode
from .ros_camera import ros_camera
from .signs.factory import build_sign_detector
from .threaded_perception import ThreadedPerception
from .traffic_light import TrafficLightDetector

MODES = {
    PerceptionRequest.TRAFFIC_LIGHT: PerceptionMode.TRAFFIC_LIGHT,
    PerceptionRequest.SIGNS: PerceptionMode.SIGNS,
}


class PerceptionNode(Node):
    def __init__(self):
        super().__init__("perception")
        camera = load_camera(CONFIG_DIR / "camera.json")
        mission = load_mission(CONFIG_DIR / "mission.json")
        traffic = load_traffic_light(CONFIG_DIR / "traffic_light.json")
        detector = build_sign_detector(load_vision(CONFIG_DIR / "vision.json"), CONFIG_DIR.parent)
        check_mission_compatibility(mission, load_navigation(CONFIG_DIR / "navigation.json"), detector.confidence)
        source = self.declare_parameter("camera_source", "realsense").value
        if source not in ("realsense", "ros"):
            raise ValueError("camera_source deve ser realsense ou ros")
        self._clock_s = lambda: now_s(self)
        self._worker = ThreadedPerception(
            ros_camera(self, camera) if source == "ros" else RealSenseCamera(camera, self._clock_s),
            DetectorProcessor(TrafficLightDetector(traffic), detector, camera),
            self._clock_s, mission.perception_join_timeout_s)
        self._token = None
        self._results = self.create_publisher(PerceptionResult, "perception/result", 2)
        self._ready = self.create_publisher(Bool, "perception/ready",
                                            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(PerceptionRequest, "perception/request", self._request, 1)
        self._worker.start()
        self._ready_state = False
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.1, self._publish_ready, clock=self._steady_clock)

    def _publish_ready(self):
        ready = self._worker.camera_ready
        if ready != self._ready_state:
            self._ready_state = ready
            self._ready.publish(Bool(data=ready))

    def _request(self, request):
        if request.token != self._token or request.mode == PerceptionRequest.OFF:
            self._token = request.token
            self._worker.invalidate()
        mode = MODES.get(request.mode)
        if mode is None:
            return
        out = PerceptionResult(token=request.token, mode=request.mode)
        try:
            sample = self._worker.step(mode, self._clock_s())
        except Exception as exc:  # noqa: BLE001 - encaminha falhas de driver e inferência à missão
            self.get_logger().error(f"Percepção falhou: {exc}", throttle_duration_sec=1.0)
            out.error = str(exc) or type(exc).__name__
            self._results.publish(out)
            return
        if sample is None:
            return
        out.header.stamp = Time(nanoseconds=round(sample.stamp_s * NS_PER_S)).to_msg()
        if sample.light is not None:
            out.has_light = True
            out.start_authorized = sample.light.start_authorized
        if sample.sign is not None:
            out.has_sign = True
            out.route = sample.sign.route.value if sample.sign.route else ""
            out.confidence = sample.sign.score
            out.reason = sample.sign.reason
        if sample.sign_depth_m is not None:
            out.has_depth = True
            out.depth_m = sample.sign_depth_m
        self._results.publish(out)

    def stop(self):
        self._worker.close()


def main(args=None):
    basicConfig(level=INFO)
    run_node(PerceptionNode, args)
