"""Sequência de largada da arena em tempo simulado."""
import logging
from pathlib import Path
from time import sleep

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from trekking_core.settings import CONFIG_DIR, load_gazebo
from trekking_transport.node_runtime import now_s, run_node

from .gazebo_harness import (
    DEFAULT_SCENARIO_PATH,
    TrafficLightSequencer,
    load_gazebo_scenario,
    run_gz_command,
)


class TrafficSequence(Node):
    def __init__(self):
        super().__init__("traffic_sequence")
        scenario_path = Path(self.declare_parameter("scenario_file", str(DEFAULT_SCENARIO_PATH)).value)
        config = load_gazebo(CONFIG_DIR / "gazebo.json")
        self._sequence = TrafficLightSequencer(load_gazebo_scenario(scenario_path).traffic_light,
                                              config.world_name, self._wait_until, run_gz_command)
        self._started = False
        self.create_subscription(String, "mission/state", self._on_state,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def _wait_until(self, deadline_s, real_timeout_s):
        if now_s(self) < deadline_s:
            sleep(min(real_timeout_s, 0.02))
        return now_s(self) >= deadline_s

    def _on_state(self, msg):
        if msg.data == "wait_traffic_light" and not self._started:
            self._started = True
            self._sequence.start(now_s(self))

    def stop(self):
        self._sequence.stop()


def main(args=None):
    logging.basicConfig(level=logging.INFO)
    run_node(TrafficSequence, args)
