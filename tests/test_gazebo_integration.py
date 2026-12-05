"""Missão completa no Gazebo. Opcional: só roda com `ROBOCAR_GAZEBO=1` e o ROS 2 carregado no ambiente."""
import importlib.util
import os
import re
import subprocess

import pytest
from trekking_core.settings import CONFIG_DIR

SCRIPT = CONFIG_DIR.parents[2] / "tools" / "run_gazebo_mission.sh"
MISSION_TIMEOUT_S = 600
FINISHED_PATTERN = re.compile(r"RESULT state=FINISHED reason=- elapsed_s=[\d.]+ corners=10 exit=0")

pytestmark = pytest.mark.skipif(
    os.environ.get("ROBOCAR_GAZEBO") != "1" or importlib.util.find_spec("rclpy") is None,
    reason="defina ROBOCAR_GAZEBO=1 e carregue /opt/ros/jazzy/setup.bash para rodar a missão no Gazebo")


def test_scripted_mission_finishes_in_gazebo():
    completed = subprocess.run(["bash", str(SCRIPT), "--signs", "scripted"], capture_output=True, text=True,
                               timeout=MISSION_TIMEOUT_S, check=False)
    assert completed.returncode == 0, completed.stdout[-2000:]
    assert FINISHED_PATTERN.search(completed.stdout), completed.stdout[-2000:]
