import json
import os
import re
import signal
import subprocess
import sys
import threading
from time import monotonic

import pytest
import trekking_tools.__main__ as cli
from trekking_core.settings import CONFIG_DIR

from trekking_mission import MissionState

ROOT = CONFIG_DIR.parents[2]
DEFAULT_SCENARIO = CONFIG_DIR / "scenarios" / "mock_default.json"
RESULT_PATTERN = re.compile(r"RESULT state=(\w+) reason=(\S+) elapsed_s=([\d.]+) corners=(\d+) exit=(\d+)( esp32_mode=\w+)?")
LIMIT_CONFIG_KEYS = ("max_speed_m_s", "max_wheel_rad_s", "encoder_ticks_per_rev")
SUBPROCESS_TIMEOUT_S = 60
SIGTERM_EXIT_DEADLINE_S = 6
STARTED_MARKER = "mission_started"
STUCK_MARKER = "PROCESSING"
HARNESS_WATCHDOG_S = 30
STUCK_DRIVER = """
import sys
from trekking_tools.__main__ import main
from trekking_tools.offline import ScenarioProcessor

original = ScenarioProcessor.process

def announcing(self, frame, mode):
    print("PROCESSING", flush=True)
    return original(self, frame, mode)

ScenarioProcessor.process = announcing
sys.exit(main(sys.argv[1:]))
"""


def subprocess_env():
    return {**os.environ, "PYTHONPATH": os.pathsep.join(str(p) for p in sorted((ROOT / "src").iterdir())), "PYTHONDONTWRITEBYTECODE": "1"}


def run_cli(*args, timeout=SUBPROCESS_TIMEOUT_S):
    return subprocess.run([sys.executable, "-m", "trekking_tools", *args], cwd=ROOT, env=subprocess_env(),
                          capture_output=True, text=True, timeout=timeout, stdin=subprocess.DEVNULL, check=False)


def result_line(stdout):
    lines = [line for line in stdout.splitlines() if line.startswith("RESULT ")]
    assert len(lines) == 1, stdout
    return RESULT_PATTERN.fullmatch(lines[0]), lines[0]


def start_cli(args, driver=None):
    command = [sys.executable, *(["-c", driver] if driver else ["-m", "trekking_tools"]), *args]
    process = subprocess.Popen(command, cwd=ROOT, env=subprocess_env(), stdin=subprocess.DEVNULL,
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    process.watchdog = threading.Timer(HARNESS_WATCHDOG_S, process.kill)
    process.watchdog.start()
    return process


def wait_for_line(stream, marker):
    for line in stream:
        if marker in line:
            return
    pytest.fail(f"o processo terminou sem emitir {marker!r}")


def finish(process):
    try:
        stdout, stderr = process.communicate(timeout=SUBPROCESS_TIMEOUT_S)
    finally:
        process.watchdog.cancel()
    return stdout, stderr


def test_mock_in_simulated_time_finishes_with_the_summary_line():
    completed = run_cli("--mode", "mock", "--time", "sim")
    match, line = result_line(completed.stdout)
    assert completed.returncode == 0, completed.stderr
    assert match and match.group(1) == "FINISHED" and match.group(2) == "-" and match.group(4) == "10"
    assert line.endswith("exit=0 esp32_mode=STOP_ESTOP")


def test_check_config_mock_lists_the_validated_files_and_exits_0():
    completed = run_cli("--mode", "mock", "--check-config")
    assert completed.returncode == 0, completed.stderr
    assert completed.stdout.splitlines()[-1] == "CONFIG OK" and "vehicle_sim.json OK" in completed.stdout


def test_check_config_esp32_names_the_three_missing_vehicle_values_and_exits_2(config_dir_with_pending_vehicle):
    completed = run_cli("--mode", "esp32", "--check-config", "--config-dir", str(config_dir_with_pending_vehicle))
    assert completed.returncode == 2
    assert completed.stderr.startswith("CONFIG ERROR") and all(key in completed.stderr for key in LIMIT_CONFIG_KEYS)


def test_check_config_esp32_with_the_real_vehicle_exits_0():
    completed = run_cli("--mode", "esp32", "--check-config")
    assert completed.returncode == 0, completed.stderr
    assert completed.stdout.splitlines()[-1] == "CONFIG OK" and "vehicle.json OK" in completed.stdout


def test_check_config_rejects_a_sign_confidence_below_the_detector_threshold(tmp_path):
    config_dir = tmp_path / "config"
    config_dir.mkdir()
    for source in CONFIG_DIR.rglob("*.json"):
        target = config_dir / source.relative_to(CONFIG_DIR)
        target.parent.mkdir(exist_ok=True)
        target.write_text(source.read_text(encoding="utf-8"), encoding="utf-8")
    mission_path = config_dir / "mission.json"
    mission = json.loads(mission_path.read_text(encoding="utf-8"))
    mission["sign_min_confidence"] = 0.3
    mission_path.write_text(json.dumps(mission), encoding="utf-8")
    completed = run_cli("--mode", "mock", "--check-config", "--config-dir", str(config_dir))
    assert completed.returncode == 2 and "sign_min_confidence" in completed.stderr


@pytest.mark.parametrize("argv", [
    ["--mode", "esp32", "--time", "sim"],
    ["--mode", "esp32", "--scenario", "x.json"],
    ["--mode", "gazebo", "--time", "sim"],
    ["--mode", "ros2", "--time", "sim"],
    ["--mode", "ros2", "--scenario", "x.json"],
    ["--mode", "mock", "--max-duration-s", "0"],
])
def test_usage_errors_exit_with_2_before_anything_is_built(argv):
    with pytest.raises(SystemExit) as exit_info:
        cli.main(argv)
    assert exit_info.value.code == 2


@pytest.mark.parametrize("mode, builder", [("esp32", "build_esp32_app"), ("ros2", "build_ros2_app")])
def test_the_real_car_modes_refuse_to_run_without_yes_when_stdin_is_not_interactive(monkeypatch, capsys, mode,
                                                                                    builder):
    monkeypatch.setattr(cli, builder, lambda *args: pytest.fail("o carro não pode ser montado"))
    monkeypatch.setattr(sys.stdin, "isatty", lambda: False)
    assert cli.main(["--mode", mode]) == 2
    assert "--yes" in capsys.readouterr().err


@pytest.mark.parametrize("mode", ["esp32", "ros2"])
@pytest.mark.parametrize("answer, expected_exit", [("SIM", 0), ("nao", 2), ("sim", 2)])
def test_the_real_car_confirmation_needs_the_exact_word(monkeypatch, mode, answer, expected_exit):
    monkeypatch.setattr(cli, "_run", lambda args: 0)
    monkeypatch.setattr(sys.stdin, "isatty", lambda: True)
    monkeypatch.setattr("builtins.input", lambda prompt: answer)
    assert cli.main(["--mode", mode]) == expected_exit


@pytest.mark.parametrize("mode", ["esp32", "ros2"])
def test_yes_skips_the_confirmation(monkeypatch, mode):
    monkeypatch.setattr(cli, "_run", lambda args: 0)
    monkeypatch.setattr("builtins.input", lambda prompt: pytest.fail("não deveria perguntar"))
    assert cli.main(["--mode", mode, "--yes"]) == 0


def test_the_result_line_has_no_esp32_mode_outside_the_mock():
    summary = cli.RunSummary(MissionState.FINISHED, None, 12.0, 4, 0, None)
    assert cli._format_result(summary) == "RESULT state=FINISHED reason=- elapsed_s=12.00 corners=4 exit=0"


def test_sigterm_in_real_time_stops_the_car_and_exits_with_3():
    process = start_cli(["--mode", "mock", "--time", "real", "--max-duration-s", "30"])
    wait_for_line(process.stderr, STARTED_MARKER)
    process.send_signal(signal.SIGTERM)
    stdout, _ = finish(process)
    match, line = result_line(stdout)
    assert process.returncode == 3
    assert match.group(2) == "aborted" and line.endswith("esp32_mode=STOP_ESTOP")


def test_sigterm_with_a_stuck_processor_still_exits_with_3_in_under_6_seconds(tmp_path):
    scenario = json.loads(DEFAULT_SCENARIO.read_text(encoding="utf-8"))
    scenario.update(inference_latency_s=30.0, max_duration_s=60.0)
    scenario_path = tmp_path / "stuck.json"
    scenario_path.write_text(json.dumps(scenario), encoding="utf-8")
    process = start_cli(["--mode", "mock", "--time", "real", "--scenario", str(scenario_path)], driver=STUCK_DRIVER)
    wait_for_line(process.stdout, STUCK_MARKER)
    sent_at_s = monotonic()
    process.send_signal(signal.SIGTERM)
    stdout, stderr = finish(process)
    assert process.returncode == 3
    assert monotonic() - sent_at_s < SIGTERM_EXIT_DEADLINE_S
    assert "não terminaram" in stderr and "reason=aborted" in stdout


@pytest.mark.parametrize("argv", [["--mode", "mock", "--time", "sim"], ["--mode", "mock", "--check-config"]])
def test_the_mock_mode_never_imports_torch_smbus2_or_pyrealsense2(argv):
    code = ("import sys\nfrom trekking_tools.__main__ import main\n"
            f"main({argv!r})\n"
            "print('LOADED', [name for name in ('torch', 'smbus2', 'pyrealsense2') if name in sys.modules])")
    completed = subprocess.run([sys.executable, "-c", code], cwd=ROOT, env=subprocess_env(), capture_output=True,
                               text=True, timeout=SUBPROCESS_TIMEOUT_S, stdin=subprocess.DEVNULL, check=False)
    assert completed.returncode == 0, completed.stderr
    assert completed.stdout.splitlines()[-1] == "LOADED []"



@pytest.mark.parametrize("mode", ["ros2", "gazebo"])
def test_check_config_of_the_ros_modes_without_ros_exits_2_with_the_source_hint(mode):
    completed = run_cli("--mode", mode, "--check-config")
    assert completed.returncode == 2
    assert "source /opt/ros/jazzy/setup.bash" in completed.stderr


@pytest.mark.parametrize("argv", [["--mode", "mock", "--time", "sim"], ["--mode", "mock", "--check-config"],
                                  ["--mode", "esp32", "--check-config"]])
def test_the_mock_and_esp32_modes_never_import_rclpy(argv):
    code = ("import sys\nfrom trekking_tools.__main__ import main\n"
            f"main({argv!r})\n"
            "print('LOADED', 'rclpy' in sys.modules)")
    completed = subprocess.run([sys.executable, "-c", code], cwd=ROOT, env=subprocess_env(), capture_output=True,
                               text=True, timeout=SUBPROCESS_TIMEOUT_S, stdin=subprocess.DEVNULL, check=False)
    assert completed.stdout.splitlines()[-1] == "LOADED False", completed.stderr
