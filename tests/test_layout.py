import ast
import importlib
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "src"
CONFIG_SHARE = SRC / "trekking_config"


CONFIGS = ("vision.json", "navigation.json", "vehicle.json", "vehicle_sim.json", "bridge.json", "camera.json",
           "traffic_light.json", "mission.json", "gazebo.json", "ros2.json", "scenarios/mock_default.json",
           "scenarios/gazebo_default.json")
FORBIDDEN_TOKENS = ("serial", "ttyACM", '"T1 ')
CORE_FILES = ("trekking_core.kinematics", "trekking_core.odometry", "trekking_navigation.navigator",
              "trekking_perception.traffic_light", "trekking_perception.signs.detector",
              "trekking_perception.signs.runtime", "trekking_perception.signs.network")
ROS_PACKAGES = ("rclpy", "nav_msgs", "geometry_msgs", "sensor_msgs", "rosgraph_msgs", "std_msgs", "tf2_ros", "trekking_interfaces")
MISSION_FORBIDDEN_TOP_LEVEL = ("smbus2", "pyrealsense2", "rclpy")
CONCRETE_BACKENDS = ("trekking_hardware.esp32_i2c", "trekking_tools.mock_esp32", "trekking_transport.ros2",
                     "trekking_perception.camera.realsense")
MODULES = [
    "trekking_perception.signs", "trekking_perception.traffic_light", "trekking_perception.traffic_light_cli", "trekking_navigation.navigator",
    "trekking_perception.image_input", "trekking_core.settings", "trekking_core.kinematics", "trekking_core.odometry",
    "trekking_core.protocol", "trekking_core.backend", "trekking_hardware.esp32_i2c",
    "trekking_tools.mock_esp32", "trekking_perception.camera.source", "trekking_perception.camera.realsense",
    "trekking_mission", "trekking_mission.manager", "trekking_perception.perception", "trekking_mission.runner",
    "trekking_mission.sign_vote", "trekking_perception.threaded_perception", "trekking_tools.offline",
    "trekking_transport.images", "trekking_transport.ros2", "trekking_navigation.pose", "trekking_perception.camera.gazebo", "trekking_tools.gazebo_harness", "trekking_tools.gazebo_truth",
    "trekking_tools.app", "trekking_tools.__main__",
]


def module_file(module):
    package = module.split(".")[0]
    path = SRC / package / module.replace(".", "/")
    return path / "__init__.py" if path.is_dir() else path.with_suffix(".py")


def imported_names(path):
    """Todos os módulos importados em `path` (também dentro de funções), com imports relativos resolvidos."""
    package = path.relative_to(SRC).with_suffix("").parts[1:-1]
    names = set()
    for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
        if isinstance(node, ast.Import):
            names.update(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom):
            base = list(package[:len(package) - node.level + 1]) if node.level else []
            resolved = ".".join(base + ([node.module] if node.module else []))
            names.add(resolved)
            names.update(f"{resolved}.{alias.name}" for alias in node.names)
    return names


def core_paths():
    return [module_file(module) for module in CORE_FILES]


@pytest.mark.parametrize("module", MODULES)
def test_module_imports(module):
    importlib.import_module(module)


@pytest.mark.parametrize("name", CONFIGS)
def test_config_loads_as_json_object(name):
    assert isinstance(json.loads((CONFIG_SHARE / "config" / name).read_text(encoding="utf-8")), dict)


def test_vision_manifest_path_exists():
    vision = json.loads((CONFIG_SHARE / "config/vision.json").read_text(encoding="utf-8"))
    assert (CONFIG_SHARE / vision["sign_detector"]["manifest"]).is_file()


def test_vehicle_config_has_the_confirmed_limits_and_a_todo_note_on_every_key():
    vehicle = json.loads((CONFIG_SHARE / "config/vehicle.json").read_text(encoding="utf-8"))
    assert vehicle["wheel_radius_m"]["value"] == 0.0325
    assert (vehicle["max_wheel_rad_s"]["value"], vehicle["max_speed_m_s"]["value"],
            vehicle["encoder_ticks_per_rev"]["value"]) == (21.99, 0.715, 937)
    for key in ("max_speed_m_s", "max_wheel_rad_s", "encoder_ticks_per_rev"):
        assert vehicle[key]["todo"]
    assert vehicle["odom_track_width_m"]["value"] == vehicle["track_width_rear_m"]["value"]
    assert "calibrar na pista" in vehicle["odom_track_width_m"]["todo"]
    for entry in vehicle.values():
        assert set(entry) == {"value", "todo"}


@pytest.mark.parametrize("relative", [
    "firmware/README.md",
    "src/trekking_config/models/signs/manifest.json",
    "src/trekking_config/assets/signs/placas_prova.png",
    "src/trekking_config/assets/signs/README.md",
    "src/trekking_gazebo/worlds/trekking.sdf",
    "src/trekking_gazebo/launch/spawn_robot.launch.py",
    "src/robot_description/urdf/robot.urdf.xacro",
    "src/robot_description/meshes/Chassi.stl",
    "src/trekking_perception/trekking_perception/signs/LICENSE",
    "src/trekking_config/config/vehicle_sim.json",
    "src/trekking_config/config/scenarios/mock_default.json",
    "src/trekking_config/config/gazebo.json",
    "src/trekking_config/config/ros2.json",
    "src/trekking_config/config/scenarios/gazebo_default.json",
    "src/trekking_interfaces/msg/EncoderStatus.msg",
    "tools/run_gazebo_mission.sh",
    "tools/encoder_odom_node.py",
    "src/trekking_gazebo/worlds/trekking_mission.sdf",
    "src/trekking_gazebo/models",
    "docs/checklist-pista.md",
])
def test_layout_path_exists(relative):
    assert (ROOT / relative).exists()


def test_readme_links_the_field_checklist():
    assert "docs/checklist-pista.md" in (ROOT / "README.md").read_text(encoding="utf-8")


def test_source_has_no_legacy_serial_protocol():
    offenders = [
        f"{path.relative_to(ROOT)}: {token!r}"
        for path in (ROOT / "src").rglob("*.py")
        for token in FORBIDDEN_TOKENS
        if token in path.read_text(encoding="utf-8")
    ]
    assert offenders == []


def test_smbus2_is_imported_only_by_the_i2c_backend():
    importers = {path.relative_to(SRC).as_posix() for path in SRC.rglob("*.py")
                 if any(name.split(".")[0] == "smbus2" for name in imported_names(path))}
    assert importers == {"trekking_hardware/trekking_hardware/esp32_i2c.py"}


def test_pyrealsense2_is_imported_only_by_the_realsense_camera():
    importers = {path.relative_to(SRC).as_posix() for path in SRC.rglob("*.py")
                 if any(name.split(".")[0] == "pyrealsense2" for name in imported_names(path))}
    assert importers == {"trekking_perception/trekking_perception/camera/realsense.py"}


def test_runtime_ros_imports_stay_at_package_boundaries():
    boundaries = (
        "trekking_transport.ros2", "trekking_transport.node_runtime", "trekking_hardware.twist2ackermann",
        "trekking_hardware.odometry_node", "trekking_hardware.bridge_node", "trekking_mission.node",
        "trekking_mission.remote_perception", "trekking_perception.ros_camera", "trekking_perception.node",
        "trekking_tools.traffic_sequence", "trekking_tools.sim_watchdog",
    )
    expected = {module_file(name) for name in boundaries}
    imports_ros = {path for path in SRC.glob("trekking_*/trekking_*/**/*.py")
                   if set(ROS_PACKAGES) & {name.split(".")[0] for name in imported_names(path)}}
    assert imports_ros == expected


def test_package_manifests_match_folders():
    packages = {path.parent.name for path in SRC.glob("*/package.xml")}
    assert len(packages) == 12
    assert all(ET.parse(SRC / package / "package.xml").findtext("name") == package for package in packages)


def test_core_modules_do_not_import_concrete_backends():
    offenders = [f"{path.relative_to(SRC)}: {name}" for path in core_paths()
                 for name in imported_names(path) if name in CONCRETE_BACKENDS]
    assert core_paths() and offenders == []


def test_navigation_takes_only_the_command_type_from_the_bridge_backend():
    bridge_imports = {name for name in imported_names(module_file("trekking_navigation.navigator"))
                      if name.startswith("trekking_core.backend")}
    assert bridge_imports == {"trekking_core.backend", "trekking_core.backend.DriveCommand"}


def test_mission_does_not_import_concrete_backends_or_hardware_libraries():
    mission_paths = [module_file(name) for name in ("trekking_mission.manager", "trekking_mission.runner")]
    offenders = [f"{path.relative_to(SRC)}: {name}" for path in mission_paths for name in imported_names(path)
                 if name in CONCRETE_BACKENDS or name.split(".")[0] in MISSION_FORBIDDEN_TOP_LEVEL]
    assert mission_paths and offenders == []


def test_detectors_navigation_and_odometry_do_not_import_the_mission():
    paths = core_paths()
    offenders = [f"{path.relative_to(SRC)}: {name}" for path in paths for name in imported_names(path)
                 if name.startswith("trekking_mission")]
    assert paths and offenders == []
