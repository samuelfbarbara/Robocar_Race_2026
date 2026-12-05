import xml.etree.ElementTree as ET
from pathlib import Path

SIM_DIR = Path(__file__).resolve().parents[1] / "src"
WORLD = SIM_DIR / "trekking_gazebo/worlds/trekking.sdf"
URDF_XACRO = SIM_DIR / "robot_description/urdf/robot.urdf.xacro"
CHASSIS_MESH = SIM_DIR / "robot_description/meshes/Chassi.stl"
ARENA_SIZE_M = (13.0, 9.0)


def test_world_is_valid_xml_with_arena_asphalt_of_expected_size():
    root = ET.parse(WORLD).getroot()
    models = {m.get("name"): m for m in root.iter("model")}
    sizes = [tuple(float(v) for v in s.text.split()[:2]) for s in models["minicidade_asfalto"].iter("size")]
    assert ARENA_SIZE_M in sizes


def test_xacro_is_valid_xml_with_wheel_and_steering_joints():
    root = ET.parse(URDF_XACRO).getroot()
    joint_names = [j.get("name") for j in root.iter("joint")]
    assert len([n for n in joint_names if n.startswith("junta_roda_")]) == 4
    assert len([n for n in joint_names if n.startswith("junta_direcao_")]) == 2


def test_chassis_mesh_exists():
    assert CHASSIS_MESH.is_file()
