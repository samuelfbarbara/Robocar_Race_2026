import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
from trekking_core.settings import VehicleConfig

URDF_XACRO = Path(__file__).resolve().parents[1] / "src/robot_description/urdf/robot.urdf.xacro"
TOLERANCE_M = 1e-6
WHEELS = ("roda_traseira_esquerda", "roda_traseira_direita", "roda_dianteira_esquerda", "roda_dianteira_direita")
EXPRESSION = re.compile(r"\$\{([^}]*)\}")


class XacroModel:
    """O `.xacro` com as propriedades numéricas resolvidas em Python, sem `xacro` nem ROS."""

    def __init__(self, path: Path):
        self._root = ET.parse(path).getroot()
        self._properties: dict[str, float] = {}
        for node in self._root.findall("{http://www.ros.org/wiki/xacro}property"):
            self._properties[node.get("name")] = self.numbers(node.get("value"))[0]

    def numbers(self, text: str) -> tuple[float, ...]:
        scope = {"pi": math.pi, **self._properties}
        resolved = EXPRESSION.sub(lambda match: repr(eval(match.group(1), {"__builtins__": {}}, scope)), text)
        return tuple(float(value) for value in resolved.split())

    def joint_origin_m(self, name: str) -> tuple[float, ...]:
        joint = next(joint for joint in self._root.iter("joint") if joint.get("name") == name)
        return self.numbers(joint.find("origin").get("xyz"))

    def plugin_value(self, tag: str) -> float:
        node = next(plugin for plugin in self._root.iter("plugin") if "AckermannSteering" in plugin.get("name"))
        return self.numbers(node.find(tag).text)[0]

    def collision_shapes(self, link: str) -> list[ET.Element]:
        node = next(node for node in self._root.iter("link") if node.get("name") == link)
        return [geometry[0] for geometry in node.findall("collision/geometry")]


@pytest.fixture(scope="module")
def model() -> XacroModel:
    return XacroModel(URDF_XACRO)


def test_plugin_wheel_base_is_the_distance_between_front_and_rear_axle_joints(model):
    rear_x = model.joint_origin_m("junta_roda_traseira_esquerda")[0]
    front_x = model.joint_origin_m("junta_direcao_dianteira_esquerda")[0]
    assert model.plugin_value("wheel_base") == pytest.approx(front_x - rear_x, abs=TOLERANCE_M)


def test_plugin_wheel_separation_is_the_rear_joint_spacing(model):
    left_y = model.joint_origin_m("junta_roda_traseira_esquerda")[1]
    right_y = model.joint_origin_m("junta_roda_traseira_direita")[1]
    assert model.plugin_value("wheel_separation") == pytest.approx(left_y - right_y, abs=TOLERANCE_M)


def test_plugin_kingpin_width_is_the_steering_joint_spacing(model):
    left_y = model.joint_origin_m("junta_direcao_dianteira_esquerda")[1]
    right_y = model.joint_origin_m("junta_direcao_dianteira_direita")[1]
    assert model.plugin_value("kingpin_width") == pytest.approx(left_y - right_y, abs=TOLERANCE_M)


def test_both_axle_joint_pairs_are_symmetric_about_the_centerline(model):
    for pair in (("junta_roda_traseira_esquerda", "junta_roda_traseira_direita"),
                 ("junta_direcao_dianteira_esquerda", "junta_direcao_dianteira_direita")):
        left, right = (model.joint_origin_m(name) for name in pair)
        assert left[0] == pytest.approx(right[0], abs=TOLERANCE_M)
        assert left[1] == pytest.approx(-right[1], abs=TOLERANCE_M)


def test_geometry_matches_vehicle_sim_json(model, vehicle: VehicleConfig):
    assert model.plugin_value("wheel_base") == pytest.approx(vehicle.wheelbase_m, abs=TOLERANCE_M)
    assert model.plugin_value("wheel_separation") == pytest.approx(vehicle.track_width_rear_m, abs=TOLERANCE_M)
    assert model.plugin_value("kingpin_width") == pytest.approx(vehicle.track_width_front_m, abs=TOLERANCE_M)
    assert model.plugin_value("wheel_radius") == pytest.approx(vehicle.wheel_radius_m, abs=TOLERANCE_M)


@pytest.mark.parametrize("wheel", WHEELS)
def test_wheel_collision_is_a_sphere_with_the_wheel_radius(model, vehicle: VehicleConfig, wheel):
    (shape,) = model.collision_shapes(wheel)
    assert shape.tag == "sphere"
    assert model.numbers(shape.get("radius"))[0] == pytest.approx(vehicle.wheel_radius_m, abs=TOLERANCE_M)
