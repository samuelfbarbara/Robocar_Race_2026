import dataclasses
import hashlib
import itertools
import json
import math
import re
import subprocess
import threading
from pathlib import Path

import cv2
import numpy as np
import pytest
from trekking_core.odometry import Pose
from trekking_core.settings import CONFIG_DIR, ConfigError, Corner, load_mission, load_navigation, load_vision
from trekking_perception.signs.detector import Route
from trekking_tools.app import build_mock_app, run_app
from trekking_tools.gazebo_harness import (
    Approach,
    GazeboScenario,
    ScriptedSignDetector,
    TrafficLightSequencer,
    approach_from_yaw,
    camera_pose_from_rear_axle,
    generate_models,
    generate_world,
    load_gazebo_scenario,
    project_to_image,
    sign_pose,
)

from trekking_tools import gazebo_harness as harness

SCENARIO_PATH = CONFIG_DIR / "scenarios" / "gazebo_default.json"
SIM_PACKAGE = CONFIG_DIR.parents[2] / "src" / "trekking_gazebo"
URDF = CONFIG_DIR.parents[2] / "src" / "robot_description" / "urdf" / "robot.urdf.xacro"
IMAGE_SIZE = (480, 640, 3)
HFOV = harness.CAMERA_HFOV_RAD
APPROACH_DISTANCES_M = (2.5, 1.6, 0.8)


@pytest.fixture
def scenario():
    return load_gazebo_scenario(SCENARIO_PATH)


def write_scenario(tmp_path, change):
    data = json.loads(SCENARIO_PATH.read_text(encoding="utf-8"))
    change(data)
    path = tmp_path / "scenario.json"
    path.write_text(json.dumps(data), encoding="utf-8")
    return path


def test_default_scenario_loads_with_the_ten_corner_signs_of_the_route(scenario):
    assert [sign.route for sign in scenario.signs] == [
        Route.NO_STRAIGHT, Route.RIGHT, Route.STRAIGHT, Route.LEFT, Route.NO_STRAIGHT, Route.NO_RIGHT, Route.NO_LEFT,
        Route.LEFT, Route.STRAIGHT, Route.LEFT]
    assert {sign.route for sign in scenario.signs} == set(Route)
    assert scenario.sign_source is harness.SignSource.SCRIPTED
    assert scenario.traffic_light.green_at_s == 8.0
    assert scenario.ground_truth == harness.GroundTruthLimits(0.40, 0.30, 0.02)


@pytest.mark.parametrize("change, message", [
    (lambda d: d["traffic_light"].update(yellow_at_s=1.0), "red_at_s < yellow_at_s < green_at_s"),
    (lambda d: d["traffic_light"].update(red_at_s=-1.0), "red_at_s"),
    (lambda d: d.update(sign_source="yolo"), "sign_source"),
    (lambda d: d["signs"][0].update(route="u_turn"), "route"),
    (lambda d: d["signs"][0].update(approach="up"), "approach"),
    (lambda d: d.update(sign_ahead_m=0.0), "sign_ahead_m"),
    (lambda d: d.update(sign_lateral_m=-0.1), "sign_lateral_m"),
    (lambda d: d.update(max_duration_s=0), "max_duration_s"),
    (lambda d: d["signs"].append(dict(d["signs"][0])), "mesma esquina"),
    (lambda d: d.update(extra=1), "extra"),
    (lambda d: d["ground_truth"].update(min_curb_clearance_m=0.0), "ground_truth.min_curb_clearance_m"),
    (lambda d: d["ground_truth"].pop("final_distance_m"), "ground_truth.final_distance_m"),
])
def test_scenario_rule_violations_raise_config_error_naming_the_key(tmp_path, change, message):
    with pytest.raises(ConfigError, match=message):
        load_gazebo_scenario(write_scenario(tmp_path, change))


def test_the_same_corner_with_another_approach_is_allowed(tmp_path):
    def add_other_approach(data):
        data["signs"].append({**data["signs"][0], "approach": "north"})
    assert len(load_gazebo_scenario(write_scenario(tmp_path, add_other_approach)).signs) == 11


@pytest.mark.parametrize("approach, expected_xy, expected_yaw", [
    (Approach.WEST, (-1.0 - 0.25, 4.0 + 0.3), 0.0),
    (Approach.SOUTH, (-1.0 - 0.3, 4.0 - 0.25), math.pi / 2),
    (Approach.EAST, (-1.0 + 0.25, 4.0 - 0.3), math.pi),
    (Approach.NORTH, (-1.0 + 0.3, 4.0 + 0.25), -math.pi / 2),
])
def test_sign_pose_is_ahead_of_the_corner_on_the_right_and_faces_the_car(approach, expected_xy, expected_yaw):
    sign = harness.GazeboSign(-1.0, 4.0, approach, Route.LEFT)
    x_m, y_m, yaw_rad = sign_pose(sign, 0.25, 0.3)
    assert (x_m, y_m) == pytest.approx(expected_xy)
    assert math.cos(yaw_rad - expected_yaw) == pytest.approx(1.0)


@pytest.mark.parametrize("yaw_rad, approach", [(0.1, Approach.EAST), (1.5, Approach.NORTH), (3.1, Approach.WEST),
                                               (-3.1, Approach.WEST), (-1.6, Approach.SOUTH)])
def test_approach_from_yaw_picks_the_nearest_cardinal(yaw_rad, approach):
    assert approach_from_yaw(yaw_rad) is approach


def lane_offset_m(sign):
    """Largura / 4 da rua em que o carro chega à esquina da placa."""
    navigation = load_navigation(CONFIG_DIR / "navigation.json")
    dx, _ = sign.approach.unit
    if dx != 0:
        return navigation.street_y_width_m[navigation.street_y_m.index(sign.y_m)] / 4
    return navigation.street_x_width_m[navigation.street_x_m.index(sign.x_m)] / 4


def car_pose_before_corner(sign, distance_m):
    """Pose do eixo traseiro no centro da faixa da direita, `distance_m` antes do cruzamento (ao longo do rumo)."""
    dx, dy = sign.approach.unit
    rx, ry = sign.approach.right_unit
    offset_m = lane_offset_m(sign)
    return Pose(sign.x_m - dx * distance_m + rx * offset_m, sign.y_m - dy * distance_m + ry * offset_m,
                sign.approach.heading_rad)


def effective_ahead_m(scenario, sign):
    return scenario.sign_ahead_m if sign.ahead_m is None else sign.ahead_m


@pytest.mark.parametrize("distance_m", APPROACH_DISTANCES_M)
def test_every_scripted_sign_projects_inside_the_sign_roi_from_the_right_lane(scenario, vehicle, distance_m):
    x0, y0, x1, y1 = load_vision(CONFIG_DIR / "vision.json").sign_roi
    height_px, width_px = IMAGE_SIZE[:2]
    for sign in scenario.signs:
        if distance_m + effective_ahead_m(scenario, sign) - 0.161 < 0.5:
            continue    # placa antes do cruzamento: sai do campo da câmera quando o carro chega perto dela
        x_m, y_m, _ = sign_pose(sign, scenario.sign_ahead_m, scenario.sign_lateral_m)
        camera = camera_pose_from_rear_axle(car_pose_before_corner(sign, distance_m), vehicle.wheelbase_m)
        u, v = project_to_image(camera, (x_m, y_m, harness.SIGN_CENTER_HEIGHT_M), HFOV, width_px, height_px)
        assert x0 <= u / width_px <= x1 and y0 <= v / height_px <= y1, (sign, distance_m, u, v)


def test_every_scripted_sign_is_in_the_mission_depth_range_when_the_sign_window_opens(scenario, vehicle):
    """A janela abre a `sign_window_max_m` do ponto de virada, ou logo após a curva anterior se a perna for curta."""
    mission = load_mission(CONFIG_DIR / "mission.json")
    low_m, high_m = mission.sign_depth_range_m
    previous_xy = (load_navigation(CONFIG_DIR / "navigation.json").start_finish.x_m, 4.0)
    for sign in scenario.signs:
        leg_m = abs(sign.x_m - previous_xy[0]) + abs(sign.y_m - previous_xy[1])
        open_m = min(mission.sign_window_max_m, leg_m - 0.25)
        depth_m = open_m + effective_ahead_m(scenario, sign) - (vehicle.wheelbase_m / 2 + harness.CAMERA_X_FROM_BASE_M)
        assert low_m <= depth_m <= high_m, (sign, depth_m)
        previous_xy = (sign.x_m, sign.y_m)


def test_projection_of_a_point_straight_ahead_is_the_image_center_and_behind_is_none():
    assert project_to_image((0.0, 0.0, 0.0), (2.0, 0.0, harness.CAMERA_HEIGHT_M), HFOV, 640, 480) == pytest.approx(
        (320.0, 240.0))
    assert project_to_image((0.0, 0.0, 0.0), (-1.0, 0.0, 0.1), HFOV, 640, 480) is None


def test_projection_puts_left_points_left_and_high_points_up():
    u, v = project_to_image((0.0, 0.0, 0.0), (2.0, 0.5, 0.5), HFOV, 640, 480)
    assert u < 320 and v < 240


@pytest.fixture
def detector(scenario, vehicle):
    state = {"target": Corner("c1", 1.0, 4.0), "pose": Pose(2.5, 4.0, math.pi)}
    mission = load_mission(CONFIG_DIR / "mission.json")
    window = (mission.sign_window_min_m, mission.sign_window_max_m)
    built = ScriptedSignDetector(scenario, lambda: state["target"], lambda: state["pose"], window,
                                 vehicle.wheelbase_m)
    return built, state


BLANK = np.zeros(IMAGE_SIZE, np.uint8)


def test_scripted_detector_reports_the_sign_inside_the_window_with_a_box_on_the_projection(detector, vehicle):
    scripted, _ = detector
    observation = scripted.detect(BLANK)
    assert (observation.route, observation.score, observation.reason) == (Route.NO_STRAIGHT, 0.9, "accepted")
    x0, y0, x1, y1 = observation.selected_box
    assert x1 - x0 == y1 - y0 == 2 * harness.SCRIPTED_BOX_HALF_PX
    assert 320 < (x0 + x1) / 2 < 640


@pytest.mark.parametrize("x_m", [4.6, 1.5])
def test_scripted_detector_sees_nothing_outside_the_window(detector, x_m):
    scripted, state = detector
    state["pose"] = Pose(x_m, 4.0, math.pi)
    assert scripted.detect(BLANK).reason == "no_detection"


def test_scripted_detector_matches_the_corner_and_the_arrival_heading(detector):
    scripted, state = detector
    state["pose"] = Pose(1.0, 2.5, -math.pi / 2)
    assert scripted.detect(BLANK).route is None
    state["target"] = Corner("other", 6.0, 4.0)
    state["pose"] = Pose(4.0, 4.0, math.pi)
    assert scripted.detect(BLANK).route is None


class FakeWorld:
    def __init__(self, fail_first=False):
        self.now = 0.0
        self.waits = []
        self.commands = []
        self.fail_first = fail_first

    def wait_until(self, deadline_s, real_timeout_s):
        self.waits.append(deadline_s)
        self.now = max(self.now, deadline_s)
        return True

    def run(self, args):
        self.commands.append((self.now, list(args)))
        if self.fail_first and len(self.commands) == 1:
            raise subprocess.CalledProcessError(1, args)


def request_of(command):
    return command[command.index("--req") + 1]


def test_sequencer_lights_red_yellow_green_at_the_scheduled_simulated_times(scenario):
    world = FakeWorld()
    sequencer = TrafficLightSequencer(scenario.traffic_light, "trekking_mission", world.wait_until, world.run)
    sequencer.start(100.0)
    sequencer._thread.join(5)
    assert world.waits == [102.0, 107.0, 108.0]
    assert [t for t, _ in world.commands] == [102.0, 107.0, 107.0, 108.0, 108.0]
    requests = [request_of(command) for _, command in world.commands]
    assert [re.search(r'name: "(\w+)"', r).group(1) for r in requests] == [
        "lamp_lit_red", "lamp_lit_red", "lamp_lit_yellow", "lamp_lit_yellow", "lamp_lit_green"]
    assert [float(re.search(r"z: ([-\d.]+)", r).group(1)) for r in requests] == [0.43, -1.0, 0.34, -1.0, 0.25]


def test_sequencer_command_is_the_gz_set_pose_service_of_the_mission_world(scenario):
    world = FakeWorld()
    sequencer = TrafficLightSequencer(scenario.traffic_light, "trekking_mission", world.wait_until, world.run)
    sequencer.start(0.0)
    sequencer._thread.join(5)
    command = world.commands[0][1]
    assert command[:4] == ["gz", "service", "-s", "/world/trekking_mission/set_pose"]
    assert command[command.index("--reqtype") + 1] == "gz.msgs.Pose"
    assert command[command.index("--reptype") + 1] == "gz.msgs.Boolean"
    assert "x: 2.0000 y: 4.6500" in request_of(command)


def test_a_failed_command_does_not_stop_the_remaining_lamps(scenario):
    world = FakeWorld(fail_first=True)
    sequencer = TrafficLightSequencer(scenario.traffic_light, "trekking_mission", world.wait_until, world.run)
    sequencer.start(0.0)
    sequencer._thread.join(5)
    assert len(world.commands) == 5


def test_stop_ends_a_sequencer_that_is_still_waiting(scenario):
    release = threading.Event()

    def never_reaches(deadline_s, real_timeout_s):
        release.wait(0.01)
        return False

    sequencer = TrafficLightSequencer(scenario.traffic_light, "w", never_reaches, lambda args: None)
    sequencer.start(0.0)
    sequencer.stop()
    assert not sequencer._thread.is_alive()


def test_the_sequencer_starts_only_once(scenario):
    sequencer = TrafficLightSequencer(scenario.traffic_light, "w", lambda d, t: True, lambda args: None)
    sequencer.start(0.0)
    with pytest.raises(RuntimeError):
        sequencer.start(0.0)
    sequencer.stop()


def test_generated_world_equals_the_versioned_one(scenario):
    generated = generate_world(SIM_PACKAGE / "worlds" / "trekking.sdf", scenario)
    assert generated == (SIM_PACKAGE / "worlds" / "trekking_mission.sdf").read_text(encoding="utf-8")
    assert 'world name="trekking_mission"' in generated
    assert generated.count("<uri>model://placa_") == len(scenario.signs)


def test_generating_a_world_without_the_base_world_name_raises(tmp_path, scenario):
    base = tmp_path / "base.sdf"
    base.write_text('<sdf><world name="outro"></world></sdf>', encoding="utf-8")
    with pytest.raises(ValueError, match="trekking_world"):
        generate_world(base, scenario)


def test_versioned_models_equal_the_generated_ones(tmp_path):
    generate_models(tmp_path)
    versioned = SIM_PACKAGE / "models"
    generated_files = sorted(path.relative_to(tmp_path) for path in tmp_path.rglob("*") if path.is_file())
    assert generated_files == sorted(path.relative_to(versioned) for path in versioned.rglob("*") if path.is_file())
    for relative in generated_files:
        if relative.suffix == ".png":
            generated = cv2.imread(str(tmp_path / relative))
            reference = cv2.imread(str(versioned / relative))
            assert generated.shape == reference.shape
            difference = cv2.absdiff(generated, reference)
            # O redimensionamento cúbico do OpenCV arredonda de forma diferente conforme o SIMD.
            assert difference.max() <= 1
            assert np.count_nonzero(difference) <= difference.size * 0.01
        else:
            assert (tmp_path / relative).read_text(encoding="utf-8") == (versioned / relative).read_text(encoding="utf-8")


def test_textures_are_deterministic_and_distinct():
    hashes = {}
    for route in Route:
        first, second = harness.make_sign_texture(route), harness.make_sign_texture(route)
        assert np.array_equal(first, second)
        hashes[route] = hashlib.sha256(first.tobytes()).hexdigest()
    assert len(set(hashes.values())) == len(Route)
    assert harness.make_sign_texture(Route.LEFT).shape == (harness.SIGN_TEXTURE_PX, harness.SIGN_TEXTURE_PX, 3)


def test_harness_constants_match_the_urdf_camera_and_wheel():
    text = URDF.read_text(encoding="utf-8")

    def prop(name):
        return float(re.search(rf'<xacro:property name="{name}" value="([-\d.]+)"', text).group(1))

    assert prop("cam_x") == harness.CAMERA_X_FROM_BASE_M
    assert prop("cam_z") + prop("wheel_radius") == pytest.approx(harness.CAMERA_HEIGHT_M)
    assert float(re.search(r"<horizontal_fov>([\d.]+)<", text).group(1)) == harness.CAMERA_HFOV_RAD
    assert (harness.CAMERA_HEIGHT_M, harness.CAMERA_X_FROM_BASE_M) == (0.1595, 0.087)


def test_the_rear_axle_pose_is_the_base_link_shifted_by_half_the_wheelbase(vehicle):
    navigation = load_navigation(CONFIG_DIR / "navigation.json")
    launch = (CONFIG_DIR.parents[2] / "src/trekking_gazebo/launch/spawn_robot.launch.py").read_text(encoding="utf-8")
    spawn_x = float(re.search(r"'-x', '([\d.]+)'", launch).group(1))
    assert spawn_x == pytest.approx(navigation.start_finish.x_m - vehicle.wheelbase_m / 2, abs=1e-6)


def test_run_app_calls_on_start_once_and_on_stop_before_the_backend_stop():
    app = build_mock_app(CONFIG_DIR, CONFIG_DIR / "scenarios" / "mock_default.json", "sim", threading.Event(),
                         max_duration_s=1.0)
    calls = []
    original_stop = app.backend.stop
    app = dataclasses.replace(app, on_start=lambda now_s: calls.append(("start", now_s)),
                              on_stop=lambda: calls.append("on_stop"))
    app.backend.stop = lambda: (calls.append("backend_stop"), original_stop())
    run_app(app, lambda: None)
    last_backend_stop = len(calls) - 1 - calls[::-1].index("backend_stop")
    assert calls[0] == ("start", 0.0) and sum(isinstance(call, tuple) for call in calls) == 1
    assert calls.count("on_stop") == 1 and calls.index("on_stop") < last_backend_stop


def test_scenario_dataclass_is_frozen(scenario):
    assert isinstance(scenario, GazeboScenario)
    with pytest.raises(dataclasses.FrozenInstanceError):
        scenario.max_duration_s = 1.0


def test_default_paths_point_into_the_repository():
    assert Path(harness.DEFAULT_SCENARIO_PATH) == SCENARIO_PATH


# ---------------------------------------------------------------- placas e semáforo fora da pista (D40)

SIGN_CLEARANCE_M = 0.05


def road_free_of(arena, points, margin_m):
    """Todos os `points`, ampliados de `margin_m` em cada direção, ficam sobre um quarteirão/canteiro ou fora do carpete."""
    bounds = arena.bounds
    for x_m, y_m in points:
        for dx in (-margin_m, 0.0, margin_m):
            for dy in (-margin_m, 0.0, margin_m):
                px, py = x_m + dx, y_m + dy
                outside = not bounds.x_min_m <= px <= bounds.x_max_m or not bounds.y_min_m <= py <= bounds.y_max_m
                on_block = any(box.x_min_m <= px <= box.x_max_m and box.y_min_m <= py <= box.y_max_m for box in arena.boxes)
                if not outside and not on_block:
                    return False
    return True


def test_every_sign_stands_off_the_asphalt_by_at_least_five_centimetres(scenario):
    from trekking_tools.gazebo_truth import load_arena
    arena = load_arena(SIM_PACKAGE / "worlds" / "trekking_mission.sdf")
    assert not arena.discs or all(
        math.hypot(*sign_pose(sign, scenario.sign_ahead_m, scenario.sign_lateral_m)[:2]) > 0.7 + 0.2
        for sign in scenario.signs)
    for sign in scenario.signs:
        x_m, y_m, _ = sign_pose(sign, scenario.sign_ahead_m, scenario.sign_lateral_m)
        right_x, right_y = sign.approach.right_unit
        ahead_x, ahead_y = sign.approach.unit
        half = harness.SIGN_SIDE_M / 2
        corners = [(x_m + right_x * lateral + ahead_x * along, y_m + right_y * lateral + ahead_y * along)
                   for lateral in (-half, half) for along in (-0.005, 0.005)]
        assert road_free_of(arena, corners, SIGN_CLEARANCE_M), (sign, x_m, y_m)


def test_the_traffic_light_is_outside_the_north_street_and_in_view_of_the_start(vehicle):
    light_x, light_y = harness.TRAFFIC_LIGHT_XY_M
    assert light_y > 4.5 + SIGN_CLEARANCE_M
    start = load_navigation(CONFIG_DIR / "navigation.json").start_finish
    camera = camera_pose_from_rear_axle(Pose(start.x_m, start.y_m, start.yaw_rad), vehicle.wheelbase_m)
    u, v = project_to_image(camera, (light_x, light_y, harness.LAMP_HEIGHTS_M["red"]), HFOV, 640, 480)
    assert 0.5 <= u / 640 <= 1.0 and 0 <= v / 480 <= 1.0


def test_a_sign_may_override_the_default_position_in_the_scenario(tmp_path):
    def override(data):
        data["signs"][0].update(ahead_m=-0.4, lateral_m=0.9)
    scenario = load_gazebo_scenario(write_scenario(tmp_path, override))
    assert (scenario.signs[0].ahead_m, scenario.signs[0].lateral_m) == (-0.4, 0.9)
    assert sign_pose(scenario.signs[0], 0.25, 0.65)[:2] == pytest.approx((1.0 + 0.4, 4.0 + 0.9))
    with pytest.raises(ConfigError, match="lateral_m"):
        load_gazebo_scenario(write_scenario(tmp_path, lambda data: data["signs"][0].update(lateral_m=0.0)))


# ---------------------------------------------------------------- listras do eixo

def stripe_boxes():
    navigation = load_navigation(CONFIG_DIR / "navigation.json")
    return navigation, harness.stripe_centers(navigation)


def test_stripes_lie_on_street_axes_outside_every_crossing_and_the_roundabout():
    navigation, centers = stripe_boxes()
    assert len(centers) == 192
    for x_m, y_m, horizontal in centers:
        axis_m, along_m, axes, _widths, cross_axes, cross_widths = (
            (y_m, x_m, navigation.street_y_m, navigation.street_y_width_m, navigation.street_x_m, navigation.street_x_width_m)
            if horizontal else
            (x_m, y_m, navigation.street_x_m, navigation.street_x_width_m, navigation.street_y_m, navigation.street_y_width_m))
        assert any(abs(axis_m - axis) < 1e-9 for axis in axes)
        half_dash = harness.STRIPE_LENGTH_M / 2
        for cross, width in zip(cross_axes, cross_widths, strict=True):
            assert abs(along_m - cross) - half_dash >= width / 2 - 1e-9, (x_m, y_m)
        assert math.hypot(x_m, y_m) > harness.ROUNDABOUT_STRIPE_RADIUS_M


def test_stripes_are_dashed_with_the_planned_period_and_have_no_collision():
    _, centers = stripe_boxes()
    leg = sorted(x_m for x_m, y_m, horizontal in centers if horizontal and y_m == 4.0 and 1.5 < x_m < 5.5)
    assert all(math.isclose(second - first, harness.STRIPE_PERIOD_M) for first, second in itertools.pairwise(leg))
    assert harness.STRIPE_LENGTH_M < harness.STRIPE_PERIOD_M
    assert "<collision" not in harness.stripes_sdf(load_navigation(CONFIG_DIR / "navigation.json"))


def test_the_versioned_base_world_carries_the_generated_stripes_section():
    navigation = load_navigation(CONFIG_DIR / "navigation.json")
    base = (SIM_PACKAGE / "worlds" / "trekking.sdf").read_text(encoding="utf-8")
    assert harness.apply_stripes(base, navigation) == base
    assert base.count(harness.STRIPES_BEGIN) == 1 and base.count(harness.STRIPES_END) == 1
    assert base.count('<visual name="traco_') == 192
    mission = (SIM_PACKAGE / "worlds" / "trekking_mission.sdf").read_text(encoding="utf-8")
    assert mission.count('<visual name="traco_') == 192


def test_apply_stripes_inserts_once_and_replaces_in_place():
    navigation = load_navigation(CONFIG_DIR / "navigation.json")
    bare = '<sdf><world name="w">\n  </world></sdf>'
    once = harness.apply_stripes(bare, navigation)
    assert once.count('<model name="listras_eixo">') == 1
    assert harness.apply_stripes(once, navigation) == once


def test_the_sign_has_an_opaque_back_so_it_cannot_be_read_from_behind():
    model = (SIM_PACKAGE / "models" / "placa_left" / "model.sdf").read_text(encoding="utf-8")
    assert '<visual name="verso">' in model
    assert model.index('<visual name="face">') < model.index('<visual name="verso">') < model.index('<visual name="poste">')
