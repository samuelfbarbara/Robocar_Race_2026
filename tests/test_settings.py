import dataclasses
import json
import shutil

import pytest
from trekking_core.protocol import DriveMode
from trekking_core.settings import (
    CONFIG_DIR,
    CmdVelType,
    ConfigError,
    check_mission_compatibility,
    load_bridge,
    load_camera,
    load_gazebo,
    load_mission,
    load_navigation,
    load_ros2,
    load_traffic_light,
    load_vehicle,
    load_vision,
)
from trekking_perception.signs.detector import Route


@pytest.mark.parametrize("loader, name", [
    (load_bridge, "bridge.json"),
    (load_camera, "camera.json"),
    (load_traffic_light, "traffic_light.json"),
    (load_navigation, "navigation.json"),
    (load_vision, "vision.json"),
    (load_mission, "mission.json"),
    (load_gazebo, "gazebo.json"),
    (load_ros2, "ros2.json"),
])
def test_real_configs_load(loader, name):
    assert loader(CONFIG_DIR / name) is not None


def test_bridge_values_and_types():
    bridge = load_bridge(CONFIG_DIR / "bridge.json")
    assert bridge.i2c_address == 0x42
    assert bridge.drive_mode is DriveMode.WHEEL_SPEEDS_AND_STEER
    assert bridge.max_consecutive_crc_errors == 3


def test_navigation_priority_is_typed_routes():
    navigation = load_navigation(CONFIG_DIR / "navigation.json")
    assert navigation.prohibition_priority == (Route.STRAIGHT, Route.RIGHT, Route.LEFT)


def test_real_vehicle_config_loads_with_the_confirmed_limits():
    vehicle = load_vehicle(CONFIG_DIR / "vehicle.json")
    assert (vehicle.max_wheel_rad_s, vehicle.max_speed_m_s, vehicle.encoder_ticks_per_rev) == (21.99, 0.715, 937)


def test_vehicle_config_with_null_limits_names_all_pending_keys_with_todo_text(config_dir_with_pending_vehicle):
    with pytest.raises(ConfigError) as error:
        load_vehicle(config_dir_with_pending_vehicle / "vehicle.json")
    message = str(error.value)
    for key in ("max_speed_m_s", "max_wheel_rad_s", "encoder_ticks_per_rev"):
        assert key in message
    assert "todo" in message and "preencher" in message


@pytest.mark.parametrize("name", ["vehicle.json", "vehicle_sim.json"])
def test_vehicle_config_has_the_effective_odometry_track(name):
    vehicle = load_vehicle(CONFIG_DIR / name)
    assert vehicle.odom_track_width_m > 0


@pytest.mark.parametrize("value", [None, 0, -0.1])
def test_vehicle_rejects_a_missing_null_or_non_positive_odom_track_width(tmp_path, value):
    data = json.loads((CONFIG_DIR / "vehicle_sim.json").read_text(encoding="utf-8"))
    data["odom_track_width_m"]["value"] = value
    path = tmp_path / "vehicle.json"
    path.write_text(json.dumps(data), encoding="utf-8")
    with pytest.raises(ConfigError, match="odom_track_width_m"):
        load_vehicle(path)


def test_vehicle_rejects_the_absent_odom_track_width_key(tmp_path):
    data = json.loads((CONFIG_DIR / "vehicle_sim.json").read_text(encoding="utf-8"))
    del data["odom_track_width_m"]
    path = tmp_path / "vehicle.json"
    path.write_text(json.dumps(data), encoding="utf-8")
    with pytest.raises(ConfigError, match="odom_track_width_m"):
        load_vehicle(path)


def test_vehicle_config_loads_when_filled(tmp_path):
    data = json.loads((CONFIG_DIR / "vehicle.json").read_text(encoding="utf-8"))
    data["max_speed_m_s"]["value"] = 1.0
    data["max_wheel_rad_s"]["value"] = 40.0
    data["encoder_ticks_per_rev"]["value"] = 1000
    path = tmp_path / "vehicle.json"
    path.write_text(json.dumps(data), encoding="utf-8")
    vehicle = load_vehicle(path)
    assert vehicle.encoder_ticks_per_rev == 1000
    assert vehicle.wheel_radius_m == 0.0325


def write_modified(tmp_path, name, change):
    data = json.loads((CONFIG_DIR / name).read_text(encoding="utf-8"))
    change(data)
    path = tmp_path / name
    path.write_text(json.dumps(data), encoding="utf-8")
    return path


def test_extra_key_is_rejected_naming_it(tmp_path):
    path = write_modified(tmp_path, "bridge.json", lambda data: data.update(surprise=1))
    with pytest.raises(ConfigError, match="surprise"):
        load_bridge(path)


def test_missing_key_is_rejected_naming_file_and_key(tmp_path):
    path = write_modified(tmp_path, "camera.json", lambda data: data.pop("fps"))
    with pytest.raises(ConfigError, match=r"camera\.json.*fps"):
        load_camera(path)


def test_wrong_type_is_rejected(tmp_path):
    path = write_modified(tmp_path, "bridge.json", lambda data: data.update(command_rate_hz="50"))
    with pytest.raises(ConfigError, match="command_rate_hz"):
        load_bridge(path)


def test_boolean_is_not_accepted_as_number(tmp_path):
    path = write_modified(tmp_path, "bridge.json", lambda data: data.update(link_timeout_s=True))
    with pytest.raises(ConfigError, match="link_timeout_s"):
        load_bridge(path)


def test_negative_value_is_rejected(tmp_path):
    path = write_modified(tmp_path, "bridge.json", lambda data: data.update(link_timeout_s=-0.1))
    with pytest.raises(ConfigError, match="link_timeout_s"):
        load_bridge(path)


@pytest.mark.parametrize("fraction", [0, 1.5, -0.2])
def test_depth_box_fraction_must_be_in_unit_interval(tmp_path, fraction):
    path = write_modified(tmp_path, "camera.json", lambda data: data.update(depth_box_center_fraction=fraction))
    with pytest.raises(ConfigError, match="depth_box_center_fraction"):
        load_camera(path)


def test_min_valid_depth_pixels_must_be_at_least_one(tmp_path):
    path = write_modified(tmp_path, "camera.json", lambda data: data.update(min_valid_depth_pixels=0))
    with pytest.raises(ConfigError, match="min_valid_depth_pixels"):
        load_camera(path)


def test_invalid_i2c_address_and_drive_mode_are_rejected(tmp_path):
    bad_address = write_modified(tmp_path, "bridge.json", lambda data: data.update(i2c_address="42"))
    with pytest.raises(ConfigError, match="i2c_address"):
        load_bridge(bad_address)
    bad_mode = write_modified(tmp_path, "bridge.json", lambda data: data.update(drive_mode="OPEN_LOOP_PWM"))
    with pytest.raises(ConfigError, match="drive_mode"):
        load_bridge(bad_mode)


def test_invalid_prohibition_priority_is_rejected(tmp_path):
    path = write_modified(tmp_path, "navigation.json",
                          lambda data: data.update(prohibition_priority=["straight", "right"]))
    with pytest.raises(ConfigError, match="prohibition_priority"):
        load_navigation(path)


def test_the_lane_keys_of_navigation_are_validated(tmp_path):
    navigation = load_navigation(CONFIG_DIR / "navigation.json")
    assert navigation.street_x_width_m == (1.0, 1.0, 1.0, 1.0)
    assert navigation.street_y_width_m == (1.0, 0.8, 0.8, 1.0)
    assert navigation.drive_side == "right"
    for key, value, match in [("street_x_width_m", [1.0, 1.0, 1.0], "um valor por eixo"),
                              ("street_y_width_m", [1.0, 0.0, 0.8, 1.0], "street_y_width_m"),
                              ("street_y_width_m", [1.0, -0.8, 0.8, 1.0], "street_y_width_m"),
                              ("drive_side", "left", "drive_side")]:
        path = write_modified(tmp_path, "navigation.json", lambda data, key=key, value=value: data.update({key: value}))
        with pytest.raises(ConfigError, match=match):
            load_navigation(path)
    missing = write_modified(tmp_path, "navigation.json", lambda data: data.pop("drive_side"))
    with pytest.raises(ConfigError, match="drive_side"):
        load_navigation(missing)


def test_unknown_vision_key_is_rejected_including_the_former_legacy_keys(tmp_path):
    shutil.copy(CONFIG_DIR / "vision.json", tmp_path / "vision.json")
    assert load_vision(tmp_path / "vision.json").sign_detector.backend == "trained"
    for key in ("surprise", "sign_score", "image_size"):
        path = write_modified(tmp_path, "vision.json", lambda data, key=key: data.update({key: 1}))
        with pytest.raises(ConfigError, match=key):
            load_vision(path)


def test_missing_file_and_invalid_json_raise_config_error(tmp_path):
    with pytest.raises(ConfigError, match="não encontrado"):
        load_bridge(tmp_path / "absent.json")
    broken = tmp_path / "bridge.json"
    broken.write_text("{", encoding="utf-8")
    with pytest.raises(ConfigError, match="JSON"):
        load_bridge(broken)


def test_mission_values_and_types():
    mission = load_mission(CONFIG_DIR / "mission.json")
    assert mission.sign_confirm_count == 3 and isinstance(mission.sign_confirm_count, int)
    assert mission.sign_depth_range_m == (0.6, 3.0)
    assert mission.finish_radius_m == 0.18
    assert mission.perception_join_timeout_s == 2.0


@pytest.mark.parametrize("key, value", [
    ("perception_period_s", 0),
    ("camera_stale_timeout_s", -1.0),
    ("sign_vote_window_s", 0),
    ("sign_wait_timeout_s", 0),
    ("finish_radius_m", 0),
    ("sign_window_min_m", 0),
    ("sign_window_min_m", 2.5),
    ("sign_min_confidence", 0),
    ("sign_min_confidence", 1.2),
    ("sign_confirm_count", 0),
    ("sign_confirm_count", 2.5),
    ("min_corners_before_finish", 0),
    ("sign_depth_range_m", [3.0, 0.3]),
    ("sign_depth_range_m", [0, 3.0]),
    ("camera_stale_timeout_s", 0.1),
    ("sign_vote_window_s", 0.19),
    ("perception_join_timeout_s", 0),
])
def test_mission_rule_violations_name_the_key(tmp_path, key, value):
    path = write_modified(tmp_path, "mission.json", lambda data: data.update({key: value}))
    with pytest.raises(ConfigError, match=key):
        load_mission(path)


def test_mission_rejects_unknown_and_missing_keys(tmp_path):
    with pytest.raises(ConfigError, match="surprise"):
        load_mission(write_modified(tmp_path, "mission.json", lambda data: data.update(surprise=1)))
    with pytest.raises(ConfigError, match="finish_radius_m"):
        load_mission(write_modified(tmp_path, "mission.json", lambda data: data.pop("finish_radius_m")))


def test_real_mission_navigation_and_vision_configs_are_compatible():
    mission = load_mission(CONFIG_DIR / "mission.json")
    navigation = load_navigation(CONFIG_DIR / "navigation.json")
    vision = load_vision(CONFIG_DIR / "vision.json")
    check_mission_compatibility(mission, navigation, vision.sign_detector.confidence)


@pytest.mark.parametrize("arrival_key", ["corner_turn_radius_m", "goal_tolerance_m"])
def test_window_minimum_must_exceed_the_navigator_arrival_tolerance(arrival_key):
    mission = load_mission(CONFIG_DIR / "mission.json")
    navigation = dataclasses.replace(load_navigation(CONFIG_DIR / "navigation.json"),
                                     **{arrival_key: mission.sign_window_min_m})
    with pytest.raises(ConfigError, match="sign_window_min_m"):
        check_mission_compatibility(mission, navigation)


def test_mission_confidence_must_not_be_below_the_detector_threshold():
    mission = load_mission(CONFIG_DIR / "mission.json")
    navigation = load_navigation(CONFIG_DIR / "navigation.json")
    with pytest.raises(ConfigError, match="sign_min_confidence"):
        check_mission_compatibility(mission, navigation, mission.sign_min_confidence + 0.1)
    check_mission_compatibility(mission, navigation, mission.sign_min_confidence)


def test_simulation_vehicle_config_loads_with_the_test_limits():
    vehicle = load_vehicle(CONFIG_DIR / "vehicle_sim.json")
    assert (vehicle.max_speed_m_s, vehicle.max_wheel_rad_s, vehicle.encoder_ticks_per_rev) == (1.0, 40.0, 1000)


def test_gazebo_config_values_and_rejection_of_unknown_key(tmp_path):
    gazebo = load_gazebo(CONFIG_DIR / "gazebo.json")
    assert (gazebo.link.cmd_vel_topic, gazebo.world_name, gazebo.link_timeout_real_s) == ("/cmd_vel", "trekking_mission", 2.0)
    assert (gazebo.link.odom_topic, gazebo.link.cmd_vel_type) == ("/wheel_odom", CmdVelType.TWIST)
    assert not {"joint_states_topic", "left_rear_joint", "right_rear_joint"} & json.loads(
        (CONFIG_DIR / "gazebo.json").read_text(encoding="utf-8")).keys()
    data = json.loads((CONFIG_DIR / "gazebo.json").read_text(encoding="utf-8"))
    data["extra"] = 1
    path = tmp_path / "gazebo.json"
    path.write_text(json.dumps(data), encoding="utf-8")
    with pytest.raises(ConfigError, match="extra"):
        load_gazebo(path)


def test_ros2_config_values_and_rejections(tmp_path):
    ros2 = load_ros2(CONFIG_DIR / "ros2.json")
    assert (ros2.cmd_vel_topic, ros2.cmd_vel_type, ros2.odom_topic) == ("/cmd_vel", CmdVelType.TWIST, "/odom")
    stamped = write_modified(tmp_path, "ros2.json", lambda data: data.update(cmd_vel_type="twist_stamped"))
    assert load_ros2(stamped).cmd_vel_type is CmdVelType.TWIST_STAMPED
    invalid = write_modified(tmp_path, "ros2.json", lambda data: data.update(cmd_vel_type="twist2"))
    with pytest.raises(ConfigError, match="cmd_vel_type"):
        load_ros2(invalid)
    unknown = write_modified(tmp_path, "ros2.json", lambda data: data.update(surprise=1))
    with pytest.raises(ConfigError, match="surprise"):
        load_ros2(unknown)
    relative_topic = write_modified(tmp_path, "ros2.json", lambda data: data.update(odom_topic="odom"))
    with pytest.raises(ConfigError, match="odom_topic"):
        load_ros2(relative_topic)


def test_gazebo_config_rejects_twist_stamped_because_the_launch_bridge_publishes_twist(tmp_path):
    path = write_modified(tmp_path, "gazebo.json", lambda data: data.update(cmd_vel_type="twist_stamped"))
    with pytest.raises(ConfigError, match="Twist"):
        load_gazebo(path)
