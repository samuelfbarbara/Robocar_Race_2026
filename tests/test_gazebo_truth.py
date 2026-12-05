import math
from pathlib import Path

import numpy as np
import pytest
from test_urdf_geometry import URDF_XACRO, XacroModel
from trekking_core.settings import VehicleConfig
from trekking_tools.gazebo_harness import GroundTruthLimits
from trekking_tools.gazebo_truth import (
    CHASSIS_HALF_WIDTH_M,
    CHASSIS_X_M,
    WHEEL_WIDTH_FRONT_M,
    WHEEL_WIDTH_REAR_M,
    Arena,
    Box,
    Disc,
    OdometryEvent,
    PoseSample,
    StreetGrid,
    clearance_m,
    evaluate_ground_truth,
    footprint,
    interpolated_rear_axle_xy,
    lane_margin,
    load_arena,
    main,
    polygon_gap_m,
    read_odometry_events,
    read_pose_trace,
    rear_axle_xy,
)

ROOT = Path(__file__).resolve().parents[1]
WORLD = ROOT / "src/trekking_gazebo/worlds/trekking_mission.sdf"
CHASSIS_MESH = ROOT / "src/robot_description/meshes/Chassi.stl"
LIMITS = GroundTruthLimits(final_distance_m=0.40, odometry_error_m=0.30, min_curb_clearance_m=0.02)
START = (3.5, 4.0)
OPEN_ARENA = Arena(Box(-6.5, 6.5, -4.5, 4.5), (Box(-1.0, 1.0, 1.5, 3.5),), (Disc(0.0, 0.0, 0.7),))
LOG = """\
2026-12-03 22:06:23,633 INFO trekking_mission event=transition t_s=13.972 state=X from=A to=NAVIGATE_TO_WAYPOINT reason=sign_confirmed leg=0 corners_passed=0 x_m=1.345 y_m=4.000
2026-12-03 22:06:30,795 INFO trekking_mission event=corner_passed t_s=19.194 state=NAVIGATE corner=esquina_1 corners_passed=1 x_m=-0.721 y_m=4.000
2026-12-03 22:06:34,574 INFO trekking_mission event=sign_confirmed t_s=21.472 state=D corner=c2 route=left votes=3 next_x_m=1.000 next_y_m=1.100
2026-12-03 22:07:13,088 INFO trekking_mission event=transition t_s=44.993 state=FINISHED from=NAVIGATE to=FINISHED reason=finish_reached leg=4 corners_passed=4 x_m=3.158 y_m=4.000
"""


def straight_trace(x_from_m: float, x_to_m: float, y_m: float, yaw_rad: float = 0.0) -> list[PoseSample]:
    return [PoseSample(float(step), x_from_m + (x_to_m - x_from_m) * step / 10, y_m, yaw_rad) for step in range(11)]


def square(center: tuple[float, float], half_m: float) -> list[tuple[float, float]]:
    return list(Box(center[0] - half_m, center[0] + half_m, center[1] - half_m, center[1] + half_m).corners)


def test_polygon_gap_of_face_to_face_squares_is_the_distance_between_the_faces():
    assert polygon_gap_m(square((0, 0), 1), square((3, 0), 1)) == pytest.approx(1.0)


def test_polygon_gap_of_corner_to_corner_squares_is_the_diagonal_distance():
    assert polygon_gap_m(square((0, 0), 1), square((3, 3), 1)) == pytest.approx(math.sqrt(2))


def test_polygon_gap_of_a_rotated_square_is_measured_from_its_closest_vertex():
    diamond = [(3.0, 0.0), (4.0, 1.0), (3.0, 2.0), (2.0, 1.0)]
    assert polygon_gap_m(square((0, 0), 1), diamond) == pytest.approx(1.0)


def test_polygon_gap_is_negative_when_the_polygons_overlap():
    assert polygon_gap_m(square((0, 0), 1), square((1.5, 0), 1)) == pytest.approx(-0.5)


def test_rear_axle_is_half_a_wheelbase_behind_the_base_link():
    x_m, y_m = rear_axle_xy(PoseSample(0.0, 2.0, 3.0, math.pi / 2), 0.2)
    assert (x_m, y_m) == pytest.approx((2.0, 2.9))


def test_footprint_covers_the_chassis_and_wheels_in_the_world_frame(vehicle: VehicleConfig):
    corners = footprint(PoseSample(0.0, 10.0, 20.0, math.pi / 2), vehicle.wheelbase_m, vehicle.track_width_rear_m,
                        vehicle.track_width_front_m, vehicle.wheel_radius_m)
    xs, ys = zip(*corners, strict=True)
    assert min(xs) == pytest.approx(10.0 - CHASSIS_HALF_WIDTH_M)
    assert max(xs) == pytest.approx(10.0 + CHASSIS_HALF_WIDTH_M)
    assert min(ys) == pytest.approx(20.0 + CHASSIS_X_M[0])
    assert max(ys) == pytest.approx(20.0 + CHASSIS_X_M[1])


def test_clearance_is_positive_in_the_street_and_negative_when_touching_a_block(vehicle: VehicleConfig):
    args = (vehicle.wheelbase_m, vehicle.track_width_rear_m, vehicle.track_width_front_m, vehicle.wheel_radius_m)
    street = footprint(PoseSample(0.0, 0.0, 4.0, 0.0), *args)
    touching = footprint(PoseSample(0.0, 0.0, 3.45, 0.0), *args)
    assert clearance_m(street, OPEN_ARENA) == pytest.approx(0.5 - CHASSIS_HALF_WIDTH_M)
    assert clearance_m(touching, OPEN_ARENA) < 0


def test_clearance_sees_the_arena_border_and_the_central_disc(vehicle: VehicleConfig):
    args = (vehicle.wheelbase_m, vehicle.track_width_rear_m, vehicle.track_width_front_m, vehicle.wheel_radius_m)
    at_border = footprint(PoseSample(0.0, 6.4, -4.0, 0.0), *args)
    at_disc = footprint(PoseSample(0.0, 0.0, -0.9, 0.0), *args)
    assert clearance_m(at_border, OPEN_ARENA) == pytest.approx(6.5 - 6.4 - CHASSIS_X_M[1])
    assert clearance_m(at_disc, OPEN_ARENA) == pytest.approx(0.9 - CHASSIS_HALF_WIDTH_M - 0.7, abs=1e-3)


def test_interpolation_between_samples_and_out_of_range(vehicle: VehicleConfig):
    trace = straight_trace(0.0, 10.0, 0.0)
    assert interpolated_rear_axle_xy(trace, 2.5, 0.2) == pytest.approx((2.4, 0.0))
    with pytest.raises(ValueError, match="fora da gravação"):
        interpolated_rear_axle_xy(trace, 11.0, 0.2)


def test_read_odometry_events_keeps_corners_and_the_finish_only():
    events = read_odometry_events(LOG)
    assert events == [OdometryEvent("esquina_1", 19.194, -0.721, 4.0), OdometryEvent("FINISHED", 44.993, 3.158, 4.0)]


def test_read_pose_trace_rejects_a_malformed_line(tmp_path):
    path = tmp_path / "trace.csv"
    path.write_text("1.0,2.0,3.0,0.1\n1.1,oops,3.0,0.1\n", encoding="utf-8")
    with pytest.raises(ValueError, match=r"trace\.csv:2"):
        read_pose_trace(path)


def evaluate(trace, events, vehicle: VehicleConfig, arena: Arena = OPEN_ARENA):
    return evaluate_ground_truth(trace, events, arena, START, LIMITS, vehicle.wheelbase_m, vehicle.track_width_rear_m,
                                 vehicle.track_width_front_m, vehicle.wheel_radius_m)


def test_a_run_that_ends_at_the_start_without_touching_anything_passes(vehicle: VehicleConfig):
    trace = straight_trace(0.0, START[0] + vehicle.wheelbase_m / 2, 4.0)
    result = evaluate(trace, [OdometryEvent("FINISHED", 10.0, START[0], 4.0)], vehicle)
    assert result.failures == ()
    assert result.final_distance_m == pytest.approx(0.0, abs=1e-9)
    assert result.min_clearance_m > LIMITS.min_curb_clearance_m


def test_a_run_that_scrapes_a_block_fails_the_clearance_limit(vehicle: VehicleConfig):
    trace = straight_trace(0.0, START[0] + vehicle.wheelbase_m / 2, 3.55)
    result = evaluate(trace, [], vehicle)
    assert result.min_clearance_m < LIMITS.min_curb_clearance_m
    assert any(failure.startswith("min_clearance_m") for failure in result.failures)


def test_a_run_that_stops_far_from_the_start_fails_the_final_distance(vehicle: VehicleConfig):
    trace = straight_trace(0.0, 1.5, 4.0)
    result = evaluate(trace, [], vehicle)
    assert [failure.split("=")[0] for failure in result.failures] == ["final_distance_m"]


def test_the_odometry_error_is_measured_per_event_against_the_real_pose(vehicle: VehicleConfig):
    trace = straight_trace(0.0, START[0] + vehicle.wheelbase_m / 2, 4.0)
    real_x_m = {t_s: interpolated_rear_axle_xy(trace, t_s, vehicle.wheelbase_m)[0] for t_s in (5.0, 8.0)}
    events = [OdometryEvent("near", 5.0, real_x_m[5.0] + 0.1, 4.0), OdometryEvent("far", 8.0, real_x_m[8.0] - 0.5, 4.0)]
    result = evaluate(trace, events, vehicle)
    assert dict(result.odometry_errors_m) == pytest.approx({"near": 0.1, "far": 0.5})
    assert [failure for failure in result.failures if failure.startswith("odometry_error[far]")]
    assert not [failure for failure in result.failures if failure.startswith("odometry_error[near]")]


def test_the_versioned_world_has_the_arena_bounds_blocks_and_central_disc():
    arena = load_arena(WORLD)
    assert arena.bounds == Box(-6.5, 6.5, -4.5, 4.5)
    assert len(arena.boxes) == 8
    assert arena.discs == (Disc(0.0, 0.0, 0.7),)


def test_the_start_pose_is_clear_of_every_obstacle_of_the_versioned_world(vehicle: VehicleConfig):
    start = footprint(PoseSample(0.0, START[0] - vehicle.wheelbase_m / 2, START[1], math.pi), vehicle.wheelbase_m,
                      vehicle.track_width_rear_m, vehicle.track_width_front_m, vehicle.wheel_radius_m)
    assert clearance_m(start, load_arena(WORLD)) > 0.3


def mesh_extent_in_base_link_m() -> tuple[np.ndarray, np.ndarray]:
    xacro = XacroModel(URDF_XACRO)
    raw = CHASSIS_MESH.read_bytes()
    count = int.from_bytes(raw[80:84], "little")
    record = np.dtype([("normal", "<3f4"), ("vertices", "<9f4"), ("attribute", "<u2")])
    vertices = np.frombuffer(raw, dtype=record, count=count, offset=84)["vertices"].reshape(-1, 3) * 0.001
    base_link = xacro._root.find("link[@name='base_link']/visual/origin")
    offset_x, offset_y, _ = xacro.numbers(base_link.get("xyz"))
    yaw = xacro.numbers(base_link.get("rpy"))[2]
    x = math.cos(yaw) * vertices[:, 0] - math.sin(yaw) * vertices[:, 1] + offset_x
    y = math.sin(yaw) * vertices[:, 0] + math.cos(yaw) * vertices[:, 1] + offset_y
    return np.array([x.min(), y.min()]), np.array([x.max(), y.max()])


def test_chassis_constants_cover_the_mesh_with_at_most_a_few_millimetres_of_margin():
    low, high = mesh_extent_in_base_link_m()
    assert 0 <= low[0] - CHASSIS_X_M[0] < 0.005
    assert 0 <= CHASSIS_X_M[1] - high[0] < 0.005
    assert 0 <= CHASSIS_HALF_WIDTH_M - max(-low[1], high[1]) < 0.005


def test_wheel_width_constants_match_the_urdf():
    xacro = XacroModel(URDF_XACRO)
    assert xacro._properties["wheel_width_rear"] == pytest.approx(WHEEL_WIDTH_REAR_M)
    assert xacro._properties["wheel_width_front"] == pytest.approx(WHEEL_WIDTH_FRONT_M)


def test_cli_exits_with_the_limit_code_and_prints_the_diagnostics(tmp_path, capsys):
    trace = tmp_path / "trace.csv"
    trace.write_text("".join(f"{t_s},1.5,4.0,0.0\n" for t_s in range(50)), encoding="utf-8")
    log = tmp_path / "mission.log"
    log.write_text(LOG, encoding="utf-8")
    assert main(["--trace", str(trace), "--log", str(log), "--world", str(WORLD)]) == 5
    output = capsys.readouterr().out
    assert "DIAG ground_truth final_distance_m=" in output
    assert "DIAG ground_truth FAIL" in output


# ---------------------------------------------------------------- faixa da direita (C3)

GRID = StreetGrid((-6.0, -1.0, 1.0, 6.0), (-4.0, -1.1, 1.1, 4.0), (1.0, 1.0, 1.0, 1.0), (1.0, 0.8, 0.8, 1.0))
LANE_DISC = (Disc(0.0, 0.0, 0.7),)


def lane_of(sample: PoseSample, vehicle: VehicleConfig, grid: StreetGrid = GRID):
    polygon = footprint(sample, vehicle.wheelbase_m, vehicle.track_width_rear_m, vehicle.track_width_front_m,
                        vehicle.wheel_radius_m)
    return lane_margin(sample, polygon, grid, LANE_DISC)


def lane_evaluate(trace, vehicle: VehicleConfig):
    return evaluate_ground_truth(trace, [], OPEN_ARENA, START, LIMITS, vehicle.wheelbase_m, vehicle.track_width_rear_m,
                                 vehicle.track_width_front_m, vehicle.wheel_radius_m, GRID)


def lane_trace(y_m: float, yaw_rad: float, x_from_m: float = 5.0, x_to_m: float = 2.0) -> list[PoseSample]:
    """Trecho da rua norte, entre as esquinas de x=6 e x=1, na pista `y_m`."""
    return [PoseSample(float(step), x_from_m + (x_to_m - x_from_m) * step / 10, y_m, yaw_rad) for step in range(11)]


def test_the_car_centered_on_its_right_lane_is_inside_with_the_expected_margin(vehicle: VehicleConfig):
    west = lane_of(PoseSample(0.0, 3.0, 4.25, math.pi), vehicle)
    east = lane_of(PoseSample(0.0, 3.0, 3.75, 0.0), vehicle)
    assert west[0] == east[0] == "y=4"
    assert west[1] == pytest.approx(0.25 - CHASSIS_HALF_WIDTH_M)
    assert east[1] == pytest.approx(0.25 - CHASSIS_HALF_WIDTH_M)
    narrow = lane_of(PoseSample(0.0, 3.0, 1.1 + 0.2, math.pi), vehicle)
    assert narrow[1] == pytest.approx(0.20 - CHASSIS_HALF_WIDTH_M)
    vertical = lane_of(PoseSample(0.0, 6.25, 2.0, math.pi / 2), vehicle)      # norte pela rua x=6: direita = +x
    assert vertical[0] == "x=6" and vertical[1] == pytest.approx(0.25 - CHASSIS_HALF_WIDTH_M)


def test_a_trace_inside_the_right_lane_passes_the_lane_criterion(vehicle: VehicleConfig):
    result = lane_evaluate(lane_trace(4.25, math.pi), vehicle)
    assert result.lane_violations == ()
    assert result.min_lane_margin_m == pytest.approx(0.25 - CHASSIS_HALF_WIDTH_M)
    assert not [failure for failure in result.failures if failure.startswith("lane")]


def test_a_one_centimetre_invasion_of_the_axis_fails(vehicle: VehicleConfig):
    just_inside = lane_evaluate(lane_trace(4.0 + CHASSIS_HALF_WIDTH_M + 0.001, math.pi), vehicle)
    assert just_inside.lane_violations == ()
    result = lane_evaluate(lane_trace(4.0 + CHASSIS_HALF_WIDTH_M - 0.01, math.pi), vehicle)
    assert len(result.lane_violations) == 11
    assert result.lane_violations[0].distance_m == pytest.approx(0.01)
    assert result.lane_violations[0].street == "y=4"
    assert result.min_lane_margin_m == pytest.approx(-0.01)
    assert [failure for failure in result.failures if failure.startswith("lane_violations")]


def test_driving_on_the_axis_or_in_the_opposite_lane_fails(vehicle: VehicleConfig):
    assert lane_evaluate(lane_trace(4.0, math.pi), vehicle).lane_violations
    assert lane_evaluate(lane_trace(3.75, math.pi), vehicle).lane_violations      # faixa de quem vai a leste


def test_crossing_the_axis_inside_a_crossing_zone_is_allowed(vehicle: VehicleConfig):
    # cruzamento (1; 4): zona x em [0,25; 1,75]; cruzar o eixo y=4 ali não conta
    inside = [PoseSample(float(step), 1.0, 4.4 - 0.08 * step, -math.pi / 2) for step in range(11)]
    result = lane_evaluate(inside, vehicle)
    assert result.lane_violations == () and result.min_lane_margin_m is None
    just_outside_the_zone = lane_of(PoseSample(0.0, 1.8, 4.0, math.pi), vehicle)
    assert just_outside_the_zone is not None and just_outside_the_zone[1] < 0


def test_the_whole_central_roundabout_counts_as_a_crossing(vehicle: VehicleConfig):
    assert lane_of(PoseSample(0.0, 0.0, 0.9, math.pi), vehicle) is None
    assert lane_of(PoseSample(0.0, 0.0, -0.8, math.pi), vehicle) is None
    assert lane_of(PoseSample(0.0, 0.7, 0.0, math.pi / 2), vehicle) is None


def test_a_car_across_the_street_or_outside_any_street_is_not_checked(vehicle: VehicleConfig):
    assert lane_of(PoseSample(0.0, 3.0, 4.0, math.pi / 2), vehicle) is None
    assert lane_of(PoseSample(0.0, 3.0, 2.5, math.pi), vehicle) is None


def test_the_cli_reports_the_lane_violations(tmp_path, capsys):
    trace = tmp_path / "trace.csv"
    trace.write_text("".join(f"{t_s},{5.0 - 0.05 * t_s},4.0,3.14159265\n" for t_s in range(50)), encoding="utf-8")
    log = tmp_path / "mission.log"
    log.write_text(LOG, encoding="utf-8")
    assert main(["--trace", str(trace), "--log", str(log), "--world", str(WORLD)]) == 5
    output = capsys.readouterr().out
    assert "DIAG ground_truth lane_violations=" in output and "min_lane_margin_m=-" in output
    assert "DIAG ground_truth lane_violation t_s=" in output and "street=y=4" in output
