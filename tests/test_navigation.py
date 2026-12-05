import dataclasses
import math

import pytest
from trekking_core.backend import DriveCommand
from trekking_core.odometry import Pose
from trekking_core.settings import CONFIG_DIR, Corner, load_navigation
from trekking_navigation.navigator import CircuitNavigator, NavState, NoValidExitError
from trekking_perception.signs.detector import Route
from trekking_tools.mock_esp32 import MockEsp32Backend


@pytest.fixture
def navigation_config():
    return load_navigation(CONFIG_DIR / "navigation.json")


FINISH = Corner("largada_chegada", 3.5, 4.25)
EAST_PASSAGE = Corner("passagem_leste_sul", 6.0, -1.1)
LEFT_EXIT_XY = (1.0, 1.1)
START_FACING_WEST = Pose(3.5, 4.25, math.pi)
STREET_START_FACING_EAST = Pose(-6.0, 4.0, 0.0)
FRONT_OF_CORNER_M = 0.5
HEADING_YAW_RAD = {(1, 0): 0.0, (0, 1): math.pi / 2, (-1, 0): math.pi, (0, -1): -math.pi / 2}

# Rota D35: esquina, rumo de chegada, placa e saída esperada (a próxima esquina, ou a chegada na última).
D35_ROUTE = [
    ((1.0, 4.0), Route.NO_STRAIGHT, (1.0, 1.1)),
    ((1.0, 1.1), Route.RIGHT, (-1.0, 1.1)),
    ((-1.0, 1.1), Route.STRAIGHT, (-6.0, 1.1)),
    ((-6.0, 1.1), Route.LEFT, (-6.0, -1.1)),
    ((-6.0, -1.1), Route.NO_STRAIGHT, (-1.0, -1.1)),
    ((-1.0, -1.1), Route.NO_RIGHT, (1.0, -1.1)),
    ((1.0, -1.1), Route.NO_LEFT, (6.0, -1.1)),
    ((6.0, -1.1), Route.LEFT, (6.0, 1.1)),
    ((6.0, 1.1), Route.STRAIGHT, (6.0, 4.0)),
    ((6.0, 4.0), Route.LEFT, (3.5, 4.25)),
]


def navigator_before(config, vehicle, corner_xy, arrival):
    """Navegador cujo alvo é o cruzamento `corner_xy`, vindo de `arrival` (rumo cardinal), com o ponto de passagem em ordem."""
    start = Pose(corner_xy[0] - arrival[0] * FRONT_OF_CORNER_M, corner_xy[1] - arrival[1] * FRONT_OF_CORNER_M,
                 HEADING_YAW_RAD[arrival])
    navigator = CircuitNavigator(config, vehicle)
    navigator.start(start)
    assert (navigator.target.x_m, navigator.target.y_m) == corner_xy
    return navigator


def navigator_on_street(navigation_config, vehicle, start=STREET_START_FACING_EAST):
    navigator = CircuitNavigator(navigation_config, vehicle)
    navigator.start(start)
    return navigator


def xy(corner):
    return (corner.x_m, corner.y_m)


def at_aim(navigator, yaw_rad):
    """Pose exatamente no ponto de virada atual."""
    return Pose(*navigator.aim_point, yaw_rad)


WEST = (-1, 0)
EAST = (1, 0)
SOUTH = (0, -1)
NORTH = (0, 1)
WEST_ARRIVAL = ((-1.0, 4.0), WEST)
SOUTH_ARRIVAL = ((-1.0, 1.1), SOUTH)
EAST_ARRIVAL_SOUTH_STREET = ((-1.0, -1.1), EAST)


def test_first_target_after_green_is_the_crossing_ahead_of_the_start_heading(navigation_config, vehicle):
    assert xy(navigator_on_street(navigation_config, vehicle, START_FACING_WEST).target) == (1.0, 4.0)
    assert xy(navigator_on_street(navigation_config, vehicle, Pose(-6.0, 4.0, -math.pi / 2)).target) == (-6.0, 1.1)
    assert xy(navigator_on_street(navigation_config, vehicle, Pose(0.0, 4.0, 0.0)).target) == (1.0, 4.0)


def test_start_without_a_crossing_ahead_is_rejected(navigation_config, vehicle):
    navigator = CircuitNavigator(navigation_config, vehicle)
    with pytest.raises(ValueError, match="nenhum cruzamento"):
        navigator.start(Pose(6.0, 4.0, 0.0))


def test_a_waypoint_off_the_streets_is_rejected(navigation_config, vehicle):
    off_grid = dataclasses.replace(navigation_config, waypoints=(Corner("fora", 2.0, 2.0),))
    with pytest.raises(ValueError, match="fora das ruas"):
        CircuitNavigator(off_grid, vehicle)
    mid_street_first = dataclasses.replace(navigation_config, waypoints=(FINISH, FINISH))
    with pytest.raises(ValueError, match="só o último"):
        CircuitNavigator(mid_street_first, vehicle)


def test_loop_is_not_supported(navigation_config, vehicle):
    with pytest.raises(ValueError, match="loop"):
        CircuitNavigator(dataclasses.replace(navigation_config, loop=True), vehicle)


@pytest.mark.parametrize("route, expected_xy", [(Route.STRAIGHT, (-6.0, 4.0)), (Route.LEFT, (-1.0, 1.1))])
def test_a_mandatory_sign_forces_the_exit(navigation_config, vehicle, route, expected_xy):
    corner, arrival = WEST_ARRIVAL
    exit_corner = navigator_before(navigation_config, vehicle, corner, arrival).set_sign(route)
    assert xy(exit_corner) == expected_xy


def test_a_mandatory_sign_forces_an_exit_even_when_it_lengthens_the_path(navigation_config, vehicle):
    corner, arrival = EAST_ARRIVAL_SOUTH_STREET
    navigator = navigator_before(navigation_config, vehicle, corner, arrival)
    assert xy(navigator.set_sign(Route.LEFT)) == (-1.0, 1.1)


def test_a_prohibition_takes_the_exit_with_the_shortest_path_to_the_next_waypoint(navigation_config, vehicle):
    corner, arrival = EAST_ARRIVAL_SOUTH_STREET
    navigator = navigator_before(navigation_config, vehicle, corner, arrival)
    assert xy(navigator.set_sign(Route.NO_RIGHT)) == (1.0, -1.1)


def test_the_waypoint_decides_the_exit_that_the_finish_alone_would_not_choose(navigation_config, vehicle):
    toward_passage = navigator_before(navigation_config, vehicle, (1.0, 1.1), EAST)
    assert xy(toward_passage.set_sign(Route.NO_RIGHT)) == (6.0, 1.1)
    finish_only = dataclasses.replace(navigation_config, waypoints=(FINISH,))
    toward_finish = navigator_before(finish_only, vehicle, (1.0, 1.1), EAST)
    assert xy(toward_finish.set_sign(Route.NO_RIGHT)) == (1.0, 4.0)


def tied_grid(navigation_config, **changes):
    """Grade 3x3 simétrica: chegando a leste em (0; 2) com o ponto em (2; 2), norte e sul custam igual."""
    return dataclasses.replace(navigation_config, street_x_m=(-2.0, 0.0, 2.0), street_y_m=(0.0, 2.0, 4.0),
                               waypoints=(Corner("ponto", 2.0, 2.0),), **changes)


def test_a_tie_in_cost_follows_the_prohibition_priority(navigation_config, vehicle):
    for priority, expected_xy in [((Route.STRAIGHT, Route.RIGHT, Route.LEFT), (0.0, 0.0)),
                                  ((Route.STRAIGHT, Route.LEFT, Route.RIGHT), (0.0, 4.0))]:
        config = tied_grid(navigation_config, prohibition_priority=priority)
        navigator = navigator_before(config, vehicle, (0.0, 2.0), EAST)
        assert xy(navigator.set_sign(Route.NO_STRAIGHT)) == expected_xy


@pytest.mark.parametrize("route", list(Route))
def test_no_sign_ever_sends_the_car_back_where_it_came_from(navigation_config, vehicle, route):
    corner, arrival = SOUTH_ARRIVAL
    exit_corner = navigator_before(navigation_config, vehicle, corner, arrival).set_sign(route)
    assert xy(exit_corner) != (-1.0, 4.0)


def test_the_right_turn_at_an_edge_corner_has_no_exit_in_the_grid(navigation_config, vehicle):
    corner, arrival = WEST_ARRIVAL
    navigator = navigator_before(navigation_config, vehicle, corner, arrival)
    with pytest.raises(NoValidExitError):
        navigator.set_sign(Route.RIGHT)


def test_a_prohibition_skips_the_exit_that_leaves_the_grid(navigation_config, vehicle):
    corner, arrival = WEST_ARRIVAL
    navigator = navigator_before(navigation_config, vehicle, corner, arrival)
    assert xy(navigator.set_sign(Route.NO_LEFT)) == (-6.0, 4.0)


def test_passing_a_waypoint_makes_the_next_one_the_objective(navigation_config, vehicle):
    config = dataclasses.replace(navigation_config, waypoints=(Corner("ponto", 1.0, 1.1), FINISH))
    navigator = navigator_before(config, vehicle, (1.0, 4.0), WEST)
    navigator.set_sign(Route.LEFT)
    navigator.update(at_aim(navigator, math.pi))
    assert xy(navigator.target) == (1.0, 1.1)
    assert xy(navigator.set_sign(Route.NO_RIGHT)) == (6.0, 1.1)


def toward_the_finish(navigation_config, vehicle):
    finish_only = dataclasses.replace(navigation_config, waypoints=(FINISH,))
    return navigator_before(finish_only, vehicle, (6.0, 4.0), NORTH)


def test_the_finish_in_the_middle_of_a_street_becomes_the_final_target(navigation_config, vehicle):
    navigator = toward_the_finish(navigation_config, vehicle)
    assert navigator.set_sign(Route.LEFT) == FINISH
    step = navigator.update(at_aim(navigator, math.pi / 2))
    assert step.state is NavState.DRIVING and step.passed_corner == Corner("corner_x3_y3", 6.0, 4.0)
    assert step.target == FINISH
    near_finish = navigator.update(Pose(FINISH.x_m + navigation_config.goal_tolerance_m - 0.01, FINISH.y_m, math.pi))
    assert near_finish.state is NavState.FINISHED and near_finish.command == DriveCommand(0.0, 0.0)
    assert navigator.update(Pose(0.0, 0.0, 0.0)).state is NavState.FINISHED


def test_the_finish_does_not_take_a_sign(navigation_config, vehicle):
    navigator = toward_the_finish(navigation_config, vehicle)
    navigator.set_sign(Route.LEFT)
    navigator.update(at_aim(navigator, math.pi / 2))
    with pytest.raises(RuntimeError, match="chegada"):
        navigator.set_sign(Route.STRAIGHT)


def test_the_whole_d35_route_visits_the_ten_corners_in_order_and_ends_on_the_finish(navigation_config, vehicle):
    navigator = navigator_on_street(navigation_config, vehicle, START_FACING_WEST)
    visited = []
    for corner_xy, route, expected_exit_xy in D35_ROUTE:
        assert xy(navigator.target) == corner_xy
        assert xy(navigator.set_sign(route)) == expected_exit_xy
        step = navigator.update(at_aim(navigator, 0.0))
        visited.append(xy(step.passed_corner))
    assert visited == [row[0] for row in D35_ROUTE]
    assert navigator.target == FINISH


def test_set_sign_hands_the_target_to_the_exit_when_the_corner_is_passed(navigation_config, vehicle):
    navigator = navigator_on_street(navigation_config, vehicle, START_FACING_WEST)
    exit_corner = navigator.set_sign(Route.STRAIGHT)
    step = navigator.update(at_aim(navigator, math.pi))
    assert step.state is NavState.DRIVING
    assert step.passed_corner == Corner("corner_x2_y3", 1.0, 4.0)
    assert step.target == exit_corner
    assert step.command.speed_m_s > 0


def test_set_sign_requires_an_active_route(navigation_config, vehicle):
    navigator = CircuitNavigator(navigation_config, vehicle)
    with pytest.raises(RuntimeError, match="IDLE"):
        navigator.set_sign(Route.LEFT)


def test_heading_off_the_target_gives_steer_toward_it(navigation_config, vehicle):
    to_the_left = navigator_on_street(navigation_config, vehicle).update(Pose(-6.0, 4.0, -0.3))
    to_the_right = navigator_on_street(navigation_config, vehicle).update(Pose(-6.0, 4.0, 0.3))
    assert to_the_left.command.steer_rad > 0
    assert to_the_right.command.steer_rad < 0


def test_large_heading_error_saturates_steer_at_max(navigation_config, vehicle):
    step = navigator_on_street(navigation_config, vehicle).update(Pose(-6.0, 4.0, -math.pi / 2))
    assert step.command.steer_rad == pytest.approx(vehicle.max_steer_rad)


def test_cruise_speed_when_far_and_aligned_and_corner_speed_near_or_misaligned(navigation_config, vehicle):
    cruise = navigator_on_street(navigation_config, vehicle).update(Pose(-6.0, 4.0, 0.0))
    assert cruise.command.speed_m_s == navigation_config.cruise_speed_m_s
    near_pose = Pose(-1.0 - navigation_config.corner_slowdown_radius_m + 0.1, 4.0, 0.0)
    assert navigator_on_street(navigation_config, vehicle).update(near_pose).command.speed_m_s == (
        navigation_config.corner_speed_m_s)
    misaligned = navigator_on_street(navigation_config, vehicle).update(Pose(-6.0, 4.0, math.pi / 2))
    assert misaligned.command.speed_m_s == navigation_config.corner_speed_m_s


def test_reverse_heading_with_large_cross_track_stays_within_limits_and_is_accepted_by_backend(
        navigation_config, vehicle, bridge):
    step = navigator_on_street(navigation_config, vehicle).update(Pose(-6.0, 3.0, math.pi))
    assert 0 <= step.command.speed_m_s <= min(navigation_config.cruise_speed_m_s, vehicle.max_speed_m_s)
    assert abs(step.command.steer_rad) <= vehicle.max_steer_rad
    MockEsp32Backend(bridge, vehicle, lambda: 0.0).send(step.command)


def test_navigator_clamps_to_vehicle_speed_limit_even_when_gains_are_extreme(navigation_config, vehicle):
    slow_vehicle = dataclasses.replace(vehicle, max_speed_m_s=navigation_config.cruise_speed_m_s)
    config = dataclasses.replace(navigation_config, kp_yaw=1e6, k_crosstrack=1e6)
    command = navigator_on_street(config, slow_vehicle).update(Pose(-6.0, 5.0, 3.0)).command
    assert command.speed_m_s <= slow_vehicle.max_speed_m_s
    assert abs(command.steer_rad) <= slow_vehicle.max_steer_rad


def test_constructor_rejects_cruise_speed_above_vehicle_limit(navigation_config, vehicle):
    with pytest.raises(ValueError, match="max_speed_m_s"):
        CircuitNavigator(navigation_config, dataclasses.replace(vehicle, max_speed_m_s=0.3))


def test_idle_before_start_and_after_stop_returns_stop_command(navigation_config, vehicle):
    navigator = CircuitNavigator(navigation_config, vehicle)
    pose = Pose(3.5, 4.25, math.pi)
    assert navigator.update(pose).state is NavState.IDLE
    assert navigator.update(pose).command == DriveCommand(0.0, 0.0)
    navigator.start(pose)
    assert navigator.update(pose).state is NavState.DRIVING
    navigator.stop()
    assert navigator.update(pose).state is NavState.IDLE


def test_corner_without_sign_holds_until_set_sign_then_drives_to_the_exit(navigation_config, vehicle):
    navigator = navigator_on_street(navigation_config, vehicle, START_FACING_WEST)
    first = navigator.target
    pose = Pose(navigator.aim_point[0] + 0.1, navigator.aim_point[1], math.pi)
    reached = navigator.update(pose)
    assert reached.state is NavState.CORNER_REACHED and reached.target == first
    assert reached.command == DriveCommand(0.0, 0.0)
    assert reached.passed_corner is None
    held = navigator.update(pose)
    assert held.state is NavState.CORNER_REACHED and held.command == DriveCommand(0.0, 0.0)
    exit_corner = navigator.set_sign(Route.LEFT)
    following = navigator.update(pose)
    assert following.state is NavState.DRIVING
    assert following.passed_corner == first
    assert following.target == exit_corner and xy(exit_corner) == LEFT_EXIT_XY
    assert following.command.speed_m_s > 0


def test_a_second_sign_at_the_same_corner_is_rejected_until_the_corner_is_passed(navigation_config, vehicle):
    navigator = navigator_on_street(navigation_config, vehicle, START_FACING_WEST)
    navigator.set_sign(Route.LEFT)
    with pytest.raises(RuntimeError, match="já aplicada"):
        navigator.set_sign(Route.RIGHT)
    navigator.update(at_aim(navigator, math.pi))
    navigator.set_sign(Route.STRAIGHT)


# ---------------------------------------------------------------- faixa da direita (D40)

HEADING_NAMES = {(1, 0): "east", (-1, 0): "west", (0, 1): "north", (0, -1): "south"}
OFFSET_Y_M = {-4.0: 0.25, -1.1: 0.20, 1.1: 0.20, 4.0: 0.25}
OFFSET_X_M = {-6.0: 0.25, -1.0: 0.25, 1.0: 0.25, 6.0: 0.25}


def lane_offset_m(heading, corner_xy):
    """Largura / 4 da rua que o carro percorre ao sair de `corner_xy` com `heading`."""
    return OFFSET_Y_M[corner_xy[1]] if heading[1] == 0 else OFFSET_X_M[corner_xy[0]]


def right_of(heading):
    return (heading[1], -heading[0])


def test_the_config_describes_a_right_hand_drive_with_one_width_per_street(navigation_config):
    assert navigation_config.drive_side == "right"
    assert navigation_config.street_x_width_m == (1.0, 1.0, 1.0, 1.0)
    assert navigation_config.street_y_width_m == (1.0, 0.8, 0.8, 1.0)
    assert (navigation_config.start_finish.x_m, navigation_config.start_finish.y_m) == (3.5, 4.25)


@pytest.mark.parametrize("arrival, corner_xy, offset_m", [
    (WEST, (1.0, 4.0), 0.25), (EAST, (-6.0, 4.0), 0.25), (NORTH, (6.0, -1.1), 0.25), (SOUTH, (-6.0, 1.1), 0.25),
    (WEST, (1.0, 1.1), 0.20), (EAST, (-1.0, -1.1), 0.20), (SOUTH, (-1.0, 1.1), 0.25), (NORTH, (1.0, -1.1), 0.25)])
def test_the_straight_aim_is_the_right_lane_at_the_crossing(navigation_config, vehicle, arrival, corner_xy, offset_m):
    """C1.a: o alvo é o eixo deslocado `largura / 4` à direita do rumo (reta da faixa)."""
    navigator = navigator_before(navigation_config, vehicle, corner_xy, arrival)
    right = right_of(arrival)
    assert navigator.aim_point == pytest.approx((corner_xy[0] + offset_m * right[0], corner_xy[1] + offset_m * right[1]))


def test_the_guidance_converges_to_the_right_lane_line_of_each_leg(navigation_config, vehicle):
    navigator = navigator_on_street(navigation_config, vehicle, START_FACING_WEST)
    on_lane = navigator.update(Pose(3.0, 4.25, math.pi)).command
    assert abs(on_lane.steer_rad) < 1e-6
    too_far_north = navigator.update(Pose(3.0, 4.45, math.pi)).command
    too_far_south = navigator.update(Pose(3.0, 4.05, math.pi))
    assert too_far_north.steer_rad > 0    # heading west, north is to the right: steers left (positive) toward the lane
    assert too_far_south.command.steer_rad < 0
    assert abs(navigator.update(Pose(3.0, 4.0, math.pi)).command.steer_rad) > 0   # the axis is not the target


ALL_MANEUVERS = [(Route.STRAIGHT, 0), (Route.RIGHT, 1), (Route.LEFT, -1)]


@pytest.mark.parametrize("corner_xy, arrival", [
    ((1.0, 4.0), WEST), ((1.0, 1.1), SOUTH), ((-1.0, 1.1), WEST), ((-6.0, -1.1), SOUTH), ((-1.0, -1.1), EAST),
    ((6.0, -1.1), EAST), ((6.0, 1.1), NORTH), ((-6.0, 1.1), WEST)])
@pytest.mark.parametrize("route", [Route.STRAIGHT, Route.RIGHT, Route.LEFT])
def test_the_turn_point_is_where_the_right_lanes_of_arrival_and_exit_cross(
        navigation_config, vehicle, corner_xy, arrival, route):
    """C1.b: direita, esquerda e reto, nas ruas de 1,0 m e de 0,8 m."""
    navigator = navigator_before(navigation_config, vehicle, corner_xy, arrival)
    try:
        navigator.set_sign(route)
    except NoValidExitError:
        pytest.skip("saída fora da grade")
    exit_heading = {Route.STRAIGHT: arrival, Route.LEFT: (-arrival[1], arrival[0]), Route.RIGHT: (arrival[1], -arrival[0])}[route]
    offset_in = lane_offset_m(arrival, corner_xy)
    expected = [corner_xy[0] + offset_in * right_of(arrival)[0], corner_xy[1] + offset_in * right_of(arrival)[1]]
    if exit_heading != arrival:
        offset_out = lane_offset_m(exit_heading, corner_xy)
        expected[0] += offset_out * right_of(exit_heading)[0]
        expected[1] += offset_out * right_of(exit_heading)[1]
    assert navigator.aim_point == pytest.approx(tuple(expected))


def test_the_turn_point_of_a_right_turn_into_a_narrow_street_uses_both_widths(navigation_config, vehicle):
    navigator = navigator_before(navigation_config, vehicle, (1.0, 1.1), SOUTH)    # x=1 (1,0 m) -> y=1,1 (0,8 m)
    navigator.set_sign(Route.RIGHT)
    # chegando ao sul pela rua x=1 (faixa x = 1 - 0,25), saindo a oeste pela rua y=1,1 (faixa y = 1,1 + 0,20)
    assert navigator.aim_point == pytest.approx((0.75, 1.30))


def test_the_first_target_from_the_start_lane_the_finish_and_the_goal_tolerance_stay_coherent(navigation_config, vehicle):
    """C1.c"""
    navigator = navigator_on_street(navigation_config, vehicle, START_FACING_WEST)
    assert xy(navigator.target) == (1.0, 4.0)
    assert navigator.aim_point == pytest.approx((1.0, 4.25))
    assert xy(FINISH) == (navigation_config.start_finish.x_m, navigation_config.start_finish.y_m)
    assert navigation_config.waypoints[-1] == FINISH
    assert navigation_config.goal_tolerance_m == 0.18


def test_the_finish_target_follows_the_right_lane_of_the_exit_heading(navigation_config, vehicle):
    finish_only = dataclasses.replace(navigation_config, waypoints=(FINISH,))
    from_the_east = navigator_before(finish_only, vehicle, (6.0, 4.0), NORTH)
    assert from_the_east.set_sign(Route.LEFT) == FINISH
    from_the_other_side = navigator_before(finish_only, vehicle, (1.0, 4.0), EAST)
    assert xy(from_the_other_side.set_sign(Route.STRAIGHT)) == (3.5, 3.75)    # faixa da direita de quem vai a leste


def test_the_whole_d35_route_fed_sign_by_sign_aims_only_at_right_lane_points(navigation_config, vehicle):
    """C1.d: 10 esquinas na ordem da tabela, todos os alvos na faixa da direita."""
    navigator = navigator_on_street(navigation_config, vehicle, START_FACING_WEST)
    arrival = WEST
    visited = []
    for corner_xy, route, expected_exit_xy in D35_ROUTE:
        assert xy(navigator.target) == corner_xy
        exit_corner = navigator.set_sign(route)
        assert xy(exit_corner) == expected_exit_xy
        exit_heading = _cardinal(corner_xy, expected_exit_xy)
        aim = navigator.aim_point
        step = navigator.update(Pose(*aim, HEADING_YAW_RAD[exit_heading]))
        visited.append(xy(step.passed_corner))
        arrival = exit_heading
        # a faixa seguinte: o próximo alvo está na faixa da direita do novo rumo
        if navigator.state is NavState.DRIVING and not navigator._target_is_goal:
            nxt = navigator.aim_point
            next_corner = xy(navigator.target)
            offset = lane_offset_m(arrival, next_corner)
            expected_lane = (next_corner[0] + offset * right_of(arrival)[0], next_corner[1] + offset * right_of(arrival)[1])
            assert nxt == pytest.approx(expected_lane)
    assert visited == [row[0] for row in D35_ROUTE]
    assert navigator.aim_point == pytest.approx((3.5, 4.25))


def _cardinal(origin_xy, end_xy):
    dx, dy = end_xy[0] - origin_xy[0], end_xy[1] - origin_xy[1]
    return (1 if dx > 0 else -1, 0) if abs(dx) >= abs(dy) else (0, 1 if dy > 0 else -1)
