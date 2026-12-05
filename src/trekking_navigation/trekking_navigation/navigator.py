"""Navegador por objetivo da Mini-Cidade: guia o carro de esquina em esquina pela pose da odometria.

Sem estimativa própria de posição e sem I/O: recebe a `Pose`, devolve um `DriveCommand` físico.
Convenção de sinais em `trekking_core.kinematics`; geometria da arena, pontos de passagem e ganhos em
`config/navigation.json`. A placa de cada esquina escolhe a saída que dá o caminho mais curto, sem retorno, até
o próximo ponto de passagem. O guiamento é Stanley sobre o segmento entre o ponto de virada anterior e o atual,
mais correção de rumo.

Faixa da direita (D40): o carro segue o eixo de cada rua deslocado de `largura / 4` à direita do rumo. O ponto de
virada de uma esquina é o encontro da faixa da direita de chegada com a de saída (no reto, a própria faixa).
"""
import heapq
import logging
import math
from dataclasses import dataclass
from enum import Enum

from trekking_core.backend import DriveCommand
from trekking_core.odometry import Pose, normalize_angle_rad
from trekking_core.route import Route
from trekking_core.settings import Corner, NavigationConfig, VehicleConfig

LOGGER = logging.getLogger(__name__)

STOP_COMMAND = DriveCommand(0.0, 0.0)
PROHIBITION_TO_MANEUVER = {Route.NO_STRAIGHT: Route.STRAIGHT, Route.NO_RIGHT: Route.RIGHT, Route.NO_LEFT: Route.LEFT}
POSITION_TOLERANCE_M = 1e-6
COST_TIE_TOLERANCE_M = 1e-6
Heading = tuple[int, int]
Node = tuple[int, int]


@dataclass(frozen=True)
class _Exit:
    corner: Corner
    heading: Heading
    is_goal: bool


class NavState(Enum):
    IDLE = "idle"
    DRIVING = "driving"
    CORNER_REACHED = "corner_reached"
    FINISHED = "finished"


class NoValidExitError(RuntimeError):
    """A placa não deixa nenhuma saída que exista no grid de ruas a partir da esquina atual."""


@dataclass(frozen=True)
class NavigationStep:
    """Resultado de um ciclo: estado, comando a enviar, esquina-alvo e distância até ela em m.

    `passed_corner` é a esquina que este ciclo acabou de deixar para trás (curva feita com placa aplicada).
    """
    state: NavState
    command: DriveCommand
    target: Corner
    distance_to_target_m: float
    passed_corner: Corner | None = None


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def _cardinal_direction(dx_m: float, dy_m: float) -> Heading:
    if abs(dx_m) >= abs(dy_m):
        return (1 if dx_m >= 0 else -1, 0)
    return (0, 1 if dy_m >= 0 else -1)


def _right_of(heading: Heading) -> Heading:
    """Vetor unitário à direita do rumo cardinal."""
    return (heading[1], -heading[0])


def _maneuver_headings(arrival: Heading) -> dict[Route, Heading]:
    return {Route.STRAIGHT: arrival, Route.LEFT: (-arrival[1], arrival[0]), Route.RIGHT: (arrival[1], -arrival[0])}


class CircuitNavigator:
    """Leva o carro pelos pontos de passagem de `config.waypoints`, o último sendo a chegada.

    Fluxo: `start(pose)`, depois `update(pose)` a cada ciclo. O primeiro alvo é o cruzamento à frente da largada
    pelo rumo da pose. Em cada esquina, `set_sign` escolhe a saída: a placa obrigatória a força; a de proibição
    elimina uma manobra, e fica a de menor caminho até o próximo ponto de passagem, sem retorno e dentro da grade
    (empate: `prohibition_priority`). Ao chegar à esquina com a placa já aplicada, o passo segue em `DRIVING`
    rumo à saída, sem parar. Sem placa, o passo vem com `CORNER_REACHED` e comando de parada, repetido até
    `set_sign`. A chegada, se ficar no meio de uma rua, vira alvo final quando a saída escolhida passa por ela, e
    termina em `FINISHED` com `goal_tolerance_m`.
    """

    def __init__(self, config: NavigationConfig, vehicle: VehicleConfig):
        if config.cruise_speed_m_s > vehicle.max_speed_m_s:
            raise ValueError(f"cruise_speed_m_s={config.cruise_speed_m_s} excede "
                             f"max_speed_m_s={vehicle.max_speed_m_s}")
        if config.corner_speed_m_s > config.cruise_speed_m_s:
            raise ValueError(f"corner_speed_m_s={config.corner_speed_m_s} excede "
                             f"cruise_speed_m_s={config.cruise_speed_m_s}")
        if config.loop:
            raise ValueError("loop=true não é suportado: a rota termina na chegada")
        self._config = config
        self._max_steer_rad = vehicle.max_steer_rad
        self._max_speed_m_s = min(config.cruise_speed_m_s, vehicle.max_speed_m_s)
        self._check_waypoints_lie_on_streets()
        self._state = NavState.IDLE
        self._waypoint_index = 0
        self._target = Corner("largada", config.start_finish.x_m, config.start_finish.y_m)
        self._target_is_goal = False
        self._arrival: Heading = (-1, 0)
        self._pending_exit: _Exit | None = None
        self._segment_start_m = (config.start_finish.x_m, config.start_finish.y_m)

    @property
    def aim_point(self) -> tuple[float, float]:
        """Ponto que o guiamento persegue: o ponto de virada da esquina-alvo, ou a chegada.

        Sem placa aplicada, é o ponto da faixa de chegada no cruzamento (saída em frente).
        """
        target = self._target
        if self._target_is_goal:
            return (target.x_m, target.y_m)
        exit_heading = self._pending_exit.heading if self._pending_exit is not None else self._arrival
        return self.turn_point(target, self._arrival, exit_heading)

    def turn_point(self, corner: Corner, arrival: Heading, exit_heading: Heading) -> tuple[float, float]:
        """Encontro das faixas da direita de chegada e de saída no cruzamento `corner` (D40)."""
        node = self._node_of(corner)
        arrival_offset_m = self._lane_offset_m(node, arrival)
        right_in = _right_of(arrival)
        x_m = corner.x_m + arrival_offset_m * right_in[0]
        y_m = corner.y_m + arrival_offset_m * right_in[1]
        if exit_heading != arrival:
            exit_offset_m = self._lane_offset_m(node, exit_heading)
            right_out = _right_of(exit_heading)
            x_m += exit_offset_m * right_out[0]
            y_m += exit_offset_m * right_out[1]
        return (x_m, y_m)

    def _lane_offset_m(self, node: Node, heading: Heading) -> float:
        """Deslocamento do centro da faixa da direita ao eixo da rua que passa por `node` com `heading`."""
        width_m = self._config.street_y_width_m[node[1]] if heading[1] == 0 else self._config.street_x_width_m[node[0]]
        return width_m / 4

    @property
    def state(self) -> NavState:
        return self._state

    @property
    def target(self) -> Corner:
        return self._target

    @property
    def config(self) -> NavigationConfig:
        return self._config

    def start(self, pose: Pose) -> None:
        """Começa pelo cruzamento à frente de `pose` no rumo cardinal do yaw, ancorando o primeiro segmento nela."""
        heading = _cardinal_direction(math.cos(pose.yaw_rad), math.sin(pose.yaw_rad))
        self._target = self._first_crossing_ahead(pose, heading)
        self._arrival = heading
        self._waypoint_index = 0
        self._target_is_goal = self._is_goal(self._target, 0)
        self._pending_exit = None
        self._segment_start_m = (pose.x_m, pose.y_m)
        self._state = NavState.DRIVING
        LOGGER.info("Rota iniciada rumo a %s, ponto de virada (%.3f, %.3f)", self._target.name, *self.aim_point)

    def stop(self) -> None:
        self._state = NavState.IDLE

    def set_sign(self, route: Route) -> Corner:
        """Aplica a placa à esquina-alvo atual e devolve a saída escolhida: a esquina seguinte, ou a chegada.

        A saída parte do rumo de chegada à esquina-alvo. Levanta `RuntimeError` fora de `DRIVING` e
        `CORNER_REACHED`, se a esquina-alvo já recebeu uma placa ou se é a chegada, e `NoValidExitError` se a
        placa não deixar saída na grade.
        """
        if self._state not in (NavState.DRIVING, NavState.CORNER_REACHED):
            raise RuntimeError(f"set_sign exige DRIVING ou CORNER_REACHED, estado atual: {self._state.name}")
        corner = self._target
        if self._pending_exit is not None:
            raise RuntimeError(f"placa já aplicada a {corner.name}")
        if self._target_is_goal:
            raise RuntimeError(f"{corner.name} é a chegada e não recebe placa")
        self._pending_exit = self._resolve_exit(corner, self._arrival, route)
        return self._pending_exit.corner

    def update(self, pose: Pose) -> NavigationStep:
        """Um ciclo de navegação com a pose atual.

        Comando de parada em `IDLE`, `FINISHED` e em `CORNER_REACHED` (esquina sem placa, repetido até
        `set_sign`). Com a placa aplicada, chegar à esquina ou sair de `CORNER_REACHED` avança para a
        saída no mesmo ciclo e informa a esquina deixada em `passed_corner`.
        """
        passed: Corner | None = None
        if self._state is NavState.CORNER_REACHED:
            if self._pending_exit is None:
                return self._stopped_step(pose)
            passed = self._advance()
        if self._state in (NavState.IDLE, NavState.FINISHED):
            return self._stopped_step(pose)
        target = self._target
        distance_m = self._distance_to_aim_m(pose)
        tolerance_m = self._config.goal_tolerance_m if self._target_is_goal else self._config.corner_turn_radius_m
        if distance_m <= tolerance_m:
            if self._target_is_goal or self._pending_exit is None:
                self._state = NavState.FINISHED if self._target_is_goal else NavState.CORNER_REACHED
                LOGGER.info("Esquina %s alcançada (%s)", target.name, self._state.name)
                return NavigationStep(self._state, STOP_COMMAND, target, distance_m, passed)
            passed = self._advance()
            target = self._target
            distance_m = self._distance_to_aim_m(pose)
        self._state = NavState.DRIVING
        return NavigationStep(self._state, self._guide(pose, self.aim_point, distance_m), target, distance_m, passed)

    def _distance_to_aim_m(self, pose: Pose) -> float:
        aim_x, aim_y = self.aim_point
        return math.hypot(aim_x - pose.x_m, aim_y - pose.y_m)

    def _stopped_step(self, pose: Pose) -> NavigationStep:
        return NavigationStep(self._state, STOP_COMMAND, self._target, self._distance_to_aim_m(pose))

    def _advance(self) -> Corner:
        reached = self._target
        waypoints = self._config.waypoints
        if self._waypoint_index < len(waypoints) - 1 and self._is_at(reached, waypoints[self._waypoint_index]):
            self._waypoint_index += 1
        exit_corner = self._pending_exit
        self._segment_start_m = self.aim_point
        self._target = exit_corner.corner
        self._arrival = exit_corner.heading
        self._target_is_goal = exit_corner.is_goal
        self._pending_exit = None
        self._state = NavState.DRIVING
        LOGGER.info("Esquina %s deixada para trás, próximo ponto de virada (%.3f, %.3f)", reached.name, *self.aim_point)
        return reached

    def _guide(self, pose: Pose, aim_m: tuple[float, float], distance_m: float) -> DriveCommand:
        config = self._config
        segment_dx = aim_m[0] - self._segment_start_m[0]
        segment_dy = aim_m[1] - self._segment_start_m[1]
        if math.hypot(segment_dx, segment_dy) > config.min_segment_length_m and distance_m > config.heading_mode_distance_m:
            path_yaw_rad = math.atan2(segment_dy, segment_dx)
            offset_x = pose.x_m - self._segment_start_m[0]
            offset_y = pose.y_m - self._segment_start_m[1]
            cross_track_m = -offset_x * math.sin(path_yaw_rad) + offset_y * math.cos(path_yaw_rad)
            correction_rad = math.atan2(-config.k_crosstrack * cross_track_m, config.cross_track_lookahead_m)
            target_heading_rad = normalize_angle_rad(path_yaw_rad + correction_rad)
        else:
            target_heading_rad = math.atan2(aim_m[1] - pose.y_m, aim_m[0] - pose.x_m)
        heading_error_rad = normalize_angle_rad(target_heading_rad - pose.yaw_rad)
        steer_rad = self._max_steer_rad * _clamp(config.kp_yaw * heading_error_rad, -1.0, 1.0)
        slow = abs(heading_error_rad) > config.corner_heading_error_rad or distance_m < config.corner_slowdown_radius_m
        speed_m_s = config.corner_speed_m_s if slow else config.cruise_speed_m_s
        return DriveCommand(_clamp(speed_m_s, 0.0, self._max_speed_m_s),
                            _clamp(steer_rad, -self._max_steer_rad, self._max_steer_rad))

    def _resolve_exit(self, corner: Corner, arrival: Heading, route: Route) -> _Exit:
        headings = _maneuver_headings(arrival)
        if route in PROHIBITION_TO_MANEUVER:
            forbidden = PROHIBITION_TO_MANEUVER[route]
            maneuvers = [maneuver for maneuver in self._config.prohibition_priority if maneuver is not forbidden]
        else:
            maneuvers = [route]
        objective_index = self._objective_index(corner)
        objective = self._config.waypoints[objective_index]
        node = self._node_of(corner)
        costs_m: dict[Route, float] = {}
        for maneuver in maneuvers:
            next_node = (node[0] + headings[maneuver][0], node[1] + headings[maneuver][1])
            if self._in_grid(next_node):
                costs_m[maneuver] = self._cost_via_edge_m(node, headings[maneuver], objective)
        if not costs_m:
            raise NoValidExitError(f"Placa {route.value} em {corner.name} não deixa saída no grid")
        chosen = None
        for maneuver, cost_m in costs_m.items():
            if chosen is None or cost_m < costs_m[chosen] - COST_TIE_TOLERANCE_M:
                chosen = maneuver
        heading = headings[chosen]
        LOGGER.info("Placa %s em %s rumo a %s: custos %s, saída %s, ponto de virada (%.3f, %.3f)", route.value,
                    corner.name, objective.name, {maneuver.value: round(cost_m, 3) for maneuver, cost_m in costs_m.items()},
                    chosen.value, *self.turn_point(corner, arrival, heading))
        next_node = (node[0] + heading[0], node[1] + heading[1])
        goal = self._config.waypoints[-1]
        if objective_index == len(self._config.waypoints) - 1 and self._edge_distance_to_m(node, heading, goal) is not None:
            return _Exit(self._goal_in_lane(goal, node, heading), heading, True)
        return _Exit(self._corner_at(next_node), heading, False)

    def _goal_in_lane(self, goal: Corner, node: Node, heading: Heading) -> Corner:
        """A chegada na faixa da direita do rumo de saída: o ponto do eixo da rua deslocado `largura / 4`."""
        offset_m = self._lane_offset_m(node, heading)
        right = _right_of(heading)
        if heading[1] == 0:
            axis_y_m = self._config.street_y_m[node[1]]
            return Corner(goal.name, goal.x_m, axis_y_m + offset_m * right[1])
        axis_x_m = self._config.street_x_m[node[0]]
        return Corner(goal.name, axis_x_m + offset_m * right[0], goal.y_m)

    def _cost_via_edge_m(self, node: Node, heading: Heading, objective: Corner) -> float:
        to_objective_m = self._edge_distance_to_m(node, heading, objective)
        if to_objective_m is not None:
            return to_objective_m
        next_node = (node[0] + heading[0], node[1] + heading[1])
        return self._edge_length_m(node, next_node) + self._cost_to_go_m(next_node, heading, objective)

    def _cost_to_go_m(self, node: Node, heading: Heading, objective: Corner) -> float:
        """Menor caminho em m, sem retorno, de `node` chegando com `heading` até `objective`; infinito sem caminho."""
        if self._is_at(self._corner_at(node), objective):
            return 0.0
        best_m = math.inf
        settled: set[tuple[Node, Heading]] = set()
        queue = [(0.0, node, heading)]
        while queue:
            cost_m, current, arrival = heapq.heappop(queue)
            if cost_m >= best_m:
                break
            if (current, arrival) in settled:
                continue
            settled.add((current, arrival))
            for exit_heading in _maneuver_headings(arrival).values():
                to_objective_m = self._edge_distance_to_m(current, exit_heading, objective)
                if to_objective_m is not None:
                    best_m = min(best_m, cost_m + to_objective_m)
                    continue
                next_node = (current[0] + exit_heading[0], current[1] + exit_heading[1])
                if self._in_grid(next_node):
                    heapq.heappush(queue, (cost_m + self._edge_length_m(current, next_node), next_node, exit_heading))
        return best_m

    def _edge_distance_to_m(self, node: Node, heading: Heading, point: Corner) -> float | None:
        """Distância em m de `node` até `point` se ele estiver na aresta que sai de `node` com `heading`."""
        next_node = (node[0] + heading[0], node[1] + heading[1])
        if not self._in_grid(next_node):
            return None
        origin, end = self._corner_at(node), self._corner_at(next_node)
        length_m = self._edge_length_m(node, next_node)
        along_m = ((point.x_m - origin.x_m) * (end.x_m - origin.x_m)
                   + (point.y_m - origin.y_m) * (end.y_m - origin.y_m)) / length_m
        across_m = ((point.x_m - origin.x_m) * (end.y_m - origin.y_m)
                    - (point.y_m - origin.y_m) * (end.x_m - origin.x_m)) / length_m
        # o custo da rota segue o eixo (D40): a chegada vale no eixo ou em qualquer das duas faixas da rua
        lateral_m = abs(across_m)
        on_street = lateral_m <= POSITION_TOLERANCE_M or abs(lateral_m - self._lane_offset_m(node, heading)) <= POSITION_TOLERANCE_M
        if not on_street or not POSITION_TOLERANCE_M < along_m <= length_m + POSITION_TOLERANCE_M:
            return None
        return along_m

    def _objective_index(self, corner: Corner) -> int:
        """Ponto de passagem que a saída de `corner` persegue: o seguinte se a própria esquina é o atual."""
        waypoints = self._config.waypoints
        at_current = self._is_at(corner, waypoints[self._waypoint_index])
        return self._waypoint_index + 1 if at_current and self._waypoint_index < len(waypoints) - 1 else self._waypoint_index

    def _is_goal(self, corner: Corner, waypoint_index: int) -> bool:
        waypoints = self._config.waypoints
        return waypoint_index == len(waypoints) - 1 and self._is_at(corner, waypoints[-1])

    def _first_crossing_ahead(self, pose: Pose, heading: Heading) -> Corner:
        node = self._node_of(Corner("pose", pose.x_m, pose.y_m))
        while self._in_grid(node):
            corner = self._corner_at(node)
            if (corner.x_m - pose.x_m) * heading[0] + (corner.y_m - pose.y_m) * heading[1] > POSITION_TOLERANCE_M:
                return corner
            node = (node[0] + heading[0], node[1] + heading[1])
        raise ValueError(f"nenhum cruzamento à frente de ({pose.x_m:.2f}, {pose.y_m:.2f}) rumo a {heading}")

    def _check_waypoints_lie_on_streets(self) -> None:
        waypoints = self._config.waypoints
        for index, waypoint in enumerate(waypoints):
            crossing_required = index < len(waypoints) - 1
            on_x_street = any(abs(waypoint.x_m - x_m) <= POSITION_TOLERANCE_M for x_m in self._config.street_x_m)
            on_y_street = any(abs(waypoint.y_m - y_m) <= POSITION_TOLERANCE_M for y_m in self._config.street_y_m)
            if not crossing_required:
                # a chegada pode ficar no eixo ou no centro de uma faixa da direita
                on_x_street = on_x_street or any(
                    abs(abs(waypoint.x_m - x_m) - width_m / 4) <= POSITION_TOLERANCE_M
                    for x_m, width_m in zip(self._config.street_x_m, self._config.street_x_width_m, strict=True))
                on_y_street = on_y_street or any(
                    abs(abs(waypoint.y_m - y_m) - width_m / 4) <= POSITION_TOLERANCE_M
                    for y_m, width_m in zip(self._config.street_y_m, self._config.street_y_width_m, strict=True))
            if not (on_x_street and on_y_street if crossing_required else on_x_street or on_y_street):
                raise ValueError(f"ponto de passagem {waypoint.name} fora das ruas"
                                 f"{' (só o último pode ficar no meio de uma rua)' if crossing_required else ''}")

    def _node_of(self, corner: Corner) -> Node:
        streets_x, streets_y = self._config.street_x_m, self._config.street_y_m
        return (min(range(len(streets_x)), key=lambda i: abs(streets_x[i] - corner.x_m)),
                min(range(len(streets_y)), key=lambda j: abs(streets_y[j] - corner.y_m)))

    def _corner_at(self, node: Node) -> Corner:
        i, j = node
        return Corner(f"corner_x{i}_y{j}", self._config.street_x_m[i], self._config.street_y_m[j])

    def _in_grid(self, node: Node) -> bool:
        return 0 <= node[0] < len(self._config.street_x_m) and 0 <= node[1] < len(self._config.street_y_m)

    def _edge_length_m(self, start: Node, end: Node) -> float:
        first, second = self._corner_at(start), self._corner_at(end)
        return math.hypot(second.x_m - first.x_m, second.y_m - first.y_m)

    @staticmethod
    def _is_at(corner: Corner, other: Corner) -> bool:
        return math.hypot(corner.x_m - other.x_m, corner.y_m - other.y_m) <= POSITION_TOLERANCE_M
