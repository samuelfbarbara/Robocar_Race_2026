"""Máquina de estados da missão: semáforo, navegação por esquinas, confirmação de placas e fail-safe.

Um `tick` por período de controle: lê o status, checa as flags, atualiza a odometria, roda a percepção
no período próprio e envia exatamente um comando. Todo fail-safe chama `stop()` e não tem retomada.
O relógio é injetado (`now_s`) e o log só registra eventos, nunca um registro por ciclo.
"""
import logging
import math
from dataclasses import dataclass
from enum import Enum

from trekking_core.backend import DriveCommand, LinkLostError, RobotBackend
from trekking_core.odometry import Pose
from trekking_core.protocol import CrcMismatchError, StatusFlags
from trekking_core.settings import Corner, MissionConfig, StartFinishConfig, check_mission_compatibility
from trekking_navigation.navigator import (
    STOP_COMMAND,
    CircuitNavigator,
    NavigationStep,
    NavState,
    NoValidExitError,
)
from trekking_navigation.pose import PoseProvider
from trekking_perception.camera.source import CameraUnavailableError
from trekking_perception.perception import Perception, PerceptionMode, PerceptionSample
from trekking_perception.signs.detector import Route

from trekking_mission.sign_vote import SignVote

LOGGER = logging.getLogger("trekking_mission")

NO_DEPTH_M = -1.0


class MissionState(Enum):
    WAIT_TRAFFIC_LIGHT = "wait_traffic_light"
    NAVIGATE_TO_WAYPOINT = "navigate_to_waypoint"
    DETECT_CORNER_SIGN = "detect_corner_sign"
    CORNER_WAIT_SIGN = "corner_wait_sign"
    FINISHED = "finished"
    FAILSAFE = "failsafe"


TERMINAL_STATES = (MissionState.FINISHED, MissionState.FAILSAFE)
PERCEPTION_MODE = {
    MissionState.WAIT_TRAFFIC_LIGHT: PerceptionMode.TRAFFIC_LIGHT,
    MissionState.NAVIGATE_TO_WAYPOINT: PerceptionMode.OFF,
    MissionState.DETECT_CORNER_SIGN: PerceptionMode.SIGNS,
    MissionState.CORNER_WAIT_SIGN: PerceptionMode.SIGNS,
}


class FailsafeReason(Enum):
    LINK_LOST = "link_lost"
    I2C_ERROR = "i2c_error"
    ESTOP_ACTIVE = "estop_active"
    WATCHDOG_TRIPPED = "watchdog_tripped"
    ENCODER_FAULT = "encoder_fault"
    CAMERA_UNAVAILABLE = "camera_unavailable"
    CAMERA_STALE = "camera_stale"
    NO_VALID_EXIT = "no_valid_exit"
    SIGN_TIMEOUT = "sign_timeout"
    ROUTE_ENDED_EARLY = "route_ended_early"
    UNEXPECTED_ERROR = "unexpected_error"
    ABORTED = "aborted"


CRITICAL_FLAGS = (
    (StatusFlags.ESTOP_ACTIVE, FailsafeReason.ESTOP_ACTIVE),
    (StatusFlags.WATCHDOG_TRIPPED, FailsafeReason.WATCHDOG_TRIPPED),
    (StatusFlags.ENCODER_FAULT, FailsafeReason.ENCODER_FAULT),
)


class EventKind(Enum):
    TRANSITION = "transition"
    SIGN_CONFIRMED = "sign_confirmed"
    CORNER_PASSED = "corner_passed"
    FAILSAFE = "failsafe"


@dataclass(frozen=True)
class MissionEvent:
    """Evento da missão: `state` é o estado depois dele e `fields` guarda os campos na ordem de inserção."""
    t_s: float
    kind: EventKind
    state: MissionState
    fields: tuple[tuple[str, str | int | float], ...]


@dataclass(frozen=True)
class TickResult:
    """Resultado de um ciclo. `command` é `None` quando o ciclo enviou `stop()`."""
    state: MissionState
    command: DriveCommand | None
    pose: Pose


class _FailsafeTrip(Exception):
    def __init__(self, reason: FailsafeReason, detail: str):
        super().__init__(detail)
        self.reason = reason
        self.detail = detail


class MissionManager:
    """Conduz a missão. `start(now_s)` uma vez, depois `tick(now_s)` a cada `control_period_s`.

    O fail-safe é terminal: depois dele só `stop()` é enviado. Uma exceção inesperada de dentro do ciclo
    também aciona o fail-safe (`UNEXPECTED_ERROR`), mas é relançada para o bug não passar em silêncio.
    """

    def __init__(self, config: MissionConfig, backend: RobotBackend, pose_source: PoseProvider,
                 navigator: CircuitNavigator, perception: Perception, start_finish: StartFinishConfig,
                 control_period_s: float):
        if not control_period_s > 0:
            raise ValueError(f"control_period_s deve ser > 0, recebeu {control_period_s}")
        if config.perception_period_s < control_period_s:
            raise ValueError(f"perception_period_s={config.perception_period_s} deve ser >= "
                             f"control_period_s={control_period_s}")
        check_mission_compatibility(config, navigator.config)
        self._config = config
        self._backend = backend
        self._pose_source = pose_source
        self._navigator = navigator
        self._perception = perception
        self._start_finish = start_finish
        self._perception_every_ticks = max(1, round(config.perception_period_s / control_period_s))
        self._vote = SignVote(config.sign_min_confidence, config.sign_confirm_count, config.sign_vote_window_s,
                              config.sign_depth_range_m)
        self._state: MissionState | None = None
        self._failsafe_reason: FailsafeReason | None = None
        self._events: list[MissionEvent] = []
        self._tick_index = 0
        self._leg = 0
        self._corners_passed = 0
        self._sign_latched = False
        self._crc_errors = 0
        self._esp32_crc_errors = 0
        self._mode = PerceptionMode.OFF
        self._stale_since_s = 0.0
        self._wait_started_s = 0.0

    @property
    def state(self) -> MissionState:
        if self._state is None:
            raise RuntimeError("a missão ainda não começou: chame start()")
        return self._state

    @property
    def failsafe_reason(self) -> FailsafeReason | None:
        return self._failsafe_reason

    @property
    def corners_passed(self) -> int:
        return self._corners_passed

    @property
    def events(self) -> tuple[MissionEvent, ...]:
        return tuple(self._events)

    @property
    def crc_errors(self) -> int:
        """Leituras de status com CRC inválido, isoladas, que o backend deixou passar."""
        return self._crc_errors

    @property
    def esp32_crc_errors(self) -> int:
        """Ciclos em que o ESP32 informou `CRC_ERROR_LAST_RX`."""
        return self._esp32_crc_errors

    def start(self, now_s: float) -> None:
        """Entra em `WAIT_TRAFFIC_LIGHT`, fixa a base da odometria na largada e checa as flags."""
        if self._state is not None:
            raise RuntimeError("start() já foi chamado")
        try:
            self._state = MissionState.WAIT_TRAFFIC_LIGHT
            start = self._start_finish
            self._pose_source.reset(Pose(start.x_m, start.y_m, start.yaw_rad))
            self._transition("none", MissionState.WAIT_TRAFFIC_LIGHT, "mission_started", now_s)
            self._read_status_and_update()
        except _FailsafeTrip as trip:
            self._enter_failsafe(trip.reason, now_s, trip.detail)
        except Exception as exc:
            self._enter_failsafe(FailsafeReason.UNEXPECTED_ERROR, now_s, repr(exc))
            raise

    def abort(self, now_s: float, detail: str) -> None:
        """Interrompe a missão por pedido externo (sinal, limite de tempo): fail-safe `ABORTED`. Terminal: não faz nada."""
        if self._state is None:
            raise RuntimeError("a missão ainda não começou: chame start()")
        if self._state in TERMINAL_STATES:
            return
        self._enter_failsafe(FailsafeReason.ABORTED, now_s, detail)

    def tick(self, now_s: float) -> TickResult:
        """Um ciclo de controle. Em estado terminal só envia `stop()`; nos demais, exatamente um comando."""
        if self._state is None:
            raise RuntimeError("a missão ainda não começou: chame start()")
        if self._state in TERMINAL_STATES:
            self._stop_backend()
            return TickResult(self._state, None, self._pose_source.pose)
        try:
            command = self._run_tick(now_s)
            if self._state in TERMINAL_STATES:
                self._guarded(self._backend.stop)
                command = None
            else:
                self._guarded(self._backend.send, command)
        except _FailsafeTrip as trip:
            self._enter_failsafe(trip.reason, now_s, trip.detail)
            command = None
        except Exception as exc:
            self._enter_failsafe(FailsafeReason.UNEXPECTED_ERROR, now_s, repr(exc))
            raise
        return TickResult(self._state, command, self._pose_source.pose)

    def _run_tick(self, now_s: float) -> DriveCommand:
        self._read_status_and_update()
        pose = self._pose_source.pose
        perception_due = self._tick_index % self._perception_every_ticks == 0
        self._tick_index += 1
        match self._state:
            case MissionState.WAIT_TRAFFIC_LIGHT:
                return self._wait_for_green(pose, now_s, perception_due)
            case MissionState.CORNER_WAIT_SIGN:
                return self._wait_for_sign(now_s, perception_due)
            case _:
                return self._navigate(pose, now_s, perception_due)

    def _read_status_and_update(self) -> None:
        try:
            status = self._backend.read_status()
        except CrcMismatchError:
            self._crc_errors += 1
            LOGGER.debug("CRC inválido isolado no status (%d)", self._crc_errors)
            return
        except (LinkLostError, OSError) as exc:
            raise _trip_for(exc) from exc
        if StatusFlags.CRC_ERROR_LAST_RX in status.flags:
            self._esp32_crc_errors += 1
        for flag, reason in CRITICAL_FLAGS:
            if flag in status.flags:
                raise _FailsafeTrip(reason, f"flag {flag.name} no status seq={status.seq}")
        self._pose_source.update_from_status(status)

    @staticmethod
    def _guarded(action, *args) -> None:
        try:
            action(*args)
        except (LinkLostError, OSError) as exc:
            raise _trip_for(exc) from exc

    def _stop_backend(self) -> bool:
        try:
            self._backend.stop()
        except (LinkLostError, OSError) as exc:
            LOGGER.debug("stop() falhou: %s", exc)
            return False
        return True

    def _wait_for_green(self, pose: Pose, now_s: float, perception_due: bool) -> DriveCommand:
        sample = self._perceive(now_s) if perception_due else None
        if sample is None or sample.light is None or not sample.light.start_authorized:
            return STOP_COMMAND
        self._navigator.start(pose)
        self._transition(MissionState.WAIT_TRAFFIC_LIGHT.name, MissionState.NAVIGATE_TO_WAYPOINT, "green_confirmed",
                         now_s)
        return self._navigate(pose, now_s, perception_due=False)

    def _wait_for_sign(self, now_s: float, perception_due: bool) -> DriveCommand:
        waited_s = now_s - self._wait_started_s
        if waited_s > self._config.sign_wait_timeout_s:
            raise _FailsafeTrip(FailsafeReason.SIGN_TIMEOUT,
                                f"sem placa confirmada há {waited_s:.3f} s em {self._navigator.target.name}")
        if perception_due:
            self._read_sign(now_s)
        return STOP_COMMAND

    def _navigate(self, pose: Pose, now_s: float, perception_due: bool) -> DriveCommand:
        step = self._navigator.update(pose)
        if step.passed_corner is not None:
            self._on_corner_passed(step.passed_corner, pose, now_s)
        if self._reached_finish(step, pose):
            self._navigator.stop()
            self._transition(self._state.name, MissionState.FINISHED, "finish_reached", now_s)
            return STOP_COMMAND
        if step.state is NavState.CORNER_REACHED:
            self._wait_started_s = now_s
            self._transition(self._state.name, MissionState.CORNER_WAIT_SIGN, "corner_reached_without_sign", now_s)
            return STOP_COMMAND
        self._update_sign_window(step.distance_to_target_m, now_s)
        if self._state is MissionState.DETECT_CORNER_SIGN and perception_due:
            self._read_sign(now_s)
        return step.command

    def _reached_finish(self, step: NavigationStep, pose: Pose) -> bool:
        enough_corners = self._corners_passed >= self._config.min_corners_before_finish
        if step.state is NavState.FINISHED and not enough_corners:
            raise _FailsafeTrip(FailsafeReason.ROUTE_ENDED_EARLY,
                                f"rota terminou com {self._corners_passed} esquinas passadas "
                                f"(mínimo {self._config.min_corners_before_finish})")
        if step.state is NavState.FINISHED:
            return True
        distance_m = math.hypot(pose.x_m - self._start_finish.x_m, pose.y_m - self._start_finish.y_m)
        return enough_corners and distance_m <= self._config.finish_radius_m

    def _on_corner_passed(self, corner: Corner, pose: Pose, now_s: float) -> None:
        self._corners_passed += 1
        self._leg += 1
        self._sign_latched = False
        self._vote.reset()
        self._emit(EventKind.CORNER_PASSED, now_s, (("corner", corner.name), ("corners_passed", self._corners_passed),
                                                     ("x_m", pose.x_m), ("y_m", pose.y_m)))

    def _update_sign_window(self, distance_m: float, now_s: float) -> None:
        in_window = (not self._sign_latched
                     and self._config.sign_window_min_m <= distance_m <= self._config.sign_window_max_m)
        if self._state is MissionState.NAVIGATE_TO_WAYPOINT and in_window:
            self._transition(self._state.name, MissionState.DETECT_CORNER_SIGN, "sign_window_entered", now_s)
        elif self._state is MissionState.DETECT_CORNER_SIGN and not in_window:
            self._transition(self._state.name, MissionState.NAVIGATE_TO_WAYPOINT, "sign_window_left", now_s)

    def _perceive(self, now_s: float) -> PerceptionSample | None:
        try:
            sample = self._perception.step(self._mode, now_s)
        except CameraUnavailableError as exc:
            raise _FailsafeTrip(FailsafeReason.CAMERA_UNAVAILABLE, str(exc)) from exc
        if sample is not None:
            self._stale_since_s = now_s
        elif now_s - self._stale_since_s > self._config.camera_stale_timeout_s:
            raise _FailsafeTrip(FailsafeReason.CAMERA_STALE,
                                f"sem quadro novo há {now_s - self._stale_since_s:.3f} s no modo {self._mode.value}")
        return sample

    def _read_sign(self, now_s: float) -> None:
        sample = self._perceive(now_s)
        if sample is None or sample.sign is None:
            return
        LOGGER.debug("sign_vote stamp_s=%.3f reason=%s route=%s score=%.3f depth_m=%s", sample.stamp_s,
                     sample.sign.reason, sample.sign.route.value if sample.sign.route else "-", sample.sign.score,
                     "-" if sample.sign_depth_m is None else f"{sample.sign_depth_m:.3f}")
        route = self._vote.add(sample.sign, sample.sign_depth_m, sample.stamp_s)
        if route is not None:
            self._apply_sign(route, sample, now_s)

    def _apply_sign(self, route: Route, sample: PerceptionSample, now_s: float) -> None:
        corner = self._navigator.target
        try:
            exit_corner = self._navigator.set_sign(route)
        except NoValidExitError as exc:
            raise _FailsafeTrip(FailsafeReason.NO_VALID_EXIT, str(exc)) from exc
        self._sign_latched = True
        depth_m = NO_DEPTH_M if sample.sign_depth_m is None else sample.sign_depth_m
        self._emit(EventKind.SIGN_CONFIRMED, now_s, (
            ("corner", corner.name), ("route", route.value), ("votes", len(self._vote.votes)),
            ("best_score", self._vote.best_score), ("depth_m", depth_m), ("next_corner", exit_corner.name),
            ("next_x_m", exit_corner.x_m), ("next_y_m", exit_corner.y_m)))
        self._transition(self._state.name, MissionState.NAVIGATE_TO_WAYPOINT, "sign_confirmed", now_s)

    def _transition(self, from_name: str, to: MissionState, reason: str, now_s: float) -> None:
        self._state = to
        mode = PERCEPTION_MODE.get(to, PerceptionMode.OFF)
        if mode is not self._mode:
            self._mode = mode
            self._stale_since_s = now_s
            self._perception.invalidate()
        pose = self._pose_source.pose
        self._emit(EventKind.TRANSITION, now_s, (
            ("from", from_name), ("to", to.name), ("reason", reason), ("leg", self._leg),
            ("corners_passed", self._corners_passed), ("x_m", pose.x_m), ("y_m", pose.y_m)))

    def _enter_failsafe(self, reason: FailsafeReason, now_s: float, detail: str) -> None:
        state_from = self._state
        self._state = MissionState.FAILSAFE
        self._failsafe_reason = reason
        self._mode = PerceptionMode.OFF
        self._navigator.stop()
        pose = self._pose_source.pose
        fields: list[tuple[str, str | int | float]] = [
            ("reason", reason.value), ("detail", detail), ("state_from", state_from.name),
            ("x_m", pose.x_m), ("y_m", pose.y_m)]
        if not self._stop_backend():
            fields.append(("stop_failed", 1))
        self._emit(EventKind.FAILSAFE, now_s, tuple(fields))

    def _emit(self, kind: EventKind, now_s: float, fields: tuple[tuple[str, str | int | float], ...]) -> None:
        event = MissionEvent(now_s, kind, self._state, fields)
        self._events.append(event)
        level = logging.ERROR if kind is EventKind.FAILSAFE else logging.INFO
        LOGGER.log(level, "%s", _format_event(event))


def _trip_for(error: LinkLostError | OSError) -> _FailsafeTrip:
    reason = FailsafeReason.LINK_LOST if isinstance(error, LinkLostError) else FailsafeReason.I2C_ERROR
    return _FailsafeTrip(reason, str(error))


def _format_event(event: MissionEvent) -> str:
    pairs = [f"event={event.kind.value}", f"t_s={event.t_s:.3f}", f"state={event.state.name}"]
    pairs.extend(f"{key}={value:.3f}" if isinstance(value, float) else f"{key}={value}"
                 for key, value in event.fields)
    return " ".join(pairs)
