"""Calibra a bitola efetiva da odometria de rodas no Gazebo (D36, `odom_track_width_m`).

A pose real (`gz topic` via `tools/gz_pose_trace.py`) e as juntas das rodas traseiras (`/joint_states`) medem,
nas mesmas janelas de tempo simulado, o rumo real `Δθ` e a diferença de arco das rodas `Δs_R − Δs_L = r·(Δφ_R − Δφ_L)`.
Em cada curva `Δs_R − Δs_L = b·Δθ`; o `b` que sai é a bitola que a integração do rumo deve usar.

Subcomandos (a matemática está em funções puras, sem ROS):
- `run`: nó ROS 2 que comanda a manobra por `/cmd_vel` e grava `joints.csv` e `segments.csv`;
- `analyze`: lê esses dois arquivos e o traço de pose, grava o CSV das curvas e imprime a linha `CALIB ...`;
- `gate`: lê as linhas `CALIB` de várias execuções e aplica os portões de B7 (código de saída 1 se algum falha).

Calibração no perfil da missão (rev. 3, C1), sem publicar nada: `record` grava as juntas traseiras durante uma
missão do `run_gazebo_mission.sh` (`--record-joints`), `analyze-mission` acha as curvas pelo rumo real e imprime
`CALIBM ...`, e `gate-mission` aplica o portão de C1.
"""
import argparse
import bisect
import csv
import math
import re
import sys
import time
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

from trekking_core.settings import CONFIG_DIR, load_navigation, load_vehicle

LEFT_JOINT = "junta_roda_traseira_esquerda"
RIGHT_JOINT = "junta_roda_traseira_direita"
TURN_ANGLE_RAD = math.pi / 2
TURNS_PER_SIDE = 4
LEG_M = 1.0
STRAIGHT_M = 2.0
STRAIGHTS = 2
SETTLE_S = 1.0
HOLD_S = 1.5
COMMAND_PERIOD_S = 0.02
START_TIMEOUT_REAL_S = 60.0
MAX_SIDE_DIFFERENCE = 0.02
MAX_RUN_DIFFERENCE = 0.01
MAX_DRIFT_RAD_PER_M = 0.005
B_EFF_RANGE_M = (0.143, 0.193)
MIN_TURN_RAD = 0.5
TURN_ENTER_RAD = 0.087
TURN_SETTLED_RAD = 0.02
TURN_MAX_SETTLE_S = 2.0
MISSION_B_RANGE_M = (0.160, 0.180)
RECORD_MIN_STEP_S = 0.01
DEFAULT_TURN_SCALE = 1.2
CALIBM_LINE = re.compile(
    r"CALIBM b_eff=(?P<eff>[-0-9.eE]+) b_min=(?P<lo>[-0-9.eE]+) b_max=(?P<hi>[-0-9.eE]+) "
    r"b_right=(?P<right>[-0-9.eE]+) turns=(?P<turns>\d+)")
CALIB_LINE = re.compile(
    r"CALIB b_left=(?P<left>[-0-9.eE]+) b_right=(?P<right>[-0-9.eE]+) b_eff=(?P<eff>[-0-9.eE]+) "
    r"straight_drift_rad_per_m=(?P<drift>[-0-9.eE]+) turns=(?P<turns>\d+)")


@dataclass(frozen=True)
class Step:
    """Um trecho da manobra: `label`, velocidade linear, razão de rumo e duração (tempo simulado)."""
    label: str
    speed_m_s: float
    yaw_rate_rad_s: float
    duration_s: float


@dataclass(frozen=True)
class Segment:
    label: str
    t0_s: float
    t1_s: float


@dataclass(frozen=True)
class Turn:
    """Uma curva medida: arcos das rodas esquerda e direita e giro real, todos com sinal (esquerda > 0)."""
    label: str
    left_m: float
    right_m: float
    yaw_rad: float


def yaw_rate_rad_s(speed_m_s: float, steer_rad: float, wheelbase_m: float) -> float:
    """O mesmo `ω = v·tan(δ)/L` que a ponte ROS 2 publica."""
    return speed_m_s * math.tan(steer_rad) / wheelbase_m


def plan_maneuver(turn_speed_m_s: float, straight_speed_m_s: float, steer_rad: float, wheelbase_m: float,
                  turn_scale: float = 1.0) -> list[Step]:
    """Retas de 2 m para a deriva; depois 4 curvas de 90° à esquerda e 4 à direita, com 1 m de reta entre elas.

    `turn_scale` alonga a duração das curvas: no Gazebo o carro realiza só ~82 % do `ω` comandado (esterço em rampa,
    deslizamento), e a escala leva o giro real perto de 90°.
    """
    steps = [Step(f"straight{index + 1}", straight_speed_m_s, 0.0, STRAIGHT_M / straight_speed_m_s)
             for index in range(STRAIGHTS)]
    rate = abs(yaw_rate_rad_s(turn_speed_m_s, steer_rad, wheelbase_m))
    for side, sign in (("left", 1.0), ("right", -1.0)):
        for index in range(TURNS_PER_SIDE):
            steps.append(Step(f"{side}{index + 1}", turn_speed_m_s, sign * rate, turn_scale * TURN_ANGLE_RAD / rate))
            steps.append(Step(f"leg_{side}{index + 1}", turn_speed_m_s, 0.0, LEG_M / turn_speed_m_s))
    return steps


def unwrap(angles_rad: Sequence[float]) -> list[float]:
    out: list[float] = []
    offset = 0.0
    for index, angle in enumerate(angles_rad):
        if index and angle - angles_rad[index - 1] > math.pi:
            offset -= 2 * math.pi
        elif index and angle - angles_rad[index - 1] < -math.pi:
            offset += 2 * math.pi
        out.append(angle + offset)
    return out


def interpolate(times_s: Sequence[float], values: Sequence[float], at_s: float) -> float:
    """Interpolação linear; fora do intervalo, o valor da ponta."""
    index = bisect.bisect_left(times_s, at_s)
    if index <= 0:
        return values[0]
    if index >= len(times_s):
        return values[-1]
    span_s = times_s[index] - times_s[index - 1]
    if span_s <= 0:
        return values[index]
    fraction = (at_s - times_s[index - 1]) / span_s
    return values[index - 1] + fraction * (values[index] - values[index - 1])


def measure_turn(segment: Segment, joints: Sequence[tuple[float, float, float]], pose: Sequence[tuple[float, float, float, float]],
                 wheel_radius_m: float) -> Turn:
    """`joints`: `(t_s, φ_esq, φ_dir)`; `pose`: `(t_s, x, y, yaw)`. Ambos em tempo simulado."""
    joint_t = [row[0] for row in joints]
    left = [row[1] for row in joints]
    right = [row[2] for row in joints]
    pose_t = [row[0] for row in pose]
    yaw = unwrap([row[3] for row in pose])
    left_m = wheel_radius_m * (interpolate(joint_t, left, segment.t1_s) - interpolate(joint_t, left, segment.t0_s))
    right_m = wheel_radius_m * (interpolate(joint_t, right, segment.t1_s) - interpolate(joint_t, right, segment.t0_s))
    yaw_rad = interpolate(pose_t, yaw, segment.t1_s) - interpolate(pose_t, yaw, segment.t0_s)
    return Turn(segment.label, left_m, right_m, yaw_rad)


@dataclass(frozen=True)
class Calibration:
    b_left_m: float
    b_right_m: float
    b_eff_m: float
    straight_drift_rad_per_m: float
    turns: int

    def line(self) -> str:
        return (f"CALIB b_left={self.b_left_m:.5f} b_right={self.b_right_m:.5f} b_eff={self.b_eff_m:.5f} "
                f"straight_drift_rad_per_m={self.straight_drift_rad_per_m:.5f} turns={self.turns}")


def fit_track(turns: Sequence[Turn], straights: Sequence[Turn]) -> Calibration:
    """`b = Σ(Δs_R − Δs_L) / Σ Δθ_real` por lado (curvas à esquerda e à direita) e no total (módulos).

    A deriva é o `Δθ_real` somado nas retas dividido pelo caminho que as juntas medem.
    """
    left = [turn for turn in turns if turn.yaw_rad > 0]
    right = [turn for turn in turns if turn.yaw_rad < 0]
    if not left or not right or any(abs(turn.yaw_rad) < MIN_TURN_RAD for turn in turns):
        raise ValueError("curvas insuficientes ou sem giro: não há como ajustar a bitola")
    b_left = sum(t.right_m - t.left_m for t in left) / sum(t.yaw_rad for t in left)
    b_right = sum(t.right_m - t.left_m for t in right) / sum(t.yaw_rad for t in right)
    b_eff = sum(abs(t.right_m - t.left_m) for t in turns) / sum(abs(t.yaw_rad) for t in turns)
    path_m = sum((t.left_m + t.right_m) / 2 for t in straights)
    drift = sum(t.yaw_rad for t in straights) / path_m if path_m > 0 else math.nan
    return Calibration(b_left, b_right, b_eff, drift, len(turns))


def check_gates(runs: Sequence[Calibration]) -> list[tuple[str, bool, str]]:
    """Portões de B7: `(nome, passou, detalhe)`."""
    gates = []
    for index, run in enumerate(runs, 1):
        side = abs(run.b_left_m - run.b_right_m) / ((run.b_left_m + run.b_right_m) / 2)
        gates.append((f"run{index} lados", side < MAX_SIDE_DIFFERENCE, f"|b_left-b_right|/média={side:.4f} (< {MAX_SIDE_DIFFERENCE})"))
        gates.append((f"run{index} deriva", abs(run.straight_drift_rad_per_m) < MAX_DRIFT_RAD_PER_M,
                      f"{run.straight_drift_rad_per_m:.5f} rad/m (< {MAX_DRIFT_RAD_PER_M})"))
        gates.append((f"run{index} faixa", B_EFF_RANGE_M[0] <= run.b_eff_m <= B_EFF_RANGE_M[1],
                      f"b_eff={run.b_eff_m:.5f} m em [{B_EFF_RANGE_M[0]}, {B_EFF_RANGE_M[1]}]"))
    if len(runs) >= 2:
        efforts = [run.b_eff_m for run in runs]
        spread = (max(efforts) - min(efforts)) / (sum(efforts) / len(efforts))
        gates.append(("entre execuções", spread < MAX_RUN_DIFFERENCE, f"|Δb_eff|/média={spread:.4f} (< {MAX_RUN_DIFFERENCE})"))
    return gates


def proposed_value_m(runs: Sequence[Calibration]) -> float:
    """Média dos `b_eff`, arredondada a 0,1 mm."""
    return round(sum(run.b_eff_m for run in runs) / len(runs), 4)


def find_turn_windows(pose: Sequence[tuple[float, float, float, float]]) -> list[Segment]:
    """Janelas de curva pelo rumo real (a missão anda só em ruas ortogonais, então o rumo é cardeal nas retas).

    Critério: a janela começa na última amostra em que o rumo ainda está a menos de 0,02 rad do cardeal da reta e
    termina na primeira amostra a menos de 0,02 rad do cardeal seguinte (ou 2 s depois de chegar a 0,087 rad dele,
    se não assentar antes). Um desvio acima de 0,087 rad que volta ao cardeal de partida não é curva.
    """
    times = [row[0] for row in pose]
    yaw = unwrap([row[3] for row in pose])
    quarter = math.pi / 2
    windows: list[Segment] = []
    ref = round(yaw[0] / quarter) * quarter
    last_settled = 0
    index = 0
    while index < len(yaw):
        if abs(yaw[index] - ref) <= TURN_SETTLED_RAD:
            last_settled = index
        elif abs(yaw[index] - ref) > TURN_ENTER_RAD:
            target = ref + quarter * (1 if yaw[index] > ref else -1)
            end = None
            probe = index
            while probe < len(yaw):
                if abs(yaw[probe] - ref) <= TURN_ENTER_RAD and probe > index:
                    break
                if abs(yaw[probe] - target) <= TURN_ENTER_RAD:
                    deadline_s = times[probe] + TURN_MAX_SETTLE_S
                    end = probe
                    while end < len(yaw) and abs(yaw[end] - target) > TURN_SETTLED_RAD and times[end] < deadline_s:
                        end += 1
                    break
                probe += 1
            if end is not None and end < len(yaw):
                windows.append(Segment(f"turn{len(windows) + 1}", times[last_settled], times[end]))
                ref, last_settled, index = target, end, end
            elif end is None:
                index = probe
                continue
            else:
                break
        index += 1
    return windows


def fit_mission(turns: Sequence[Turn]) -> tuple[float, float, float, float | None]:
    """`(b_eff, b_min, b_max, b_right)` com `b_i = |Δs_R−Δs_L| / |Δθ|`; `b_right` é a média das curvas à direita."""
    if not turns or any(abs(turn.yaw_rad) < MIN_TURN_RAD for turn in turns):
        raise ValueError("curvas insuficientes ou sem giro")
    ratios = [abs(t.right_m - t.left_m) / abs(t.yaw_rad) for t in turns]
    b_eff = sum(abs(t.right_m - t.left_m) for t in turns) / sum(abs(t.yaw_rad) for t in turns)
    rights = [r for r, t in zip(ratios, turns, strict=True) if t.yaw_rad < 0]
    return b_eff, min(ratios), max(ratios), (sum(rights) / len(rights) if rights else None)


def mission_line(turns: Sequence[Turn]) -> str:
    b_eff, b_min, b_max, b_right = fit_mission(turns)
    right = f"{b_right:.5f}" if b_right is not None else "nan"
    return f"CALIBM b_eff={b_eff:.5f} b_min={b_min:.5f} b_max={b_max:.5f} b_right={right} turns={len(turns)}"


def check_mission_gates(efforts: Sequence[float]) -> list[tuple[str, bool, str]]:
    gates = [(f"run{i} faixa", MISSION_B_RANGE_M[0] <= value <= MISSION_B_RANGE_M[1],
              f"b_eff={value:.5f} em {MISSION_B_RANGE_M}") for i, value in enumerate(efforts, 1)]
    if len(efforts) >= 2:
        spread = (max(efforts) - min(efforts)) / (sum(efforts) / len(efforts))
        gates.append(("entre execuções", spread < MAX_RUN_DIFFERENCE, f"{spread:.4f} (< {MAX_RUN_DIFFERENCE})"))
    return gates


def read_joints(path: Path) -> list[tuple[float, float, float]]:
    with path.open(encoding="utf-8") as handle:
        return [(float(row[0]), float(row[1]), float(row[2])) for row in csv.reader(handle) if row]


def read_segments(path: Path) -> list[Segment]:
    with path.open(encoding="utf-8") as handle:
        return [Segment(row[0], float(row[1]), float(row[2])) for row in csv.reader(handle) if row]


def read_pose(path: Path) -> list[tuple[float, float, float, float]]:
    rows = []
    with path.open(encoding="utf-8") as handle:
        for row in csv.reader(handle):
            if len(row) == 4:
                try:
                    rows.append(tuple(float(value) for value in row))
                except ValueError:
                    continue
    return rows


def analyze(joints_path: Path, segments_path: Path, pose_path: Path, vehicle_path: Path, csv_path: Path) -> Calibration:
    wheel_radius_m = load_vehicle(vehicle_path).wheel_radius_m
    joints, pose = read_joints(joints_path), read_pose(pose_path)
    measured = [measure_turn(segment, joints, pose, wheel_radius_m) for segment in read_segments(segments_path)]
    straights = [turn for turn in measured if turn.label.startswith("straight")]
    turns = [turn for turn in measured if turn.label.startswith(("left", "right"))]
    calibration = fit_track(turns, straights)
    with csv_path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["label", "left_m", "right_m", "yaw_rad", "b_m"])
        for turn in measured:
            ratio = (turn.right_m - turn.left_m) / turn.yaw_rad if abs(turn.yaw_rad) > 1e-6 else math.nan
            writer.writerow([turn.label, f"{turn.left_m:.5f}", f"{turn.right_m:.5f}", f"{turn.yaw_rad:.5f}", f"{ratio:.5f}"])
    return calibration


def analyze_mission(joints_path: Path, pose_path: Path, vehicle_path: Path, csv_path: Path) -> str:
    wheel_radius_m = load_vehicle(vehicle_path).wheel_radius_m
    joints, pose = read_joints(joints_path), read_pose(pose_path)
    start = joints[0][0]
    pose = [row for row in pose if row[0] >= start]
    turns = [measure_turn(window, joints, pose, wheel_radius_m) for window in find_turn_windows(pose)]
    with csv_path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["label", "left_m", "right_m", "yaw_rad", "b_m"])
        for turn in turns:
            writer.writerow([turn.label, f"{turn.left_m:.5f}", f"{turn.right_m:.5f}", f"{turn.yaw_rad:.5f}",
                             f"{abs(turn.right_m - turn.left_m) / abs(turn.yaw_rad):.5f}"])
    return mission_line(turns)


def parse_calib_lines(text: str) -> list[Calibration]:
    return [Calibration(float(match["left"]), float(match["right"]), float(match["eff"]), float(match["drift"]),
                        int(match["turns"])) for match in CALIB_LINE.finditer(text)]


def _run(args: argparse.Namespace) -> int:
    import threading

    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.executors import ExternalShutdownException
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import JointState

    vehicle = load_vehicle(args.vehicle)
    navigation = load_navigation(CONFIG_DIR / "navigation.json")
    steer_rad = args.steer_rad if args.steer_rad is not None else vehicle.max_steer_rad
    steps = plan_maneuver(navigation.corner_speed_m_s, navigation.cruise_speed_m_s, steer_rad, vehicle.wheelbase_m,
                           args.turn_scale)
    print(f"MANEUVER steer_rad={steer_rad} (guiamento das esquinas, kp_yaw satura em max_steer_rad) "
          f"corner_speed_m_s={navigation.corner_speed_m_s} cruise_speed_m_s={navigation.cruise_speed_m_s}", flush=True)

    rclpy.init()
    node = rclpy.create_node("calibrate_odom_track")
    publisher = node.create_publisher(Twist, "/cmd_vel", 10)
    state = {"clock_s": 0.0, "joints": 0}
    joints_file = args.joints.open("w", encoding="utf-8")
    lock = threading.Lock()

    def on_clock(message) -> None:
        state["clock_s"] = message.clock.sec + message.clock.nanosec * 1e-9

    def on_joints(message) -> None:
        if LEFT_JOINT in message.name and RIGHT_JOINT in message.name:
            stamp_s = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
            with lock:
                joints_file.write(f"{stamp_s:.4f},{message.position[message.name.index(LEFT_JOINT)]:.6f},"
                                  f"{message.position[message.name.index(RIGHT_JOINT)]:.6f}\n")
            state["joints"] += 1

    from rclpy.qos import qos_profile_sensor_data
    node.create_subscription(Clock, "/clock", on_clock, 10)
    node.create_subscription(JointState, "/joint_states", on_joints, qos_profile_sensor_data)
    def spin() -> None:
        try:
            rclpy.spin(node)
        except (ExternalShutdownException, RuntimeError) as error:  # o encerramento do contexto derruba o spin
            print(f"spin encerrado: {error}", file=sys.stderr)

    spinner = threading.Thread(target=spin, daemon=True)
    spinner.start()

    def command(speed_m_s: float, rate_rad_s: float, duration_s: float) -> None:
        end_s = state["clock_s"] + duration_s
        while state["clock_s"] < end_s:
            message = Twist()
            message.linear.x, message.angular.z = speed_m_s, rate_rad_s
            publisher.publish(message)
            time.sleep(COMMAND_PERIOD_S)

    deadline = time.monotonic() + START_TIMEOUT_REAL_S
    while (state["clock_s"] == 0.0 or state["joints"] < 5) and time.monotonic() < deadline:
        time.sleep(0.1)
    if state["clock_s"] == 0.0 or state["joints"] < 5:
        print("sem /clock ou /joint_states", file=sys.stderr)
        return 1
    segments = []
    command(0.0, 0.0, SETTLE_S)
    for step in steps:
        t0_s = state["clock_s"]
        command(step.speed_m_s, step.yaw_rate_rad_s, step.duration_s)
        command(0.0, 0.0, HOLD_S)
        segments.append(Segment(step.label, t0_s, state["clock_s"]))
    for _ in range(25):
        publisher.publish(Twist())
        time.sleep(COMMAND_PERIOD_S)
    time.sleep(0.5)
    joints_file.close()
    with args.segments.open("w", encoding="utf-8") as handle:
        for segment in segments:
            handle.write(f"{segment.label},{segment.t0_s:.4f},{segment.t1_s:.4f}\n")
    rclpy.try_shutdown()
    spinner.join(timeout=2.0)
    node.destroy_node()
    return 0


def _record(args: argparse.Namespace) -> int:
    import signal

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState

    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = rclpy.create_node("calibrate_odom_record")
    out = args.joints.open("w", encoding="utf-8", buffering=1)
    last = [-1.0]

    def on_joints(message) -> None:
        if LEFT_JOINT not in message.name or RIGHT_JOINT not in message.name:
            return
        stamp_s = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if stamp_s - last[0] < RECORD_MIN_STEP_S:
            return
        last[0] = stamp_s
        out.write(f"{stamp_s:.4f},{message.position[message.name.index(LEFT_JOINT)]:.6f},"
                  f"{message.position[message.name.index(RIGHT_JOINT)]:.6f}\n")

    node.create_subscription(JointState, "/joint_states", on_joints, qos_profile_sensor_data)
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *_: rclpy.try_shutdown())
    try:
        rclpy.spin(node)
    except Exception as error:  # noqa: BLE001
        print(f"gravador encerrado: {error}", file=sys.stderr)
    out.close()
    return 0


def _parse_args(argv: Sequence[str] | None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="command", required=True)
    run = sub.add_parser("run")
    run.add_argument("--vehicle", type=Path, default=CONFIG_DIR / "vehicle_sim.json")
    run.add_argument("--joints", type=Path, required=True)
    run.add_argument("--segments", type=Path, required=True)
    run.add_argument("--turn-scale", type=float, default=DEFAULT_TURN_SCALE)
    run.add_argument("--steer-rad", type=float, default=None, help="esterço das curvas (padrão: max_steer_rad)")
    analysis = sub.add_parser("analyze")
    analysis.add_argument("--vehicle", type=Path, default=CONFIG_DIR / "vehicle_sim.json")
    analysis.add_argument("--joints", type=Path, required=True)
    analysis.add_argument("--segments", type=Path, required=True)
    analysis.add_argument("--pose", type=Path, required=True)
    analysis.add_argument("--csv", type=Path, required=True)
    record = sub.add_parser("record")
    record.add_argument("--joints", type=Path, required=True)
    mission = sub.add_parser("analyze-mission")
    mission.add_argument("--vehicle", type=Path, default=CONFIG_DIR / "vehicle_sim.json")
    mission.add_argument("--joints", type=Path, required=True)
    mission.add_argument("--pose", type=Path, required=True)
    mission.add_argument("--csv", type=Path, required=True)
    gate_mission = sub.add_parser("gate-mission")
    gate_mission.add_argument("logs", type=Path, nargs="+")
    gate = sub.add_parser("gate")
    gate.add_argument("logs", type=Path, nargs="+")
    return parser.parse_args(argv)


def main(argv: Sequence[str] | None = None) -> int:
    args = _parse_args(argv)
    if args.command == "run":
        return _run(args)
    if args.command == "record":
        return _record(args)
    if args.command == "analyze-mission":
        print(analyze_mission(args.joints, args.pose, args.vehicle, args.csv))
        return 0
    if args.command == "gate-mission":
        efforts = [float(m["eff"]) for path in args.logs for m in CALIBM_LINE.finditer(path.read_text(encoding="utf-8"))]
        if not efforts:
            print("nenhuma linha CALIBM encontrada", file=sys.stderr)
            return 2
        results = check_mission_gates(efforts)
        for name, passed, detail in results:
            print(f"GATE {name}: {'PASS' if passed else 'FAIL'} {detail}")
        print(f"PROPOSED odom_track_width_m={round(sum(efforts) / len(efforts), 4)}")
        return 0 if all(passed for _, passed, _ in results) else 1
    if args.command == "analyze":
        print(analyze(args.joints, args.segments, args.pose, args.vehicle, args.csv).line())
        return 0
    runs = [run for path in args.logs for run in parse_calib_lines(path.read_text(encoding="utf-8"))]
    if not runs:
        print("nenhuma linha CALIB encontrada", file=sys.stderr)
        return 2
    results = check_gates(runs)
    for name, passed, detail in results:
        print(f"GATE {name}: {'PASS' if passed else 'FAIL'} {detail}")
    print(f"PROPOSED odom_track_width_m={proposed_value_m(runs)}")
    return 0 if all(passed for _, passed, _ in results) else 1


if __name__ == "__main__":
    sys.exit(main())
