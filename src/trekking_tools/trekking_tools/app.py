"""Montagem e execução da missão: modos `mock` (offline), `gazebo` (simulador), `esp32` e `ros2` (carro real).

`run_app` é o único dono da limpeza: qualquer saída, normal, por exceção ou por pedido de parada,
envia `stop()` (`STOP_ESTOP`), encerra a percepção e fecha o backend.
"""
import importlib
import logging
import sys
import threading
import time
from collections.abc import Callable
from contextlib import ExitStack
from dataclasses import dataclass
from importlib.util import find_spec
from pathlib import Path

from trekking_core.backend import RobotBackend
from trekking_core.odometry import Pose, WheelOdometry
from trekking_core.settings import (
    CONFIG_DIR,
    BridgeConfig,
    CameraConfig,
    ConfigError,
    MissionConfig,
    NavigationConfig,
    TrafficLightConfig,
    VehicleConfig,
    VisionConfig,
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
from trekking_mission.manager import FailsafeReason, MissionManager, MissionState
from trekking_mission.runner import MissionRunner
from trekking_navigation.navigator import CircuitNavigator
from trekking_navigation.pose import OdomPose
from trekking_perception.camera.gazebo import GazeboCamera
from trekking_perception.perception import DetectorProcessor
from trekking_perception.signs.factory import build_sign_detector, resolve_detector_confidence
from trekking_perception.threaded_perception import ThreadedPerception
from trekking_perception.traffic_light import TrafficLightDetector
from trekking_transport.ros2 import RclpyTransport, Ros2Backend

from trekking_tools.gazebo_harness import (
    ScriptedSignDetector,
    SignSource,
    TrafficLightSequencer,
    load_gazebo_scenario,
    run_gz_command,
)
from trekking_tools.mock_esp32 import FreeRunningMockEsp32Backend, MockEsp32Device
from trekking_tools.offline import RealTimeWait, ScenarioProcessor, SimClock, SyntheticCamera, load_scenario

LOGGER = logging.getLogger(__name__)

MODES = ("mock", "esp32", "ros2", "gazebo")
TIME_MODES = ("real", "sim")
VEHICLE_FILE = {"mock": "vehicle_sim.json", "esp32": "vehicle.json", "ros2": "vehicle.json",
                "gazebo": "vehicle_sim.json"}
DEFAULT_SCENARIO = Path("scenarios") / "mock_default.json"
DEFAULT_GAZEBO_SCENARIO = Path("scenarios") / "gazebo_default.json"
GAZEBO_FILE = "gazebo.json"
ROS2_FILE = "ros2.json"
RCLPY_MISSING = "rclpy indisponível: rode `source /opt/ros/jazzy/setup.bash` e instale requirements-gazebo.txt"
PROJECT_DIR = CONFIG_DIR.parent
SIM_FRAMES_PER_CONTROL_PERIOD = 2

EXIT_FINISHED = 0
EXIT_FAILSAFE = 1
EXIT_CONFIG = 2
EXIT_ABORTED = 3
EXIT_INTERNAL_ERROR = 4

MAX_DURATION_REASON = "max_duration"


@dataclass(frozen=True)
class RunSummary:
    """Resultado de uma execução. `esp32_mode` é o `DriveMode` final do dispositivo simulado (só no `mock`)."""
    state: MissionState
    failsafe_reason: FailsafeReason | None
    elapsed_s: float
    corners_passed: int
    exit_code: int
    esp32_mode: str | None


@dataclass(frozen=True)
class MissionApp:
    """Tudo montado e nada rodando. `max_duration_s` vazio significa sem limite de tempo.

    `on_start(now_s)` roda uma vez depois da percepção iniciar e `on_stop()` na limpeza, antes do `stop()` do backend.
    """
    manager: MissionManager
    runner: MissionRunner
    backend: RobotBackend
    perception: ThreadedPerception
    clock: Callable[[], float]
    device: MockEsp32Device | None
    max_duration_s: float | None
    on_start: Callable[[float], None] | None = None
    on_stop: Callable[[], None] | None = None


@dataclass(frozen=True)
class _Configs:
    bridge: BridgeConfig
    camera: CameraConfig
    traffic_light: TrafficLightConfig
    navigation: NavigationConfig
    vision: VisionConfig
    mission: MissionConfig
    vehicle: VehicleConfig


def _load_configs(mode: str, config_dir: Path) -> _Configs:
    return _Configs(
        bridge=load_bridge(config_dir / "bridge.json"),
        camera=load_camera(config_dir / "camera.json"),
        traffic_light=load_traffic_light(config_dir / "traffic_light.json"),
        navigation=load_navigation(config_dir / "navigation.json"),
        vision=load_vision(config_dir / "vision.json"),
        mission=load_mission(config_dir / "mission.json"),
        vehicle=load_vehicle(config_dir / VEHICLE_FILE[mode]),
    )


def check_config(mode: str, config_dir: Path, project_dir: Path) -> list[str]:
    """Valida todos os JSONs do modo sem abrir hardware nem importar `torch`; devolve uma linha por arquivo.

    Levanta `ConfigError` (ou `ValueError` do navegador) no primeiro problema.
    """
    configs = _load_configs(mode, config_dir)
    CircuitNavigator(configs.navigation, configs.vehicle)
    check_mission_compatibility(configs.mission, configs.navigation,
                                resolve_detector_confidence(configs.vision, project_dir))
    files = ["bridge.json", "camera.json", "traffic_light.json", "navigation.json", "vision.json", "mission.json",
             VEHICLE_FILE[mode]]
    if mode == "mock":
        load_scenario(config_dir / DEFAULT_SCENARIO)
        files.append(DEFAULT_SCENARIO.as_posix())
    if mode == "gazebo":
        load_gazebo(config_dir / GAZEBO_FILE)
        load_gazebo_scenario(config_dir / DEFAULT_GAZEBO_SCENARIO)
        files += [GAZEBO_FILE, DEFAULT_GAZEBO_SCENARIO.as_posix()]
    if mode == "ros2":
        load_ros2(config_dir / ROS2_FILE)
        files.append(ROS2_FILE)
    lines = [f"{name} OK" for name in files]
    lines.append(f"odom_track_width_m={configs.vehicle.odom_track_width_m} (bitola efetiva da odometria)")
    return lines + _ros_environment() if mode in ("ros2", "gazebo") else lines


def _ros_environment() -> list[str]:
    """Versões e caminhos de `numpy`, `torch` e `rclpy`; exige `rclpy` e os pacotes do `.venv` (sem sombra do ROS)."""
    try:
        rclpy = importlib.import_module("rclpy")
    except ImportError as exc:
        raise ConfigError(RCLPY_MISSING) from exc
    lines = []
    for name in ("numpy", "torch"):
        if name == "torch" and find_spec(name) is None:
            lines.append("torch ausente (obrigatório no modo detector)")
            continue
        module = importlib.import_module(name)
        if sys.prefix != sys.base_prefix and not Path(module.__file__).resolve().is_relative_to(sys.prefix):
            raise ConfigError(f"{name} vem de {module.__file__}, fora do ambiente virtual {sys.prefix}: "
                              "o PYTHONPATH do ROS está sombreando o .venv")
        lines.append(f"{name} {module.__version__} {module.__file__}")
    lines.append(f"rclpy {rclpy.__file__}")
    return lines


def build_mock_app(config_dir: Path, scenario_path: Path, time_mode: str, stop_event: threading.Event,
                   max_duration_s: float | None = None) -> MissionApp:
    """Missão offline contra o ESP32 simulado, com câmera e semáforo/placas do roteiro.

    `time_mode` `real` usa o relógio do sistema, contado da montagem (os tempos do roteiro são relativos a ela); `sim` usa um relógio simulado que só anda quando o laço o avança,
    esperando a percepção ficar em dia a cada passo (determinístico, sem latência de inferência).
    `max_duration_s` sobrepõe o do roteiro. Levanta `ConfigError` em configuração inválida.
    """
    configs = _load_configs("mock", config_dir)
    scenario = load_scenario(scenario_path)
    if time_mode == "sim" and (scenario.inference_latency_s > 0 or scenario.camera_stall_at_s is not None):
        raise ConfigError(f"{scenario_path.name}: 'inference_latency_s' e 'camera_stall_at_s' só valem com --time real")
    sim_clock = SimClock() if time_mode == "sim" else None
    origin_s = time.monotonic()
    clock: Callable[[], float] = sim_clock or (lambda: time.monotonic() - origin_s)
    backend = FreeRunningMockEsp32Backend(configs.bridge, configs.vehicle, clock)
    start = configs.navigation.start_finish
    odometry = WheelOdometry(configs.vehicle, Pose(start.x_m, start.y_m, start.yaw_rad))
    navigator = CircuitNavigator(configs.navigation, configs.vehicle)
    # Em tempo simulado, um quadro por passo do relógio: `wait_idle` só termina com um quadro do instante atual.
    frame_period_s = (backend.command_period_s / SIM_FRAMES_PER_CONTROL_PERIOD if sim_clock
                      else 1 / configs.camera.fps)
    camera = SyntheticCamera(clock, sim_clock or RealTimeWait(clock), frame_period_s, configs.camera.frame_timeout_s,
                             configs.camera.width_px, configs.camera.height_px,
                             scenario.camera_unavailable_at_s, scenario.camera_stall_at_s)
    processor = ScenarioProcessor(scenario, clock(), lambda: navigator.target, lambda: odometry.pose, time.sleep)
    perception = ThreadedPerception(camera, processor, clock, configs.mission.perception_join_timeout_s)
    sleep = (_sim_sleep(sim_clock, perception, configs.mission.perception_join_timeout_s) if sim_clock
             else stop_event.wait)
    manager = MissionManager(configs.mission, backend, odometry, navigator, perception, start,
                             backend.command_period_s)
    runner = MissionRunner(manager, backend.command_period_s, clock, sleep)
    return MissionApp(manager, runner, backend, perception, clock, backend.device,
                      max_duration_s or scenario.max_duration_s)


def build_gazebo_app(config_dir: Path, project_dir: Path, scenario_path: Path, stop_event: threading.Event,
                     max_duration_s: float | None = None) -> MissionApp:
    """Missão no Gazebo: o mesmo núcleo do `mock`, com a pose pelo `/wheel_odom` do nó de encoders e a câmera do simulador.

    Exige o ROS 2 carregado e o Gazebo no ar (`tools/run_gazebo_mission.sh`). Relógio e `sleep` seguem o tempo
    simulado (`/clock`). `max_duration_s` sobrepõe o do roteiro. Se a montagem falha no meio, o transporte é
    fechado antes de propagar.
    """
    configs = _load_configs("gazebo", config_dir)
    gazebo = load_gazebo(config_dir / GAZEBO_FILE)
    scenario = load_gazebo_scenario(scenario_path)
    detector = None
    if scenario.sign_source is SignSource.DETECTOR:
        detector = build_sign_detector(configs.vision, project_dir)
    detector_confidence = detector.confidence if detector else resolve_detector_confidence(configs.vision, project_dir)
    check_mission_compatibility(configs.mission, configs.navigation, detector_confidence)
    navigator = CircuitNavigator(configs.navigation, configs.vehicle)
    start = configs.navigation.start_finish
    pose_source = OdomPose(Pose(start.x_m, start.y_m, start.yaw_rad))
    with ExitStack() as opened:
        try:
            transport = RclpyTransport(gazebo.link, gazebo)
        except ImportError as exc:
            raise ConfigError(RCLPY_MISSING) from exc
        opened.callback(transport.close)
        transport.wait_ready(gazebo.link.startup_timeout_real_s)
        backend = Ros2Backend(transport, configs.bridge, configs.vehicle, time.monotonic,
                              gazebo.link_timeout_real_s)
        camera = GazeboCamera(transport, configs.camera)
        if detector is None:
            detector = ScriptedSignDetector(scenario, lambda: navigator.target, lambda: pose_source.pose,
                                            (configs.mission.sign_window_min_m, configs.mission.sign_window_max_m),
                                            configs.vehicle.wheelbase_m)
        processor = DetectorProcessor(TrafficLightDetector(configs.traffic_light), detector, configs.camera)
        clock = transport.now_s
        perception = ThreadedPerception(camera, processor, clock, configs.mission.perception_join_timeout_s)
        sequencer = TrafficLightSequencer(scenario.traffic_light, gazebo.world_name, transport.wait_until,
                                          run_gz_command)

        def sleep(dt_s: float) -> None:
            transport.wait_until(clock() + dt_s, dt_s + gazebo.link_timeout_real_s)

        manager = MissionManager(configs.mission, backend, pose_source, navigator, perception, start,
                                 backend.command_period_s)
        runner = MissionRunner(manager, backend.command_period_s, clock, sleep)
        app = MissionApp(manager, runner, backend, perception, clock, None,
                         max_duration_s or scenario.max_duration_s, sequencer.start, sequencer.stop)
        opened.pop_all()
    return app


def _sim_sleep(clock: SimClock, perception: ThreadedPerception, timeout_s: float) -> Callable[[float], None]:
    def wait_for_perception() -> None:
        if not perception.wait_idle(timeout_s):
            raise RuntimeError(f"a percepção não ficou em dia com o relógio simulado em {timeout_s} s")

    def sleep(dt_s: float) -> None:
        wait_for_perception()
        clock.advance(dt_s)
        wait_for_perception()

    return sleep


def build_esp32_app(config_dir: Path, project_dir: Path, stop_event: threading.Event,
                    max_duration_s: float | None = None) -> MissionApp:
    """Missão no carro real: I2C, RealSense e os detectores treinados.

    Os valores do `vehicle.json` e o limiar do detector são checados antes de abrir qualquer hardware
    (`ConfigError`). Se a montagem falha no meio, o que já foi aberto é fechado antes de propagar.
    """
    from trekking_hardware.esp32_i2c import Esp32I2cBackend, SmbusI2cBus
    from trekking_perception.camera.realsense import RealSenseCamera

    configs = _load_configs("esp32", config_dir)
    detector = build_sign_detector(configs.vision, project_dir)
    check_mission_compatibility(configs.mission, configs.navigation, detector.confidence)
    navigator = CircuitNavigator(configs.navigation, configs.vehicle)
    start = configs.navigation.start_finish
    odometry = WheelOdometry(configs.vehicle, Pose(start.x_m, start.y_m, start.yaw_rad))
    with ExitStack() as opened:
        bus = SmbusI2cBus(configs.bridge.i2c_bus_path, configs.bridge.i2c_status_prepare_s)
        backend = Esp32I2cBackend(bus, configs.bridge, configs.vehicle, time.monotonic)
        opened.callback(backend.close)
        camera = RealSenseCamera(configs.camera, time.monotonic)
        opened.callback(camera.close)
        processor = DetectorProcessor(TrafficLightDetector(configs.traffic_light), detector, configs.camera)
        perception = ThreadedPerception(camera, processor, time.monotonic, configs.mission.perception_join_timeout_s)
        manager = MissionManager(configs.mission, backend, odometry, navigator, perception, start,
                                 backend.command_period_s)
        runner = MissionRunner(manager, backend.command_period_s, time.monotonic, stop_event.wait)
        app = MissionApp(manager, runner, backend, perception, time.monotonic, None, max_duration_s)
        opened.pop_all()
    return app


def build_ros2_app(config_dir: Path, project_dir: Path, stop_event: threading.Event,
                   max_duration_s: float | None = None) -> MissionApp:
    """Missão no carro real pelo contrato ROS 2: `/cmd_vel`, `/odom`, RealSense e os detectores treinados.

    Os valores do `vehicle.json` e o limiar do detector são checados antes de abrir qualquer coisa
    (`ConfigError`). Exige o ROS 2 carregado e a `hardware_interface` publicando o `/odom`. Se a montagem falha no
    meio, o que já foi aberto é fechado antes de propagar.
    """
    from trekking_perception.camera.realsense import RealSenseCamera

    configs = _load_configs("ros2", config_dir)
    ros2 = load_ros2(config_dir / ROS2_FILE)
    check_mission_compatibility(configs.mission, configs.navigation,
                                resolve_detector_confidence(configs.vision, project_dir))
    navigator = CircuitNavigator(configs.navigation, configs.vehicle)
    start = configs.navigation.start_finish
    pose_source = OdomPose(Pose(start.x_m, start.y_m, start.yaw_rad))
    with ExitStack() as opened:
        try:
            transport = RclpyTransport(ros2, None)
        except ImportError as exc:
            raise ConfigError(RCLPY_MISSING) from exc
        opened.callback(transport.close)
        detector = build_sign_detector(configs.vision, project_dir)
        transport.wait_ready(ros2.startup_timeout_real_s)
        backend = Ros2Backend(transport, configs.bridge, configs.vehicle, time.monotonic, None)
        camera = RealSenseCamera(configs.camera, time.monotonic)
        opened.callback(camera.close)
        processor = DetectorProcessor(TrafficLightDetector(configs.traffic_light), detector, configs.camera)
        perception = ThreadedPerception(camera, processor, time.monotonic, configs.mission.perception_join_timeout_s)
        manager = MissionManager(configs.mission, backend, pose_source, navigator, perception, start,
                                 backend.command_period_s)
        runner = MissionRunner(manager, backend.command_period_s, time.monotonic, stop_event.wait)
        app = MissionApp(manager, runner, backend, perception, time.monotonic, None, max_duration_s)
        opened.pop_all()
    return app


def run_app(app: MissionApp, should_stop: Callable[[], str | None]) -> RunSummary:
    """Roda a missão até o fim e limpa tudo, aconteça o que acontecer.

    `should_stop` devolve o motivo de um pedido externo (sinal); o limite `max_duration_s` do app
    vira o motivo `max_duration`. Uma exceção do laço é registrada e vira `exit_code` 4, sem propagar.
    """
    start_s = app.clock()

    def stop_reason() -> str | None:
        requested = should_stop()
        if requested is not None:
            return requested
        if app.max_duration_s is not None and app.clock() - start_s >= app.max_duration_s:
            return MAX_DURATION_REASON
        return None

    crashed = False
    try:
        app.perception.start()
        if app.on_start is not None:
            app.on_start(start_s)
        app.runner.run(stop_reason)
    except Exception:
        LOGGER.exception("A missão terminou por exceção")
        crashed = True
    finally:
        if app.on_stop is not None:
            _run_cleanup("encerramento do auxiliar de simulação", app.on_stop)
        _run_cleanup("stop()", app.backend.stop)
        _run_cleanup("encerramento da percepção", lambda: _close_perception(app.perception))
        _run_cleanup("fechamento do backend", app.backend.close)
    return _summarize(app, start_s, crashed)


def _close_perception(perception: ThreadedPerception) -> None:
    if not perception.close():
        LOGGER.error("A thread de percepção não terminou no prazo; seguindo o encerramento")


def _run_cleanup(label: str, action: Callable[[], None]) -> None:
    try:
        action()
    except Exception:
        LOGGER.exception("Falha na limpeza (%s)", label)


def _summarize(app: MissionApp, start_s: float, crashed: bool) -> RunSummary:
    manager = app.manager
    reason = manager.failsafe_reason
    if crashed:
        exit_code = EXIT_INTERNAL_ERROR
    elif manager.state is MissionState.FINISHED:
        exit_code = EXIT_FINISHED
    elif reason is FailsafeReason.ABORTED:
        exit_code = EXIT_ABORTED
    else:
        exit_code = EXIT_FAILSAFE
    return RunSummary(manager.state, reason, app.clock() - start_s, manager.corners_passed, exit_code,
                      None if app.device is None else app.device.mode.name)
