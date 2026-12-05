"""Peças do modo Gazebo que não dependem de ROS: roteiro, placas roteirizadas, semáforo, texturas e mundo.

Nada aqui importa `rclpy`. O mundo `trekking_mission.sdf`, os modelos e as texturas versionados em
`src/trekking_gazebo/` são gerados por `python -m trekking_tools.gazebo_harness {generate-world,generate-models}`
a partir do roteiro `config/scenarios/gazebo_default.json`.
Frame da arena: x para leste, y para norte, yaw anti-horário (`trekking_core.kinematics`).
"""
import argparse
import logging
import math
import subprocess
import threading
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from enum import Enum
from pathlib import Path

import cv2
import numpy as np
from trekking_core.odometry import Pose
from trekking_core.settings import CONFIG_DIR, ConfigError, Corner, NavigationConfig, _open, load_navigation
from trekking_perception.signs.detector import Route, SignObservation

LOGGER = logging.getLogger(__name__)

SIM_PACKAGE_DIR = Path("src/trekking_gazebo")
DEFAULT_SCENARIO_PATH = CONFIG_DIR / "scenarios" / "gazebo_default.json"
BASE_WORLD_NAME = "trekking_world"
MISSION_WORLD_NAME = "trekking_mission"

# Geometria da D435i no URDF (`cam_x`, `cam_z`, `horizontal_fov`); `tests/test_gazebo_harness.py` confere os dois.
CAMERA_X_FROM_BASE_M = 0.087
CAMERA_HEIGHT_M = 0.1595
CAMERA_HFOV_RAD = 1.2043

SIGN_SIDE_M = 0.20
SIGN_CENTER_HEIGHT_M = 0.30
SIGN_TEXTURE_PX = 256
SCRIPTED_BOX_HALF_PX = 20
SCRIPTED_SCORE = 0.9

# Fora da rua norte (y em [3,5; 4,5]), do lado norte, 0,15 m além da borda da rua: o carro da faixa da direita
# (y = 4,25) passa a 0,40 m dele, na metade direita da imagem.
TRAFFIC_LIGHT_XY_M = (2.0, 4.65)
LAMP_HEIGHTS_M = {"green": 0.25, "yellow": 0.34, "red": 0.43}
LAMP_DIAMETER_M = 0.06
LIT_LAMP_DIAMETER_M = 0.062
BURIED_Z_M = -1.0
LIT_LAMP_COLORS = {"red": (1.0, 0.0, 0.0), "yellow": (1.0, 0.85, 0.0), "green": (0.0, 1.0, 0.0)}
SEQUENCER_POLL_REAL_S = 1.0
GZ_COMMAND_TIMEOUT_MS = 2000
GZ_COMMAND_TIMEOUT_REAL_S = 5.0
POSITION_DECIMALS = 4


class Approach(Enum):
    """Rumo cardinal do carro ao chegar à esquina."""
    NORTH = "north"
    SOUTH = "south"
    EAST = "east"
    WEST = "west"

    @property
    def heading_rad(self) -> float:
        return {Approach.EAST: 0.0, Approach.NORTH: math.pi / 2, Approach.WEST: math.pi,
                Approach.SOUTH: -math.pi / 2}[self]

    @property
    def unit(self) -> tuple[float, float]:
        return round(math.cos(self.heading_rad)), round(math.sin(self.heading_rad))

    @property
    def right_unit(self) -> tuple[float, float]:
        dx, dy = self.unit
        return dy, -dx


def approach_from_yaw(yaw_rad: float) -> Approach:
    """Rumo cardinal mais próximo de `yaw_rad`."""
    return max(Approach, key=lambda approach: math.cos(yaw_rad - approach.heading_rad))


class SignSource(Enum):
    SCRIPTED = "scripted"
    DETECTOR = "detector"


@dataclass(frozen=True)
class GazeboSign:
    """Placa da esquina `(x_m, y_m)` para o carro que chega com rumo `approach`.

    `ahead_m` e `lateral_m`, quando presentes, substituem `sign_ahead_m` e `sign_lateral_m` do roteiro nesta placa
    (placas que não cabem fora da pista na posição padrão).
    """
    x_m: float
    y_m: float
    approach: Approach
    route: Route
    ahead_m: float | None = None
    lateral_m: float | None = None


@dataclass(frozen=True)
class TrafficLightSchedule:
    """Instantes, em s do tempo simulado desde a largada da missão, em que cada lâmpada acende."""
    red_at_s: float
    yellow_at_s: float
    green_at_s: float


@dataclass(frozen=True)
class GroundTruthLimits:
    """Limites da verdade de campo: pose real (Gazebo) contra a largada, contra a odometria e contra o meio-fio."""
    final_distance_m: float
    odometry_error_m: float
    min_curb_clearance_m: float


@dataclass(frozen=True)
class GazeboScenario:
    """Roteiro do modo Gazebo.

    As placas ficam `sign_ahead_m` além do cruzamento e `sign_lateral_m` à direita do EIXO da rua, fora do asfalto
    (borda do quarteirão, da ilha ou da arena); `ahead_m` e `lateral_m` de cada placa podem substituí-los.
    """
    traffic_light: TrafficLightSchedule
    ground_truth: GroundTruthLimits
    sign_source: SignSource
    max_duration_s: float
    sign_ahead_m: float
    sign_lateral_m: float
    signs: tuple[GazeboSign, ...]


def _enum_value[E: Enum](section, key: str, enum_type: type[E]) -> E:
    name = section.text(key)
    try:
        return enum_type(name)
    except ValueError as exc:
        raise section._fail(key, f"deve ser um de {[member.value for member in enum_type]}, recebeu {name!r}") from exc


def load_gazebo_scenario(path: Path) -> GazeboScenario:
    """Carrega e valida o roteiro; qualquer problema é um `ConfigError` com o nome do arquivo e da chave."""
    root = _open(path)
    light = root.section("traffic_light")
    schedule = TrafficLightSchedule(light.number("red_at_s", ge=0), light.number("yellow_at_s", ge=0),
                                    light.number("green_at_s", ge=0))
    light.finish()
    if not schedule.red_at_s < schedule.yellow_at_s < schedule.green_at_s:
        raise ConfigError(f"{path.name}: chave 'traffic_light' exige red_at_s < yellow_at_s < green_at_s")
    truth = root.section("ground_truth")
    limits = GroundTruthLimits(truth.number("final_distance_m", gt=0), truth.number("odometry_error_m", gt=0),
                               truth.number("min_curb_clearance_m", gt=0))
    truth.finish()
    signs = []
    for item in root.items("signs"):
        signs.append(GazeboSign(item.number("x_m"), item.number("y_m"), _enum_value(item, "approach", Approach),
                                _enum_value(item, "route", Route),
                                item.number("ahead_m") if item.has("ahead_m") else None,
                                item.number("lateral_m", gt=0) if item.has("lateral_m") else None))
        item.finish()
    keys = [(round(sign.x_m, POSITION_DECIMALS), round(sign.y_m, POSITION_DECIMALS), sign.approach) for sign in signs]
    if len(set(keys)) != len(keys):
        raise ConfigError(f"{path.name}: chave 'signs' tem duas placas para a mesma esquina e o mesmo rumo")
    scenario = GazeboScenario(
        traffic_light=schedule,
        ground_truth=limits,
        sign_source=_enum_value(root, "sign_source", SignSource),
        max_duration_s=root.number("max_duration_s", gt=0),
        sign_ahead_m=root.number("sign_ahead_m", gt=0),
        sign_lateral_m=root.number("sign_lateral_m", gt=0),
        signs=tuple(signs),
    )
    root.finish()
    return scenario


def sign_pose(sign: GazeboSign, ahead_m: float, lateral_m: float) -> tuple[float, float, float]:
    """`(x, y, yaw)` do centro da placa: além do cruzamento, à direita do eixo, com a face voltada para o carro."""
    ahead_m = ahead_m if sign.ahead_m is None else sign.ahead_m
    lateral_m = lateral_m if sign.lateral_m is None else sign.lateral_m
    ahead_x, ahead_y = sign.approach.unit
    right_x, right_y = sign.approach.right_unit
    yaw_rad = math.atan2(math.sin(sign.approach.heading_rad + math.pi), math.cos(sign.approach.heading_rad + math.pi))
    return (sign.x_m + ahead_x * ahead_m + right_x * lateral_m,
            sign.y_m + ahead_y * ahead_m + right_y * lateral_m, yaw_rad)


def camera_pose_from_rear_axle(pose: Pose, wheelbase_m: float) -> tuple[float, float, float]:
    """`(x, y, yaw)` da câmera para a pose do eixo traseiro: `wheelbase/2 + cam_x` à frente."""
    forward_m = wheelbase_m / 2 + CAMERA_X_FROM_BASE_M
    return (pose.x_m + forward_m * math.cos(pose.yaw_rad), pose.y_m + forward_m * math.sin(pose.yaw_rad),
            pose.yaw_rad)


def project_to_image(camera_xy_yaw: tuple[float, float, float], point_xyz: tuple[float, float, float],
                     hfov_rad: float, width_px: int, height_px: int) -> tuple[float, float] | None:
    """Pixel `(u, v)` de um ponto do mundo (modelo pinhole, câmera a `CAMERA_HEIGHT_M` do chão).

    `None` quando o ponto está atrás da câmera. O pixel pode cair fora da imagem.
    """
    camera_x, camera_y, yaw_rad = camera_xy_yaw
    dx, dy, dz = point_xyz[0] - camera_x, point_xyz[1] - camera_y, point_xyz[2] - CAMERA_HEIGHT_M
    forward_m = dx * math.cos(yaw_rad) + dy * math.sin(yaw_rad)
    if forward_m <= 0:
        return None
    left_m = -dx * math.sin(yaw_rad) + dy * math.cos(yaw_rad)
    focal_px = (width_px / 2) / math.tan(hfov_rad / 2)
    return width_px / 2 - focal_px * left_m / forward_m, height_px / 2 - focal_px * dz / forward_m


class ScriptedSignDetector:
    """`SignDetector` roteirizado: devolve a placa do roteiro na janela de aproximação da esquina-alvo.

    O quadro só informa o tamanho da imagem. A caixa é centrada na projeção da placa, para que a
    profundidade medida pelo `DetectorProcessor` seja a da placa no Gazebo. Lê alvo e pose de outra thread
    (`Corner` e `Pose` são imutáveis e trocados por atribuição).
    """

    def __init__(self, scenario: GazeboScenario, target: Callable[[], Corner], pose: Callable[[], Pose],
                 window_m: tuple[float, float], wheelbase_m: float):
        self._scenario = scenario
        self._target = target
        self._pose = pose
        self._window_m = window_m
        self._wheelbase_m = wheelbase_m

    def detect(self, bgr: np.ndarray) -> SignObservation:
        nothing = SignObservation(None, 0.0, "no_detection")
        target, pose = self._target(), self._pose()
        if not self._window_m[0] <= math.hypot(pose.x_m - target.x_m, pose.y_m - target.y_m) <= self._window_m[1]:
            return nothing
        approach = approach_from_yaw(pose.yaw_rad)
        sign = next((candidate for candidate in self._scenario.signs
                     if candidate.approach is approach and math.isclose(candidate.x_m, target.x_m, abs_tol=1e-6)
                     and math.isclose(candidate.y_m, target.y_m, abs_tol=1e-6)), None)
        if sign is None:
            return nothing
        height_px, width_px = bgr.shape[:2]
        x_m, y_m, _ = sign_pose(sign, self._scenario.sign_ahead_m, self._scenario.sign_lateral_m)
        pixel = project_to_image(camera_pose_from_rear_axle(pose, self._wheelbase_m),
                                 (x_m, y_m, SIGN_CENTER_HEIGHT_M), CAMERA_HFOV_RAD, width_px, height_px)
        if pixel is None or not 0 <= pixel[0] < width_px or not 0 <= pixel[1] < height_px:
            return nothing
        u, v = pixel
        half = SCRIPTED_BOX_HALF_PX
        box = (u - half, v - half, u + half, v + half)
        return SignObservation(sign.route, SCRIPTED_SCORE, "accepted", (), box)


def run_gz_command(args: Sequence[str]) -> None:
    """Roda um comando `gz`. Levanta `subprocess.SubprocessError` ou `OSError` se falhar ou se o serviço negar."""
    completed = subprocess.run(args, check=True, capture_output=True, text=True, timeout=GZ_COMMAND_TIMEOUT_REAL_S)
    if "data: true" not in completed.stdout:
        raise subprocess.SubprocessError(f"serviço negado: {completed.stdout.strip()!r}")


def _set_pose_command(world_name: str, model: str, x_m: float, y_m: float, z_m: float) -> list[str]:
    request = (f'name: "{model}" position: {{x: {x_m:.{POSITION_DECIMALS}f} y: {y_m:.{POSITION_DECIMALS}f} '
               f'z: {z_m:.{POSITION_DECIMALS}f}}} orientation: {{w: 1.0}}')
    return ["gz", "service", "-s", f"/world/{world_name}/set_pose", "--reqtype", "gz.msgs.Pose",
            "--reptype", "gz.msgs.Boolean", "--timeout", str(GZ_COMMAND_TIMEOUT_MS), "--req", request]


class TrafficLightSequencer:
    """Acende vermelho, amarelo e verde do semáforo do mundo nos instantes simulados do roteiro.

    `wait_until(deadline_s, real_timeout_s)` é o `TimeWaiter` do relógio simulado e `run_command` executa o
    comando `gz`. Uma falha do comando é registrada e não derruba a missão, que fica esperando o verde.
    """

    def __init__(self, schedule: TrafficLightSchedule, world_name: str,
                 wait_until: Callable[[float, float], bool], run_command: Callable[[Sequence[str]], None]):
        self._events = ((schedule.red_at_s, "red"), (schedule.yellow_at_s, "yellow"), (schedule.green_at_s, "green"))
        self._world_name = world_name
        self._wait_until = wait_until
        self._run_command = run_command
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self, start_s: float) -> None:
        if self._thread is not None:
            raise RuntimeError("TrafficLightSequencer já foi iniciado")
        self._thread = threading.Thread(target=self._run, args=(start_s,), name="traffic-light", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(GZ_COMMAND_TIMEOUT_REAL_S * 2)

    def _run(self, start_s: float) -> None:
        previous: str | None = None
        for offset_s, color in self._events:
            while not self._wait_until(start_s + offset_s, SEQUENCER_POLL_REAL_S):
                if self._stop.is_set():
                    return
            if self._stop.is_set():
                return
            if previous is not None:
                self._move(previous, BURIED_Z_M)
            self._move(color, LAMP_HEIGHTS_M[color])
            previous = color

    def _move(self, color: str, z_m: float) -> None:
        command = _set_pose_command(self._world_name, f"lamp_lit_{color}", *TRAFFIC_LIGHT_XY_M, z_m)
        try:
            self._run_command(command)
        except (subprocess.SubprocessError, OSError):
            LOGGER.exception("Falha ao mover a lâmpada %s do semáforo", color)


# ---------------------------------------------------------------- texturas

SIGN_ASSETS_DIR = CONFIG_DIR.parent / "assets" / "signs"


def make_sign_texture(route: Route) -> np.ndarray:
    """Textura BGR `SIGN_TEXTURE_PX` quadrada da placa `route`: o recorte da foto das placas da prova, redimensionado."""
    path = SIGN_ASSETS_DIR / f"{route.value}.png"
    crop = cv2.imread(str(path))
    if crop is None:
        raise FileNotFoundError(f"recorte da placa {route.value} ausente ou ilegível: {path}")
    return cv2.resize(crop, (SIGN_TEXTURE_PX, SIGN_TEXTURE_PX), interpolation=cv2.INTER_CUBIC)


def make_sign_textures(out_dir: Path) -> None:
    """Grava `<route>.png` das 6 placas em `out_dir`."""
    out_dir.mkdir(parents=True, exist_ok=True)
    for route in Route:
        if not cv2.imwrite(str(out_dir / f"{route.value}.png"), make_sign_texture(route)):
            raise OSError(f"não foi possível gravar a textura de {route.value} em {out_dir}")


# ---------------------------------------------------------------- modelos e mundo

MODEL_CONFIG = """<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.8">model.sdf</sdf>
  <description>{description}</description>
</model>
"""

SIGN_MODEL_SDF = """<?xml version="1.0"?>
<sdf version="1.8">
  <model name="placa_{route}">
    <static>true</static>
    <link name="link">
      <visual name="face">
        <pose>0 0 {center_z} 0 0 0</pose>
        <geometry><box><size>0.005 {side} {side}</size></box></geometry>
        <material>
          <pbr><metal>
            <albedo_map>model://placa_{route}/materials/textures/{route}.png</albedo_map>
            <emissive_map>model://placa_{route}/materials/textures/{route}.png</emissive_map>
            <metalness>0.0</metalness>
            <roughness>1.0</roughness>
          </metal></pbr>
        </material>
      </visual>
      <visual name="verso">
        <pose>-0.0045 0 {center_z} 0 0 0</pose>
        <geometry><box><size>0.004 {side} {side}</size></box></geometry>
        <material><ambient>0.3 0.3 0.3 1</ambient><diffuse>0.3 0.3 0.3 1</diffuse></material>
      </visual>
      <visual name="poste">
        <pose>-0.008 0 {pole_z} 0 0 0</pose>
        <geometry><box><size>0.01 0.01 {pole_length}</size></box></geometry>
        <material><ambient>0.3 0.3 0.3 1</ambient><diffuse>0.3 0.3 0.3 1</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>
"""

LAMP_VISUAL = """      <visual name="lampada_{color}">
        <pose>0 0 {z} 0 0 0</pose>
        <geometry><sphere><radius>{radius}</radius></sphere></geometry>
        <material><ambient>0.12 0.12 0.12 1</ambient><diffuse>0.12 0.12 0.12 1</diffuse></material>
      </visual>
"""

TRAFFIC_LIGHT_MODEL_SDF = """<?xml version="1.0"?>
<sdf version="1.8">
  <model name="semaforo_largada">
    <static>true</static>
    <link name="link">
      <visual name="poste">
        <pose>-0.03 0 {pole_z} 0 0 0</pose>
        <geometry><box><size>0.02 0.02 {pole_length}</size></box></geometry>
        <material><ambient>0.3 0.3 0.3 1</ambient><diffuse>0.3 0.3 0.3 1</diffuse></material>
      </visual>
      <visual name="painel">
        <pose>-0.02 0 {panel_z} 0 0 0</pose>
        <geometry><box><size>0.02 0.08 {panel_height}</size></box></geometry>
        <material><ambient>0.02 0.02 0.02 1</ambient><diffuse>0.02 0.02 0.02 1</diffuse></material>
      </visual>
{lamps}    </link>
  </model>
</sdf>
"""

LIT_LAMP_MODEL_SDF = """<?xml version="1.0"?>
<sdf version="1.8">
  <model name="lamp_lit_{color}">
    <static>true</static>
    <link name="link">
      <visual name="luz">
        <geometry><sphere><radius>{radius}</radius></sphere></geometry>
        <material>
          <ambient>{r} {g} {b} 1</ambient>
          <diffuse>{r} {g} {b} 1</diffuse>
          <emissive>{r} {g} {b} 1</emissive>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""

PANEL_MARGIN_M = 0.05
LIGHT_POLE_TOP_M = min(LAMP_HEIGHTS_M.values()) - PANEL_MARGIN_M
SIGN_POLE_LENGTH_M = SIGN_CENTER_HEIGHT_M - SIGN_SIDE_M / 2


def _model_files() -> dict[str, str]:
    """Caminho relativo a `models/` → texto, de todos os arquivos de modelo exceto as texturas."""
    files: dict[str, str] = {}
    for route in Route:
        name = f"placa_{route.value}"
        files[f"{name}/model.config"] = MODEL_CONFIG.format(name=name, description=f"Placa de regulamentação {route.value}")
        files[f"{name}/model.sdf"] = SIGN_MODEL_SDF.format(
            route=route.value, center_z=SIGN_CENTER_HEIGHT_M, side=SIGN_SIDE_M,
            pole_z=round(SIGN_POLE_LENGTH_M / 2, POSITION_DECIMALS), pole_length=round(SIGN_POLE_LENGTH_M, POSITION_DECIMALS))
    lamps = "".join(LAMP_VISUAL.format(color=color, z=z, radius=LAMP_DIAMETER_M / 2)
                    for color, z in LAMP_HEIGHTS_M.items())
    panel_bottom, panel_top = LIGHT_POLE_TOP_M, max(LAMP_HEIGHTS_M.values()) + PANEL_MARGIN_M
    files["semaforo_largada/model.config"] = MODEL_CONFIG.format(
        name="semaforo_largada", description="Semáforo de largada com três lâmpadas apagadas")
    files["semaforo_largada/model.sdf"] = TRAFFIC_LIGHT_MODEL_SDF.format(
        pole_z=LIGHT_POLE_TOP_M / 2, pole_length=LIGHT_POLE_TOP_M, panel_z=(panel_bottom + panel_top) / 2,
        panel_height=panel_top - panel_bottom, lamps=lamps)
    for color, (red, green, blue) in LIT_LAMP_COLORS.items():
        name = f"lamp_lit_{color}"
        files[f"{name}/model.config"] = MODEL_CONFIG.format(name=name, description=f"Lâmpada {color} acesa")
        files[f"{name}/model.sdf"] = LIT_LAMP_MODEL_SDF.format(color=color, radius=LIT_LAMP_DIAMETER_M / 2,
                                                              r=red, g=green, b=blue)
    return files


def generate_models(models_dir: Path) -> None:
    """Grava modelos e texturas das placas, do semáforo e das lâmpadas acesas em `models_dir`."""
    for relative, text in _model_files().items():
        path = models_dir / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8")
    for route in Route:
        make_sign_textures(models_dir / f"placa_{route.value}" / "materials" / "textures")


# ---------------------------------------------------------------- listras do eixo

STRIPES_BEGIN = "<!-- listras: gerado por trekking_tools.gazebo_harness generate-stripes; não edite à mão -->"
STRIPES_END = "<!-- fim das listras -->"
STRIPE_LENGTH_M = 0.15
STRIPE_WIDTH_M = 0.03
STRIPE_PERIOD_M = 0.30
STRIPE_THICKNESS_M = 0.001
STRIPE_Z_M = 0.0025
ROUNDABOUT_XY_M = (0.0, 0.0)
ROUNDABOUT_STRIPE_RADIUS_M = 0.7 + 0.1


def _street_legs(axes_m: Sequence[float], widths_m: Sequence[float]) -> list[tuple[float, float]]:
    """Trechos entre as faixas de cruzamento das ruas que cruzam: `[axis_i + w_i/2, axis_i+1 - w_i+1/2]`."""
    return [(axes_m[i] + widths_m[i] / 2, axes_m[i + 1] - widths_m[i + 1] / 2) for i in range(len(axes_m) - 1)
            if axes_m[i + 1] - widths_m[i + 1] / 2 > axes_m[i] + widths_m[i] / 2]


def stripe_centers(navigation: NavigationConfig) -> list[tuple[float, float, bool]]:
    """Centros `(x, y, horizontal)` dos traços do eixo de todas as ruas, fora dos cruzamentos e da rotatória.

    Em cada trecho, traços de `STRIPE_LENGTH_M` a cada `STRIPE_PERIOD_M`, centrados no trecho.
    """
    centers: list[tuple[float, float, bool]] = []
    legs_along_x = _street_legs(navigation.street_x_m, navigation.street_x_width_m)
    legs_along_y = _street_legs(navigation.street_y_m, navigation.street_y_width_m)
    for horizontal, axes, legs in ((True, navigation.street_y_m, legs_along_x), (False, navigation.street_x_m, legs_along_y)):
        for axis_m in axes:
            for start_m, end_m in legs:
                count = int((end_m - start_m - STRIPE_LENGTH_M) / STRIPE_PERIOD_M + 1e-9) + 1
                first_m = (start_m + end_m) / 2 - (count - 1) * STRIPE_PERIOD_M / 2
                for index in range(count):
                    along_m = first_m + index * STRIPE_PERIOD_M
                    x_m, y_m = (along_m, axis_m) if horizontal else (axis_m, along_m)
                    reach_m = ROUNDABOUT_STRIPE_RADIUS_M + STRIPE_LENGTH_M / 2
                    if math.hypot(x_m - ROUNDABOUT_XY_M[0], y_m - ROUNDABOUT_XY_M[1]) <= reach_m:
                        continue
                    centers.append((x_m, y_m, horizontal))
    return centers


def stripes_sdf(navigation: NavigationConfig) -> str:
    """Seção marcada do `trekking.sdf` com o modelo `listras_eixo` (só visuais, sem colisão), por laço."""
    visuals = []
    for index, (x_m, y_m, horizontal) in enumerate(stripe_centers(navigation)):
        size = (STRIPE_LENGTH_M, STRIPE_WIDTH_M) if horizontal else (STRIPE_WIDTH_M, STRIPE_LENGTH_M)
        visuals.append(
            f'        <visual name="traco_{index:03d}">\n'
            f"          <pose>{x_m:.{POSITION_DECIMALS}f} {y_m:.{POSITION_DECIMALS}f} {STRIPE_Z_M} 0 0 0</pose>\n"
            f"          <geometry><box><size>{size[0]} {size[1]} {STRIPE_THICKNESS_M}</size></box></geometry>\n"
            "          <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material>\n"
            "        </visual>\n")
    return (f"    {STRIPES_BEGIN}\n"
            '    <model name="listras_eixo">\n      <static>true</static>\n      <link name="link">\n'
            f"{''.join(visuals)}      </link>\n    </model>\n    {STRIPES_END}\n")


def apply_stripes(world_text: str, navigation: NavigationConfig) -> str:
    """`world_text` com a seção de listras regerada: troca a seção marcada ou a insere antes de `</world>`."""
    block = stripes_sdf(navigation)
    begin, end = world_text.find(f"    {STRIPES_BEGIN}"), world_text.find(STRIPES_END)
    if begin >= 0 and end > begin:
        return world_text[:begin] + block + world_text[end + len(STRIPES_END) + 1:]
    if world_text.count("</world>") != 1:
        raise ValueError("mundo sem um único </world>")
    return world_text.replace("  </world>", f"\n{block}\n  </world>")


WORLD_PLUGINS = """
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
"""


def _include(uri: str, name: str, x_m: float, y_m: float, z_m: float, yaw_rad: float) -> str:
    pose = " ".join(f"{round(value, POSITION_DECIMALS) + 0.0:.{POSITION_DECIMALS}f}"
                    for value in (x_m, y_m, z_m, 0.0, 0.0, yaw_rad))
    return f"    <include>\n      <uri>model://{uri}</uri>\n      <name>{name}</name>\n      <pose>{pose}</pose>\n    </include>\n"


def generate_world(base_sdf: Path, scenario: GazeboScenario) -> str:
    """Texto de `trekking_mission.sdf`: `base_sdf` com sensores, semáforo, lâmpadas acesas e placas."""
    text = base_sdf.read_text(encoding="utf-8")
    if f'<world name="{BASE_WORLD_NAME}">' not in text or text.count("</world>") != 1:
        raise ValueError(f"{base_sdf.name}: mundo '{BASE_WORLD_NAME}' não encontrado")
    text = text.replace(f'<world name="{BASE_WORLD_NAME}">', f'<world name="{MISSION_WORLD_NAME}">')
    light_x, light_y = TRAFFIC_LIGHT_XY_M
    includes = [_include("semaforo_largada", "semaforo_largada", light_x, light_y, 0.0, 0.0)]
    includes += [_include(f"lamp_lit_{color}", f"lamp_lit_{color}", light_x, light_y, BURIED_Z_M, 0.0)
                 for color in LIT_LAMP_COLORS]
    for index, sign in enumerate(scenario.signs, start=1):
        x_m, y_m, yaw_rad = sign_pose(sign, scenario.sign_ahead_m, scenario.sign_lateral_m)
        includes.append(_include(f"placa_{sign.route.value}", f"placa_{index}", x_m, y_m, 0.0, yaw_rad))
    insertion = f"{WORLD_PLUGINS}\n    <!-- Gerado por trekking_tools.gazebo_harness: semáforo e placas do roteiro -->\n{''.join(includes)}"
    return text.replace("</world>", f"{insertion}\n  </world>")


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m trekking_tools.gazebo_harness",
                                     description="Gera o mundo, os modelos, as texturas e as listras do modo Gazebo.")
    parser.add_argument("command", choices=("generate-world", "generate-models", "generate-stripes"))
    parser.add_argument("--scenario", type=Path, default=DEFAULT_SCENARIO_PATH)
    parser.add_argument("--sim-dir", type=Path, default=SIM_PACKAGE_DIR)
    args = parser.parse_args(argv)
    if args.command == "generate-models":
        generate_models(args.sim_dir / "models")
        return 0
    if args.command == "generate-stripes":
        base = args.sim_dir / "worlds" / "trekking.sdf"
        base.write_text(apply_stripes(base.read_text(encoding="utf-8"), load_navigation(CONFIG_DIR / "navigation.json")),
                        encoding="utf-8")
        return 0
    world = generate_world(args.sim_dir / "worlds" / "trekking.sdf", load_gazebo_scenario(args.scenario))
    (args.sim_dir / "worlds" / "trekking_mission.sdf").write_text(world, encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
