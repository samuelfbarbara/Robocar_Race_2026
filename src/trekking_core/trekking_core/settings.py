"""Carga e validação tipada de `config/*.json`.

Cada arquivo vira um dataclass congelado. Chave ausente, chave desconhecida, tipo
errado, valor fora de faixa e placeholder `null` levantam `ConfigError` com o nome
do arquivo e da chave. Nenhum valor tem padrão silencioso, exceto as chaves
declaradas opcionais abaixo.
"""
import json
import math
import re
from dataclasses import dataclass
from enum import Enum
from pathlib import Path
from typing import Any

from trekking_core.protocol import DriveMode
from trekking_core.route import Route


def config_share() -> Path:
    """Localiza a configuração instalada pelo ament ou a cópia do checkout para testes offline."""
    source_share = Path(__file__).resolve().parents[2] / "trekking_config"
    if (source_share / "config").is_dir():
        return source_share
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory("trekking_config"))


CONFIG_DIR = config_share() / "config"

I2C_ADDRESS_PATTERN = re.compile(r"0x[0-9a-fA-F]{1,2}")
I2C_MAX_ADDRESS = 0x77
I2C_STATUS_PREPARE_S = 0.005
BRIDGE_DRIVE_MODES = (DriveMode.VELOCITY_DIFF_RAD_S, DriveMode.ACKERMANN_V_STEER)
MANEUVER_ROUTES = (Route.STRAIGHT, Route.RIGHT, Route.LEFT)


class ConfigError(ValueError):
    """Arquivo de configuração ausente, malformado ou com valor inválido."""


class _Section:
    """Leitor estrito de um objeto JSON: cada chave é lida uma vez e `finish` rejeita as sobras."""

    def __init__(self, source: str, data: object, prefix: str = ""):
        if not isinstance(data, dict):
            raise ConfigError(f"{source}: '{prefix.rstrip('.') or '<raiz>'}' deve ser um objeto JSON")
        self._source = source
        self._data = data
        self._prefix = prefix
        self._read: set[str] = set()

    def _fail(self, key: str, problem: str) -> ConfigError:
        return ConfigError(f"{self._source}: chave '{self._prefix}{key}' {problem}")

    def raw(self, key: str) -> Any:
        if key not in self._data:
            raise self._fail(key, "ausente")
        self._read.add(key)
        return self._data[key]

    def has(self, key: str) -> bool:
        return key in self._data

    def number(self, key: str, *, gt: float | None = None, ge: float | None = None,
               le: float | None = None) -> float:
        value = self.raw(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise self._fail(key, f"deve ser número finito, recebeu {value!r}")
        if gt is not None and not value > gt:
            raise self._fail(key, f"deve ser > {gt}, recebeu {value}")
        if ge is not None and not value >= ge:
            raise self._fail(key, f"deve ser >= {ge}, recebeu {value}")
        if le is not None and not value <= le:
            raise self._fail(key, f"deve ser <= {le}, recebeu {value}")
        return float(value)

    def integer(self, key: str, *, ge: int | None = None, le: int | None = None) -> int:
        value = self.raw(key)
        if isinstance(value, bool) or not isinstance(value, int):
            raise self._fail(key, f"deve ser inteiro, recebeu {value!r}")
        if ge is not None and value < ge:
            raise self._fail(key, f"deve ser >= {ge}, recebeu {value}")
        if le is not None and value > le:
            raise self._fail(key, f"deve ser <= {le}, recebeu {value}")
        return value

    def boolean(self, key: str) -> bool:
        value = self.raw(key)
        if not isinstance(value, bool):
            raise self._fail(key, f"deve ser booleano, recebeu {value!r}")
        return value

    def text(self, key: str) -> str:
        value = self.raw(key)
        if not isinstance(value, str) or not value:
            raise self._fail(key, f"deve ser texto não vazio, recebeu {value!r}")
        return value

    def numbers(self, key: str, size: int, *, ge: float | None = None,
                le: float | None = None) -> tuple[float, ...]:
        value = self.raw(key)
        if not isinstance(value, list) or len(value) != size:
            raise self._fail(key, f"deve ser lista de {size} números, recebeu {value!r}")
        return self._checked_numbers(key, value, ge, le)

    def positive_numbers(self, key: str) -> tuple[float, ...]:
        value = self.raw(key)
        if not isinstance(value, list) or not value:
            raise self._fail(key, f"deve ser lista de números positivos, recebeu {value!r}")
        items = self._checked_numbers(key, value, None, None)
        if any(item <= 0 for item in items):
            raise self._fail(key, f"deve conter só valores > 0, recebeu {value!r}")
        return items

    def increasing_numbers(self, key: str, min_size: int) -> tuple[float, ...]:
        value = self.raw(key)
        if not isinstance(value, list) or len(value) < min_size:
            raise self._fail(key, f"deve ser lista de {min_size} ou mais números, recebeu {value!r}")
        items = self._checked_numbers(key, value, None, None)
        if list(items) != sorted(set(items)):
            raise self._fail(key, f"deve ser estritamente crescente, recebeu {value!r}")
        return items

    def _checked_numbers(self, key: str, value: list, ge: float | None, le: float | None) -> tuple[float, ...]:
        items = []
        for item in value:
            if isinstance(item, bool) or not isinstance(item, (int, float)) or not math.isfinite(item):
                raise self._fail(key, f"contém valor inválido {item!r}")
            if (ge is not None and item < ge) or (le is not None and item > le):
                raise self._fail(key, f"contém valor fora de [{ge}, {le}]: {item}")
            items.append(float(item))
        return tuple(items)

    def texts(self, key: str) -> tuple[str, ...]:
        value = self.raw(key)
        if not isinstance(value, list) or not all(isinstance(item, str) for item in value):
            raise self._fail(key, f"deve ser lista de textos, recebeu {value!r}")
        return tuple(value)

    def ordered_pair(self, key: str, *, gt: float | None = None) -> tuple[float, float]:
        low, high = self.numbers(key, 2, ge=gt)
        if not low < high or (gt is not None and low <= gt):
            raise self._fail(key, f"deve ter mínimo < máximo (e > {gt}), recebeu {[low, high]}")
        return low, high

    def integers(self, key: str, size: int, *, ge: int, le: int) -> tuple[int, ...]:
        value = self.raw(key)
        valid = isinstance(value, list) and len(value) == size and all(
            isinstance(item, int) and not isinstance(item, bool) and ge <= item <= le for item in value)
        if not valid:
            raise self._fail(key, f"deve ser lista de {size} inteiros em [{ge}, {le}], recebeu {value!r}")
        return tuple(value)

    def section(self, key: str) -> "_Section":
        return _Section(self._source, self.raw(key), f"{self._prefix}{key}.")

    def items(self, key: str) -> list["_Section"]:
        value = self.raw(key)
        if not isinstance(value, list) or not value:
            raise self._fail(key, "deve ser lista não vazia de objetos")
        return [_Section(self._source, item, f"{self._prefix}{key}[{index}].")
                for index, item in enumerate(value)]

    def finish(self) -> None:
        unknown = sorted(set(self._data) - self._read)
        if unknown:
            raise ConfigError(f"{self._source}: chaves desconhecidas em '{self._prefix.rstrip('.') or '<raiz>'}': {unknown}")


def _open(path: Path) -> _Section:
    source = path.name
    try:
        text = path.read_text(encoding="utf-8")
    except FileNotFoundError as exc:
        raise ConfigError(f"{path}: arquivo não encontrado") from exc
    try:
        data = json.loads(text)
    except json.JSONDecodeError as exc:
        raise ConfigError(f"{source}: JSON inválido ({exc})") from exc
    return _Section(source, data)


@dataclass(frozen=True)
class VehicleConfig:
    """Geometria e limites do carro. Distâncias em m, ângulos em rad, velocidades em m/s ou rad/s.

    `odom_track_width_m` é a bitola efetiva da odometria de rodas (calibrada, D36): só a integração do rumo a usa;
    a cinemática e a verdade de campo ficam na geométrica `track_width_rear_m`.
    """
    wheel_radius_m: float
    wheelbase_m: float
    track_width_rear_m: float
    track_width_front_m: float
    odom_track_width_m: float
    max_steer_rad: float
    max_speed_m_s: float
    max_wheel_rad_s: float
    encoder_ticks_per_rev: int


def load_vehicle(path: Path = CONFIG_DIR / "vehicle.json") -> VehicleConfig:
    """Carrega `vehicle.json` (formato `{"value", "todo"}`); qualquer `value` nulo é um `ConfigError`.

    A mensagem lista todas as chaves pendentes com o texto `todo` de cada uma.
    """
    root = _open(path)
    values: dict[str, Any] = {}
    pending: list[str] = []
    for key in VehicleConfig.__dataclass_fields__:
        entry = root.section(key)
        value = entry.raw("value")
        todo = entry.raw("todo")
        entry.finish()
        if value is None:
            pending.append(f"{key} (todo: {todo})")
        values[key] = value
    root.finish()
    if pending:
        raise ConfigError(f"{path.name}: valores pendentes de preenchimento: {', '.join(pending)}")
    checked = _Section(path.name, values)
    config = VehicleConfig(
        wheel_radius_m=checked.number("wheel_radius_m", gt=0),
        wheelbase_m=checked.number("wheelbase_m", gt=0),
        track_width_rear_m=checked.number("track_width_rear_m", gt=0),
        track_width_front_m=checked.number("track_width_front_m", gt=0),
        odom_track_width_m=checked.number("odom_track_width_m", gt=0),
        max_steer_rad=checked.number("max_steer_rad", gt=0, le=math.pi / 2),
        max_speed_m_s=checked.number("max_speed_m_s", gt=0),
        max_wheel_rad_s=checked.number("max_wheel_rad_s", gt=0),
        encoder_ticks_per_rev=checked.integer("encoder_ticks_per_rev", ge=1),
    )
    checked.finish()
    return config


@dataclass(frozen=True)
class BridgeConfig:
    """Ponte I2C com o ESP32 (`PROJECT.md` 6.1). Tempos em s, taxa em Hz."""
    i2c_bus_path: str
    i2c_address: int
    command_rate_hz: float
    link_timeout_s: float
    max_consecutive_crc_errors: int
    drive_mode: DriveMode
    esp32_watchdog_timeout_s: float
    i2c_status_prepare_s: float = I2C_STATUS_PREPARE_S


def load_bridge(path: Path = CONFIG_DIR / "bridge.json") -> BridgeConfig:
    root = _open(path)
    address_text = root.text("i2c_address")
    if not I2C_ADDRESS_PATTERN.fullmatch(address_text) or not 0x03 <= int(address_text, 16) <= I2C_MAX_ADDRESS:
        raise ConfigError(f"{path.name}: chave 'i2c_address' deve ser hexadecimal '0x03'..'0x77', recebeu {address_text!r}")
    mode_name = root.text("drive_mode")
    modes = {mode.name: mode for mode in BRIDGE_DRIVE_MODES}
    if mode_name not in modes:
        raise ConfigError(f"{path.name}: chave 'drive_mode' deve ser um de {sorted(modes)}, recebeu {mode_name!r}")
    config = BridgeConfig(
        i2c_bus_path=root.text("i2c_bus_path"),
        i2c_address=int(address_text, 16),
        command_rate_hz=root.number("command_rate_hz", gt=0),
        link_timeout_s=root.number("link_timeout_s", gt=0),
        max_consecutive_crc_errors=root.integer("max_consecutive_crc_errors", ge=1),
        drive_mode=modes[mode_name],
        esp32_watchdog_timeout_s=root.number("esp32_watchdog_timeout_s", gt=0),
        i2c_status_prepare_s=(root.number("i2c_status_prepare_s", ge=0)
                              if root.has("i2c_status_prepare_s") else I2C_STATUS_PREPARE_S),
    )
    root.finish()
    return config


class CmdVelType(str, Enum):
    TWIST = "twist"
    TWIST_STAMPED = "twist_stamped"


@dataclass(frozen=True)
class Ros2Config:
    """Contrato ROS 2 do carro (`docs/contrato-ros2.md`). Tempos `_real_s` são de relógio do sistema, em s."""
    cmd_vel_topic: str
    cmd_vel_type: CmdVelType
    odom_topic: str
    startup_timeout_real_s: float
    flush_real_s: float


def _topic(root: _Section, key: str) -> str:
    topic = root.text(key)
    if not topic.startswith("/"):
        raise root._fail(key, f"deve começar com '/', recebeu {topic!r}")
    return topic


def _cmd_vel_type(root: _Section) -> CmdVelType:
    name = root.text("cmd_vel_type")
    if name not in {kind.value for kind in CmdVelType}:
        raise root._fail("cmd_vel_type", f"deve ser um de {sorted(kind.value for kind in CmdVelType)}, recebeu {name!r}")
    return CmdVelType(name)


def _ros2_link(root: _Section) -> Ros2Config:
    return Ros2Config(
        cmd_vel_topic=_topic(root, "cmd_vel_topic"),
        cmd_vel_type=_cmd_vel_type(root),
        odom_topic=_topic(root, "odom_topic"),
        startup_timeout_real_s=root.number("startup_timeout_real_s", gt=0),
        flush_real_s=root.number("flush_real_s", ge=0),
    )


def load_ros2(path: Path = CONFIG_DIR / "ros2.json") -> Ros2Config:
    root = _open(path)
    config = _ros2_link(root)
    root.finish()
    return config


@dataclass(frozen=True)
class GazeboConfig:
    """Modo Gazebo: o contrato ROS 2 em `link` mais `/clock`, imagens e o mundo. Tempos `_real_s` são de relógio do sistema, em s."""
    link: Ros2Config
    clock_topic: str
    color_topic: str
    depth_topic: str
    world_name: str
    link_timeout_real_s: float


def load_gazebo(path: Path = CONFIG_DIR / "gazebo.json") -> GazeboConfig:
    root = _open(path)
    link = _ros2_link(root)
    if link.cmd_vel_type is not CmdVelType.TWIST:
        raise ConfigError(f"{path.name}: cmd_vel_type deve ser 'twist': a ponte do launch publica geometry_msgs/Twist")
    config = GazeboConfig(
        link=link,
        clock_topic=_topic(root, "clock_topic"),
        color_topic=_topic(root, "color_topic"),
        depth_topic=_topic(root, "depth_topic"),
        world_name=root.text("world_name"),
        link_timeout_real_s=root.number("link_timeout_real_s", gt=0),
    )
    root.finish()
    return config


@dataclass(frozen=True)
class CameraConfig:
    """Câmera RGB-D. `depth_box_center_fraction` é a fração do miolo da caixa amostrado na profundidade."""
    width_px: int
    height_px: int
    fps: int
    enable_depth: bool
    frame_timeout_s: float
    depth_box_center_fraction: float
    min_valid_depth_pixels: int


def load_camera(path: Path = CONFIG_DIR / "camera.json") -> CameraConfig:
    root = _open(path)
    config = CameraConfig(
        width_px=root.integer("width_px", ge=1),
        height_px=root.integer("height_px", ge=1),
        fps=root.integer("fps", ge=1),
        enable_depth=root.boolean("enable_depth"),
        frame_timeout_s=root.number("frame_timeout_s", gt=0),
        depth_box_center_fraction=root.number("depth_box_center_fraction", gt=0, le=1),
        min_valid_depth_pixels=root.integer("min_valid_depth_pixels", ge=1),
    )
    root.finish()
    return config


@dataclass(frozen=True)
class HsvRange:
    """Faixa HSV do OpenCV (H em 0..179, S e V em 0..255), limites inclusivos."""
    low: tuple[int, int, int]
    high: tuple[int, int, int]


@dataclass(frozen=True)
class ColorTriplet[T]:
    """Um valor para cada lâmpada do semáforo."""
    red: T
    yellow: T
    green: T


@dataclass(frozen=True)
class TrafficLightConfig:
    """Parâmetros do detector de semáforo. Áreas em px², distâncias em px, tempos em s."""
    require_full_sequence: bool
    confirm_frames: ColorTriplet[int]
    transition_timeout_s: float
    hsv_ranges: ColorTriplet[tuple[HsvRange, ...]]
    morph_kernel_px: int
    min_area_px2: ColorTriplet[float]
    min_circularity: ColorTriplet[float]
    aspect_ratio: tuple[float, float]
    tracking_tolerance_factor: float
    tracking_min_tolerance_px: float
    tracking_diameter_ratio: tuple[float, float]
    below_min_dx_px: float
    below_diameter_ratio: tuple[float, float]
    below_spacing_diameters: tuple[float, float]
    below_nominal_spacing_diameters: float
    below_expected_distance_ratio: tuple[float, float]


def _hsv_ranges(section: _Section, key: str) -> tuple[HsvRange, ...]:
    ranges = []
    for item in section.items(key):
        low = item.integers("low", 3, ge=0, le=255)
        high = item.integers("high", 3, ge=0, le=255)
        item.finish()
        if low[0] > 179 or high[0] > 179 or any(a > b for a, b in zip(low, high, strict=True)):
            raise section._fail(key, f"contém faixa HSV inválida: {low} {high}")
        ranges.append(HsvRange(low, high))
    return tuple(ranges)


def _color_numbers(root: _Section, key: str, **bounds: float) -> ColorTriplet[float]:
    section = root.section(key)
    values = ColorTriplet(section.number("red", **bounds), section.number("yellow", **bounds),
                          section.number("green", **bounds))
    section.finish()
    return values


def load_traffic_light(path: Path = CONFIG_DIR / "traffic_light.json") -> TrafficLightConfig:
    root = _open(path)
    frames = root.section("confirm_frames")
    confirm_frames = ColorTriplet(frames.integer("red", ge=1), frames.integer("yellow", ge=1),
                                  frames.integer("green", ge=1))
    frames.finish()
    hsv = root.section("hsv_ranges")
    hsv_ranges = ColorTriplet(_hsv_ranges(hsv, "red"), _hsv_ranges(hsv, "yellow"), _hsv_ranges(hsv, "green"))
    hsv.finish()
    config = TrafficLightConfig(
        require_full_sequence=root.boolean("require_full_sequence"),
        confirm_frames=confirm_frames,
        transition_timeout_s=root.number("transition_timeout_s", gt=0),
        hsv_ranges=hsv_ranges,
        morph_kernel_px=root.integer("morph_kernel_px", ge=1),
        min_area_px2=_color_numbers(root, "min_area_px2", gt=0),
        min_circularity=_color_numbers(root, "min_circularity", gt=0, le=1),
        aspect_ratio=root.ordered_pair("aspect_ratio", gt=0),
        tracking_tolerance_factor=root.number("tracking_tolerance_factor", gt=0),
        tracking_min_tolerance_px=root.number("tracking_min_tolerance_px", gt=0),
        tracking_diameter_ratio=root.ordered_pair("tracking_diameter_ratio", gt=0),
        below_min_dx_px=root.number("below_min_dx_px", gt=0),
        below_diameter_ratio=root.ordered_pair("below_diameter_ratio", gt=0),
        below_spacing_diameters=root.ordered_pair("below_spacing_diameters", gt=0),
        below_nominal_spacing_diameters=root.number("below_nominal_spacing_diameters", gt=0),
        below_expected_distance_ratio=root.ordered_pair("below_expected_distance_ratio", gt=0),
    )
    root.finish()
    return config


@dataclass(frozen=True)
class Corner:
    """Esquina nomeada da arena, em m no frame da arena (x leste, y norte)."""
    name: str
    x_m: float
    y_m: float


@dataclass(frozen=True)
class StartFinishConfig:
    """Pose de largada e chegada no frame da arena."""
    x_m: float
    y_m: float
    yaw_rad: float


@dataclass(frozen=True)
class NavigationConfig:
    """Rota por esquinas e ganhos do navegador. Distâncias em m, velocidades em m/s, ângulos em rad.

    `street_x_m`/`street_y_m` são os eixos das ruas e `street_x_width_m`/`street_y_width_m`, as larguras (uma por
    eixo). O carro segue a faixa `drive_side` ("right"): o eixo deslocado de `largura / 4`.
    """
    start_finish: StartFinishConfig
    waypoints: tuple[Corner, ...]
    street_x_m: tuple[float, ...]
    street_y_m: tuple[float, ...]
    street_x_width_m: tuple[float, ...]
    street_y_width_m: tuple[float, ...]
    drive_side: str
    prohibition_priority: tuple[Route, ...]
    goal_tolerance_m: float
    corner_turn_radius_m: float
    corner_slowdown_radius_m: float
    loop: bool
    cruise_speed_m_s: float
    corner_speed_m_s: float
    k_crosstrack: float
    kp_yaw: float
    cross_track_lookahead_m: float
    min_segment_length_m: float
    heading_mode_distance_m: float
    corner_heading_error_rad: float


def load_navigation(path: Path = CONFIG_DIR / "navigation.json") -> NavigationConfig:
    root = _open(path)
    start = root.section("start_finish")
    start_finish = StartFinishConfig(start.number("x_m"), start.number("y_m"),
                                     start.number("yaw_rad", ge=-math.pi, le=math.pi))
    start.finish()
    waypoints = []
    for item in root.items("waypoints"):
        waypoints.append(Corner(item.text("name"), item.number("x_m"), item.number("y_m")))
        item.finish()
    priority_names = root.texts("prohibition_priority")
    if sorted(priority_names) != sorted(route.value for route in MANEUVER_ROUTES):
        raise ConfigError(f"{path.name}: chave 'prohibition_priority' deve ordenar straight, right e left, "
                          f"recebeu {list(priority_names)!r}")
    priority = tuple(Route(name) for name in priority_names)
    street_x_m = root.increasing_numbers("street_x_m", 2)
    street_y_m = root.increasing_numbers("street_y_m", 2)
    street_x_width_m = root.positive_numbers("street_x_width_m")
    street_y_width_m = root.positive_numbers("street_y_width_m")
    if len(street_x_width_m) != len(street_x_m) or len(street_y_width_m) != len(street_y_m):
        raise ConfigError(f"{path.name}: 'street_x_width_m' e 'street_y_width_m' devem ter um valor por eixo de "
                          f"'street_x_m' ({len(street_x_m)}) e 'street_y_m' ({len(street_y_m)})")
    drive_side = root.text("drive_side")
    if drive_side != "right":
        raise ConfigError(f"{path.name}: chave 'drive_side' deve ser 'right', recebeu {drive_side!r}")
    config = NavigationConfig(
        start_finish=start_finish,
        waypoints=tuple(waypoints),
        street_x_m=street_x_m,
        street_y_m=street_y_m,
        street_x_width_m=street_x_width_m,
        street_y_width_m=street_y_width_m,
        drive_side=drive_side,
        prohibition_priority=priority,
        goal_tolerance_m=root.number("goal_tolerance_m", gt=0),
        corner_turn_radius_m=root.number("corner_turn_radius_m", gt=0),
        corner_slowdown_radius_m=root.number("corner_slowdown_radius_m", gt=0),
        loop=root.boolean("loop"),
        cruise_speed_m_s=root.number("cruise_speed_m_s", gt=0),
        corner_speed_m_s=root.number("corner_speed_m_s", gt=0),
        k_crosstrack=root.number("k_crosstrack", gt=0),
        kp_yaw=root.number("kp_yaw", gt=0),
        cross_track_lookahead_m=root.number("cross_track_lookahead_m", gt=0),
        min_segment_length_m=root.number("min_segment_length_m", gt=0),
        heading_mode_distance_m=root.number("heading_mode_distance_m", gt=0),
        corner_heading_error_rad=root.number("corner_heading_error_rad", gt=0, le=math.pi),
    )
    root.finish()
    return config


@dataclass(frozen=True)
class MissionConfig:
    """Limiares da máquina de estados da missão. Tempos em s, distâncias e profundidades em m."""
    perception_period_s: float
    camera_stale_timeout_s: float
    sign_window_min_m: float
    sign_window_max_m: float
    sign_min_confidence: float
    sign_confirm_count: int
    sign_vote_window_s: float
    sign_depth_range_m: tuple[float, float]
    sign_wait_timeout_s: float
    min_corners_before_finish: int
    finish_radius_m: float
    perception_join_timeout_s: float


def load_mission(path: Path = CONFIG_DIR / "mission.json") -> MissionConfig:
    root = _open(path)
    window_min_m = root.number("sign_window_min_m", gt=0)
    window_max_m = root.number("sign_window_max_m", gt=0)
    if not window_min_m < window_max_m:
        raise ConfigError(f"{path.name}: chave 'sign_window_min_m' deve ser < 'sign_window_max_m', "
                          f"recebeu {window_min_m} e {window_max_m}")
    config = MissionConfig(
        perception_period_s=root.number("perception_period_s", gt=0),
        camera_stale_timeout_s=root.number("camera_stale_timeout_s", gt=0),
        sign_window_min_m=window_min_m,
        sign_window_max_m=window_max_m,
        sign_min_confidence=root.number("sign_min_confidence", gt=0, le=1),
        sign_confirm_count=root.integer("sign_confirm_count", ge=1),
        sign_vote_window_s=root.number("sign_vote_window_s", gt=0),
        sign_depth_range_m=root.ordered_pair("sign_depth_range_m", gt=0),
        sign_wait_timeout_s=root.number("sign_wait_timeout_s", gt=0),
        min_corners_before_finish=root.integer("min_corners_before_finish", ge=1),
        finish_radius_m=root.number("finish_radius_m", gt=0),
        perception_join_timeout_s=root.number("perception_join_timeout_s", gt=0),
    )
    root.finish()
    if not config.camera_stale_timeout_s > config.perception_period_s:
        raise ConfigError(f"{path.name}: chave 'camera_stale_timeout_s' deve ser > 'perception_period_s', "
                          f"recebeu {config.camera_stale_timeout_s} e {config.perception_period_s}")
    minimum_window_s = (config.sign_confirm_count - 1) * config.perception_period_s
    if config.sign_vote_window_s < minimum_window_s:
        raise ConfigError(f"{path.name}: chave 'sign_vote_window_s' deve ser >= (sign_confirm_count - 1) * "
                          f"perception_period_s = {minimum_window_s}, recebeu {config.sign_vote_window_s}")
    return config


def check_mission_compatibility(mission: MissionConfig, navigation: NavigationConfig,
                                detector_confidence: float | None = None) -> None:
    """Levanta `ConfigError` se os configs da missão, da navegação e do detector se contradizem."""
    arrival_m = max(navigation.corner_turn_radius_m, navigation.goal_tolerance_m)
    if not mission.sign_window_min_m > arrival_m:
        raise ConfigError(f"mission.json: chave 'sign_window_min_m'={mission.sign_window_min_m} deve ser maior que a "
                          f"tolerância de chegada da navegação ({arrival_m} m, navigation.json "
                          f"'corner_turn_radius_m' e 'goal_tolerance_m')")
    if detector_confidence is not None and mission.sign_min_confidence < detector_confidence:
        raise ConfigError(f"mission.json: chave 'sign_min_confidence'={mission.sign_min_confidence} está abaixo do "
                          f"limiar do detector ({detector_confidence}) e seria ignorada")


@dataclass(frozen=True)
class SignDetectorConfig:
    """Detector de placas. `confidence=None` usa o limiar do manifesto dos pesos."""
    backend: str
    manifest: str
    device: str
    confidence: float | None


@dataclass(frozen=True)
class VisionConfig:
    """Visão: ROI normalizada das placas `(x0, y0, x1, y1)` e detector de placas."""
    sign_roi: tuple[float, float, float, float]
    sign_detector: SignDetectorConfig


def load_vision(path: Path = CONFIG_DIR / "vision.json") -> VisionConfig:
    """Carrega `vision.json`; chave desconhecida é um `ConfigError`."""
    root = _open(path)
    x0, y0, x1, y1 = root.numbers("sign_roi", 4, ge=0, le=1)
    if not x0 < x1 or not y0 < y1:
        raise ConfigError(f"{path.name}: chave 'sign_roi' deve ser [x0, y0, x1, y1] com x0 < x1 e y0 < y1")
    detector = root.section("sign_detector")
    device = detector.text("device") if detector.has("device") else "auto"
    confidence = detector.number("confidence", gt=0, le=1) if detector.has("confidence") else None
    sign_detector = SignDetectorConfig(detector.text("backend"), detector.text("manifest"), device, confidence)
    detector.finish()
    root.finish()
    return VisionConfig((x0, y0, x1, y1), sign_detector)
