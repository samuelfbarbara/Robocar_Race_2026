import json
import shutil

import pytest
from trekking_core.settings import (
    CONFIG_DIR,
    BridgeConfig,
    CameraConfig,
    GazeboConfig,
    Ros2Config,
    VehicleConfig,
    load_bridge,
    load_camera,
    load_gazebo,
    load_ros2,
    load_vehicle,
)


@pytest.fixture
def vehicle() -> VehicleConfig:
    """Valores do URDF mais limites de simulação, de `config/vehicle_sim.json`."""
    return load_vehicle(CONFIG_DIR / "vehicle_sim.json")


@pytest.fixture
def bridge() -> BridgeConfig:
    return load_bridge(CONFIG_DIR / "bridge.json")


@pytest.fixture
def camera_config() -> CameraConfig:
    return load_camera(CONFIG_DIR / "camera.json")


@pytest.fixture
def gazebo_config() -> GazeboConfig:
    return load_gazebo(CONFIG_DIR / "gazebo.json")


@pytest.fixture
def ros2_config() -> Ros2Config:
    return load_ros2(CONFIG_DIR / "ros2.json")


@pytest.fixture
def config_dir_with_pending_vehicle(tmp_path):
    """Cópia de `config/` com os três limites do `vehicle.json` em `null` (valor pendente de preenchimento)."""
    config_dir = tmp_path / "config"
    shutil.copytree(CONFIG_DIR, config_dir)
    vehicle_path = config_dir / "vehicle.json"
    vehicle = json.loads(vehicle_path.read_text(encoding="utf-8"))
    for key in ("max_speed_m_s", "max_wheel_rad_s", "encoder_ticks_per_rev"):
        vehicle[key]["value"] = None
        vehicle[key]["todo"] = "preencher"
    vehicle_path.write_text(json.dumps(vehicle), encoding="utf-8")
    return config_dir
