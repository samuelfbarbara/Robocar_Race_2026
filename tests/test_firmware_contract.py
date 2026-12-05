"""Verifica o contrato binário entre o codec Python e o firmware C++ sem uma placa."""
import shutil
import subprocess
from pathlib import Path

import pytest

from trekking_core.protocol import (
    CommandPacket,
    DriveMode,
    StatusFlags,
    StatusPacket,
    decode_status,
    encode_command,
)
from trekking_hardware.ackermann import translate


def test_ros_command_and_firmware_status_are_wire_compatible(tmp_path, vehicle):
    compiler = shutil.which("g++")
    if compiler is None:
        pytest.skip("g++ indisponível para validar o codec C++ no host")
    firmware = Path(__file__).resolve().parents[1] / "firmware/esp32"
    binary = tmp_path / "firmware_contract"
    subprocess.run([compiler, "-std=c++17", "-Wall", "-Wextra", "-Werror", "-I", str(firmware / "include"),
                    str(firmware / "tests/test_contract.cpp"), "-o", str(binary)], check=True, timeout=30)
    reference = translate(0.10, 0.30, vehicle)
    command = encode_command(CommandPacket(
        DriveMode.WHEEL_SPEEDS_AND_STEER, reference.left_rad_s, reference.right_rad_s, reference.steer_rad))
    completed = subprocess.run([str(binary)], input=command, capture_output=True, check=True, timeout=5)
    assert decode_status(completed.stdout) == StatusPacket(
        255, StatusFlags.MOTOR_ENABLED | StatusFlags.CRC_ERROR_LAST_RX | StatusFlags.THREE_AXIS_COMMAND,
        -123456, 2147483647)
