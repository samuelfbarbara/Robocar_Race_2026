"""CLI da missão: `python -m robocar --mode {mock,esp32,ros2,gazebo}`. Só lê argumentos, instala sinais e imprime o resumo."""
import argparse
import logging
import signal
import sys
import threading
from collections.abc import Sequence
from pathlib import Path

from trekking_core.settings import CONFIG_DIR, ConfigError

from trekking_tools.app import (
    DEFAULT_GAZEBO_SCENARIO,
    DEFAULT_SCENARIO,
    EXIT_CONFIG,
    MODES,
    PROJECT_DIR,
    TIME_MODES,
    MissionApp,
    RunSummary,
    build_esp32_app,
    build_gazebo_app,
    build_mock_app,
    build_ros2_app,
    check_config,
    run_app,
)

LOGGER = logging.getLogger(__name__)

LOG_LEVELS = ("DEBUG", "INFO", "WARNING", "ERROR")
LOG_FORMAT = "%(asctime)s %(levelname)s %(name)s %(message)s"
CONFIRMATION_WORD = "SIM"
REAL_CAR_MODES = ("esp32", "ros2")
HANDLED_SIGNALS = (signal.SIGINT, signal.SIGTERM)
NO_REASON = "-"


def _parse_args(argv: Sequence[str] | None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(prog="python -m robocar", description="Missão do carro: semáforo, placas e esquinas.")
    parser.add_argument("--mode", choices=MODES, default="mock", help="mock: ESP32 simulado; esp32: carro real por I2C; ros2: carro real pelo contrato ROS 2 (/cmd_vel, /odom); gazebo: simulador (exige ROS 2 e Gazebo no ar)")
    parser.add_argument("--check-config", action="store_true", help="valida os JSONs do modo e sai, sem acionar nada")
    parser.add_argument("--time", choices=TIME_MODES, default="real", dest="time_mode",
                        help="real: relógio do sistema; sim: relógio simulado e determinístico (só mock)")
    parser.add_argument("--scenario", type=Path, help="roteiro do mock ou do gazebo (padrão: scenarios/<modo>_default.json)")
    parser.add_argument("--max-duration-s", type=float, help="limite de tempo da missão, em s")
    parser.add_argument("--config-dir", type=Path, default=CONFIG_DIR, help="pasta dos JSONs")
    parser.add_argument("--yes", action="store_true", help="dispensa a confirmação dos modos esp32 e ros2")
    parser.add_argument("--log-level", choices=LOG_LEVELS, default="INFO")
    args = parser.parse_args(argv)
    if args.time_mode == "sim" and args.mode != "mock":
        parser.error("--time sim só vale com --mode mock")
    if args.scenario is not None and args.mode not in ("mock", "gazebo"):
        parser.error("--scenario só vale com --mode mock ou --mode gazebo")
    if args.max_duration_s is not None and not args.max_duration_s > 0:
        parser.error("--max-duration-s deve ser > 0")
    return args


def _confirmed(args: argparse.Namespace) -> bool:
    if args.mode not in REAL_CAR_MODES or args.yes:
        return True
    if not sys.stdin.isatty():
        print(f"O modo {args.mode} move o carro real: sem terminal interativo, passe --yes.", file=sys.stderr)
        return False
    answer = input(f"O modo {args.mode} move o carro real. Digite {CONFIRMATION_WORD} para continuar: ")
    return answer.strip() == CONFIRMATION_WORD


def _build_app(args: argparse.Namespace, stop_event: threading.Event) -> MissionApp:
    if args.mode == "esp32":
        return build_esp32_app(args.config_dir, PROJECT_DIR, stop_event, args.max_duration_s)
    if args.mode == "ros2":
        return build_ros2_app(args.config_dir, PROJECT_DIR, stop_event, args.max_duration_s)
    if args.mode == "gazebo":
        scenario_path = args.scenario or args.config_dir / DEFAULT_GAZEBO_SCENARIO
        return build_gazebo_app(args.config_dir, PROJECT_DIR, scenario_path, stop_event, args.max_duration_s)
    scenario_path = args.scenario or args.config_dir / DEFAULT_SCENARIO
    return build_mock_app(args.config_dir, scenario_path, args.time_mode, stop_event, args.max_duration_s)


def _format_result(summary: RunSummary) -> str:
    reason = NO_REASON if summary.failsafe_reason is None else summary.failsafe_reason.value
    line = (f"RESULT state={summary.state.name} reason={reason} elapsed_s={summary.elapsed_s:.2f} "
            f"corners={summary.corners_passed} exit={summary.exit_code}")
    return line if summary.esp32_mode is None else f"{line} esp32_mode={summary.esp32_mode}"


def _run(args: argparse.Namespace) -> int:
    stop_event = threading.Event()
    received: list[str] = []

    def on_signal(signum: int, frame: object) -> None:
        received.append(signal.Signals(signum).name)
        stop_event.set()

    previous = {sig: signal.signal(sig, on_signal) for sig in HANDLED_SIGNALS}
    try:
        try:
            app = _build_app(args, stop_event)
        except (ConfigError, ValueError) as exc:
            print(f"CONFIG ERROR: {exc}", file=sys.stderr)
            return EXIT_CONFIG
        summary = run_app(app, lambda: received[0] if received else None)
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)
    print(_format_result(summary))
    return summary.exit_code


def main(argv: Sequence[str] | None = None) -> int:
    args = _parse_args(argv)
    logging.basicConfig(level=args.log_level, format=LOG_FORMAT)
    if args.check_config:
        try:
            lines = check_config(args.mode, args.config_dir, PROJECT_DIR)
        except (ConfigError, ValueError) as exc:
            print(f"CONFIG ERROR: {exc}", file=sys.stderr)
            return EXIT_CONFIG
        print("\n".join([*lines, "CONFIG OK"]))
        return 0
    if not _confirmed(args):
        return EXIT_CONFIG
    return _run(args)


if __name__ == "__main__":
    sys.exit(main())
