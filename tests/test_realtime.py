import json
import os
import signal
import threading

import pytest
from trekking_core.protocol import StatusFlags
from trekking_core.settings import CONFIG_DIR, load_mission
from trekking_tools.__main__ import main
from trekking_tools.app import EXIT_ABORTED, build_mock_app, run_app

from trekking_mission import EventKind, FailsafeReason, MissionState, PerceptionMode

DEFAULT_SCENARIO = CONFIG_DIR / "scenarios" / "mock_default.json"
NEVER_GREEN_S = 1000.0
RUN_S = 2.5
MAX_COMMAND_GAP_S = 0.1
STALL_AT_S = 1.0
SIGINT_AFTER_S = 1.0
PERCEPTION_THREAD_PREFIX = "robocar-perception"


def build_app(tmp_path, **scenario_changes):
    data = json.loads(DEFAULT_SCENARIO.read_text(encoding="utf-8"))
    data.update(scenario_changes)
    path = tmp_path / "scenario.json"
    path.write_text(json.dumps(data), encoding="utf-8")
    return build_mock_app(CONFIG_DIR, path, "real", threading.Event())


def instrument(app, monkeypatch):
    """Registra o instante de cada pacote escrito, as flags de cada status e as amostras de percepção."""
    spy = type("Spy", (), {"write_times_s": [], "flags": [], "samples": []})()
    write, read_status, step = app.device.write, app.backend.read_status, app.perception.step

    def timed_write(address, data):
        spy.write_times_s.append(app.clock())
        write(address, data)

    def spying_read_status():
        status = read_status()
        spy.flags.append(status.flags)
        return status

    def spying_step(mode, now_s):
        sample = step(mode, now_s)
        if sample is not None:
            spy.samples.append(sample)
        return sample

    monkeypatch.setattr(app.device, "write", timed_write)
    monkeypatch.setattr(app.backend, "read_status", spying_read_status)
    monkeypatch.setattr(app.perception, "step", spying_step)
    return spy


def failsafe_event(app):
    return next(event for event in app.manager.events if event.kind is EventKind.FAILSAFE)


@pytest.mark.parametrize("latency_s, minimum_results", [(0.3, 4), (0.45, 4)])
def test_a_slow_inference_never_raises_a_false_camera_stale_alarm(tmp_path, monkeypatch, latency_s, minimum_results):
    app = build_app(tmp_path, green_at_s=NEVER_GREEN_S, inference_latency_s=latency_s, max_duration_s=RUN_S)
    spy = instrument(app, monkeypatch)
    summary = run_app(app, lambda: None)
    assert summary.state is MissionState.FAILSAFE and summary.failsafe_reason is FailsafeReason.ABORTED
    assert sum(sample.light is not None for sample in spy.samples) >= minimum_results


def test_a_camera_that_really_stops_trips_camera_stale_within_the_timeout_even_with_slow_inference(
        tmp_path, monkeypatch):
    stale_timeout_s = load_mission(CONFIG_DIR / "mission.json").camera_stale_timeout_s
    frame_timeout_s = 0.25
    app = build_app(tmp_path, green_at_s=NEVER_GREEN_S, inference_latency_s=0.3, camera_stall_at_s=STALL_AT_S,
                    max_duration_s=10.0)
    summary = run_app(app, lambda: None)
    tripped_at_s = failsafe_event(app).t_s
    assert summary.failsafe_reason is FailsafeReason.CAMERA_STALE
    assert STALL_AT_S + stale_timeout_s - 0.05 <= tripped_at_s <= STALL_AT_S + stale_timeout_s + 0.2 + frame_timeout_s


@pytest.mark.parametrize("latency_s", [0.12, 0.3])
def test_the_control_loop_keeps_its_cadence_and_the_watchdog_quiet_under_slow_inference(
        tmp_path, monkeypatch, latency_s):
    app = build_app(tmp_path, green_at_s=0.3, inference_latency_s=latency_s, max_duration_s=RUN_S)
    spy = instrument(app, monkeypatch)
    summary = run_app(app, lambda: None)
    gaps_s = [later - earlier for earlier, later in zip(spy.write_times_s, spy.write_times_s[1:], strict=False)]
    reasons = [dict(event.fields).get("reason") for event in app.manager.events]
    assert max(gaps_s) < MAX_COMMAND_GAP_S
    assert "green_confirmed" in reasons
    assert all(StatusFlags.WATCHDOG_TRIPPED not in flags for flags in spy.flags)
    assert summary.failsafe_reason is FailsafeReason.ABORTED and summary.exit_code == EXIT_ABORTED


def test_the_perception_mode_follows_the_mission_while_inference_is_slow(tmp_path, monkeypatch):
    app = build_app(tmp_path, green_at_s=0.3, inference_latency_s=0.3, max_duration_s=RUN_S)
    spy = instrument(app, monkeypatch)
    run_app(app, lambda: None)
    assert any(sample.light is not None for sample in spy.samples)
    assert PerceptionMode.OFF not in {event.state for event in app.manager.events}


def test_a_real_sigint_stops_the_car_with_exit_3_and_restores_the_previous_handler(tmp_path, capsys):
    handler_before = signal.getsignal(signal.SIGINT)
    sender = threading.Timer(SIGINT_AFTER_S, os.kill, (os.getpid(), signal.SIGINT))
    sender.start()
    try:
        exit_code = main(["--mode", "mock", "--max-duration-s", "10", "--config-dir", str(CONFIG_DIR)])
    finally:
        sender.cancel()
    output = capsys.readouterr().out
    assert exit_code == 3
    assert "reason=aborted" in output and "esp32_mode=STOP_ESTOP" in output
    assert signal.getsignal(signal.SIGINT) is handler_before
    assert not [thread for thread in threading.enumerate() if thread.name.startswith(PERCEPTION_THREAD_PREFIX)]
