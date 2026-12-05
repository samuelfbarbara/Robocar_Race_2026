import logging

import pytest

from trekking_mission import MissionRunner, MissionState

PERIOD_S = 0.02


class FakeClock:
    def __init__(self):
        self.now_s = 100.0
        self.sleeps = []

    def __call__(self):
        return self.now_s

    def sleep(self, delay_s):
        self.sleeps.append(delay_s)
        self.now_s += delay_s


class FakeManager:
    """Fica terminal no tick `terminal_at` e gasta `work_s[i]` de relógio no tick `i`."""

    def __init__(self, clock, terminal_at, work_s):
        self._clock = clock
        self._terminal_at = terminal_at
        self._work_s = work_s
        self.starts = []
        self.ticks = []
        self.aborts = []
        self.state = None

    def start(self, now_s):
        self.starts.append(now_s)
        self.state = MissionState.WAIT_TRAFFIC_LIGHT

    def abort(self, now_s, detail):
        self.aborts.append((now_s, detail))
        self.state = MissionState.FAILSAFE

    def tick(self, now_s):
        self.ticks.append(now_s)
        self._clock.now_s += self._work_s(len(self.ticks) - 1)
        if len(self.ticks) == self._terminal_at:
            self.state = MissionState.FINISHED


def runner_for(terminal_at, work_s):
    clock = FakeClock()
    manager = FakeManager(clock, terminal_at, work_s)
    return MissionRunner(manager, PERIOD_S, clock, clock.sleep), manager, clock


def test_sleeps_the_period_minus_the_work_and_returns_the_terminal_state():
    runner, manager, clock = runner_for(5, lambda index: 0.005)
    assert runner.run() is MissionState.FINISHED
    assert len(manager.ticks) == 5
    assert clock.sleeps == pytest.approx([PERIOD_S - 0.005] * 5)
    assert runner.overruns == 0


def test_start_is_called_once_with_the_clock_reading_and_ticks_follow_the_period():
    runner, manager, _ = runner_for(4, lambda index: 0.0)
    runner.run()
    assert manager.starts == [100.0]
    assert manager.ticks == pytest.approx([100.0 + index * PERIOD_S for index in range(4)])


def test_a_slow_tick_counts_one_overrun_and_resynchronizes():
    runner, manager, clock = runner_for(5, lambda index: 0.05 if index == 1 else 0.0)
    runner.run()
    assert runner.overruns == 1
    assert clock.sleeps == pytest.approx([PERIOD_S, PERIOD_S, PERIOD_S, PERIOD_S])
    assert manager.ticks[2] - manager.ticks[1] == pytest.approx(0.05)


def test_a_slightly_late_tick_counts_an_overrun_and_catches_up_without_resynchronizing():
    runner, manager, clock = runner_for(4, lambda index: 0.03 if index == 0 else 0.0)
    runner.run()
    assert runner.overruns == 1
    assert clock.sleeps[0] == pytest.approx(PERIOD_S - 0.01)
    assert manager.ticks[2] - manager.ticks[0] == pytest.approx(2 * PERIOD_S)


def test_the_first_overrun_logs_a_warning_with_the_delay(caplog):
    runner, *_ = runner_for(3, lambda index: 0.03)
    with caplog.at_level(logging.INFO, logger="trekking_mission"):
        runner.run()
    warnings = [record for record in caplog.records if record.levelno == logging.WARNING]
    assert len(warnings) == 1 and "ms" in warnings[0].getMessage()
    assert "ciclos atrasados" in caplog.records[-1].getMessage()


def test_tick_exceptions_propagate():
    clock = FakeClock()
    manager = FakeManager(clock, 3, lambda index: 0.0)

    def failing_tick(now_s):
        raise ZeroDivisionError("bug")

    manager.tick = failing_tick
    with pytest.raises(ZeroDivisionError):
        MissionRunner(manager, PERIOD_S, clock, clock.sleep).run()


def test_a_non_positive_period_is_rejected():
    clock = FakeClock()
    with pytest.raises(ValueError, match="period_s"):
        MissionRunner(FakeManager(clock, 1, lambda index: 0.0), 0.0, clock, clock.sleep)


def test_should_stop_returning_text_aborts_the_mission_after_that_tick():
    runner, manager, clock = runner_for(100, lambda index: 0.0)
    stops = iter([None, None, "SIGINT"])
    assert runner.run(lambda: next(stops)) is MissionState.FAILSAFE
    assert len(manager.ticks) == 3
    assert manager.aborts == [(clock.now_s, "SIGINT")]


def test_should_stop_is_ignored_once_the_mission_is_terminal():
    runner, manager, _ = runner_for(1, lambda index: 0.0)
    assert runner.run(lambda: "late") is MissionState.FINISHED
    assert manager.aborts == []


def test_a_should_stop_that_stays_quiet_changes_nothing():
    runner, manager, _ = runner_for(3, lambda index: 0.0)
    assert runner.run(lambda: None) is MissionState.FINISHED
    assert manager.aborts == [] and len(manager.ticks) == 3
