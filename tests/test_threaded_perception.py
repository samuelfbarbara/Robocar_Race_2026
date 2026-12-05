import itertools
import logging
import threading
from time import monotonic

import numpy as np
import pytest
from trekking_perception.camera.source import CameraTimeoutError, CameraUnavailableError, Frame
from trekking_perception.perception import PerceptionMode, PerceptionSample
from trekking_perception.signs.detector import Route, SignObservation
from trekking_perception.threaded_perception import ThreadedPerception
from trekking_perception.traffic_light import StartLightState, StartPhase

TIGHT_WAIT_S = 2.0
FRAME_READ_TIMEOUT_S = 0.05
FRAME_STEP_S = 0.1
SIGN_BOX_PX = (0.0, 0.0, 10.0, 10.0)
NAME_COUNTER = itertools.count()
THREAD_NAME_PATTERN = "{}-"


def stamp_of(frame_number):
    return frame_number * FRAME_STEP_S


class GatedCamera:
    """Entrega um quadro por permissão (`release`); sem permissão, `read` estoura o prazo como a câmera real."""

    def __init__(self):
        self.cond = threading.Condition()
        self.permits = 0
        self.reads = 0
        self.timeouts = 0
        self.close_calls = 0
        self.error = None

    def release(self, count=1):
        with self.cond:
            self.permits += count
            self.cond.notify_all()

    def fail_with(self, error):
        with self.cond:
            self.error = error
            self.cond.notify_all()

    def wait_timeouts(self, count):
        with self.cond:
            assert self.cond.wait_for(lambda: self.timeouts >= count, TIGHT_WAIT_S)

    def read(self):
        with self.cond:
            self.cond.wait_for(lambda: self.permits > 0 or self.error is not None, FRAME_READ_TIMEOUT_S)
            if self.error is not None:
                raise self.error
            if self.permits == 0:
                self.timeouts += 1
                self.cond.notify_all()
                raise CameraTimeoutError("sem quadro")
            self.permits -= 1
            self.reads += 1
            return Frame(np.zeros((4, 4, 3), dtype=np.uint8), None, stamp_of(self.reads))

    def close(self):
        self.close_calls += 1


class FakeProcessor:
    def __init__(self, gate=None, error=None):
        self.cond = threading.Condition()
        self.calls = []
        self.running = 0
        self.max_running = 0
        self.gate = gate
        self.error = error

    def wait_calls(self, count):
        with self.cond:
            assert self.cond.wait_for(lambda: len(self.calls) >= count, TIGHT_WAIT_S)

    def process(self, frame, mode):
        with self.cond:
            self.calls.append((frame.stamp_s, mode))
            self.running += 1
            self.max_running = max(self.max_running, self.running)
            self.cond.notify_all()
        try:
            if self.gate is not None:
                self.gate.wait(TIGHT_WAIT_S * 2)
            if self.error is not None:
                raise self.error
        finally:
            with self.cond:
                self.running -= 1
        if mode is PerceptionMode.TRAFFIC_LIGHT:
            return PerceptionSample(frame.stamp_s, StartLightState(StartPhase.WAITING_RED, False, None, 0), None, None)
        return PerceptionSample(frame.stamp_s, None, SignObservation(Route.LEFT, 0.9, "accepted", (), SIGN_BOX_PX), 1.5)


@pytest.fixture
def gate():
    event = threading.Event()
    yield event
    event.set()


@pytest.fixture
def build(request):
    created = []

    def factory(processor=None, camera=None, join_timeout_s=1.0, clock=lambda: 0.0):
        camera = camera or GatedCamera()
        processor = processor or FakeProcessor()
        name = f"tp{next(NAME_COUNTER)}"
        perception = ThreadedPerception(camera, processor, clock, join_timeout_s, thread_name=name)
        created.append((perception, name))
        perception.start()
        return perception, camera, processor

    yield factory
    for perception, name in created:
        perception.close()
        for thread in threading.enumerate():
            if thread.name.startswith(THREAD_NAME_PATTERN.format(name)):
                thread.join(TIGHT_WAIT_S)


def poll(perception, mode, accept, camera=None):
    """Chama `step` sem dormir até uma amostra aceita; devolve todas as amostras vistas.

    Com `camera`, libera um quadro por chamada: um resultado só sai quando existe um quadro mais novo.
    """
    deadline_s = monotonic() + TIGHT_WAIT_S
    seen = []
    while monotonic() < deadline_s:
        if camera is not None:
            camera.release(1)
        sample = perception.step(mode, 0.0)
        if sample is not None:
            seen.append(sample)
            if accept(sample):
                return seen
    pytest.fail(f"nenhuma amostra aceita em {TIGHT_WAIT_S} s; vistas: {seen}")


def is_light_result(sample):
    return sample.light is not None


def is_sign_result(sample):
    return sample.sign is not None


def is_heartbeat(sample):
    return sample.light is None and sample.sign is None and sample.sign_depth_m is None


def test_first_step_without_a_frame_returns_none_and_the_next_ones_return_heartbeats_until_the_result(build, gate):
    perception, camera, processor = build(FakeProcessor(gate=gate))
    assert perception.step(PerceptionMode.TRAFFIC_LIGHT, 0.0) is None
    assert processor.calls == []
    camera.release(1)
    heartbeats = poll(perception, PerceptionMode.TRAFFIC_LIGHT, lambda sample: True)
    assert is_heartbeat(heartbeats[0]) and heartbeats[0].stamp_s == stamp_of(1)
    processor.wait_calls(1)
    gate.set()
    seen = poll(perception, PerceptionMode.TRAFFIC_LIGHT, is_light_result, camera)
    assert seen[-1].stamp_s == stamp_of(1)


def test_at_most_one_request_is_in_flight_and_nothing_queues_behind_it(build, gate):
    perception, camera, processor = build(FakeProcessor(gate=gate), clock=lambda: stamp_of(5))
    camera.release(5)
    assert perception.wait_idle(TIGHT_WAIT_S)
    perception.step(PerceptionMode.TRAFFIC_LIGHT, 0.0)
    processor.wait_calls(1)
    for _ in range(200):
        perception.step(PerceptionMode.TRAFFIC_LIGHT, 0.0)
    assert len(processor.calls) == 1 and processor.max_running == 1
    gate.set()
    poll(perception, PerceptionMode.TRAFFIC_LIGHT, is_light_result, camera)
    for _ in range(50):
        camera.release(1)
        perception.step(PerceptionMode.TRAFFIC_LIGHT, 0.0)
    assert processor.max_running == 1


def test_the_processor_gets_the_latest_captured_frame_not_the_oldest(build):
    perception, camera, processor = build(clock=lambda: stamp_of(3))
    camera.release(3)
    assert perception.wait_idle(TIGHT_WAIT_S)
    perception.step(PerceptionMode.TRAFFIC_LIGHT, 0.0)
    processor.wait_calls(1)
    assert processor.calls == [(stamp_of(3), PerceptionMode.TRAFFIC_LIGHT)]


def test_a_result_is_withheld_until_the_camera_delivers_a_newer_frame(build):
    perception, camera, processor = build(clock=lambda: stamp_of(1))
    camera.release(1)
    perception.step(PerceptionMode.TRAFFIC_LIGHT, 0.0)
    processor.wait_calls(1)
    assert perception.wait_idle(TIGHT_WAIT_S)
    seen = [perception.step(PerceptionMode.TRAFFIC_LIGHT, 0.0) for _ in range(100)]
    assert all(sample is None or is_heartbeat(sample) for sample in seen)
    assert len(processor.calls) == 1
    camera.release(1)
    delivered = poll(perception, PerceptionMode.TRAFFIC_LIGHT, is_light_result)
    assert delivered[-1].stamp_s == stamp_of(1)


def test_a_result_computed_before_invalidate_is_never_returned(build, gate):
    perception, camera, processor = build(FakeProcessor(gate=gate))
    camera.release(1)
    perception.step(PerceptionMode.SIGNS, 0.0)
    processor.wait_calls(1)
    perception.invalidate()
    gate.set()
    assert perception.wait_idle(TIGHT_WAIT_S)
    seen = poll(perception, PerceptionMode.SIGNS, is_sign_result, camera)
    assert all(is_heartbeat(sample) for sample in seen[:-1])
    assert seen[-1].stamp_s > stamp_of(1)


def test_a_mode_change_without_explicit_invalidate_drops_the_other_modes_result(build, gate):
    perception, camera, processor = build(FakeProcessor(gate=gate))
    camera.release(1)
    perception.step(PerceptionMode.TRAFFIC_LIGHT, 0.0)
    processor.wait_calls(1)
    perception.step(PerceptionMode.SIGNS, 0.0)
    gate.set()
    assert perception.wait_idle(TIGHT_WAIT_S)
    seen = poll(perception, PerceptionMode.SIGNS, is_sign_result, camera)
    assert all(sample.light is None for sample in seen)
    assert seen[-1].stamp_s > stamp_of(1)
    assert [mode for _, mode in processor.calls] == [PerceptionMode.TRAFFIC_LIGHT, PerceptionMode.SIGNS]


def test_off_is_rejected(build):
    perception, _, _ = build()
    with pytest.raises(ValueError, match="OFF"):
        perception.step(PerceptionMode.OFF, 0.0)


def test_a_processor_failure_is_raised_by_every_following_step_as_the_same_exception(build):
    boom = RuntimeError("boom")
    perception, camera, _ = build(FakeProcessor(error=boom))
    camera.release(1)
    perception.step(PerceptionMode.TRAFFIC_LIGHT, 0.0)
    assert perception.wait_idle(TIGHT_WAIT_S)
    raised = []
    for _ in range(3):
        with pytest.raises(RuntimeError) as caught:
            perception.step(PerceptionMode.TRAFFIC_LIGHT, 0.0)
        raised.append(caught.value)
    assert all(error is boom for error in raised)


def test_a_fatal_camera_error_is_raised_by_the_next_step(build):
    perception, camera, _ = build()
    camera.fail_with(CameraUnavailableError("desconectada"))
    assert perception.wait_idle(TIGHT_WAIT_S)
    with pytest.raises(CameraUnavailableError, match="desconectada"):
        perception.step(PerceptionMode.TRAFFIC_LIGHT, 0.0)


def test_camera_timeouts_do_not_kill_the_capture_thread(build):
    perception, camera, _ = build()
    camera.wait_timeouts(2)
    camera.release(1)
    seen = poll(perception, PerceptionMode.TRAFFIC_LIGHT, lambda sample: True)
    assert seen[0].stamp_s == stamp_of(1)
    assert perception.alive


def test_heartbeats_keep_coming_while_the_processor_is_stuck(build, gate):
    perception, camera, processor = build(FakeProcessor(gate=gate))
    camera.release(1)
    perception.step(PerceptionMode.TRAFFIC_LIGHT, 0.0)
    processor.wait_calls(1)
    stamps = []
    for frame_number in (2, 3, 4):
        camera.release(1)
        stamps.append(poll(perception, PerceptionMode.TRAFFIC_LIGHT,
                           lambda sample, number=frame_number: sample.stamp_s == stamp_of(number))[-1])
    assert all(is_heartbeat(sample) for sample in stamps)
    assert [sample.stamp_s for sample in stamps] == sorted(sample.stamp_s for sample in stamps)


def test_both_threads_are_daemons(build):
    perception, _, _ = build()
    ours = [thread for thread in threading.enumerate()
            if thread.name.startswith("tp") and thread.name.endswith(("-capture", "-inference"))]
    assert len(ours) == 2 and all(thread.daemon for thread in ours)
    assert perception.alive


def test_close_is_idempotent_closes_the_camera_once_and_ends_the_perception(build):
    perception, camera, _ = build()
    assert perception.close() is True
    assert perception.close() is True
    assert camera.close_calls == 1
    assert not perception.alive
    with pytest.raises(CameraUnavailableError, match="encerrada"):
        perception.step(PerceptionMode.TRAFFIC_LIGHT, 0.0)


def test_close_returns_within_the_join_timeout_when_the_camera_read_is_blocked_by_timeouts(build):
    perception, camera, _ = build(join_timeout_s=1.0)
    camera.wait_timeouts(1)
    started_s = monotonic()
    assert perception.close() is True
    assert monotonic() - started_s < 1.0


def test_a_stuck_processor_does_not_hold_close_and_the_camera_stays_open(build, gate, caplog):
    perception, camera, processor = build(FakeProcessor(gate=gate), join_timeout_s=0.3)
    camera.release(1)
    perception.step(PerceptionMode.TRAFFIC_LIGHT, 0.0)
    processor.wait_calls(1)
    started_s = monotonic()
    with caplog.at_level(logging.WARNING):
        assert perception.close() is False
    assert monotonic() - started_s < 0.3 + 0.5
    assert camera.close_calls == 0
    assert any(record.levelno == logging.WARNING and "inference" in record.getMessage() for record in caplog.records)
    assert perception.close() is False


def test_start_twice_is_an_error_and_step_before_start_is_unavailable():
    camera, processor = GatedCamera(), FakeProcessor()
    perception = ThreadedPerception(camera, processor, lambda: 0.0, 1.0, thread_name="tp-start")
    with pytest.raises(CameraUnavailableError, match="encerrada"):
        perception.step(PerceptionMode.TRAFFIC_LIGHT, 0.0)
    perception.start()
    try:
        with pytest.raises(RuntimeError, match="start"):
            perception.start()
    finally:
        perception.close()


def test_a_non_positive_join_timeout_is_rejected():
    with pytest.raises(ValueError, match="join_timeout_s"):
        ThreadedPerception(GatedCamera(), FakeProcessor(), lambda: 0.0, 0.0)
