"""Percepção em threads: captura contínua e inferência sob pedido, sem bloquear o laço de controle."""
import logging
import threading
from collections.abc import Callable
from time import monotonic

from trekking_perception.camera.source import CameraSource, CameraTimeoutError, CameraUnavailableError, Frame
from trekking_perception.perception import FrameProcessor, PerceptionMode, PerceptionSample

LOGGER = logging.getLogger(__name__)


class ThreadedPerception:
    """`Perception` com captura e inferência em threads próprias (`daemon`); `step` nunca bloqueia.

    A thread de captura lê a câmera sem parar e guarda só o quadro mais recente. A de inferência processa
    um pedido por vez, sempre sobre esse quadro, e guarda um único resultado. Enquanto o resultado não
    chega, `step` devolve um batimento (`light`, `sign` e `sign_depth_m` vazios) a cada quadro novo, o que
    prova que a câmera está viva mesmo com inferência lenta. Um resultado só é devolvido depois que a câmera
    entrega um quadro mais novo que o dele: o resultado de um quadro antigo não prova que a câmera está viva.
    A falha fatal de qualquer thread é relançada em todo `step` seguinte.

    Cada pedido e cada resultado levam a geração em que nasceram. `invalidate()`, a troca de modo e o
    `close()` encerram a geração, e um resultado de geração anterior nunca é devolvido.
    """

    def __init__(self, camera: CameraSource, processor: FrameProcessor, clock: Callable[[], float],
                 join_timeout_s: float, thread_name: str = "robocar-perception"):
        if not join_timeout_s > 0:
            raise ValueError(f"join_timeout_s deve ser > 0, recebeu {join_timeout_s}")
        self._camera = camera
        self._processor = processor
        self._clock = clock
        self._join_timeout_s = join_timeout_s
        self._cond = threading.Condition()
        self._capture_thread = threading.Thread(target=self._capture_loop, name=f"{thread_name}-capture",
                                                daemon=True)
        self._inference_thread = threading.Thread(target=self._inference_loop, name=f"{thread_name}-inference",
                                                  daemon=True)
        self._started = False
        self._stopping = False
        self._close_result: bool | None = None
        self._error: Exception | None = None
        self._latest_frame: Frame | None = None
        self._capture_count = 0
        self._processed_capture = 0
        self._generation = 0
        self._active_mode: PerceptionMode | None = None
        self._request: tuple[int, PerceptionMode] | None = None
        self._busy = False
        self._result: tuple[int, PerceptionMode, PerceptionSample, int] | None = None
        self._last_result_stamp_s = float("-inf")
        self._last_heartbeat_count = 0

    @property
    def alive(self) -> bool:
        return self._capture_thread.is_alive() or self._inference_thread.is_alive()

    @property
    def camera_ready(self) -> bool:
        """Há um quadro recebido e a captura continua disponível."""
        with self._cond:
            return self._latest_frame is not None and self._error is None and not self._stopping

    def start(self) -> None:
        """Inicia as duas threads. Levanta `RuntimeError` se já foi chamado."""
        with self._cond:
            if self._started:
                raise RuntimeError("ThreadedPerception.start() já foi chamado")
            self._started = True
        self._capture_thread.start()
        self._inference_thread.start()

    def step(self, mode: PerceptionMode, now_s: float) -> PerceptionSample | None:
        """Devolve o resultado pronto, ou um batimento, ou `None`; pede a próxima inferência se há folga.

        Levanta `ValueError` em `OFF`, `CameraUnavailableError` antes de `start` ou depois de `close`, e a
        exceção fatal das threads, a mesma em toda chamada.
        """
        if mode is PerceptionMode.OFF:
            raise ValueError("ThreadedPerception.step não aceita o modo OFF")
        with self._cond:
            if not self._started or self._stopping:
                raise CameraUnavailableError("percepção encerrada")
            if self._error is not None:
                raise self._error
            if mode is not self._active_mode:
                self._invalidate_locked()
                self._active_mode = mode
            sample = self._take_result(mode) or self._take_heartbeat()
            if self._request is None and not self._busy and self._result is None:
                self._request = (self._generation, mode)
                self._cond.notify_all()
            return sample

    def invalidate(self) -> None:
        """Nova geração: descarta o pedido e o resultado pendentes e faz o resultado em curso ser ignorado."""
        with self._cond:
            self._invalidate_locked()

    def wait_idle(self, timeout_s: float) -> bool:
        """Espera a inferência ociosa e a captura em dia com `clock()`; `False` se estourar `timeout_s`.

        Só para o tempo simulado, em que o relógio é avançado pelo chamador. Também devolve `True`
        quando uma thread falhou ou terminou, para o erro aparecer no próximo `step`.
        """
        with self._cond:
            return self._cond.wait_for(self._is_idle_or_failed, timeout_s)

    def close(self) -> bool:
        """Para as threads em até `join_timeout_s` e fecha a câmera. Idempotente.

        Devolve `False`, com um aviso no log e sem fechar a câmera, se alguma thread não terminou:
        fechar o driver enquanto uma thread o usa é pior do que deixá-la vazar.
        """
        with self._cond:
            if self._close_result is not None:
                return self._close_result
            self._stopping = True
            self._cond.notify_all()
        # Prazo em tempo real do sistema: o `clock` injetado pode ser o simulado e não avançar.
        deadline_s = monotonic() + self._join_timeout_s
        for thread in (self._capture_thread, self._inference_thread):
            if thread.ident is not None:
                thread.join(max(0.0, deadline_s - monotonic()))
        stuck = [thread.name for thread in (self._capture_thread, self._inference_thread) if thread.is_alive()]
        if stuck:
            LOGGER.warning("Threads de percepção não terminaram em %.1f s: %s; câmera não fechada",
                           self._join_timeout_s, ", ".join(stuck))
        else:
            self._close_camera()
        self._close_result = not stuck
        return self._close_result

    def _close_camera(self) -> None:
        try:
            self._camera.close()
        except Exception:
            LOGGER.exception("Falha ao fechar a câmera")

    def _invalidate_locked(self) -> None:
        self._generation += 1
        self._request = None
        self._result = None
        self._active_mode = None

    def _take_result(self, mode: PerceptionMode) -> PerceptionSample | None:
        if self._result is None:
            return None
        generation, result_mode, sample, result_capture = self._result
        if result_capture >= self._capture_count:
            return None
        self._result = None
        if generation != self._generation or result_mode is not mode or not sample.stamp_s > self._last_result_stamp_s:
            return None
        self._last_result_stamp_s = sample.stamp_s
        self._last_heartbeat_count = self._capture_count
        return sample

    def _take_heartbeat(self) -> PerceptionSample | None:
        if self._latest_frame is None or self._capture_count <= self._last_heartbeat_count:
            return None
        self._last_heartbeat_count = self._capture_count
        return PerceptionSample(self._latest_frame.stamp_s, None, None, None)

    def _is_idle_or_failed(self) -> bool:
        if self._error is not None or self._stopping or not self.alive:
            return True
        caught_up = self._latest_frame is not None and self._latest_frame.stamp_s >= self._clock()
        return self._request is None and not self._busy and caught_up

    def _capture_loop(self) -> None:
        while True:
            with self._cond:
                if self._stopping or self._error is not None:
                    return
            try:
                frame = self._camera.read()
            except CameraTimeoutError:
                continue
            except Exception as exc:
                LOGGER.exception("Captura de percepção falhou")
                self._fail(exc)
                return
            with self._cond:
                self._latest_frame = frame
                self._capture_count += 1
                self._cond.notify_all()

    def _inference_loop(self) -> None:
        while True:
            with self._cond:
                self._cond.wait_for(self._has_work_or_must_stop)
                if self._stopping or self._error is not None:
                    return
                generation, mode = self._request
                self._request = None
                frame, capture_count = self._latest_frame, self._capture_count
                self._busy = True
            try:
                sample = self._processor.process(frame, mode)
            except Exception as exc:
                LOGGER.exception("Inferência de percepção falhou")
                self._fail(exc)
                return
            with self._cond:
                self._busy = False
                self._processed_capture = capture_count
                if generation == self._generation:
                    self._result = (generation, mode, sample, capture_count)
                self._cond.notify_all()

    def _has_work_or_must_stop(self) -> bool:
        if self._stopping or self._error is not None:
            return True
        return self._request is not None and self._capture_count > self._processed_capture

    def _fail(self, error: Exception) -> None:
        with self._cond:
            self._busy = False
            if not self._stopping and self._error is None:
                self._error = error
            self._cond.notify_all()
