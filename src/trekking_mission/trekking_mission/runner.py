"""Laço de controle da missão: agenda um `tick` por período com relógio e `sleep` injetados."""
import logging
from collections.abc import Callable

from trekking_mission.manager import TERMINAL_STATES, MissionManager, MissionState

LOGGER = logging.getLogger(__name__)

MS_PER_S = 1000


class MissionRunner:
    """Chama `manager.tick` a cada `period_s`. `overruns` conta os ciclos que terminaram depois do prazo."""

    def __init__(self, manager: MissionManager, period_s: float, clock: Callable[[], float],
                 sleep: Callable[[float], None]):
        if not period_s > 0:
            raise ValueError(f"period_s deve ser > 0, recebeu {period_s}")
        self._manager = manager
        self._period_s = period_s
        self._clock = clock
        self._sleep = sleep
        self.overruns = 0

    def run(self, should_stop: Callable[[], str | None] | None = None) -> MissionState:
        """Faz `start(clock())` e roda os ciclos até um estado terminal, que devolve. As exceções do `tick` sobem.

        Depois de cada ciclo não terminal, `should_stop()` devolvendo um texto aborta a missão
        (`manager.abort`) com esse texto como detalhe.
        """
        deadline_s = self._clock()
        self._manager.start(deadline_s)
        while self._manager.state not in TERMINAL_STATES:
            self._manager.tick(self._clock())
            reason = should_stop() if should_stop is not None else None
            if reason is not None and self._manager.state not in TERMINAL_STATES:
                self._manager.abort(self._clock(), reason)
                break
            deadline_s += self._period_s
            delay_s = deadline_s - self._clock()
            if delay_s > 0:
                self._sleep(delay_s)
                continue
            self._register_overrun(-delay_s)
            if -delay_s > self._period_s:
                deadline_s = self._clock()
        LOGGER.info("Missão encerrada em %s com %d ciclos atrasados", self._manager.state.name, self.overruns)
        return self._manager.state

    def _register_overrun(self, late_s: float) -> None:
        if self.overruns == 0:
            LOGGER.warning("Primeiro ciclo atrasado: %.1f ms além do período", late_s * MS_PER_S)
        self.overruns += 1
