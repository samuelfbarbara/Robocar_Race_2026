"""Confirmação de placa por votos: puro, sem I/O nem relógio próprio."""
from collections import Counter, deque

from trekking_perception.signs.detector import Route, SignObservation


class SignVote:
    """Confirma uma `Route` quando `confirm_count` leituras válidas dela caem em `window_s`.

    Uma leitura vota se tem rota, `score >= min_confidence` e profundidade ausente ou dentro de
    `depth_range_m`; as demais são descartadas sem contar contra. Os instantes são os dos quadros.
    """

    def __init__(self, min_confidence: float, confirm_count: int, window_s: float,
                 depth_range_m: tuple[float, float]):
        self._min_confidence = min_confidence
        self._confirm_count = confirm_count
        self._window_s = window_s
        self._depth_range_m = depth_range_m
        self._entries: deque[tuple[float, Route, float]] = deque()
        self._confirmed: Route | None = None
        self._best_score = 0.0

    def reset(self) -> None:
        self._entries.clear()
        self._confirmed = None
        self._best_score = 0.0

    @property
    def votes(self) -> tuple[tuple[float, Route], ...]:
        """Votos na janela, como `(stamp_s, route)`."""
        return tuple((stamp_s, route) for stamp_s, route, _ in self._entries)

    @property
    def best_score(self) -> float:
        """Maior score entre os votos da rota confirmada; 0 enquanto nada foi confirmado."""
        return self._best_score

    def add(self, observation: SignObservation, depth_m: float | None, stamp_s: float) -> Route | None:
        """Registra uma leitura e devolve a rota confirmada, ou `None`. Confirma uma vez até `reset()`."""
        while self._entries and self._entries[0][0] < stamp_s - self._window_s:
            self._entries.popleft()
        if self._confirmed is not None or not self._votes_for(observation, depth_m):
            return None
        self._entries.append((stamp_s, observation.route, observation.score))
        counts = Counter(route for _, route, _ in self._entries)
        route, count = counts.most_common(1)[0]
        others = [other for other_route, other in counts.items() if other_route is not route]
        if count < self._confirm_count or any(other >= count for other in others):
            return None
        self._confirmed = route
        self._best_score = max(score for _, entry_route, score in self._entries if entry_route is route)
        return route

    def _votes_for(self, observation: SignObservation, depth_m: float | None) -> bool:
        if observation.route is None or observation.score < self._min_confidence:
            return False
        low_m, high_m = self._depth_range_m
        return depth_m is None or low_m <= depth_m <= high_m
