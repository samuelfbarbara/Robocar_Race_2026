"""Cliente dos tópicos de percepção para a máquina de estados."""
import math
from uuid import uuid4

from trekking_core.route import Route
from trekking_perception.camera.source import CameraUnavailableError
from trekking_perception.perception import PerceptionMode, PerceptionSample
from trekking_perception.signs.detector import SignObservation
from trekking_perception.traffic_light import StartLightState, StartPhase
from trekking_transport.node_runtime import NS_PER_S, stamp_ns

from trekking_interfaces.msg import PerceptionRequest

MODES = {
    PerceptionMode.OFF: PerceptionRequest.OFF,
    PerceptionMode.TRAFFIC_LIGHT: PerceptionRequest.TRAFFIC_LIGHT,
    PerceptionMode.SIGNS: PerceptionRequest.SIGNS,
}


class RemotePerception:
    def __init__(self, publisher, clock, heartbeat_age_s, observation_age_s):
        self._publish = publisher
        self._clock = clock
        self._heartbeat_age_s = heartbeat_age_s
        self._observation_age_s = observation_age_s
        self._token = uuid4().hex
        self._mode = PerceptionRequest.OFF
        self._sample = None
        self._heartbeat = None
        self._error = ""
        self._last_observation_ns = 0
        self._last_heartbeat_ns = 0

    def accept(self, msg):
        if msg.token != self._token or msg.mode != self._mode:
            return
        if msg.error:
            self._error = msg.error
            return
        ns = stamp_ns(msg.header.stamp)
        stamp_s = ns / NS_PER_S
        is_observation = msg.has_light or msg.has_sign
        max_age_s = self._observation_age_s if is_observation else self._heartbeat_age_s
        if not 0 <= self._clock() - stamp_s <= max_age_s:
            return
        if is_observation:
            if ns <= self._last_observation_ns:
                return
            light = None
            sign = None
            depth = None
            if msg.has_light and self._mode == PerceptionRequest.TRAFFIC_LIGHT:
                phase = StartPhase.START_AUTHORIZED if msg.start_authorized else StartPhase.WAITING_GREEN
                light = StartLightState(phase, msg.start_authorized, None, 0)
            elif msg.has_sign and self._mode == PerceptionRequest.SIGNS and 0 <= msg.confidence <= 1:
                try:
                    route = Route(msg.route) if msg.route else None
                except ValueError:
                    return
                sign = SignObservation(route, msg.confidence, msg.reason)
                if msg.has_depth and math.isfinite(msg.depth_m) and msg.depth_m > 0:
                    depth = msg.depth_m
            else:
                return
            self._sample = PerceptionSample(stamp_s, light, sign, depth)
            self._last_observation_ns = ns
        elif ns > self._last_heartbeat_ns:
            self._heartbeat = PerceptionSample(stamp_s, None, None, None)
        self._last_heartbeat_ns = max(self._last_heartbeat_ns, ns)

    def step(self, mode, now_s):
        if self._error:
            raise CameraUnavailableError(self._error)
        self._mode = MODES[mode]
        self._publish(PerceptionRequest(token=self._token, mode=self._mode))
        sample = self._sample
        heartbeat = self._heartbeat
        self._sample = self._heartbeat = None
        for candidate, max_age_s in ((sample, self._observation_age_s), (heartbeat, self._heartbeat_age_s)):
            if candidate is not None and 0 <= self._clock() - candidate.stamp_s <= max_age_s:
                return candidate
        return None

    def invalidate(self):
        self._token = uuid4().hex
        self._mode = PerceptionRequest.OFF
        self._sample = self._heartbeat = None
        self._error = ""
        self._publish(PerceptionRequest(token=self._token, mode=self._mode))
