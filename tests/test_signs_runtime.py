import json
from pathlib import Path

import numpy as np
from trekking_perception.signs.detector import Route, SignDetector, SignObservation
from trekking_perception.signs.runtime import TrainedSignRuntime

MANIFEST = Path(__file__).resolve().parents[1] / "src/trekking_config/models/signs/manifest.json"
BLACK_FRAME_BGR = np.zeros((480, 640, 3), dtype=np.uint8)


def test_black_frame_yields_no_detection_on_cpu():
    runtime = TrainedSignRuntime(MANIFEST, device="cpu")
    observation = SignDetector(runtime).detect(BLACK_FRAME_BGR)
    assert observation.reason == "no_detection"
    assert observation.route is None


def test_observation_diagnostics_serialize_the_route_as_json_text():
    record = SignObservation(Route.NO_LEFT, 0.9, "accepted").diagnostics()
    assert json.loads(json.dumps(record, allow_nan=False))["route"] == "no_left"
