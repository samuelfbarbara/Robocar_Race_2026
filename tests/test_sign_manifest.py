import hashlib
import json
from pathlib import Path

import pytest
from trekking_perception.signs.detector import LABEL_TO_ROUTE

SIGNS_DIR = Path(__file__).resolve().parents[1] / "src/trekking_config/models/signs"
MANIFEST = json.loads((SIGNS_DIR / "manifest.json").read_text(encoding="utf-8"))


@pytest.mark.parametrize("role", ["detector", "classifier"])
def test_weight_sha256_matches_manifest(role):
    spec = MANIFEST[role]
    digest = hashlib.sha256((SIGNS_DIR / spec["file"]).read_bytes()).hexdigest()
    assert digest == spec["sha256"]


def test_classifier_hash_in_pipeline_matches_classifier_entry():
    assert MANIFEST["pipeline"]["classifier_sha256"] == MANIFEST["classifier"]["sha256"]


def test_manifest_classes_match_navigation_labels():
    assert MANIFEST["classes"] == list(LABEL_TO_ROUTE)
