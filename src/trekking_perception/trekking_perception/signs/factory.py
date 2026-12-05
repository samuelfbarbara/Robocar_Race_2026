"""Construção explícita do detector aprovado a partir do pacote instalado."""
import json
from pathlib import Path

from trekking_core.settings import VisionConfig

from trekking_perception.signs.detector import SignDetector


def resolve_detector_confidence(config: VisionConfig, project_dir: Path) -> float:
    """Limiar do detector: `sign_detector.confidence`, ou o `confidence` do manifesto dos pesos. Não importa `torch`."""
    confidence = config.sign_detector.confidence
    if confidence is not None:
        return confidence
    manifest_path = Path(project_dir) / config.sign_detector.manifest
    return json.loads(manifest_path.read_text(encoding="utf-8"))["confidence"]


def build_sign_detector(config: VisionConfig, project_dir: Path) -> SignDetector:
    """Monta o detector com o runtime treinado. Levanta `ValueError` se `sign_detector.backend` não for `trained`."""
    from trekking_perception.signs.runtime import TrainedSignRuntime
    detector_config = config.sign_detector
    if detector_config.backend != "trained":
        raise ValueError("Esta ferramenta requer sign_detector.backend=trained")
    runtime = TrainedSignRuntime(Path(project_dir) / detector_config.manifest, device=detector_config.device)
    return SignDetector(runtime, confidence=resolve_detector_confidence(config, project_dir), roi=config.sign_roi)
