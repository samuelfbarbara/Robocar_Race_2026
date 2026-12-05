"""Validação compartilhada da imagem antes de OpenCV ou da rede neural."""
import numpy as np


def require_bgr(image):
    if (not isinstance(image, np.ndarray) or image.ndim != 3 or image.shape[2] != 3
            or image.shape[0] == 0 or image.shape[1] == 0 or image.dtype != np.uint8):
        raise ValueError("Imagem deve ser BGR uint8, com altura e largura positivas")
