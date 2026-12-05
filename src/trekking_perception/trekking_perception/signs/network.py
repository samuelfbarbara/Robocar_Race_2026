"""Arquitetura e recorte do classificador aprovado. Entrada RGB, 128 x 128.

Os nomes features/head e a ordem das camadas preservam o state_dict treinado.
O índice 6 é fundo; os índices 0 a 5 correspondem às seis placas oficiais.
"""
import cv2
import numpy as np
import torch
from torch import nn


class SignClassifier(nn.Module):
    def __init__(self):
        super().__init__()
        blocks = []
        channels = 3
        for out in [24, 48, 96, 128]:
            blocks.extend([
                nn.Conv2d(channels, out, 3, padding=1, bias=False),
                nn.BatchNorm2d(out), nn.ReLU(inplace=True),
                nn.Conv2d(out, out, 3, padding=1, bias=False),
                nn.BatchNorm2d(out), nn.ReLU(inplace=True), nn.MaxPool2d(2),
            ])
            channels = out
        self.features = nn.Sequential(*blocks, nn.AvgPool2d(2))
        self.head = nn.Sequential(
            nn.Flatten(), nn.Linear(128 * 4 * 4, 192), nn.ReLU(inplace=True),
            nn.Dropout(.1), nn.Linear(192, 7),
        )

    def forward(self, x):
        return self.head(self.features(x))


def crop_face(image, box, multiple=1.4, jitter=(0, 0)):
    """Recorta pixels nativos; a caixa recebida é uma previsão, não um rótulo."""
    h, w = image.shape[:2]
    l, t, r, b = box
    side = min(min(h, w), max(16, int(np.ceil(max(r - l, b - t) * multiple))))
    x = int(np.clip(round((l + r - side) / 2 + jitter[0] * (r - l)), 0, w - side))
    y = int(np.clip(round((t + b - side) / 2 + jitter[1] * (b - t)), 0, h - side))
    return image[y:y + side, x:x + side].copy(), np.array([[l - x, t - y, r - x, b - y]], float)


def tensor_patch(image):
    image = cv2.resize(image, (128, 128), interpolation=cv2.INTER_LINEAR)
    rgb_channels_first = np.ascontiguousarray(image[:, :, ::-1].transpose(2, 0, 1))
    return torch.from_numpy(rgb_channels_first).float() / 255
