# Placas da prova

`placas_prova.png` é a foto das placas da prova (588 x 234 px), fornecida pelo humano em 2026-12-04. Grade de 3 colunas por 2 linhas: seguir em frente, virar à esquerda e virar à direita na linha de cima; proibido virar à esquerda, proibido seguir em frente e proibido virar à direita na linha de baixo.

`<route>.png` (`straight`, `left`, `right`, `no_left`, `no_straight`, `no_right`) são as 6 células da grade, cada uma centralizada num quadrado branco do lado da maior dimensão da célula (196 x 196 px). `robocar.gazebo_harness` as redimensiona para `SIGN_TEXTURE_PX` e as grava como texturas dos modelos `placa_*` de `sim/trekking_gazebo/models/`.

Método dos recortes, para refazê-los a partir da foto:

```python
import cv2
import numpy as np

photo = cv2.imread("placas_prova.png")
height, width = photo.shape[:2]
names = ["straight", "left", "right", "no_left", "no_straight", "no_right"]
for index, name in enumerate(names):
    row, col = divmod(index, 3)
    cell = photo[row * height // 2:(row + 1) * height // 2, col * width // 3:(col + 1) * width // 3]
    side = max(cell.shape[:2])
    square = np.full((side, side, 3), 255, np.uint8)
    top, left = (side - cell.shape[0]) // 2, (side - cell.shape[1]) // 2
    square[top:top + cell.shape[0], left:left + cell.shape[1]] = cell
    cv2.imwrite(f"{name}.png", square)
```
