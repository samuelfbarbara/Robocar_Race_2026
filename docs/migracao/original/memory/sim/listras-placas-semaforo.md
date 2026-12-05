# Listras, placas e semáforo no mundo: regerar, não editar

**Escopo:** `robocar/src/robocar/gazebo_harness.py`, `robocar/sim/trekking_gazebo/worlds/trekking.sdf`, `robocar/sim/trekking_gazebo/worlds/trekking_mission.sdf`, `robocar/sim/trekking_gazebo/models/placa_*/model.sdf`, `robocar/config/scenarios/gazebo_default.json`, `robocar/config/traffic_light.json`.

- **Ordem de regeneração:** `python -m robocar.gazebo_harness generate-stripes`, depois `generate-world`. `generate-models` é separado. Depois, `gz sdf -k` nos dois mundos.
- **`generate-stripes` escreve a seção marcada do `trekking.sdf`** (`<!-- listras: gerado por ... -->`). O `generate-world` copia o `trekking.sdf` para o `trekking_mission.sdf`, então a missão herda as listras. Editar qualquer um dos três à mão se perde na próxima geração.
- **Listras só visuais, no eixo.** Traços de 0,15 × 0,03 m a cada 0,30 m, em cada trecho entre cruzamentos, sem o disco de 0,8 m da rotatória. O modelo `listras_eixo` é estático e sem colisão.
- **Posição por placa.** `sign_ahead_m` e `sign_lateral_m` são o padrão do cenário. `ahead_m` e `lateral_m` de uma placa, quando presentes, os substituem. `ahead_m` é medido ao longo do rumo a partir do ponto da esquina, e `lateral_m` é medido do eixo para a direita.
- **Verso opaco.** Cada placa tem o visual `verso`. Sem ele, o detector lê a placa por trás, e a leitura de profundidade curta vence a votação pela regra da mais próxima (D37).
- **Perna curta.** Uma placa logo depois do cruzamento pode não coletar os 3 votos. Ela tem de ficar onde a janela de 0,8 a 2,5 m tenha tempo de votar. Por isso a placa 3 está 1,2 m além do cruzamento, e não a 0,58 m.
- **Semáforo.** `TRAFFIC_LIGHT_XY_M` = (2,0; 4,65), ao norte da rua norte. `traffic_light.json` não mudou, porque a ROI continua a mesma.
