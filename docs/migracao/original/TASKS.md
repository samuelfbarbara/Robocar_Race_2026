# TASKS.md: Cycle 8, andar sempre na faixa da direita

| | |
|---|---|
| Status | CLOSED |
| Milestone | M8: a missão completa a volta D35 com o detector real andando na faixa da direita, sem invadir a faixa contrária fora dos cruzamentos |
| Planned | 2026-12-04 |
| Revision | 1 (pedido do humano no chat em 2026-12-04: "o robô tem que andar sempre na faixa da direita ... faça as mudanças necessárias para ele se controlar dentro desse limite"; desenhar as listras no Gazebo) |
| Coder | Claude Code subagent, Claude Sonnet 5.5 |
| Aide | Claude Code subagent, Claude Haiku 5.5 |

> Layout: o kit Polaris está na RAIZ do repositório. Todo caminho de código abaixo é relativo a `robocar/`, salvo indicação. O Cycle 7 está no commit `39a64e4`.

## 1. Brief

Hoje o carro segue o **eixo** de cada rua (`street_x_m`, `street_y_m`) e passa pelo centro dos cruzamentos. A regra da prova é andar sempre na **faixa da direita**. Este ciclo:

1. **Faixas (D40).** Cada rua tem duas faixas separadas pelo eixo. O alvo do guiamento passa a ser o **centro da faixa da direita** do rumo atual: deslocado `largura_da_rua / 4` para a direita do eixo. Nas esquinas, o ponto de virada é o encontro da faixa da direita de chegada com a faixa da direita de saída. A escolha de saída (D33), as placas e os pontos de passagem não mudam.
2. **Listras no Gazebo.** Linha tracejada branca no eixo de todas as ruas, como na imagem da arena enviada pelo humano, fora dos cruzamentos e da rotatória. Só visual.
3. **Placas e semáforo fora da pista.** Hoje as placas ficam 0,30 m à direita do eixo, dentro da faixa da direita, e o semáforo da largada fica em y = 4,40, dentro da rua norte. Com o carro na faixa, os dois ficam no caminho. Eles vão para fora do asfalto, na calçada ou na borda do quarteirão à direita.
4. **Verdade de campo da faixa.** Um critério novo no `gazebo_truth`: fora dos cruzamentos, nenhum ponto do contorno do carro passa para o outro lado do eixo da rua.

Os limites de verdade de campo atuais continuam: até 0,30 m de erro por esquina, chegada a no máximo 0,40 m, folga ao meio-fio acima de 0,02 m.

### Geometria da arena (medida pelo planejador em `trekking.sdf`, colisões `col_*`)

| Rua | Eixo | Limites | Largura | Centro da faixa da direita |
|---|---|---|---|---|
| Norte / Sul (externas) | y = ±4,0 | entre o quarteirão (\|y\| = 3,5) e a borda (\|y\| = 4,5) | 1,0 m | eixo ± 0,25 m |
| Oeste / Leste (externas) | x = ±6,0 | entre a borda (\|x\| = 6,5) e o quarteirão (\|x\| = 5,5) | 1,0 m | eixo ± 0,25 m |
| Verticais internas | x = ±1,0 | entre o quarteirão (\|x\| = 1,5) e a ilha central (\|x\| = 0,5) | 1,0 m | eixo ± 0,25 m |
| Horizontais internas | y = ±1,1 | entre o quarteirão (\|y\| = 1,5) e a ilha ou rotatória (\|y\| = 0,7) | 0,8 m | eixo ± 0,20 m |

- Carro: meia largura de 0,1004 m (`CHASSIS_HALF_WIDTH_M`).
- Folga lateral do carro centrado na faixa: 0,15 m por lado nas ruas de 1,0 m e 0,10 m nas de 0,8 m.
- O erro de odometria medido no Cycle 7 foi de até 0,075 m.

## 2. Acceptance criteria

- **C1. Navegação em faixa, testes sem ROS (`tests/test_navigation.py`).**
  - C1.a: em cada perna, o guiamento converge para a reta da faixa da direita (deslocamento `largura/4` à direita do rumo).
  - C1.b: o ponto de virada de cada manobra é o encontro das faixas da direita de chegada e de saída. Vale para direita, esquerda e reto, nas ruas de 1,0 e de 0,8 m.
  - C1.c: o 1º alvo a partir da largada na faixa, a chegada e `goal_tolerance_m` continuam coerentes.
  - C1.d: a rota D35 inteira, alimentada placa a placa (sem física), visita as 10 esquinas na ordem da tabela do Cycle 7, com todos os alvos na faixa da direita.
- **C2. `mock` (`--time sim`):** `FINISHED corners=10 exit=0`.
- **C3. Verdade de campo da faixa (`gazebo_truth`).**
  - Novo critério `lane`: fora das zonas de cruzamento, o contorno do carro (`footprint`) nunca cruza o eixo da rua em que o carro está.
  - Zona de cruzamento: o retângulo de interseção das duas ruas, ampliado em 0,25 m para cada lado. A rotatória central inteira conta como cruzamento.
  - Relatório: `lane_violations`, com tempo, pose, rua e distância ao eixo, e `min_lane_margin_m`.
  - Testes sem ROS com traços sintéticos: dentro da faixa passa, uma invasão de 1 cm reprova, cruzar o eixo dentro do cruzamento é permitido.
  - O critério entra no código de saída como os outros.
- **C4. Gazebo, placas roteirizadas.** `tools/run_gazebo_mission.sh --signs scripted`, 3 execuções: `FINISHED corners=10 exit=0` e a verdade de campo OK (faixa, esquinas, chegada, folga). A ordem das esquinas é a da tabela D35.
- **C5. Gazebo, detector real.** `--signs detector`, 3 execuções: as mesmas exigências, mais as 10 placas confirmadas iguais à D35. Depois, 1 execução com `--gui` (abre uma janela na tela do humano; tudo bem).
- **C6. Sem regressão.**
  - Suíte inteira verde em menos de 75 s e `ruff` limpo.
  - `--check-config` dos 4 modos dá `CONFIG OK`.
  - O semáforo continua reconhecido (largada no verde) com a nova posição.

## 3. Context

- `src/robocar/navigation.py`: `CircuitNavigator`, `_guide` (cross-track com `k_crosstrack`, `cross_track_lookahead_m`), `_resolve_exit`, `start`, `target`. O guiamento já segue um segmento; a faixa muda a reta que ele segue e os pontos de virada.
- `config/navigation.json`: `start_finish` (3,5; 4,0; π), `street_x_m`, `street_y_m`, `waypoints` (`passagem_leste_sul` (6; −1,1) e `largada_chegada` (3,5; 4,0)).
- `src/robocar/gazebo_harness.py`: `sign_pose`, `sign_ahead_m` e `sign_lateral_m` do cenário, `TRAFFIC_LIGHT_XY_M` = (2,0; 4,40), `generate_world` e `ScriptedSignDetector`.
- `src/robocar/gazebo_truth.py`: `load_arena`, `footprint`, os critérios atuais e o código de saída 5.
- `sim/trekking_gazebo/launch/spawn_robot.launch.py`: pose de nascimento do carro (`-x 3.4258775`, `-y`, yaw).
- `sim/trekking_gazebo/worlds/trekking.sdf`: o mundo base. As listras entram aqui como visuais do modelo `minicidade_asfalto`, sem colisão e logo acima do asfalto.
- `config/traffic_light.json`: a ROI do semáforo na imagem, se mover o semáforo exigir.
- Imagem da arena enviada pelo humano: eixo tracejado nas ruas; as ruas de 100 cm e de 80 cm batem com a tabela da seção 1.

## 4. Scope

**Modify:**

- `config/navigation.json`:
  - novas chaves `street_x_width_m` = [1,0; 1,0; 1,0; 1,0], `street_y_width_m` = [1,0; 0,8; 0,8; 1,0] e `drive_side` = `"right"`;
  - `start_finish` e o ponto de passagem `largada_chegada` vão para a faixa da direita da rua norte rumo oeste: (3,5; 4,25);
  - `passagem_leste_sul` continua sendo o cruzamento (6; −1,1).
  - Nada mais muda: ganhos, velocidades e tolerâncias ficam.
- `src/robocar/settings.py` (`NavigationConfig`, validação: larguras > 0, mesmo tamanho das listas de ruas, `drive_side` só `"right"`) e `src/robocar/navigation.py` (D40). A largada fica no centro da faixa; o carro nasce ali.
- `sim/trekking_gazebo/launch/spawn_robot.launch.py`: o `-y` de nascimento passa à faixa (o `base_link` em y = 4,25; o x fica).
- `src/robocar/gazebo_harness.py`:
  - placas fora do asfalto, à direita do rumo de chegada: na calçada ou na borda do quarteirão, a pelo menos 0,05 m da borda da rua;
  - semáforo fora da rua norte, do lado norte (y > 4,5) ou num ponto visível da câmera na largada;
  - nenhuma placa ou semáforo pode ficar sobre uma rua, a rotatória ou a pista de outra perna da rota;
  - registre as poses finais e o porquê.
- `config/scenarios/gazebo_default.json`: `sign_ahead_m` e `sign_lateral_m`, ou o novo esquema de posição.
- `sim/trekking_gazebo/worlds/trekking.sdf`: listras (eixo tracejado branco, por exemplo traços de 0,15 m × 0,03 m a cada 0,30 m, z logo acima do asfalto) em todas as ruas, fora dos cruzamentos e da rotatória.
- `sim/trekking_gazebo/worlds/trekking_mission.sdf` e `models/**`: **regerados** pelo gerador, nunca à mão; `gz sdf -k` nos dois.
- `src/robocar/gazebo_truth.py` (C3) e `tests/test_gazebo_truth.py`.
- Testes: `test_navigation.py`, `test_settings.py`, `test_gazebo_harness.py`, `test_gazebo_integration.py`, `test_offline.py`, `test_app.py`, `test_cli.py`, `test_layout.py`, `test_mission*.py`. Só o que a faixa muda.
- `config/traffic_light.json`: só a ROI, e só se a nova posição do semáforo exigir (registre antes e depois).
- `README.md`, `docs/checklist-pista.md` (montar as placas fora da pista; medir as larguras das ruas reais) e `docs/contrato-ros2.md` (uma linha, se algo do contrato mudar; não deve mudar).

**Excluded:** firmware; pesos; `signs/**`; `vision.json`; `mission.json`; `vehicle*.json`; ganhos, velocidades e tolerâncias do `navigation.json`; a física; o URDF; `bridge/**`; `camera/**`; `PROJECT.md`, `LATER.md`, `LOGS.md`, `SYSTEM.md`, `MEMORY.md` e `memory/` (planejador e aide).

## 5. Design

### 5.1 Faixa da direita (D40)

- `right(h)` = vetor unitário à direita do rumo cardinal `h` (rumo leste → (0; −1); oeste → (0; +1); norte → (+1; 0); sul → (−1; 0)).
- Offset da rua `s` = `largura(s) / 4`.
- **Perna** do cruzamento A ao B com rumo `h`: a reta seguida é o eixo deslocado `offset · right(h)`.
- **Ponto de virada** no cruzamento C, chegando com `h_in` e saindo com `h_out` = `C + offset_in · right(h_in) + offset_out · right(h_out)`, onde `offset_in` é o da rua de chegada e `offset_out` o da de saída. No reto (`h_out = h_in`), é `C + offset · right(h)`.
- O guiamento existente (cross-track até o segmento entre pontos de virada, `corner_turn_radius_m`, `corner_slowdown_radius_m`) passa a usar esses pontos e retas. Não mude ganhos nem velocidades. Se a virada à direita, a mais fechada, não couber no raio mínimo do carro sem invadir a faixa ou o meio-fio, pare e relate com números (raio pedido contra o mínimo, 0,257 m).
- **Chegada:** o ponto `largada_chegada` já está na faixa, e o alvo final usa `goal_tolerance_m`.
- **Pontos de passagem em cruzamento** (`passagem_leste_sul`): alcançados ao passar a esquina, como hoje. A distância da janela de placa (`sign_window_*`) é medida até o ponto de virada.
- **Custo da rota (D33):** continua pelos eixos. A faixa não muda a escolha de saída.
- Log INFO da escolha: inclua o ponto de virada.

### 5.2 Listras

- Eixo tracejado branco nas 8 pernas das ruas externas e internas, interrompido dentro dos cruzamentos (o retângulo de interseção) e da rotatória (disco de raio 0,7 m mais 0,1 m).
- Gerar por um laço no gerador. Se o `trekking.sdf` for estático, escreva as listras numa seção marcada `<!-- listras: gerado por ... -->` e registre como foram feitas.
- Confira que as listras não disparam o detector de placas nem o de semáforo. As 10 placas e o verde ainda têm de ser confirmados em C5.

### 5.3 Placas e semáforo fora da pista

- Cada placa:
  - à direita do rumo de chegada da sua esquina;
  - fora de qualquer rua: na calçada ou em cima da borda do quarteirão, da ilha, ou além da borda da arena quando a esquina é externa;
  - entre 0,3 m antes e 0,6 m depois do ponto de virada, ao longo do rumo;
  - virada para o carro que chega.
- Confira com quadros da câmera (como em `/tmp/claude-1000/s/983965051533/scratchpad/rtest/run.sh`, que grava um quadro por `set_pose`) que cada placa entra na ROI do detector (`vision.json` `sign_roi`, metade direita) durante a janela de 0,8 a 2,5 m.
- A profundidade da placa precisa ficar entre 0,6 e 3,0 m quando a janela abre, por causa do D39.
- Semáforo: fora da rua; visível na largada; registre a imagem da câmera na largada e o resultado do detector (vermelho, amarelo e verde).

## 6. Steps

- [x] **S1. Faixa na navegação** — `settings.py`, `navigation.py`, `navigation.json`, `tests/test_navigation.py`, `tests/test_settings.py`. Do: 5.1. Test: C1 e a suíte.
- [x] **S2. Mock** — C2 e os testes de missão.
- [x] **S3. Verdade de campo da faixa** — `gazebo_truth.py` e testes (C3). Rode o critério novo nos traços do Cycle 7 em `.colcon/log/` e registre quanto o carro invadia a faixa contrária (esperado: invadia, porque andava no eixo).
- [x] **S4. Mundo** — listras (5.2), placas e semáforo (5.3), nascimento na faixa, regerar e `gz sdf -k`. Quadros de conferência.
- [x] **S5. Gazebo** — C4 (3×), C5 (3× headless + 1 `--gui`). Antes de cada execução: o Gazebo livre (nunca encerre um `gz sim` alheio). Depois: `pgrep -a "gz|ros2|parameter_bridge|encoder_odom"` vazio. Se a largada cair em `link_lost` ou `camera_stale` antes do verde, por causa da máquina, rode `fastdds shm clean` e repita; registre quantas vezes.
- [x] **S6. Docs e verificação** — README, checklist, seção 7.

## 7. Verification

```bash
cd robocar && PYTHONDONTWRITEBYTECODE=1 .venv/bin/python -m pytest -q -p no:cacheprovider     # verde, < 75 s
cd robocar && .venv/bin/python -m ruff check src tests tools --no-cache                        # 0 problemas
cd robocar && PYTHONPATH=src .venv/bin/python -m robocar --mode mock --time sim                # FINISHED corners=10 exit=0
for m in mock esp32 gazebo ros2; do bash -c "source /opt/ros/jazzy/setup.bash && cd robocar && PYTHONPATH=src:\$PYTHONPATH .venv/bin/python -m robocar --mode $m --check-config"; done   # CONFIG OK x4
bash robocar/tools/run_gazebo_mission.sh --signs scripted                                       # x3, ground_truth OK com lane
bash robocar/tools/run_gazebo_mission.sh --signs detector                                       # x3, 10 placas = D35, ground_truth OK
bash robocar/tools/run_gazebo_mission.sh --signs detector --gui                                 # x1
git diff --quiet -- robocar/config/mission.json robocar/config/vision.json robocar/config/vehicle.json robocar/config/vehicle_sim.json robocar/src/robocar/signs robocar/src/robocar/bridge robocar/src/robocar/camera robocar/sim/robot_description && echo intactos
pgrep -a "gz|ros2|parameter_bridge|encoder_odom" || echo "nenhum processo"
```

## 8. Stop conditions

- **Hardware real:** qualquer acesso a `/dev/i2c*`, `/dev/tty*` ou câmera real; `--mode esp32`/`ros2` sem `--check-config`.
- **Arquivos protegidos:** precisar editar algo de "Excluded" em 4.
- **Verdade de campo:** uma execução reprova (faixa, esquina, chegada ou folga). Registre os números, a pose, a rua e o instante, e pare. Não mexa em ganhos, velocidades, tolerâncias, `mission.json` nem na física.
- **Geometria:** a virada à direita na faixa não cabe no raio mínimo, ou uma placa não pode ficar fora da pista e visível ao mesmo tempo. Pare e relate.
- **Processos:** um processo `gz`, ROS ou `encoder_odom` sobra depois do roteiro.
- Não execute `git commit`, `git push`, `git add` nem `git stash`.

## 9. Report

<Escrito pelo coder. Só fatos. Subseção vazia vira `None`.>

### 9.1 Implemented

- **Navegação (D40).** `settings.py`: chaves `street_x_width_m`, `street_y_width_m` (uma por eixo, > 0) e `drive_side` (só `"right"`) em `NavigationConfig`. `navigation.py`: `aim_point` e `turn_point`. Ponto de virada = `C + off_chegada · right(h_in) + off_saída · right(h_out)`, `off = largura/4` da rua do rumo respectivo; no reto, `C + off · right(h)`. Sem placa aplicada o alvo é o ponto reto. O guiamento (Stanley, raio de virada, janela de placa, `distance_to_target_m`) usa o ponto de virada; segmento = ponto de virada anterior até o atual. A chegada vira a faixa da direita do rumo de saída (3,5; 4,25 rumo oeste; 3,5; 3,75 se chegasse a leste). Custo e escolha de saída continuam pelos eixos (a chegada vale no eixo e nas duas faixas). Log INFO da escolha traz o ponto de virada. `navigation.json`: larguras [1,0; 1,0; 1,0; 1,0] e [1,0; 0,8; 0,8; 1,0], `drive_side` right, `start_finish` e `largada_chegada` em (3,5; 4,25). `spawn_robot.launch.py`: `-y 4.25`.
- **Verdade de campo (C3).** `gazebo_truth.py`: `StreetGrid`, `lane_margin`, `LaneViolation`; zona de cruzamento = interseção das duas ruas + 0,25 m, mais a rotatória (disco 0,7 + 0,25); amostra com o carro atravessado na rua (|cos| < 0,5) ou fora de rua não conta; violação = `margem < 0` (contorno passa do eixo, lado da direita pelo rumo). Relatório `lane_violations` (tempo, pose, rua, distância) e `min_lane_margin_m`; entra no código de saída 5.
- **Mundo.** `gazebo_harness.py`: `stripe_centers`, `stripes_sdf`, `apply_stripes` e o comando `generate-stripes`: modelo `listras_eixo` (192 traços 0,15 × 0,03 m, período 0,30 m, z = 0,0025, sem colisão) numa seção marcada do `trekking.sdf` (`<!-- listras: gerado por ... -->`), por laço sobre as ruas de `navigation.json`, fora dos cruzamentos e da rotatória (disco 0,8). `generate-world` copia o `trekking.sdf`, então o `trekking_mission.sdf` as traz. Os dois e os 6 `models/placa_*/model.sdf` foram regerados (`generate-stripes`, `generate-world`, `generate-models`); `gz sdf -k` Valid nos dois mundos.
- **Placas.** `GazeboSign` ganhou `ahead_m`/`lateral_m` opcionais por placa; padrão `sign_ahead_m` 0,25 e `sign_lateral_m` 0,65 (do eixo). Poses finais (x; y; yaw rad): 1 (0,75; 4,65; 0), 2 (0,30; 1,65; 1,5708), 3 (−2,20; 1,75; 0), 4 (−6,58; 1,75; 0), 5 (−6,65; −1,35; 1,5708), 6 (−0,42; −1,75; 3,1416), 7 (1,58; −1,75; 3,1416), 8 (6,58; −1,75; 3,1416), 9 (6,65; 1,35; −1,5708), 10 (6,65; 4,25; −1,5708). Todas fora do asfalto, painel a ≥ 0,05 m da borda da rua, sobre quarteirão/canteiro ou além da borda da arena. Overrides: placa 2 (ahead −0,55, lateral 0,70; ilha antes do cruzamento, o único lado livre), placas 3, 4, 6, 7, 8 (ahead 0,58, e 1,2 na 3), onde o lado direito no cruzamento é rua. Placa com verso opaco (visual `verso`), porque lida por trás a textura espelhada dava `right` 0,84 no quadro do corredor da esquina 3.
- **Semáforo.** `TRAFFIC_LIGHT_XY_M` = (2,0; 4,65), ao norte da rua norte (borda em 4,5). `traffic_light.json` não mudou.
- **Docs.** README (D40, listras, `generate-stripes`, critério de faixa) e `docs/checklist-pista.md` (placas fora da pista, medir larguras).
- **Testes.** `test_navigation.py` (C1.a a C1.d, 4 skips de saída fora da grade), `test_settings.py`, `test_closed_loop.py`, `test_gazebo_truth.py` (C3 sintético: dentro passa, 1 cm reprova, cruzamento e rotatória permitidos), `test_gazebo_harness.py` (placas fora do asfalto, semáforo, listras, verso, ROI e profundidade da janela a partir da faixa).

### 9.2 Verification results

- Suíte: 706 passed, 10 skipped em 70,3 s (46 s com a máquina livre antes da última execução). `ruff check src tests tools --no-cache`: All checks passed. `--check-config` mock, esp32, gazebo, ros2: CONFIG OK x4. `--mode mock --time sim`: `FINISHED corners=10 exit=0` (89,7 s sim). Arquivos protegidos intactos. `pgrep` final: nenhum processo.
- **S3 (traços do Cycle 7, critério novo, 4 execuções completas em `.colcon/log/`):** 100% das amostras verificadas violam (6374/6374, 5907/5907, 6447/6447, 6250/6250). Margem mínima −0,141 a −0,142 m, mediana −0,100 m (o carro andava no eixo, meia largura 0,1004 m).
- Quadros da câmera (headless, set_pose, a 2,5; 2,0; 1,5; 1,0; 0,8 m do cruzamento, na faixa), detector real: todas as placas lidas com score 0,89 a 0,98 entre 2,0 e 0,8 m (a 2,5 m: 0,77 a 0,94; placas 4 e 8 com 0,77 e 6 com 0,81 a 2,5 m); a placa 2 (antes do cruzamento) sai da ROI a 1,0 m. Semáforo: sequência vermelho 8 quadros, amarelo 3, verde 5 em quadros da câmera: `start_authorized=True`. Listras visíveis, nenhuma detecção de placa vinda delas; o painel do semáforo dá um falso `right` 0,48 (< 0,8) a 2,5 m da placa 1, sem efeito nos votos.

**C4 (`--signs scripted`, mundo final), 3 execuções:**

| Run | RESULT | lane_violations | min_lane_margin_m | max erro de esquina (m) | dist. final (m) | folga mín. (m) | placas vs D35 |
|---|---|---|---|---|---|---|---|
| 1 | FINISHED corners=10 exit=0 | 0 | 0,054 | 0,103 | 0,223 | 0,021 | iguais |
| 2 | FINISHED corners=10 exit=0 | 0 | 0,054 | 0,107 | 0,229 | 0,023 | iguais |
| 3 | FINISHED corners=10 exit=0 | 0 | 0,054 | 0,107 | 0,230 | 0,022 | iguais |

**C5 (`--signs detector`, mundo final):**

| Run | RESULT | lane_violations | min_lane_margin_m | max erro de esquina (m) | dist. final (m) | folga mín. (m) | placas vs D35 |
|---|---|---|---|---|---|---|---|
| 1 | FINISHED corners=10 exit=0 | 0 | 0,057 | 0,096 | 0,232 | 0,032 | 10/10 iguais |
| 2 | FINISHED corners=10 exit=0 | 0 | 0,056 | 0,099 | 0,236 | 0,031 | 10/10 iguais |
| 3 | FINISHED corners=10 exit=0 | 0 | 0,057 | 0,101 | 0,235 | 0,032 | 10/10 iguais |
| GUI | FINISHED corners=10 exit=0 | 0 | 0,052 | 0,106 | 0,233 | 0,021 | 10/10 iguais |

Execuções finais, todas com `ground_truth OK` e `leftover_processes: none`; zero repetições por `link_lost`/`camera_stale` nas 7 execuções finais. A folga mínima de 0,021 a 0,023 m dos runs scripted e do GUI é a margem da curva à direita (limite 0,02).

### 9.3 Deviations from the plan

- Listras geradas pelo gerador na seção marcada do `trekking.sdf` (item "Modify" previa o arquivo base); `trekking_mission.sdf` herda.
- Placas fora da janela "0,3 m antes a 0,6 m depois do ponto de virada": placa 2 a 0,55 m antes do cruzamento (única posição livre à direita), placa 3 a 1,2 m depois (ver 9.4); as demais 0,25 a 0,58 m depois do cruzamento.
- Esquema de posição das placas: `ahead_m`/`lateral_m` por placa, além dos padrões globais.
- Adicionado o verso opaco nas placas (não previsto).
- Verificação com quadros usou um script próprio no scratchpad (`rtest/` do planejador não existia).

### 9.4 Problems encountered and fixed

- Leitura da placa 2 por trás pelo carro rumo à esquina 3 (`right` 0,84, profundidade 1,0 m, venceria os votos como a mais próxima): corrigido com o verso opaco.
- `--signs detector`, 1ª rodada: execução detector 2 com `link_lost` antes do verde (1 repetição após `fastdds shm clean`), depois execução detector 2 e uma com `--log-level DEBUG` falharam com `sign_timeout` na esquina 3 (2 de 3 execuções, 1 aprovada por margem de ~0,2 m). Causa (logs DEBUG): a perna 2 → 3 tem 2,0 m e o carro só alinha à faixa depois da curva à direita (virada em y = 1,577); com a placa 3 a 0,58 m do cruzamento só 2 votos entraram na janela. Corrigido movendo a placa 3 para ahead 1,2 m (x = −2,20), e todas as execuções finais (7) foram refeitas no mundo final.
- Zonas de cruzamento do verdade de campo e testes ajustados para os limites reais (rotatória: disco de 0,95 m).

### 9.5 Blocked or unresolved

None.

### 9.6 Observations

- A folga ao meio-fio nos runs scripted e GUI é de 0,021 a 0,023 m, a 1 a 3 mm do limite de 0,02 m, na curva à direita (raio pedido contra o mínimo 0,257 m não foi o fator: a virada fechou sem invadir faixa nem meio-fio). Os runs detector tiveram 0,031 a 0,032 m.
- A margem de faixa mínima ficou em 0,052 a 0,057 m (0,15 m de folga teórica no centro da faixa).
- A suíte leva 46 a 70 s conforme a carga da máquina; o limite de 75 s fica apertado.
- O falso `right` 0,48 do painel do semáforo a 2,5 m não vota (score < 0,8), mas, como "mais próxima", mascara a placa 1 nos primeiros ~0,5 m da janela.

### 9.7 Proposed next steps

- Reavaliar o limite `min_curb_clearance_m` ou a virada à direita se a folga de 0,021 m preocupar.
- Medir as larguras reais das ruas da arena e conferir o centro da faixa da largada com o carro real.

---

## 10. Review

Planner, 2026-12-04. **Verdict: ACCEPTED.** M8 atingido.

- **Critérios.** C1–C6 passam.
  - 3/3 voltas com placas roteirizadas e 3/3 com o detector (10/10 placas), mais 1 com a interface: todas `FINISHED corners=10` com a verdade de campo OK.
  - Faixa: 0 invasões em todas, margem mínima de 0,052–0,057 m. Erro máximo por esquina de 0,096–0,107 m; chegada a 0,22–0,24 m.
  - Nos traços do Cycle 7, o critério novo reprova 100 % das amostras (margem −0,10 m): o carro andava no eixo, como esperado.
  - Nenhum arquivo protegido mudou. No `navigation.json` só entraram as larguras, `drive_side` e a largada e chegada na faixa (y = 4,25).
- **Desvios aceitos.**
  - As placas 2 e 3 ficaram fora da faixa de posição do plano. A placa 2 está na ilha antes do cruzamento, o único lugar livre. A placa 3 está 1,2 m além do cruzamento, porque a perna da esquina 2 à 3 tem 2,0 m e não cabiam 3 votos.
  - Cada placa pode receber `ahead_m` e `lateral_m` próprios no cenário.
  - As placas ganharam o verso opaco. Sem isso, o carro lia a placa 2 por trás.
- **Ressalvas** (viram itens no `LATER.md`).
  - A folga ao meio-fio na curva à direita ficou em 0,021–0,023 m, contra o limite de 0,02 m. Passa, mas é a menor margem do sistema.
  - A margem até o eixo é de cerca de 0,05 m. No carro real, com odometria pior que a do Gazebo, é o primeiro ponto a medir.
  - A posição das placas na pista real é da organização. A placa 3 mostrou que, numa perna curta com a placa logo depois do cruzamento, os 3 votos podem não caber na janela.
  - A suíte levou 70 s com a máquina carregada, perto do limite de 75 s.

## 11. Adendo: largada robusta (L-023)

- **Taxa de falha antes da correção.** 4 de 18 largadas com `--signs detector --gui --max-duration-s 12` caíram em `link_lost` antes do verde (0 de 8 no primeiro lote, 4 de 10 no segundo, com a instrumentação já completa). Mais as 3 falhas do humano (13:54, 13:57, 17:01).
- **Evidência.** Contadores de callbacks (DEBUG, no máximo 1 por segundo) e um log `event=ros2_ready` na saída de `wait_ready`. Nas 4 falhas, `ros2_ready` mostra `odom_received_s=0.0` com 1 a 29 callbacks de `/wheel_odom` já recebidos e só 1 a 10 de `/clock` (por exemplo `now_s=6.365 odom_received_s=0.0 clock=1 odom=12`). Os callbacks de `/odom` não pararam e nenhuma mensagem se perdeu. Nas 4 largadas com `/odom` antes do `/clock` e sorte (o `/odom` seguinte chegou a tempo), a missão passou. Em 4 de 8 largadas do primeiro lote o primeiro callback foi um `/odom` com `clock=0`.
- **Causa raiz.** Corrida de ordem na largada, não falta de callbacks. Na descoberta do DDS o `/wheel_odom` chega antes do primeiro `/clock`. `_on_odom` guarda `received_s = self._now_s`, que ainda é 0. O primeiro `/clock` pula direto para a hora do simulador (~6 s) e libera o `wait_ready` (que só pedia um `/odom`, o `/clock` e uma imagem). A primeira leitura da missão acontece em microssegundos, antes do próximo `/odom` (a cada 20 ms), e vê `silence_s = now_s - 0 = 6,4 s`. As hipóteses de starvation do executor, QoS best effort e `PublishGate` do encoder não se sustentaram: o `/odom` fluía a ~50 Hz em todas as falhas.
- **Correção.**
  - Novo `TransportState` em `src/robocar/bridge/ros2.py`, sem ROS, com o estado e a regra de prontidão. `RclpyTransport` só converte mensagens.
  - No modo gazebo, `/odom` recebido antes do primeiro `/clock` é descartado (sem hora válida no relógio do modo).
  - `wait_ready` exige `READY_ODOM_COUNT = 3` `/odom` recebidos depois do `/clock` (e a primeira imagem de cor no gazebo). No carro real (`--mode ros2`) vale a mesma regra de 3 `/odom`, sem nada específico do Gazebo.
  - `link_timeout_s`, configs, ganhos, QoS e contrato ROS ficaram como estavam. Executor e QoS não foram alterados, porque a evidência os descarta.
  - `tools/run_gazebo_mission.sh` agora espera uma mensagem de verdade de `/wheel_odom` (`timeout 10 ros2 topic echo --once`) antes de subir a missão, e aborta com código 1 se não vier.
  - Instrumentação permanente em DEBUG: `event=ros2_callbacks` (contadores de clock, odom, color e depth, no máximo 1 por segundo) e `event=ros2_ready`.
- **Validação.**
  - 8 de 8 largadas GUI sem `link_lost`: todas `aborted` em max_duration com x entre 2,16 e 2,24 m (< 3,4, o carro andou). Em 4 delas houve `/odom` descartado antes do `/clock` (o caso que antes falhava).
  - Volta GUI completa `--signs detector --gui`: `FINISHED corners=10`, 97,8 s, `ground_truth OK`, `lane_violations=0`, `min_lane_margin_m=0.052`, `final_distance_m=0.230`.
  - Volta headless completa: `FINISHED corners=10`, 99,5 s, `ground_truth OK`, `lane_violations=0`, `min_lane_margin_m=0.057`.
  - Suíte: 714 passed, 10 skipped (eram 706 antes, +8 testes). `ruff check src tests tools`: limpo. `ruff check .` ainda acusa I001 em `sim/trekking_gazebo/launch/spawn_robot.launch.py`, que já estava assim e não foi tocado.
  - Depois de cada execução não sobrou `gz`, `ros2`, `parameter_bridge` nem `encoder_odom`.
- **Arquivos alterados.** `robocar/src/robocar/bridge/ros2.py`, `robocar/tools/run_gazebo_mission.sh`, `robocar/tests/test_ros2_backend.py` (8 testes sem ROS: descarte do `/odom` antes do `/clock`, prontidão com N `/odom`, carro real, outra thread, reprodução com o `Ros2Backend`) e este adendo.
