# Faixa da direita: alvo, ponto de virada e critério de faixa

**Escopo:** `robocar/src/robocar/navigation.py`, `robocar/config/navigation.json`, `robocar/src/robocar/settings.py` (`NavigationConfig`), `robocar/src/robocar/gazebo_truth.py` (critério `lane`), `robocar/sim/trekking_gazebo/launch/spawn_robot.launch.py`, `robocar/tests/test_navigation.py`, `robocar/tests/test_gazebo_truth.py`.

- **Deslocamento = largura/4 do eixo, à direita do rumo.** `_lane_offset_m` lê `street_y_width_m` para rumo leste ou oeste, e `street_x_width_m` para norte ou sul. Ruas de 1,0 m dão 0,25 m, e as de 0,8 m dão 0,20 m.
- **Ponto de virada = encontro das duas faixas da direita.** `turn_point` soma o deslocamento da rua de chegada, à direita do rumo de chegada, ao da rua de saída, à direita do rumo de saída. Em reta, vale só um deslocamento. A janela de placa (`sign_window_*`) é medida até esse ponto.
- **Escolha de saída e custo da rota continuam pelos eixos** (D33). Mudar o deslocamento não muda a rota.
- **`drive_side` aceita só `"right"`.** A validação exige larguras maiores que zero e o mesmo número de larguras e eixos.
- **Largada e chegada na faixa.** `start_finish` e `largada_chegada` estão em (3,5; 4,25). `spawn_robot.launch.py` nasce com `-y 4.25`. Os dois valores andam juntos.
- **Critério `lane` (`gazebo_truth`).** A zona de cruzamento é a interseção das duas ruas ampliada em 0,25 m por lado. A rotatória conta como cruzamento com o disco de 0,7 m mais 0,25 m. Fora dela, a amostra não conta se o carro estiver fora de rua ou atravessado nela. A margem é a menor distância dos vértices do contorno ao eixo, positiva do lado direito. Violação é margem menor que zero.
- **Controle do critério.** Os traços do Cycle 7, que andavam no eixo, reprovam 100 % das amostras, com margem mediana de −0,10 m. Se o critério mudar, rode esses traços de novo antes de confiar nele.
- **A curva à direita é a mais apertada.** A folga ao meio-fio ficou em 0,021 a 0,023 m no roteiro scripted e com interface, contra o limite de 0,02 m. Mexer em raio, velocidade ou ponto de virada exige nova volta completa.
