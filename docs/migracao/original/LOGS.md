# LOGS.md: Timeline

One entry per closed cycle, appended by the aide (under planner direction) at close under `POLARIS.md` section 6.5. Oldest first, newest at the end. Entries are never edited. Each entry says what happened, never how it works: the explanation of the last cycle is in `DEBRIEF.md`, and the visual overview of the system is in `SYSTEM.md`.

At most three bullets per entry. A part of the third bullet that does not apply is omitted, and the whole bullet is omitted when none applies.

```markdown
## Cycle <N>, <title> (<YYYY-MM-DD>)

- <One or two lines: what the system can do now that it could not before.>
- <Revisions and blocks, each with its cause in a few words, or `Closed on the first revision.`>
- <Milestone completed, amendments applied, `LATER.md` IDs resolved.>
```

## Cycle 1, Consolidação em robocar/ e quarentena (2026-12-03)

- Projeto ativo reunido em `robocar/`: leitor de placas e semáforo testados offline, simulação Gazebo compila; `Trekking/` foi para a quarentena sem perda (6224 arquivos).
- Revisões 2 e 3 vieram das respostas do humano (Gazebo entra no escopo; `sim/` copiado e torch só em CPU). Revisão 4 fez rework do `torchvision` CUDA baixado do PyPI.
- M1 concluído, aguarda confirmação do humano. Emenda da seção 8 do `PROJECT.md` (testes no `.venv`) aplicada.

## Cycle 2, Contrato I2C, backends, odometria e interfaces padronizadas (2026-12-03)

- Navegador guia o carro até a esquina pelos bytes do protocolo I2C (CRC, watchdog, odometria) contra um ESP32 simulado; firmware e pesos intocados.
- Revisão 2 com travas T1–T4 do humano. Bloqueio na revisão 2 por `I001` do ruff em dois arquivos fora do escopo, resolvido na revisão 3 só com ordenação de imports.
- M2 concluído, aguarda confirmação do humano. L-001 e L-007 resolvidos; L-010 e L-011 adicionados.

## Cycle 3, Mission Manager (FSM), confirmação de placas e fail-safe (2026-12-03)

- Missão offline completa sobre o mock: espera o verde, confirma placas, faz as curvas sem parar e termina na largada em 36,78 s simulados, a 0,343 m do início, após 4 esquinas. Fail-safe em 11 causas, sem retomada. 291 testes.
- Decisões D12–D15 e travas T1–T3 do humano, aprovadas. Emenda D13 aplicada a `PROJECT.md` seção 2 (`CORNER_WAIT_SIGN` vira estado). Aceito na revisão 1, sem bloqueios.
- M3 concluído, aguarda confirmação do humano. `L-002` resolvido; `L-010` atualizado (comando de pytest do README); `L-013` adicionado (`manager.py` com 382 linhas).

## Cycle 4, Percepção em thread, `python -m robocar` e missão offline ponta a ponta (2026-12-03)

- `python -m robocar` roda a missão inteira offline: mock faz 4 esquinas em 36,90 s simulados, saída 0, com percepção em thread e limpeza garantida em qualquer saída. Checklist de pista pronto; `--mode esp32` montado mas não executado. 403 testes em cerca de 32 s.
- Aceito na revisão 1, sem bloqueios. Parada com câmera travada detectada em 1,70 a 1,80 s com inferência de 0,3 s, sem alarme falso de câmera. Resultado só vale com quadro mais novo (ajuste da revisão 1, registrado no Report).
- M4 concluído, aguarda confirmação do humano. Emenda D19 aplicada a `PROJECT.md` seção 10; decisões D16–D20 e travas T1–T3 aprovadas. `L-003` resolvido; `L-011` parcial (chaves legadas de `vision.json` removidas); `L-010` atualizado; `L-014` adicionado.

## Cycle 5, Integração Gazebo: arena com semáforo e placas e `--mode gazebo` (2026-12-03)

- A missão roda no Gazebo Harmonic com o mesmo núcleo, com placas roteirizadas (o detector ainda não lê as azuis), e termina em `FINISHED` com 4 esquinas. A pose real fica a 0,35 m da largada, com erro de odometria de até 0,10 m e folga de 0,285 m até o meio-fio. Os 537 testes offline levam cerca de 36 s, sem ROS.
- Revisão 2 foi retrabalho: a revisão 1 dava `FINISHED` só pela odometria, e o carro batia no meio-fio. A causa era a colisão cilíndrica das rodas, que deixava a curva 4,2% mais aberta; esferas corrigiram. Passou a valer o critério de verdade de campo, com a pose real do Gazebo.
- M5 concluído, aguarda confirmação do humano. Emenda D27 aplicada ao `PROJECT.md`; D21 a D27 aprovadas. `L-005`, `L-006` e `L-008` resolvidos; `L-015` (placas azuis no YOLO) e `L-016` (fusão da IMU) adicionados.

## Cycle 6, Contrato ROS 2 único, `--mode ros2` e `vehicle.json` real (2026-12-04)

- Um contrato ROS 2 único (`/cmd_vel` e `/odom`) move o carro real pelo modo `--mode ros2`, e `vehicle.json` tem os valores medidos. No Gazebo, a pose vem do nó de encoders em `/wheel_odom`: chegada a 0,342 a 0,356 m da largada, erro máximo de 0,099 m por esquina, folga de 0,285 m, e SIGINT zera a velocidade em 1 s (A13). 610 testes em cerca de 37 s.
- Bloqueios nas revisões 3 a 5: o `/odom` do plugin, cinemático, reprovou a verdade de campo em curva (chegada a 0,566 m, erro de pose de 0,624 m); o nó de encoders reprovou a porta de 0,02 m aos 90° (0,0354 m e 0,0281 m). Revisão 6: o humano fixou a porta do nó em 0,02 m na reta e 0,05 m aos 90°, e o ciclo passou.
- M6 concluído, aguarda confirmação do humano. Emenda D28 aplicada; decisões D29 a D32 no ciclo, com o filtro verde da equipe (D32) configurável em `traffic_light.json`. `L-012` resolvido; `L-015` vai para o Cycle 7.

## Cycle 7, Rota por objetivo, 10 placas no Gazebo e placas da prova (2026-12-04)

- O carro chega à largada por uma rota por objetivo, em que cada placa escolhe a saída da esquina, e o detector real lê as 6 placas da prova nas 10 esquinas do Gazebo. Três voltas com `--signs detector` terminam em `FINISHED`, com as 10 placas confirmadas iguais ao gabarito, chegada a 0,204 a 0,207 m (limite 0,40 m) e erro máximo por esquina de 0,070 a 0,071 m (limite 0,30 m). A interface do Gazebo mostra as placas com `--gui-engine ogre2`.
- Cinco revisões: a 1 parou no B4 por erro de rumo da odometria nas curvas (chegada a 0,49 a 0,50 m) e um `link_lost` na largada; a 2 calibrou a bitola efetiva e corrigiu o `link_lost`; a 3 recalibrou no perfil de curva da missão, porque a calibração a esterço fixo piorou a volta; a 4 pôs a chegada em 0,18 m, a bitola em 0,169 m e a interface em `ogre2`, porque o Ogre 1 escondia as placas; a 5 escolheu a placa mais próxima, porque placas alinhadas atrás dividiam os votos e o B5 parou na 9ª esquina.
- M7 concluído, aguarda confirmação do humano. Decisões D33 a D37 no ciclo, e `finish_radius_m` 0,35 para 0,18 aprovado pelo humano. `L-015` resolvido.

## Cycle 8, Andar na faixa da direita (2026-12-04)

- O carro segue o centro da faixa da direita, a 0,25 m do eixo nas ruas de 1,0 m e a 0,20 m nas de 0,8 m, e começa em y = 4,25. O Gazebo desenha as listras do eixo, e placas e semáforo saem do asfalto. Nas 7 execuções finais, todas `FINISHED`, com 0 invasões da faixa, margem de ~0,05 m e folga ao meio-fio de 0,021 a 0,032 m.
- Dois ajustes de placas: a placa 2 era lida por trás do carro, e ganhou verso opaco; a placa 3 não coletava 3 votos numa perna curta (2 de 3 execuções com `sign_timeout`), e foi para 1,2 m depois da esquina.
- M8 concluído, aguarda confirmação do humano. Decisão D40 no ciclo. A folga ao meio-fio e a margem até o eixo vão para o `LATER.md` como itens de medição na pista.
