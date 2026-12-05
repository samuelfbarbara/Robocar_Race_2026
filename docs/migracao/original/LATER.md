# LATER.md: Backlog

Everything known that is not in the current cycle, in priority order. Maintained by the planner under `POLARIS.md` section 6.4. Resolved items are deleted, and `LOGS.md` records the resolution.

Types: `bug`, `debt`, `improvement`, `idea`. IDs are never reused.

Next ID: L-026

## Must

Required for correctness or for a milestone. Each is scheduled before the milestone in `Due` closes.

| ID | Type | Item | Why it matters | Due | Origin |
|---|---|---|---|---|---|

## Should

Clear value, no deadline. Ordered by value.

| ID | Type | Item | Why it matters | Origin |
|---|---|---|---|---|
| L-010 | debt | Dividir `settings.py` (520 linhas após o C3) e decidir sobre `ruff format` (42 linhas com mais de 110 caracteres); alinhar o comando de pytest do README a `PYTHONDONTWRITEBYTECODE=1 ... -p no:cacheprovider`; expor uma leitura pública de JSON para `offline.py`, que hoje usa `_open`/`_Section._fail`. | Tamanho e consistência (AGENT 4.4) | Cycle 2, 9.6 |
| L-014 | improvement | Distinguir no `RESULT` da CLI o motivo do `ABORTED` (`SIGINT`, `SIGTERM`, `max_duration`). Hoje ele só aparece no `detail` do evento no log. | Diagnóstico em pista | Cycle 4, 9.6 |
| L-013 | debt | Separar tipos e eventos de `mission/manager.py` (382 linhas), por exemplo em `mission/events.py`, sem mudar o comportamento. | Tamanho (AGENT 4.4) | Cycle 3, 9.3 |
| L-011 | debt | Resolver a duplicação `largada_chegada` (último waypoint de `navigation.json`) e `start_finish`. O navegador usa `waypoints[-1]` para decidir a esquina final (C3). As chaves legadas de `vision.json` já saíram no C4 (D20). | Fonte única (AGENT 1.5) | Cycle 2, 9.3/9.6 |
| L-019 | improvement | Na pista, modo `ros2`: a odometria do carro real é a do `/odom` da `hardware_interface` (equipe de baixo nível), não a `WheelOdometry` daqui; quem calibra a bitola efetiva (pela volta inteira, como em `docs/checklist-pista.md`) é a equipe, no cálculo dela. O `odom_track_width_m` do `vehicle.json` só vale no modo `esp32`. Conferir também a escolha da placa mais próxima (D37) com a profundidade da D435i real e placas alinhadas. | Pose e leitura de placas confiáveis no carro real | Cycle 7, Review; corrigido na auditoria de integração |
| L-020 | improvement | Medir na RPi 5 o ritmo do detector de placas dentro da missão (linhas `sign_vote` com `--log-level DEBUG`) e o tempo da janela até a confirmação; no Gazebo, com carga, a 3ª esquina levou até 3,06 s. Se ficar perto do fim da janela de leitura, limitar as threads do torch ou reduzir o custo do detector (L-017). | Confirmação de placa a tempo no carro real | Cycle 7, adendo D38/D39 |
| L-021 | improvement | Depois do carro rodando integrado na pista: remover o caminho legado `--mode esp32` (`bridge/esp32_i2c.py`, `smbus2`, campos de I2C do `bridge.json`), trocar o `mock` do protocolo ESP32 (`protocol.py`, `mock_esp32.py`) por um simulador do contrato (`/cmd_vel` → `/odom`), levar ao `vehicle_sim.json` as chaves que só servem ao ESP32 e ao simulador (ticks, `max_wheel_rad_s`, `odom_track_width_m`), tirar a exigência de `firmware/` nos testes e atualizar o `docs/checklist-pista.md` para o fluxo 100% ROS 2 (a calibração da odometria passa à equipe de baixo nível, `L-019`). Opcional. | Um só caminho até o hardware, sem dois mestres no ESP32 | Auditoria de integração, 2026-12-04 |
| L-022 | improvement | Câmera por tópicos ROS no `--mode ros2`, reaproveitando a leitura de `camera/gazebo.py` (cor e profundidade pareadas pelo stamp), se a equipe de baixo nível confirmar que sobe o nó ROS da RealSense (por exemplo, para usar a IMU, `L-016`). Hoje a missão abre a RealSense direto, e os dois disputariam o dispositivo. Opcional. | Integração sem conflito pela câmera | Auditoria de integração, 2026-12-04 |
| L-024 | improvement | Faixa da direita (D40): na curva à direita a folga ao meio-fio no Gazebo é de 0,021–0,023 m (limite 0,02) e a margem até o eixo de ~0,05 m. Na pista, medir a largura real das ruas (`street_*_width_m`) e a folga nas curvas à direita; se faltar margem, estudar começar a curva à direita mais cedo ou reduzir a velocidade de curva, com aprovação. | Não encostar no meio-fio nem invadir a contramão no carro real | Cycle 8, Review |
| L-025 | improvement | Placa logo depois do cruzamento numa perna curta (como a esquina 3 do Cycle 8, perna de 2,0 m) não junta 3 votos dentro da janela de leitura. Na pista, conferir onde a organização põe as placas; se ficarem assim, abrir a janela pela distância à placa, não ao ponto de virada, ou permitir a leitura em `CORNER_WAIT_SIGN` com o carro mais recuado. | Leitura de placa em qualquer posição de montagem | Cycle 8, Review |
| L-016 | improvement | Fundir a IMU (D435i, `/camera/imu/data`) à odometria de rodas para o rumo. A odometria lê só as rodas traseiras e não vê escorregamento lateral nas curvas: no Gazebo, a revisão 1 do Cycle 5 acumulou cerca de 0,25 rad em 3 curvas. | Pose confiável em pista e no Gazebo | Cycle 5, 9.6 |
| L-018 | improvement | Portar para `traffic_light_cli` o diagnóstico de calibração da equipe (`atualizacoes/Detector_Semaforo_RoboCar_RealSense_Calibrar_Verde/calibrar_verde.py`): máscaras HSV bruta e filtrada, contagem de rejeições por área ou forma, amostra HSV por clique, impressão dos parâmetros e ROI do semáforo em pixels. Depois, calibrar o verde e a ROI na pista com a D435i e gravar em `traffic_light.json`. | Calibração reproduzível do verde e uma ROI que contenha os falsos candidatos do verde relaxado (D32). Liga-se ao `L-009` | Cycle 6, auditoria V3 e V4 |
| L-009 | improvement | Medir a precisão do detector de placas e do semáforo com a D435i em condições de pista (hoje só há validação sintética). | Os limiares de score e de frames dependem disso | Fechamento do Cycle 1 |

## Could

Unproven value. Kept so the idea is not lost.

| ID | Type | Item | Why it matters | Origin |
|---|---|---|---|---|
| L-017 | idea | Proposta de placa por quadrado branco no HSV (`white_square` da equipe), antes do classificador, no lugar do YOLO. Custa cerca de 1 ms contra 48 ms do YOLO nesta CPU. Medido nas texturas do Gazebo: não propõe as 3 placas azuis e troca `no_straight` por `no_right` (0,71). Só reavaliar com as placas oficiais (`L-015`) e medição em pista (`L-009`). | Latência na RPi 5, se a precisão se confirmar | Cycle 6, auditoria V6 |

## Open questions

For the human. Not blocking the current cycle.

| ID | Question | Context | Origin |
|---|---|---|---|
| L-004 | Implementar o lado ESP32 do contrato `PROJECT.md` 6.1 (`I2cTargetNode` .cpp, modos 0–3, watchdog 250 ms, flags, `enc_*` como `int32` (D7), servo de direção para o modo 2 (D8), pinos e `max_rad_s` reais)? Só com aprovação explícita. | Hoje o firmware não recebe nem envia nada e não tem servo; sem isso, o teste em pista real é impossível. | Cycle 1 plan |
