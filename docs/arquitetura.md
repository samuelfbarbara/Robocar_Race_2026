# Arquitetura do Trekking

```mermaid
flowchart LR
  CAM[RealSense ou câmera Gazebo] --> V[trekking_perception]
  V -->|perception/result| M[trekking_mission]
  M -->|perception/request| V
  N[trekking_navigation] --- M
  O[encoder_odometry] -->|/odom| M
  M -->|/cmd_vel| A[twist2ackermann]
  A -->|drive/ackermann| B[esp32_bridge]
  B <-->|I2C| E[ESP32 · encoders, PID, motores e servo]
  B -->|hardware/encoder_status| O
  B -->|hardware/encoder_status| M
  M -->|/cmd_vel| G[Watchdog e bridge do Gazebo]
  G --> S[Gazebo]
  S -->|/joint_states| O
```

| Pacote | Responsabilidade |
|---|---|
| `trekking_core` | Tipos do domínio, cinemática, odometria por ticks, codec I²C e carregamento validado. |
| `trekking_interfaces` | Mensagens do setpoint, do status da ESP32 e da percepção. |
| `trekking_navigation` | Alvo, corredor, trajetória de curva, escolha de saída e transformação para o mapa da arena. |
| `trekking_perception` | RealSense ou imagens ROS, semáforo HSV e detector/classificador de placas, com captura e inferência em threads. |
| `trekking_mission` | Máquina de estados, votos, parada por falha e nó de missão. |
| `trekking_hardware` | Conversão de Twist, ponte I²C, odometria ROS e TF. |
| `robot_description`, `trekking_gazebo` | Xacro, malhas, arena, modelos, luzes, texturas e bridge Gazebo. |
| `trekking_config`, `trekking_bringup` | Parâmetros e ativos instaláveis, composição física e simulada. |
| `trekking_tools` | Mock determinístico, sequenciador do semáforo, watchdog e ferramentas de diagnóstico. |

## Largada e placas

`WAIT_TRAFFIC_LIGHT` mantém velocidade zero. Com `require_full_sequence=true`, a lógica HSV localiza e segue as lâmpadas e confirma vermelho, amarelo e verde na ordem, com contagens configuráveis de quadros. Mantenha o perfil fiel ao semáforo da arena.

Em `NAVIGATE_TO_WAYPOINT` a percepção de placas fica ociosa até a janela de aproximação. Em `DETECT_CORNER_SIGN`, o detector YOLO propõe caixas e o classificador escolhe entre seis classes. A ROI recorta a região esperada à direita. Se houver várias placas aceitas, o processador usa a menor profundidade mediana válida. Quando falta profundidade, usa a maior caixa e desempata pelo score. A missão confirma a saída com votos de quadros distintos na janela configurada. Se chegar à esquina sem confirmação, `CORNER_WAIT_SIGN` para e espera até o timeout. O token da requisição muda nas transições de modo e evita que uma inferência atrasada seja reaproveitada em outra etapa.

Antes de começar, a missão espera um quadro da câmera e amostras consecutivas de odometria. Durante a execução, a janela de votos limita a idade de uma inferência. A supervisão da câmera tem seu próprio prazo, aplicado aos batimentos de quadros novos.

| Dataset | Rota |
|---|---|
| `virar_direita` | `right` |
| `virar_esquerda` | `left` |
| `seguir_em_frente` | `straight` |
| `proibido_virar_direita` | `no_right` |
| `proibido_virar_esquerda` | `no_left` |
| `proibido_seguir_em_frente` | `no_straight` |

Os pesos e hashes do manifesto são os fornecidos pelo Trekking-main. A pasta contém pesos, nomes de classes e imagens de referência. A documentação do modelo registra validação sintética, com desempenho em câmera física ainda a medir.

## Waypoints e pose

`navigation.json` define as ruas e cruzamentos, o sentido de largada e os pontos obrigatórios em ordem. Uma placa obrigatória fixa a saída. Uma placa de proibição elimina uma manobra. Entre as saídas dentro da grade, o planejador escolhe o menor caminho ao próximo waypoint, com desempate em `prohibition_priority`. As curvas são geradas a partir da faixa atual e da faixa de saída. A posição de rodagem fica deslocada a um quarto da largura da rua para a direita. O retorno à região de largada só encerra a missão depois do número mínimo de esquinas configurado.

`/odom` começa no centro do eixo traseiro. A missão ancora a primeira amostra recebida na pose de largada do mapa, incluindo a rotação, antes de comparar a pose com os waypoints. Mude `start_finish` se mudar a posição inicial. No Gazebo, a posição do modelo no `spawn_robot.launch.py` também deve representar essa largada. `/simulation/plugin_odom` é a estimativa cinemática do Gazebo para diagnóstico. O nó de odometria usa as juntas simuladas ou os ticks físicos.

## Onde ajustar

Os arquivos ficam em `src/trekking_config/config/`. Com `--symlink-install`, confira o diretório ativo com `ros2 pkg prefix --share trekking_config`. Ao empacotar com instalação por cópia, recompile depois de alterar o perfil.

| Ajuste | Arquivo |
|---|---|
| Geometria, limites, ticks por volta, bitola efetiva | `vehicle.json`, `vehicle_sim.json` |
| Ruas, waypoints, trajetória, faixa e velocidades | `navigation.json` |
| Votos, distâncias, chegada e tolerância à perda da câmera | `mission.json` |
| HSV, sequência e confirmações de lâmpadas | `traffic_light.json` |
| ROI, manifesto, dispositivo de inferência e confiança | `vision.json` |
| Cor, profundidade e tamanho dos frames | `camera.json` |
| Barramento, endereço, watchdog e frequência de controle | `bridge.json` |
| Nomes e tipo de mensagens de movimento e odometria | `ros2.json` |
| Perfis de regressão e posições das placas no mundo | `scenarios/` |

`/mission/state` é latched (transient local) e expõe `initializing`, `wait_traffic_light`, `navigate_to_waypoint`, `detect_corner_sign`, `corner_wait_sign`, `finished` ou `failsafe`. Veja os motivos no log da missão.
