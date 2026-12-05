# SYSTEM.md: RoboCar Trekking (Mini-Cidade), System Overview

A visual, plain-language guide to how the system works today, written for the human. `PROJECT.md` is the intent, `MEMORY.md` holds agent working memory, and this file is the human's high-level view. Maintained by the aide at every close from the actual code. Nothing planned or aspirational appears here.

## 1. Snapshot

- **Does today:** `python -m robocar` tem quatro modos. `mock` (padrão) usa um ESP32 simulado, e `gazebo` roda a missão no Gazebo Harmonic (sem interface gráfica por padrão). Nos dois, o carro espera o verde, lê as placas perto de cada esquina, faz as curvas e para na largada. A rota é por objetivo: a placa escolhe a saída de cada esquina, e o carro segue até a largada pelo menor caminho. O carro anda pelo centro da faixa da direita de cada rua, não pelo eixo. No Gazebo, o detector lê as 6 placas da prova nas 10 esquinas. A percepção roda numa thread própria. `esp32` e `ros2` montam o carro real, mas nunca rodaram com ele, então nada fala com o carro hoje.
- **Milestone:** M8, andar na faixa da direita, concluído. Aguarda confirmação do humano.

## 2. System map

Mostra o que existe em `robocar/` hoje. Seta é fluxo de dados ou comando. Nada chega ao carro real: a linha pontilhada é o caminho ainda não ligado.

```mermaid
flowchart LR
  cfg[("config/*.json")]
  subgraph perc["Percepção"]
    cam["Câmera"]
    det["Detectores de luz e placa"]
  end
  subgraph miss["Missão"]
    fsm["Máquina da missão"]
    nav["Navegador de esquinas"]
    odo["Odometria"]
  end
  subgraph ponte["Ponte com o carro"]
    be["Backend I2C"]
    mock["ESP32 simulado"]
  end
  real["ESP32 real (não ligado)"]
  cfg -.->|"lê limites de"| fsm
  cam -->|"entrega quadros a"| det
  det -->|"envia luz e placa a"| fsm
  fsm -->|"pede guiamento a"| nav
  nav -->|"devolve comando a"| fsm
  fsm -->|"envia comando a"| be
  be <-->|"troca bytes com"| mock
  be -->|"entrega ticks a"| odo
  odo -->|"envia pose a"| fsm
  be -.->|"I2C, sem teste em hardware"| real
```

**Modos gazebo e ros2:** o mesmo núcleo, com o backend ROS 2 e a câmera do modo. Os dois falam o mesmo contrato, `/cmd_vel` e `/odom`. No Gazebo, a pose vem de `/wheel_odom`, calculado por um nó de encoders. O núcleo não sabe qual simulador ou carro está do outro lado.

```mermaid
flowchart LR
  nucleo["Núcleo: missão, percepção, pose"]
  subgraph ad["Adaptadores ROS 2"]
    r2b["Backend ROS 2"]
    gcam["Câmera do modo"]
    tr["Transporte ROS 2"]
  end
  gz(["Gazebo Harmonic: carro e arena"])
  enc["Nó de encoders"]
  car(["Carro real (não ligado)"])
  nucleo -->|"envia comando a"| r2b
  nucleo -->|"pede quadro a"| gcam
  r2b -->|"publica /cmd_vel por"| tr
  gcam -->|"lê imagens de"| tr
  tr <-->|"troca tópicos com"| gz
  gz -->|"publica juntas para"| enc
  enc -->|"publica /wheel_odom por"| tr
  tr <-.->|"/odom, sem teste"| car
```

## 3. Key flows

Os fluxos rodam hoje, offline ou no Gazebo. Nenhum deles comanda o carro real.

### 3.1 Estados da missão

Seis estados. `FINISHED` e `FAILSAFE` são terminais: não há retomada. Qualquer estado ativo vai para `FAILSAFE` por uma de onze causas, como enlace perdido, flag do ESP32, câmera parada ou tempo de espera estourado. As setas dessas causas não aparecem no diagrama.

```mermaid
stateDiagram-v2
  [*] --> WAIT_TRAFFIC_LIGHT: start()
  state "Espera verde" as WAIT_TRAFFIC_LIGHT
  state "Navega à esquina" as NAVIGATE_TO_WAYPOINT
  state "Procura placa" as DETECT_CORNER_SIGN
  state "Espera placa na esquina" as CORNER_WAIT_SIGN
  state "Fim" as FINISHED
  state "Fail-safe" as FAILSAFE
  WAIT_TRAFFIC_LIGHT --> NAVIGATE_TO_WAYPOINT: verde confirmado
  NAVIGATE_TO_WAYPOINT --> DETECT_CORNER_SIGN: entra na janela de placa
  DETECT_CORNER_SIGN --> NAVIGATE_TO_WAYPOINT: placa confirmada ou sai da janela
  NAVIGATE_TO_WAYPOINT --> CORNER_WAIT_SIGN: esquina sem placa
  DETECT_CORNER_SIGN --> CORNER_WAIT_SIGN: esquina sem placa
  CORNER_WAIT_SIGN --> NAVIGATE_TO_WAYPOINT: placa confirmada
  NAVIGATE_TO_WAYPOINT --> FINISHED: chegou à largada
  DETECT_CORNER_SIGN --> FINISHED: chegou à largada
  FINISHED --> [*]
  FAILSAFE --> [*]
```

A placa só é lida numa janela de 0,8 a 2,5 m antes da esquina, e precisa de três votos para a mesma rota numa janela de 1 s. Com a placa confirmada antes da esquina, a curva é contínua e o carro não para. Sem placa, o carro para e espera até 5 s. Depois disso, `FAILSAFE`. A missão termina ao chegar à largada, depois de pelo menos três esquinas (dez no roteiro padrão). Pela odometria, a chegada vale com tolerância de 0,18 m.

### 3.2 Ciclo de controle a 50 Hz

Um ciclo a cada 20 ms. A percepção roda a cada 5 ciclos (0,1 s) só nos estados que pedem câmera.

```mermaid
sequenceDiagram
  participant M as Máquina da missão
  participant P as Percepção
  participant N as Navegador
  participant B as Backend I2C
  participant E as ESP32 simulado
  loop a cada 20 ms
    M->>B: lê status
    B->>E: registrador de status
    E-->>B: status de 13 bytes
    B-->>M: ticks e flags
    Note over M: checa flags e atualiza odometria
    opt a cada 5 ciclos, em espera de luz ou placa
      M->>P: pede quadro
      P-->>M: luz ou placa
    end
    M->>N: pose atual
    N-->>M: comando e esquina passada
    M->>B: envia comando
    B->>E: comando de 11 bytes
  end
```

Entre o verde e a chegada, o carro só para nas esquinas sem placa. O comando sai limitado aos limites do veículo, e o backend recusa valores fora deles como última barreira. O mesmo laço roda em tempo real (`--time real`) e em tempo simulado (`--time sim`). No modo `gazebo`, o backend ROS 2 entra no lugar do backend I2C, e o relógio é o do simulador. No modo `ros2`, o mesmo backend usa o relógio do sistema.

### 3.3 Troca I2C com CRC e watchdog

```mermaid
sequenceDiagram
  participant B as Backend I2C
  participant E as ESP32 simulado
  B->>E: comando de 11 bytes, com registrador e CRC
  alt CRC confere
    E->>E: guarda o comando e reinicia o watchdog
  else CRC errado
    E->>E: marca erro de CRC e ignora o comando
  end
  B->>E: registrador de status
  E-->>B: status de 13 bytes, com CRC
  alt CRC errado 3 vezes seguidas, ou seq parado por mais de 0,25 s
    B->>B: perda de enlace
  end
```

O CRC cobre também o byte do registrador, então um byte deslocado falha como erro de CRC. No carro, sem comando válido por 0,25 s, o ESP32 para os motores e acende a flag de watchdog. O backend só informa a perda de enlace. A máquina da missão decide a reação.

### 3.4 Semáforo de largada

Entrada: quadros da câmera, pela CLI de webcam. Saída: largada autorizada ou não. As lâmpadas aparecem nesta ordem, uma abaixo da outra.

```mermaid
stateDiagram-v2
  [*] --> vermelho
  state "Espera vermelho" as vermelho
  state "Espera amarelo" as amarelo
  state "Espera verde" as verde
  state "Largada autorizada" as autorizada
  vermelho --> amarelo: 5 quadros de vermelho
  amarelo --> verde: 1 quadro de amarelo
  verde --> autorizada: 3 quadros de verde
  autorizada --> [*]
```

Se passar mais de 30 s entre duas etapas, ou se a tecla R for pressionada, a sequência recomeça do vermelho. Verde sozinho não autoriza.

### 3.5 Execução: CLI, montagem e encerramento

`python -m robocar` tem quatro modos. `mock` (padrão) liga a missão ao ESP32 simulado, com câmera e semáforo/placas vindos de um roteiro. `gazebo` liga a missão ao simulador, e exige o ROS 2 carregado e o Gazebo no ar. `esp32` liga o carro real por I2C. `ros2` liga o carro real pelo contrato ROS 2 (`/cmd_vel` e `/odom`). `esp32` e `ros2` pedem a confirmação `SIM` (ou `--yes`). `--check-config` valida os JSONs do modo e sai, sem abrir hardware.

No `mock`, `--time real` usa o relógio do sistema, e `--time sim` usa um relógio simulado, que só anda quando o laço manda. O `sim` é determinístico e não tem latência de inferência. No `gazebo`, o relógio segue o `/clock` do simulador, e `--time sim` é recusado.

Ao fim, a linha `RESULT` resume a execução e o código de saída diz o desfecho:

| Código | Quando |
|---|---|
| 0 | Missão `FINISHED` |
| 1 | `FAILSAFE` por qualquer causa, menos sinal ou tempo |
| 2 | Configuração inválida ou uso incorreto da CLI |
| 3 | Parada pedida: Ctrl+C, SIGTERM ou limite de tempo |
| 4 | Exceção não tratada no laço |
| 5 | Só no roteiro do Gazebo: a missão terminou, mas a pose real do carro violou um limite |

Qualquer saída, inclusive exceção, passa pela mesma limpeza, nesta ordem: `stop()` no backend (manda `STOP_ESTOP`), fecha a percepção, fecha o backend. Cada passo roda mesmo se o anterior falhar.

```mermaid
flowchart LR
  cli(["python -m robocar"])
  app["Montagem e limpeza"]
  runner["Laço de controle 50 Hz"]
  manager["Máquina da missão"]
  subgraph perc["Percepção em threads"]
    cap["Captura: câmera"]
    inf["Inferência: detectores"]
  end
  backend["Backend: ESP32 simulado, I2C ou ROS 2"]
  cli -->|"monta e chama"| app
  app -->|"roda"| runner
  runner -->|"tick a cada 20 ms"| manager
  manager -->|"pede quadro ou leitura"| perc
  cap -->|"guarda o último quadro para"| inf
  inf -->|"devolve luz ou placa a"| manager
  manager -->|"envia comando a"| backend
```

A percepção nunca segura o laço: `step` devolve na hora. Os tempos e o relógio ficam fora da missão, injetados pela montagem.

A pose da missão vem de uma fonte trocável. No `mock` e no `esp32`, são os ticks dos encoders. No `ros2` e no `gazebo`, é a `/odom` ancorada na largada.

**Modo gazebo.** O roteiro `tools/run_gazebo_mission.sh` compila `sim/`, valida o mundo e o URDF, para o daemon do ROS 2 (que esconde tópicos novos), sobe o Gazebo sem tela (com interface, em `--gui`, com o motor de `--gui-engine`, padrão `ogre2`) e o nó de encoders, roda a CLI e grava a pose real do carro. `--signs scripted` usa as placas do roteiro, e `--signs detector` usa o detector real. Depois da missão, confere a verdade de campo: a pose real precisa ficar a até 0,40 m da largada, com erro de odometria de até 0,30 m, folga de 0,02 m do meio-fio e nenhum trecho do carro passando do eixo da rua fora dos cruzamentos. Quem fecha o simulador é o próprio roteiro, que mata o grupo de processos.

Os dados passam pelos tópicos ROS 2 abaixo. A missão lê `/wheel_odom`, que o nó de encoders calcula a partir das juntas das rodas traseiras. O `/odom` do plugin é cinemático e só serve de diagnóstico.

| Tópico ou serviço | Sentido | Para quê |
|---|---|---|
| `/cmd_vel` | robocar → Gazebo | velocidade linear e taxa de guinada; o plugin Ackermann converte em esterço |
| `/joint_states` | Gazebo → nó de encoders | posição das rodas traseiras, integrada em pose pelo nó |
| `/wheel_odom` | nó de encoders → robocar | pose da missão no Gazebo |
| `/odom` | Gazebo → roteiro | pose do plugin Ackermann; a missão não lê, só o diagnóstico |
| `/clock` | Gazebo → robocar | tempo do simulador, usado pelos timeouts e pelo laço |
| `/camera/color/image_raw` e `/camera/depth/image_raw` | Gazebo → robocar | quadros RGB-D da câmera simulada |
| serviço `set_pose` | robocar → Gazebo | acende as lâmpadas do semáforo, na ordem de largada |

### 3.6 Percepção em threads

A captura lê a câmera sem parar e guarda só o quadro mais recente. A inferência roda sob pedido, sobre esse quadro. Um pedido de cada vez, e um resultado guardado por vez. Quando o modo muda, o resultado antigo é descartado.

Um resultado só é entregue quando já existe um quadro capturado depois dele. Sem isso, uma câmera parada devolveria leituras velhas e a falha de câmera demoraria a aparecer. Enquanto a câmera entrega quadros, cada quadro novo sem resultado vira uma amostra vazia, que prova que a câmera está viva.

As duas threads são `daemon`. `close()` espera até o prazo de `perception_join_timeout_s`. Se uma thread travar, ele registra aviso e não fecha a câmera, porque fechar um driver ainda em uso é pior que deixar a câmera aberta.

### 3.7 Harness offline

Sem carro, `--mode mock` roda a missão contra quatro peças que substituem o mundo físico:

- **Relógio simulado** (`SimClock`): anda só quando o laço avança, ou segue o relógio do sistema em `--time real`.
- **Câmera sintética** (`SyntheticCamera`): entrega quadros vazios no ritmo do relógio. Pode desconectar ou parar num instante do roteiro.
- **Processador roteirizado** (`ScenarioProcessor`): responde verde e placas como o roteiro manda, com latência opcional.
- **ESP32 simulado com física própria** (`FreeRunningMockEsp32Backend`): a física anda sozinha entre as leituras de status, então o mock não precisa de avanço manual.

O roteiro padrão (`config/scenarios/mock_default.json`) tem o verde aos 1 s e uma placa em cada uma das dez esquinas da rota. O modo `gazebo` substitui essas quatro peças pelo simulador, e usa `config/scenarios/gazebo_default.json`.

## 4. Parts at a glance

O contrato de bytes do ESP32 está em `PROJECT.md` 6.1. O contrato ROS 2 do carro (`/cmd_vel` e `/odom`) está em `robocar/docs/contrato-ros2.md`.

| Part | What it does | Where it lives |
|---|---|---|
| Configurações | Carrega e valida os JSON de `config/`, inclusive `mission.json`, `gazebo.json` e `ros2.json`. Recusa chave ausente, desconhecida ou `null`, e checa a compatibilidade entre missão, navegação e detector | `robocar/src/robocar/settings.py`, `robocar/config/` |
| Codec da ponte | Monta e lê os pacotes de 11 e 13 bytes com CRC-8. Única implementação do formato | `robocar/src/robocar/bridge/protocol.py` |
| Backend I2C | Envia comandos, lê status e detecta perda de enlace. Único módulo que importa `smbus2` | `robocar/src/robocar/bridge/backend.py`, `bridge/esp32_i2c.py` |
| ESP32 simulado | Dispositivo em bytes, com watchdog e ticks de encoder. Usa o mesmo backend I2C | `robocar/src/robocar/bridge/mock_esp32.py` |
| Backend ROS 2 | Publica `/cmd_vel` e lê a pose de `/odom` (ou `/wheel_odom` no Gazebo). Declara perda de enlace se o tópico para. Usado pelos modos `ros2` e `gazebo` | `robocar/src/robocar/bridge/ros2.py` |
| Transporte ROS 2 | Única peça do código que importa ROS 2, com import só ao abrir o transporte. Publica `/cmd_vel`, lê `/clock`, `/odom` e as imagens | `robocar/src/robocar/bridge/ros2.py` (`RclpyTransport`) |
| Nó de encoders | No Gazebo, integra as juntas das rodas traseiras e publica `/wheel_odom`, a pose da missão | `robocar/tools/encoder_odom_node.py` |
| Fonte de pose | Interface `PoseProvider`: ticks de encoder (`WheelOdometry`) ou `/odom` ancorado na largada (`OdomPose`) | `robocar/src/robocar/pose.py` |
| Contrato ROS 2 | O que a `hardware_interface` do carro precisa cumprir: `/cmd_vel` e `/odom` | `robocar/docs/contrato-ros2.md` |
| Câmera Gazebo | Entrega cor e profundidade do mesmo instante do simulador | `robocar/src/robocar/camera/gazebo.py` |
| Carro e arena no Gazebo | Carro Ackermann com câmera RGB-D (D435i), arena de 13 × 9 m, semáforo e placas gerados por script, fora do asfalto, e listras no eixo das ruas | `robocar/sim/`, `robocar/src/robocar/gazebo_harness.py` |
| Verdade de campo | Confere, depois da missão, a pose real do carro contra a largada, a odometria, o meio-fio e a faixa da direita fora dos cruzamentos | `robocar/src/robocar/gazebo_truth.py` |
| Roteiro do Gazebo | Compila, sobe o simulador (sem tela, a menos que `--gui`), roda a missão, grava a pose e aplica a verdade de campo | `robocar/tools/run_gazebo_mission.sh` |
| Calibração da bitola | Mede a bitola efetiva da odometria (D36) no Gazebo, com uma manobra ou com as curvas da missão | `robocar/tools/calibrate_odom_track.py`, `robocar/tools/calibrate_odom_track.sh` |
| Texturas das placas | Foto oficial das placas da prova, recortada em 6 placas, usada como textura do Gazebo | `robocar/assets/signs/` |
| Cinemática | Converte velocidade e esterço nas rodas traseiras, com a convenção de sinais do projeto | `robocar/src/robocar/kinematics.py` |
| Odometria | Integra os ticks dos encoders em pose (x, y, yaw). O rumo usa a bitola efetiva calibrada (`odom_track_width_m`); o resto do carro usa a geométrica | `robocar/src/robocar/odometry.py` |
| Câmera | Entrega quadros de cor e profundidade. RealSense ainda não validada em hardware | `robocar/src/robocar/camera/` |
| Semáforo de largada | Confirma vermelho, amarelo e verde em ordem. A interface de webcam é separada | `robocar/src/robocar/traffic_light.py`, `traffic_light_cli.py` |
| Leitor de placas | Detecta a placa em uma imagem e devolve uma rota tipada (`Route`). Lê as 6 placas da prova: 3 de proibição e 3 azuis | `robocar/src/robocar/signs/`, pesos em `robocar/models/signs/` |
| Navegador de esquinas | Guia pela rota até a largada, pelo centro da faixa da direita. Cada placa escolhe a saída da esquina; com placa aplicada, passa a esquina sem parar; sem placa, espera | `robocar/src/robocar/navigation.py`, `robocar/config/navigation.json` |
| Máquina da missão | Dona dos seis estados. Decide quando ler a placa, quando parar, quando terminar e quando entrar em fail-safe. Emite eventos | `robocar/src/robocar/mission/manager.py` |
| Percepção | Entrega luz ou placa, com a profundidade da placa, a partir da câmera. Entre placas aceitas na mesma imagem, escolhe a mais próxima. Pode rodar em thread própria, sem travar o laço | `robocar/src/robocar/mission/perception.py`, `mission/threaded_perception.py` |
| Votação de placas | Confirma uma rota com três votos na janela de 1 s, sem repetir a confirmação | `robocar/src/robocar/mission/sign_vote.py` |
| Laço de controle | Chama a missão a 50 Hz, com relógio e `sleep` injetados. Para quando recebe um pedido de parada | `robocar/src/robocar/mission/runner.py` |
| CLI | `python -m robocar`: modos `mock`, `esp32`, `ros2` e `gazebo`, `--check-config`, confirmação `SIM` e códigos de saída | `robocar/src/robocar/__main__.py` |
| Montagem da app | Liga as peças de cada modo, roda a missão e faz a limpeza, mesmo com exceção | `robocar/src/robocar/app.py` |
| Modo offline | Relógio simulado, câmera sintética e roteiro de semáforo e placas | `robocar/src/robocar/offline.py`, `config/scenarios/` |
| Firmware ESP32 | Referência do contrato. Ainda não fala o protocolo | `robocar/firmware/trekking-firmware-ESP32/` (repositório próprio) |
| Testes | 706 testes offline (10 pulados), sem câmera, serial, I2C ou ROS, em 46 a 70 s, conforme a carga da máquina. Inclui a missão ponta a ponta e a CLI. Os testes de integração com ROS 2 e Gazebo são opcionais | `robocar/tests/` |
| Quarentena | Código antigo, sem uso. Saiu do repositório antes do Cycle 5 | `_para_revisar_excluir/` (fora do repositório) |

## 5. Not real yet

- **Carro real.** `--mode esp32` e `--mode ros2` estão montados, mas nunca rodaram com o carro. Só `--check-config`, as recusas e os testes com transporte falso foram exercitados. Não há `hardware_interface` neste repositório, então nada publica `/odom` no carro. `L-004`
- **Firmware.** Não implementa o contrato: não tem protocolo, watchdog, modo de Ackermann nem servo de direção, e os encoders ainda são `float`. Editar exige aprovação. `L-004`
- **Carro real: valores.** Os três valores que eram `null` em `config/vehicle.json` estão preenchidos com medidas do humano. Base, bitolas e esterço máximo ainda vêm do URDF e precisam de confirmação no carro. A bitola efetiva do carro real (0,168 m) é a geométrica até a calibração na pista. `L-012` resolvido.
- **Faixa da direita no carro real.** O guiamento usa a faixa em todos os modos, mas só foi medido no Gazebo. A margem de ~0,05 m até o eixo e a folga de 0,021 a 0,032 m ao meio-fio, na curva à direita, ainda não foram medidas na pista. `L-024`
- **Odometria no Gazebo.** A missão usa `/wheel_odom`. Na curva de 90°, o erro medido foi de 0,028 m, contra a porta de 0,05 m. O `/odom` do plugin não serve para a missão: é cinemático e erra em curva fechada.
- **Precisão do semáforo com a câmera real.** Não foi medida com a câmera do carro. A latência real da percepção na Raspberry Pi também não. O limite do verde (D32) não foi calibrado na pista com a D435i. `L-009`, `L-018`
- **Placas com a câmera real.** O detector lê as 6 placas da prova no Gazebo, mas isso não foi medido com a câmera do carro. A escolha da placa mais próxima depende de profundidade válida da D435i. `L-009`
- **Fusão da IMU.** A odometria usa só as rodas traseiras. Nas curvas, o rumo deriva: no Gazebo, a pose errou cerca de 0,07 m em 34 m. A IMU não entra na missão. `L-016`
