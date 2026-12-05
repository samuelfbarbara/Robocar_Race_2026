# Integração Raspberry Pi 5 ↔ ESP32

| Tópico | Tipo | Origem e destino |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` ou `TwistStamped` | Missão → `twist2ackermann`. Configuração em `ros2.json`. |
| `/drive/ackermann` | `trekking_interfaces/msg/AckermannSetpoint` | Tradutor → ponte. Velocidade do eixo traseiro em m/s, esterço em rad e rodas em rad/s no mesmo pacote. |
| `/hardware/encoder_status` | `trekking_interfaces/msg/EncoderStatus` | Ponte → missão e odometria. Sequência, flags e ticks acumulados em `int32`. |
| `/odom` | `nav_msgs/msg/Odometry` | Odometria → missão. `odom` → `rear_axle`. O nó também publica esta transformação em `/tf`. |
| `/perception/request`, `/perception/result` | `trekking_interfaces/msg/PerceptionRequest`, `PerceptionResult` | Missão ↔ visão. Token, modo, leitura de semáforo ou placa, score e profundidade opcional. |

Todos os comandos de movimento usam QoS reliable e fila de profundidade 1. A odometria usa um publicador reliable e a missão aceita best effort. A ponte espera setpoints e status dos encoders a cerca de 50 Hz. Ao ligar a Raspberry Pi, a publicação de status deve avançar também com o carro parado.

`angular.z` é taxa de giro do veículo, em rad/s. O tradutor recupera o esterço com `atan(L × ω / v)`, usa velocidades de roda Ackermann, limita o ângulo, a velocidade linear e a roda externa e envia zero quando `v` é aproximadamente zero. Um esterço positivo aponta à esquerda. O servo recebe uma referência em radianos pelo barramento. Converta para PWM e calibre centro, sentido e extremos no firmware. Os sinais dos encoders devem fazer ambas as contagens crescerem numa reta para a frente.

## Protocolo I²C

A Raspberry Pi é controladora do I²C (`/dev/i2c-1` no perfil padrão) e a ESP32 é alvo em `0x42`. A escrita usa bytes crus. A leitura de status usa duas transações e um intervalo configurável para a tarefa da ESP32 preencher o FIFO após o STOP. O ESP32 clássico não estende o clock quando opera como alvo. [Documentação do ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-reference/peripherals/i2c.html)

| Operação | Layout little-endian, sem padding |
|---|---|
| Comando de 11 bytes | `u8 reg=0x10`, `u8 mode`, `f32 a`, `f32 b`, `u8 crc` |
| Status de 13 bytes | `u8 reg=0x01`, `u8 seq`, `u16 flags`, `i32 left_ticks`, `i32 right_ticks`, `u8 crc` |
| Leitura | Escrever `0x01` com STOP, aguardar `i2c_status_prepare_s` (5 ms no perfil padrão), ler 13 bytes. |
| CRC | CRC-8/SMBUS, polinômio `0x07`, início `0x00`, sem reflexão ou XOR final. Cobre os bytes incluindo o registrador e termina antes do próprio CRC. |

- Modo `2`, padrão. `a=v` em m/s, `b=δ` em rad. A ESP32 executa a cinemática e o PID.
- Modo `1`, bancada. `a` e `b` são referências das rodas traseiras em rad/s. O firmware centraliza o servo nesse modo.
- Modo `0`, `STOP_ESTOP`. A ESP32 deve zerar os atuadores.
- `seq` é `uint8`, avança a cada status novo e volta a zero após 255. Os dois contadores de ticks acumulam em `int32`, incluindo a volta de sinal. Reiniciar os contadores no meio da missão invalida a odometria. Reinicie a sessão quando reiniciar a ESP32.
- Flags `0` a `4` em ordem. Motor habilitado, watchdog disparado, e-stop ativo, CRC inválido no último comando recebido, falha de encoder. Bits `5` a `15` reservados em zero.

A ESP32 precisa ter watchdog local de 250 ms após o último comando válido. A ponte verifica CRC, avanço de `seq` e timeout do setpoint. Ao inibir a ponte por falha, ela envia `STOP_ESTOP` e exige reiniciar o nó após a correção. A missão requer odometria e status recentes para partir, e zera o comando em estado terminal. Antes de um primeiro setpoint, a ponte envia referência normal de velocidade zero se o status estiver saudável. Alinhe com o firmware o procedimento de habilitação e o significado de `ESTOP_ACTIVE` após energizar.

## Conferência na bancada

1. Grave o perfil de telemetria e confira alimentação, terra comum, níveis I²C e o barramento disponível de acordo com o [guia do firmware](../firmware/esp32/README.md). Ligue a ESP32 antes de iniciar a ponte. O primeiro ciclo da ponte lê o status antes de escrever o comando.
2. Com rodas suspensas e firmware pronto, rode `robot.launch.py enable_motion:=true start_mission:=false`. Verifique `/hardware/encoder_status`, `/odom` e `/tf`. Gire cada roda no sentido de avanço e confira o sinal correspondente. Confirme que as mensagens avançam paradas.
3. Com os GPIOs confirmados e o perfil de atuação gravado, publique uma referência lenta com `ros2 topic pub -r 50 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.1}, angular: {z: 0.0}}'`. Confira os setpoints, a parada ao interromper e o watchdog local ao cortar a comunicação. Calibre a curva e a bitola efetiva antes da prova.
