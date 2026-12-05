# Integração Raspberry Pi 5 ↔ ESP32

| Tópico | Tipo | Origem e destino |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` ou `TwistStamped` | Missão → `twist2ackermann`. Configuração em `ros2.json`. |
| `/drive/ackermann` | `trekking_interfaces/msg/AckermannSetpoint` | Tradutor → ponte. `left_rad_s`, `right_rad_s` e `steer_rad` seguem juntos para a ESP32. `speed_m_s` fica disponível no ROS como telemetria. |
| `/hardware/encoder_status` | `trekking_interfaces/msg/EncoderStatus` | Ponte → missão e odometria. Sequência, flags e ticks acumulados em `int32`. |
| `/odom` | `nav_msgs/msg/Odometry` | Odometria → missão. `odom` → `rear_axle`. O nó também publica esta transformação em `/tf`. |
| `/perception/request`, `/perception/result` | `trekking_interfaces/msg/PerceptionRequest`, `PerceptionResult` | Missão ↔ visão. Token, modo, leitura de semáforo ou placa, score e profundidade opcional. |

Todos os comandos de movimento usam QoS reliable e fila de profundidade 1. A odometria usa um publicador reliable e a missão aceita best effort. A ponte espera setpoints e status dos encoders a cerca de 50 Hz. Ao ligar a Raspberry Pi, a publicação de status deve avançar também com o carro parado.

`angular.z` é taxa de giro do veículo, em rad/s. O tradutor recupera o esterço com `atan(L × ω / v)`, calcula as velocidades das duas rodas, aplica os limites e produz zero quando `v` é aproximadamente zero. A ponte transmite as três referências calculadas. Na ESP32, cada velocidade alimenta o controle do motor correspondente. O esterço em radianos, positivo à esquerda, passa pela calibração de centro, sentido e curso do servo para gerar PWM. Os sinais dos encoders devem fazer ambas as contagens crescerem numa reta para a frente.

## Protocolo I²C

A Raspberry Pi é controladora do I²C (`/dev/i2c-1` no perfil padrão) e a ESP32 é alvo em `0x42`. A escrita usa bytes crus. A leitura de status usa duas transações e um intervalo configurável para a tarefa da ESP32 preencher o FIFO após o STOP. O ESP32 clássico não estende o clock quando opera como alvo. [Documentação do ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-reference/peripherals/i2c.html)

| Operação | Layout little-endian, sem padding |
|---|---|
| Comando de 15 bytes | `u8 reg=0x10`, `u8 mode`, `f32 left_rad_s`, `f32 right_rad_s`, `f32 steer_rad`, `u8 crc` |
| Status de 13 bytes | `u8 reg=0x01`, `u8 seq`, `u16 flags`, `i32 left_ticks`, `i32 right_ticks`, `u8 crc` |
| Leitura | Escrever `0x01` com STOP, aguardar `i2c_status_prepare_s` (5 ms no perfil padrão), ler 13 bytes. |
| CRC | CRC-8/SMBUS, polinômio `0x07`, início `0x00`, sem reflexão ou XOR final. Cobre os bytes incluindo o registrador e termina antes do próprio CRC. |

- Modo `4`, `WHEEL_SPEEDS_AND_STEER`. A Raspberry Pi envia as duas velocidades em rad/s e a referência do servo em radianos. O ESP32 aplica os limites de proteção, controla os motores e usa a calibração local do servo.
- Modo `0`, `STOP_ESTOP`. A ponte preenche as três referências com zero e o firmware desabilita a tração e trava o estado de falha.
- `seq` é `uint8`, avança a cada status novo e volta a zero após 255. Os dois contadores de ticks acumulam em `int32`, incluindo a volta de sinal. Reiniciar os contadores no meio da missão invalida a odometria. Reinicie a sessão quando reiniciar a ESP32.
- Flags `0` a `5` em ordem. Motor habilitado, watchdog disparado, e-stop ativo, CRC inválido no último comando recebido, falha de encoder e suporte ao pacote de três referências (`THREE_AXIS_COMMAND`). Bits `6` a `15` reservados em zero.

Atualize o firmware da ESP32 e recompile o workspace da Pi juntos. A ponte exige a flag `THREE_AXIS_COMMAND` no status para habilitar o envio periódico. A ESP32 aceita comandos de 15 bytes com CRC válido e modo reconhecido. Em uma bancada com `linear.x=0.10` e `angular.z=+0.30`, os valores esperados na configuração física atual são aproximadamente `left_rad_s=2.30`, `right_rad_s=3.85` e `steer_rad=0.418`.

Na ESP32, a task de atuadores produz os ticks e as flags em cada ciclo. A task I²C prepara a resposta com essa amostra quando a Pi consulta o registrador de status. Veja os núcleos e a verificação pelo monitor serial no [guia do firmware](../firmware/esp32/README.md).

A ESP32 precisa ter watchdog local de 250 ms após o último comando válido. A ponte verifica CRC, avanço de `seq` e timeout do setpoint. Ao inibir a ponte por falha, ela envia `STOP_ESTOP` e exige reiniciar o nó após a correção. A missão requer odometria e status recentes para partir, e zera o comando em estado terminal. Antes de um primeiro setpoint, a ponte envia referência normal de velocidade zero se o status estiver saudável. Alinhe com o firmware o procedimento de habilitação e o significado de `ESTOP_ACTIVE` após energizar.

## Conferência na bancada

1. Grave o perfil de telemetria e confira alimentação, terra comum, níveis I²C e o barramento disponível de acordo com o [guia do firmware](../firmware/esp32/README.md). Ligue a ESP32 antes de iniciar a ponte. O primeiro ciclo da ponte lê o status antes de escrever o comando.
2. Com rodas suspensas e firmware pronto, rode `robot.launch.py enable_motion:=true start_mission:=false`. Verifique `/hardware/encoder_status`, `/odom` e `/tf`. Gire cada roda no sentido de avanço e confira o sinal correspondente. Confirme que as mensagens avançam paradas.
3. Com os GPIOs confirmados e o perfil de atuação gravado, publique uma referência lenta com `ros2 topic pub -r 50 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.1}, angular: {z: 0.0}}'`. Confira os setpoints, a parada ao interromper e o watchdog local ao cortar a comunicação. Calibre a curva e a bitola efetiva antes da prova.
