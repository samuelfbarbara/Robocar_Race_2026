# Firmware Trekking ESP32

Projeto PlatformIO para a placa DOIT ESP32 DEVKIT V1 com ESP-IDF. Na raiz do projeto de firmware, compile o perfil de telemetria.

```bash
pio run -e esp32doit-devkit-v1
pio run -e esp32doit-devkit-v1 -t upload
```

Esse perfil inicializa os encoders e o I²C. O pino STBY da ponte H fica em nível baixo e o PWM do servo não é inicializado. No repositório, o build lê os limites de roda e de esterço, os ticks por volta, a taxa de controle e o watchdog da configuração ROS. O ZIP inclui os mesmos JSONs em `config/` para compilar em uma pasta separada.

## Tasks FreeRTOS

| Task | Core | Trabalho |
|---|---|---|
| `trekking_actuators` | 0 | A cada 20 ms no perfil atual, pega o comando I²C mais recente, verifica o watchdog, lê os dois encoders e, no perfil de atuação, aplica as referências dos motores e do servo. Publica os ticks e as flags para o próximo pedido da Raspberry Pi. |
| `trekking_i2c` | 1 | Inicializa o driver I²C neste núcleo, valida o CRC dos comandos e guarda o último comando válido com o instante de recepção. Quando a Raspberry Pi solicita status, copia a amostra mais recente e prepara os 13 bytes da resposta. |

O firmware publica a primeira amostra de encoder antes de abrir o I²C. As tasks trocam uma amostra inteira de comando ou de status sob seção crítica, sem esperar pelo barramento dentro do ciclo de controle. Confira no monitor serial as linhas `TREKKING_ACTUATORS: Core 0` e `TREKKING_I2C: Core 1`. [Afinidade de tasks no ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/freertos_idf.html)

## Ligação a conferir

| Sinal | GPIO no perfil |
|---|---|
| I²C SDA / SCL | 21 / 22 |
| Ponte H STBY compartilhado | 26 |
| Motor esquerdo IN1 / IN2 / PWM | 14 / 27 / 13 |
| Motor direito IN1 / IN2 / PWM | 25 / 33 / 32 |
| Encoder esquerdo A / B | 36 / 39 |
| Encoder direito A / B | 35 / 34 |
| Servo PWM | 17 |

A ordem IN1/IN2 esquerda segue o programa principal recebido. O cabeçalho antigo trazia 27/14. O material também menciona GPIO 18 como outra possibilidade para o servo. Confira os fios nesses dois pontos e ajuste `include/board_config.hpp` conforme a montagem. Use terra comum e níveis de 3,3 V no I²C.

## Teste de telemetria

1. Ligue a ESP32 com o perfil de telemetria. Na Raspberry Pi, suba `ros2 launch trekking_bringup robot.launch.py enable_motion:=true start_mission:=false`.
2. Confira `ros2 topic hz /hardware/encoder_status` e `ros2 topic echo /odom --once`. As atualizações continuam com as rodas paradas.
3. Gire cada roda para a frente e observe `ros2 topic echo /hardware/encoder_status`. Ajuste `left_encoder_sign` e `right_encoder_sign` se o sinal de avanço estiver invertido. Meça o total de ticks em uma volta da roda e compare com o perfil ROS.
4. Confira se o status tem o bit `THREE_AXIS_COMMAND` (valor 32). Ele identifica o firmware que aceita o pacote `WHEEL_SPEEDS_AND_STEER` com 15 bytes. A ponte envia `left_rad_s`, `right_rad_s` e `steer_rad` no mesmo pacote, nas unidades rad/s, rad/s e rad, respectivamente.

## Teste de atuação

Com o chicote conferido e as rodas suspensas, grave o perfil com atuadores.

```bash
pio run -e esp32doit-devkit-v1-actuators -t upload
```

Nesse perfil o servo vai para o centro ao ligar. Suba novamente a ponte sem iniciar a missão. Use uma referência baixa e confira a direção dos motores antes de calibrar o servo. Os ajustes `servo_center_deg` e `servo_degrees_per_steer_degree` mapeiam o esterço da roda para a posição do servo. Os pulsos inicial e final do projeto recebido são 1000 e 2000 µs. Confira os batentes no seu chassi.

Os ganhos do PID e o duty mínimo vieram zerados. Com os ganhos em zero, o acionamento usa apenas o PWM proporcional à referência. Ajuste os ganhos e o duty mínimo de cada motor durante a calibração de bancada.

A primeira referência válida inicia o watchdog. Ao perder comandos pelo prazo configurado, receber `STOP_ESTOP` ou detectar falha de encoder ou atuação, o firmware baixa STBY e mantém a falha travada. Para rearmar, corrija a causa, reinicie a ESP32 e suba a ponte novamente. Teste a parada tanto ao interromper o comando no ROS quanto ao interromper a comunicação I²C.

Confira a RealSense, os sinais dos encoders e a pose de largada antes de habilitar a missão autônoma.
