# Checklist de pista

Use os comandos na raiz do workspace carregado. O [contrato da ESP32](esp32.md) descreve a sequência de bancada.

## Antes da primeira volta

- [ ] `ros2 run trekking_tools run_scenario --mode esp32 --check-config` termina em `CONFIG OK`.
- [ ] A ponte I²C reconhece a ESP32, a odometria continua publicando com o carro parado, as duas rodas contam ticks de avanço com sinal positivo e o watchdog foi testado com as rodas suspensas.
- [ ] A RealSense entrega cor e profundidade alinhadas e os modelos carregam no Python da Raspberry Pi.
- [ ] Confira `wheel_radius_m`, `wheelbase_m`, bitolas, limite de esterço e ticks por volta. O perfil fonte registra 32,5 mm de raio, 0,715 m/s, 21,99 rad/s e 937 ticks por volta.
- [ ] Posicione o centro do eixo traseiro na pose `start_finish` de `navigation.json`. No perfil entregue, é `(3,50 m, 4,25 m)` com o carro apontado para oeste.
- [ ] Posicione as placas na margem direita de cada aproximação. Confira a distância em que entram na ROI e os votos no log `sign_confirmed`, incluindo `depth_m` quando disponível.
- [ ] Calibre o HSV do semáforo e valide a sequência completa em `traffic_light.json` com a iluminação do local.

## Calibrar a bitola efetiva

Meça o rumo real no começo e no fim de cada curva, usando marcas no chão. Grave o status com o carro na bancada ou durante os perfis de curva da pista.

```bash
ros2 bag record /hardware/encoder_status /odom /cmd_vel /mission/state
```

1. Obtenha `Δticks` das duas rodas entre as marcas de cada curva, ajustando o wrap de `int32` quando necessário. Converta em distância com `Δs = Δticks × 2π × raio / ticks_por_volta`.
2. Calcule `b_eff = Σ|Δs_R − Δs_L| / Σ|Δψ_real|` em pelo menos duas voltas com o perfil real de esterço e velocidade.
3. Compare os valores das duas voltas e registre o valor em `odom_track_width_m` de `vehicle.json`. O valor inicial físico é 0,168 m. O perfil do Gazebo usa 0,169 m.
4. Verifique a deriva na reta e a pose de chegada em uma volta completa. Compare também o rumo ao terminar as curvas. Os scripts em `tools/` medem essa diferença no Gazebo.

## Sessão curta

```bash
ros2 launch trekking_bringup robot.launch.py enable_motion:=true max_duration_s:=60.0
```

- [ ] O carro permanece parado em `wait_traffic_light` e larga após o verde confirmado.
- [ ] `detect_corner_sign` ocorre na aproximação e a saída corresponde à placa. Em `corner_wait_sign`, confira velocidade zero.
- [ ] `finished` ou `failsafe` mantém a saída em zero. Confira também a parada por Ctrl+C.
- [ ] Registre ajustes da arena e dos limiares nos arquivos de configuração junto com as medições.
