# vehicle.json: valores medidos, null recusado e vehicle_sim.json

**Escopo:** `robocar/config/vehicle.json`, `robocar/config/vehicle_sim.json`, `robocar/src/robocar/settings.py`, `robocar/src/robocar/app.py`, `robocar/tests/conftest.py`.

- `vehicle.json` tem os valores medidos pelo humano: velocidade máxima, velocidade máxima da roda e ticks por volta. Não substitua por palpites.
- Um `null` em qualquer campo continua recusado: `load_vehicle` levanta `ConfigError` com o nome da chave. Os campos de base, bitolas e esterço máximo ainda vêm do URDF, marcados com `todo` no próprio arquivo, e não são medidos.
- `config/vehicle_sim.json` tem os limites de simulação (1,0 m/s, 40 rad/s, 1000 ticks). É o arquivo de `mock` (`build_mock_app`, `check_config` com `--mode mock`), de `gazebo` (`build_gazebo_app`) e da fixture `vehicle` de `robocar/tests/conftest.py`.
- `esp32` e `ros2` (`build_esp32_app`, `build_ros2_app` e `check_config` com esses modos) carregam só o `vehicle.json`, de forma estrita. Por isso os testes passam com a fixture de simulação, e o modo real só é testado com `--check-config`, que não abre hardware.
- Não rode `--mode esp32` nem `--mode ros2` para testar esta configuração.
- `odom_track_width_m` é obrigatória e maior que zero nos dois arquivos. Ausente ou ≤ 0 é recusada. O significado está em `memory/config/bitola-efetiva-odometria.md`.
