# Bitola efetiva da odometria: calibrar pela volta inteira

**Escopo:** `robocar/config/vehicle.json`, `robocar/config/vehicle_sim.json`, `robocar/src/robocar/odometry.py`, `robocar/src/robocar/kinematics.py`, `robocar/src/robocar/settings.py`, `robocar/src/robocar/bridge/mock_esp32.py`, `robocar/src/robocar/gazebo_truth.py`, `robocar/tools/calibrate_odom_track.py`, `robocar/tools/calibrate_odom_track.sh`.

- **Duas bitolas, uma por uso.** `track_width_rear_m` (geométrica, 0,168 m) vale para a cinemática, a física, o URDF e a verdade de campo. `odom_track_width_m` (efetiva, D36) vale só para a integração do rumo em `odometry.py`. Não troque uma pela outra: a verdade de campo e a cinemática precisam da geométrica.
- **Valores.** `vehicle_sim.json` tem 0,169 m, medido no Gazebo. `vehicle.json` tem 0,168 m, que é a geométrica, até a calibração na pista (ver `LATER.md`).
- **A bitola efetiva depende do esterço.** A 0,30 rad o valor medido foi 0,1719 m, a 0,40 rad 0,1741 m, e a 0,5236 rad 0,1791 m. Calibrar só nas curvas isoladas (0,1662 m) ou a esterço máximo (0,1791 m) piorou a volta da missão. O 0,169 m veio do rumo real da primeira curva da missão.
- **Confira a calibração pela volta inteira.** Rumo e posição na chegada da missão são o juiz. As curvas isoladas não bastam.
- **Mock calibrado.** `bridge/mock_esp32.py` gera a diferença de ticks entre as rodas com a bitola efetiva, para o mock representar um carro já calibrado.
- **Ferramentas.** `tools/calibrate_odom_track.sh` sobe o Gazebo headless e roda a manobra por `/cmd_vel`. `tools/calibrate_odom_track.py` tem os subcomandos `run`, `analyze` e `gate`, e para a missão, `record`, `analyze-mission` e `gate-mission`.
