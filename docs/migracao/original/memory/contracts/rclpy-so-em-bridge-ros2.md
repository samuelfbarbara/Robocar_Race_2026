# rclpy: uma única fronteira, com import tardio

**Escopo:** `robocar/src/robocar/bridge/ros2.py`, `robocar/src/robocar/app.py`, `robocar/tools/encoder_odom_node.py`, `robocar/tests/test_layout.py`.

- A única importação de ROS em `robocar/src/` é `bridge/ros2.py`, e só dentro de `RclpyTransport`. Os pacotes são `rclpy`, `nav_msgs`, `geometry_msgs`, `sensor_msgs` e `rosgraph_msgs`. `test_layout.py` quebra se outro módulo de `src/` importar algum deles.
- Módulos sem ROS (`pose.py`, `odometry.py`, `bridge/backend.py`, `bridge/gazebo.py`, `gazebo_harness.py`, `gazebo_truth.py` e a missão) só falam com o transporte pela interface `Ros2Transport`. Por isso os testes de backend e de missão usam transporte falso e rodam sem ROS.
- Não mova um import de ROS para o topo de nenhum módulo. Isso quebra os testes sem ROS.
- `app.py` converte `ImportError` de `RclpyTransport` em `ConfigError` com a dica de `source /opt/ros/jazzy/setup.bash`. Por isso a falta de ROS aparece em `--check-config` (código 2), antes de qualquer hardware.
- `tools/encoder_odom_node.py` segue a mesma regra: a parte pura não importa ROS, e `rclpy` entra só dentro de `main()`.
