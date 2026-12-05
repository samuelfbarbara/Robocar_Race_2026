# Gazebo: ambiente de execução e armadilhas

**Escopo:** `robocar/sim/**`, `robocar/src/robocar/bridge/gazebo.py`, `robocar/src/robocar/bridge/ros2.py`, `robocar/src/robocar/pose.py`, `robocar/src/robocar/camera/gazebo.py`, `robocar/src/robocar/gazebo_harness.py`, `robocar/src/robocar/gazebo_truth.py`, `robocar/tools/run_gazebo_mission.sh`, `robocar/tools/encoder_odom_node.py`, `robocar/tests/test_gazebo_*.py`.

- Rodar com o ROS carregado, a partir de `robocar/`: `source /opt/ros/jazzy/setup.bash` e `PYTHONPATH=src:$PYTHONPATH .venv/bin/python -m robocar --mode gazebo`. Só `PYTHONPATH=src` perde o `rclpy`.
- Pytest com o ROS carregado exige `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`. Sem isso, o plugin `launch_testing` falha por falta de `lark` no `.venv`. A suíte normal, sem ROS, não precisa da variável.
- Um `gz sim` órfão continua respondendo nos mesmos tópicos, com modelos antigos (placas pretas, imagens erradas). Mate o grupo de processos inteiro, não só o `ros2 launch`. O roteiro já faz isso e imprime `leftover_processes`.
- `gz sdf -k` no mundo precisa de `SDF_PATH` apontando para `sim/trekking_gazebo/models`. O roteiro já exporta essa variável.
- Rodas com colisão cilíndrica dão curvas cerca de 4% mais abertas. Esferas do mesmo raio corrigem (0,01%). Não volte para cilindro.
- O plugin `AckermannSteering` lê `angular.z` como taxa de guinada, não como ângulo de esterço: `ω = v·tan(δ)/L`.
- O spawn em x = 3,4258775 alinha o eixo traseiro, origem da odometria, com a pose do mundo. Com x = 3,50, a odometria fica deslocada em L/2 = 0,074 m.
- `ros2 topic echo` iniciado antes de o tópico existir grava só o aviso. Espere o tópico aparecer antes de gravar.
- Os gravadores de diagnóstico e os callbacks em Python baixam o fator de tempo real para cerca de 0,7. O Gazebo sozinho marca 1,0. Use o `/clock` como referência, não o relógio do sistema.
- **A pose da missão no Gazebo é `/wheel_odom`.** `tools/encoder_odom_node.py` integra as juntas das rodas traseiras (`/joint_states`) e publica a pose. O `/odom` do plugin `AckermannSteering` é cinemático: em curva fechada, o carro gira mais do que o plugin indica, e a verdade de campo reprovou a missão com ele (chegada a 0,624 m). Use o `/odom` só como diagnóstico.
- **Daemon do ROS 2 esconde tópicos.** Um daemon velho mostra só `/rosout` e `/parameter_events` em `ros2 topic list`. O roteiro roda `ros2 daemon stop` antes do Gazebo e espera os tópicos com `--no-daemon`. Ao rodar à mão, faça o mesmo.
- **Gravador de pose.** O `gz topic -e` sobe com `setsid`, e a limpeza do roteiro mata o grupo inteiro. Ao rodar à mão, confira com `pgrep -af gz-transport-topic`: a lista deve estar vazia ao fim.
- **Interface gráfica: `ogre2`.** Com `--gui`, o roteiro usa `--gui-engine ogre2` por padrão. O Ogre 1 (`ogre`) não mostra a textura PBR das placas, que ficam em branco. A câmera do robô usa `ogre2` nos dois casos.
- **Carga na máquina causa `link_lost`.** Uma interface gráfica aberta por um humano durante a rodada de teste carregou a máquina e causou `link_lost`. Os `ros2 topic echo` de diagnóstico também atrasam o `/wheel_odom` e causam o mesmo. Por isso, eles só sobem com `--sigint-after`. Não abra interface nem `echo` junto de uma execução que vale.
