# Trekking · RoboCar Race Master

Workspace ROS 2 Jazzy do Margarete, carro Ackermann para a prova de Mini-Cidade. A Raspberry Pi 5 executa a visão e a missão. A ESP32 recebe referências de movimento e responde com os encoders.

## Preparar o workspace

Use Ubuntu 24.04 de 64 bits, ROS 2 Jazzy e Python 3.12. Para a simulação, use Gazebo Harmonic. Rode na raiz do repositório.

```bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-rosdep python3-pytest python3-venv
source /opt/ros/jazzy/setup.bash
# Na primeira instalação do rosdep na máquina, rode sudo rosdep init.
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --symlink-install
source install/setup.bash
```

Para usar o detector de placas, instale as dependências no Python 3.12 do workspace. O exemplo usa PyTorch CPU em x86_64. Na Raspberry Pi 5, instale wheels ARM64 de `torch` e `torchvision` que sejam compatíveis entre si. O driver `pyrealsense2` também precisa estar disponível para o Python 3.12 quando se usa a câmera física.

```bash
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install torch==2.7.1 torchvision==0.22.1 --index-url https://download.pytorch.org/whl/cpu
python -m pip install -r requirements-vision.txt
python -c 'import rclpy, cv2, torch, ultralytics; print(torch.__version__)'
# Recompile com o Python da venv para que ros2 run use o mesmo interpretador.
python /usr/bin/colcon build --symlink-install
source install/setup.bash
```

## Executar

**Regressão offline.** Roda com odometria e ESP32 virtuais, sem abrir câmera ou barramento. O cenário fornecido termina depois de 10 esquinas.

```bash
ros2 run trekking_tools run_scenario --mode mock --time sim
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q
# Com o overlay carregado, exercita também os novos nós por DDS:
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 ROS_DOMAIN_ID=71 TREKKING_ROS_TEST=1 python3 -m pytest tests/test_native_ros.py -q
```

**Gazebo.** `start_mission:=false` sobe sensores, odometria e o caminho de comandos. A execução completa usa a câmera simulada para ler as lâmpadas e as placas.

```bash
ros2 launch trekking_bringup simulation.launch.py start_mission:=false
# Depois de encerrar a sessão acima, para executar com o detector instalado:
ros2 launch trekking_bringup simulation.launch.py headless:=false
# Regressão com semáforo por imagem e placas roteirizadas, com verificação de verdade de campo:
bash tools/run_gazebo_mission.sh --signs scripted
```

**Raspberry Pi 5 e ESP32.** Compile e grave o perfil de telemetria antes de ligar a ponte na bancada. O [guia do firmware](firmware/README.md) inclui o código, o ZIP e os passos para habilitar a atuação após conferir o chicote. Use `start_mission:=false` durante a validação da comunicação.

```bash
ros2 launch trekking_bringup robot.launch.py
# Quando o firmware e a bancada estiverem prontos:
ros2 launch trekking_bringup robot.launch.py enable_motion:=true start_mission:=false
ros2 topic echo /hardware/encoder_status --once
ros2 topic hz /odom
# Após encerrar o teste de bancada, largada autônoma:
ros2 launch trekking_bringup robot.launch.py enable_motion:=true
```

### Referências do projeto

- [Arquitetura, estados, waypoints, visão e configuração](docs/arquitetura.md)
- [Contrato ROS 2 e I²C para a ESP32](docs/esp32.md)
- [Checklist e calibração de pista](docs/checklist-pista.md)
- [Histórico e proveniência da migração](docs/migracao/README.md)
- [Licença do repositório de origem](LICENSE) e [licença Apache-2.0 do detector](src/trekking_perception/trekking_perception/signs/LICENSE)
