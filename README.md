# UFVision — Missão Bouncing (Processo Trainee 2026)

Sistema de navegação autônoma e visão computacional para a Missão Bouncing do Processo Trainee UFVision 2026 (adaptação da Missão 3 do regulamento EletroQuad SAE BRASIL 2025). O drone decola, identifica 3 figuras geométricas-alvo informadas dinamicamente, pousa em ordem sobre cada uma e aguarda a parada total dos rotores antes de seguir para o próximo alvo — tudo em simulação PX4 + Gazebo, com comunicação exclusivamente via **MAVROS**.

Para os detalhes de arquitetura, método de visão e máquina de estados, veja [`report.md`](./report.md) (ou `report.pdf`).

## Estrutura do repositório

```
ufvision_ws/
├── src/ufvision_controller/
│   ├── ufvision_controller/
│   │   ├── offboard_control.py   # maquina de estados de voo
│   │   └── vision_node.py        # deteccao das figuras por cor (OpenCV)
│   ├── launch/
│   │   └── mission.launch.py     # sobe MAVROS + bridges + os dois nos, junto
│   ├── package.xml
│   └── setup.py
├── worlds/                        # mundos Gazebo customizados usados no desenvolvimento
└── scripts/                       # scripts auxiliares de log/diagnostico
```

## 1. Dependências do sistema

```bash
sudo apt install ros-jazzy-mavros ros-jazzy-mavros-extras ros-jazzy-mavros-msgs
sudo apt install ros-jazzy-ros-gz
sudo apt install ros-jazzy-cv-bridge python3-opencv
```

Além disso: Ubuntu 24.04 com ROS 2 Jazzy, e o [PX4-Autopilot](https://github.com/PX4/PX4-Autopilot) compilado localmente (veja seção 2).

## 2. Preparando o ambiente

### 2.1 PX4-Autopilot

```bash
cd ~/PX4-Autopilot
python3 -m venv .venv
source .venv/bin/activate
pip install -r Tools/setup/requirements.txt
make px4_sitl gz_x500   # build inicial
```

### 2.2 Mundo da missão (`trainee`) e modelos das plataformas

O mundo oficial da missão depende de **dois conjuntos de arquivos**, fornecidos pela equipe UFVision — os dois são necessários, faltar um deles impede o Gazebo de carregar o mundo:

1. **Mundo:** copie `trainee_base.sdf`, `trainee.sdf` e `randomiza_trainee.py` para:
   `~/PX4-Autopilot/Tools/simulation/gz/worlds/`

2. **Modelos das plataformas:** copie a pasta `models/` inteira (`Plataforma_Circulo`, `Plataforma_Triangulo`, `Plataforma_Quadrado`, `Plataforma_Hexagono`, `Plataforma_Pentagono`, `Plataforma_Seta`, `Plataforma_Cruz`, `Plataforma_Estrela`) para:
   `~/PX4-Autopilot/Tools/simulation/gz/models/`

Para gerar uma nova randomização das 8 plataformas (opcional — `trainee.sdf` já vem com uma distribuição válida):
```bash
cd ~/PX4-Autopilot/Tools/simulation/gz/worlds/
python3 randomiza_trainee.py
```

### 2.3 Workspace ROS 2

```bash
cd ~/ufvision_ws
colcon build --packages-select ufvision_controller --symlink-install
source install/setup.bash
```

## 3. Executando a missão

### Terminal 1 — PX4 + Gazebo (mundo oficial da missão)

```bash
cd ~/PX4-Autopilot
source .venv/bin/activate
PX4_GZ_WORLD=trainee PX4_GZ_MODEL=x500_mono_cam_down make px4_sitl gz_x500
```

Aguarde a mensagem de inicialização completa e o Gazebo abrir com o drone e as 8 plataformas visíveis.

### Terminal 2 — MAVROS + visão + controle, via launch file

```bash
source /opt/ros/jazzy/setup.bash
source ~/ufvision_ws/install/setup.bash
ros2 launch ufvision_controller mission.launch.py alvos:="['Cruz','Circulo','Pentagono']"
```

Troque a lista de `alvos` pelas 3 figuras informadas no momento da avaliação — nomes válidos: `Circulo`, `Triangulo`, `Quadrado`, `Hexagono`, `Pentagono`, `Seta`, `Cruz`, `Estrela`.

**Alternativa manual** (equivalente ao launch file, terminal por terminal — útil para depuração isolada de cada componente):
```bash
# Terminal 2 — MAVROS
ros2 run mavros mavros_node --ros-args -p fcu_url:=udp://:14540@127.0.0.1:14557

# Terminal 3 — bridge de imagem
ros2 run ros_gz_bridge parameter_bridge \
  /world/trainee/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/image@sensor_msgs/msg/Image[gz.msgs.Image

# Terminal 4 — nó de visão
ros2 run ufvision_controller vision_node

# Terminal 5 — nó de controle
ros2 run ufvision_controller offboard_control --ros-args -p alvos:="['Cruz','Circulo','Pentagono']"
```

## 4. Parâmetros principais (`offboard_control_node`)

| Parâmetro | Default | Descrição |
|---|---|---|
| `alvos` | `['Circulo','Quadrado','Hexagono']` | As 3 figuras-alvo, na ordem de pouso — **este é o parâmetro que a comissão deve sobrescrever na avaliação** |
| `deadband_px` | `15` | Tolerância (em pixels) para considerar o alvo centralizado antes de descer |
| `altitude_busca` | `2.5` | Altitude (m) de varredura/busca |
| `altitude_pouso_final` | `0.6` | Altitude (m) na qual o `AUTO.LAND` é acionado |
| `shape_lost_grace_s` | `1.2` | Tempo (s) tolerado sem ver o alvo antes de abortar a aproximação |
| `raio_busca` | `3.5` | Raio (m) do círculo de waypoints de busca |

## 5. Solução de problemas

- **Nenhuma forma detectada:** confirme que as bridges de câmera estão ativas — `ros2 topic list | grep -i image`.
- **`Arming denied` / drone não decola:** o PX4 SITL exige, por padrão, uma aplicação MAVLink identificada como GCS conectada para liberar certas checagens de pré-voo. Se necessário, conecte o QGroundControl em paralelo (porta `14550`) apenas para satisfazer essa checagem — a lógica de missão continua exclusivamente via MAVROS.
- **Simulação trava em "Waiting for Gazebo world":** confirme que os arquivos do mundo e da pasta `models/` (seção 2.2) foram copiados para os dois caminhos corretos dentro de `PX4-Autopilot/Tools/simulation/gz/`.

## 6. Limitações conhecidas

Veja a seção "Limitações Conhecidas" em [`report.md`](./report.md) para os desafios de estabilidade de centralização identificados durante os testes (ambiguidade entre plataformas adjacentes e latência da cadeia câmera→visão→controle sob carga).
