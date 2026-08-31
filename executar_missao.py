#!/usr/bin/env python3

import subprocess
import time


def abrir_terminal(titulo, comando):
    subprocess.Popen([
        "gnome-terminal",
        "--tab",          # <-- Flag adicionada para forçar abertura em nova aba
        "--title", titulo,
        "--",
        "bash",
        "-c",
        f"{comando}; exec bash"
    ])


# ============================================================
# 1. RANDOMIZAR AS FIGURAS
# ============================================================

print("[1/6] Randomizando as figuras...")

subprocess.run(
    [
        "bash",
        "-c",
        """
        cd ~/PX4-Autopilot/Tools/simulation/gz/worlds/
        python3 randomiza_trainee.py
        """
    ],
    check=True
)


# ============================================================
# 2. TERMINAL 1 — PX4 + GAZEBO
# ============================================================

print("[2/6] Abrindo PX4 + Gazebo...")

abrir_terminal(
    "PX4 + Gazebo",
    """
    cd ~/PX4-Autopilot
    source .venv/bin/activate

    PX4_GZ_WORLD=trainee make px4_sitl gz_x500_mono_cam_down
    """
)


# ============================================================
# 3. QGROUNDCONTROL
# ============================================================

print("[3/6] Abrindo QGroundControl...")

time.sleep(15)

abrir_terminal(
    "QGroundControl",
    """
    cd ~/Downloads
    chmod +x QGroundControl-x86_64.AppImage
    ./QGroundControl-x86_64.AppImage
    """
)


# ============================================================
# 4. AGUARDAR PX4
# ============================================================

print()
print("============================================================")
print(" PX4 foi iniciado.")
print(" Aguarde o sinal/mensagem de inicialização no terminal")
print(" do PX4 antes de continuar.")
print("============================================================")
print()
time.sleep(15)
input("Pressione ENTER quando o PX4 estiver pronto...")


# ============================================================
# 5. MAVROS
# ============================================================

print("[4/6] Iniciando MAVROS...")

abrir_terminal(
    "MAVROS",
    """
    source /opt/ros/jazzy/setup.bash

    ros2 run mavros mavros_node \
        --ros-args \
        -p fcu_url:=udp://:14540@127.0.0.1:14557
    """
)


# ============================================================
# 6. NÓ DE VISÃO (VISION NODE)
# ============================================================

print("[5/6] Iniciando vision_node...")

time.sleep(15)

abrir_terminal(
    "Vision Node",
    """
    source /opt/ros/jazzy/setup.bash
    source ~/ufvision_ws/install/setup.bash

    ros2 run ufvision_controller vision_node --ros-args -p camera_topic:='/world/trainee/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/image'
    """
)
# ============================================================
# 7. CAMERA BRIDGE
# ============================================================

print("Iniciando bridge da câmera...")

time.sleep(15)

abrir_terminal(
    "Camera Bridge",
    """
    source /opt/ros/jazzy/setup.bash

    ros2 run ros_gz_bridge parameter_bridge \
      '/world/trainee/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/image@sensor_msgs/msg/Image[gz.msgs.Image'
    """
)


# ============================================================
# 8. RQT IMAGE VIEW
# ============================================================

print("Abrindo visualização da câmera (Debug)...")

time.sleep(15)

abrir_terminal(
    "Camera View",
    """
    source /opt/ros/jazzy/setup.bash

    ros2 run rqt_image_view rqt_image_view /ufvision/vision_debug
    """
)

# ============================================================
# 9. NÓ DA MISSÃO (OFFBOARD CONTROL)
# ============================================================

print("[6/6] Iniciando offboard_control...")

time.sleep(15)

abrir_terminal(
    "UFVision Controller",
    """
    source /opt/ros/jazzy/setup.bash
    source ~/ufvision_ws/install/setup.bash

    ros2 run ufvision_controller offboard_control --ros-args -p alvos:="['Cruz', 'Circulo', 'Pentagono']"
    """
)




print()
print("============================================================")
print(" MISSÃO INICIADA")
print("============================================================")
# ============================================================
# 10. ENCERRAR MISSÃO (CLEANUP)
# ============================================================

print()
input("Pressione ENTER nesta aba para encerrar a missão e limpar a memória...")
print("Encerrando processos (PX4, Gazebo, ROS 2, MAVROS)...")

# O pkill -f busca os processos ativos pelos nomes e os encerra
subprocess.run([
    "bash",
    "-c",
    "pkill -f 'px4_sitl' ; pkill -f 'gz' ; pkill -f 'ros2' ; pkill -f 'mavros'"
])

print("Processos encerrados com sucesso! Você já pode fechar a janela com as abas no 'X'.")
