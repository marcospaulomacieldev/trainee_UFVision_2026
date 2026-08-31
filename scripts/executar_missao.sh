
# antes de tudo, rodar o comando abaixo para posicionar as figuras no mundo
cd ~/PX4-Autopilot/Tools/simulation/gz/worlds/
python3 randomiza_trainee.py
# -----------------------------------------------------------------------------
# TERMINAL 1 — PX4 SITL + Gazebo (o drone simulado)
# Usa o .venv do PX4 (empy, pyros-genmsg, kconfiglib, pyyaml)
# -----------------------------------------------------------------------------
cd ~/PX4-Autopilot
source .venv/bin/activate
PX4_GZ_WORLD=trainee_base make px4_sitl gz_x500_mono_cam_down
# TERMINAL 1.2: INICIAL QGROUND
cd ~/Downloads
chmod +x QGroundControl-x86_64.AppImage
./QGroundControl-x86_64.AppImage
# APOS ISSO ESPERAR O SINAL QUE IRA APARECER NO TERMINAL DO PX4 PARA SOMENTE APOS ISSO RODAR OS COMANDOS SEGUINTES -----------------------------------------------------------------------------
# TERMINAL 2 — MAVROS (ponte entre PX4/MAVLink e ROS 2)
# NÃO ativar o .venv do PX4 aqui
# -----------------------------------------------------------------------------
source /opt/ros/jazzy/setup.bash
ros2 run mavros mavros_node --ros-args -p fcu_url:=udp://:14540@127.0.0.1:14557


# -----------------------------------------------------------------------------
# TERMINAL 3 — Nó de missão (ufvision_controller / offboard_control)
# NÃO ativar o .venv do PX4 aqui
# -----------------------------------------------------------------------------
source /opt/ros/jazzy/setup.bash
source ~/ufvision_ws/install/setup.bash
ros2 run ufvision_controller offboard_control


# configuração e ativação da camera
# terminal 4
source /opt/ros/jazzy/setup.bash

ros2 run ros_gz_bridge parameter_bridge \
  /world/trainee/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/image@sensor_msgs/msg/Image[gz.msgs.Image

#terminal 4.1 ver imagem
source /opt/ros/jazzy/setup.bash
ros2 run rqt_image_view rqt_image_view
