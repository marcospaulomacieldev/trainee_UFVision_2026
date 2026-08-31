"""
mission.launch.py

Sobe todo o lado ROS 2 da Missao Bouncing em um unico comando:
  - MAVROS (ponte MAVLink <-> ROS 2 com o PX4)
  - Bridge da camera (imagem + camera_info, Gazebo -> ROS 2)
  - vision_node (deteccao das figuras por cor)
  - offboard_control_node (maquina de estados de voo)

IMPORTANTE: este launch file NAO substitui o PX4 + Gazebo. Eles precisam
estar rodando ANTES, no terminal separado de sempre (dentro do .venv do
PX4-Autopilot):

    cd ~/PX4-Autopilot
    source .venv/bin/activate
    PX4_GZ_WORLD=trainee PX4_GZ_MODEL=x500_mono_cam_down make px4_sitl gz_x500

Isso e assim de proposito: o PX4 SITL e compilado/executado via seu proprio
sistema de build (fora do ecossistema ROS 2), com um ambiente Python (.venv)
proprio -- misturar isso num launch file ROS 2 tornaria a inicializacao mais
fragil, nao mais simples.

USO (depois do PX4+Gazebo ja estarem rodando):

    ros2 launch ufvision_controller mission.launch.py alvos:="['Cruz','Circulo','Pentagono']"

Se 'alvos' nao for passado, usa o default abaixo.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


CAMERA_IMAGE_TOPIC = (
    "/world/trainee/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/image"
)
CAMERA_INFO_TOPIC = (
    "/world/trainee/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/camera_info"
)


def generate_launch_description():

    alvos_arg = DeclareLaunchArgument(
        "alvos",
        default_value="['Circulo', 'Quadrado', 'Hexagono']",
        description="Lista das 3 figuras-alvo, na ordem de pouso (formato YAML/lista Python)."
    )

    fcu_url_arg = DeclareLaunchArgument(
        "fcu_url",
        default_value="udp://:14540@127.0.0.1:14557",
        description="URL de conexao MAVLink do MAVROS com o PX4 SITL."
    )

    camera_topic_arg = DeclareLaunchArgument(
        "camera_topic",
        default_value=CAMERA_IMAGE_TOPIC,
        description="Topico ROS 2 (ja bridgeado) de onde o vision_node le a imagem."
    )

    # --- MAVROS ---
    # Mesmo comando que rodavamos manualmente no Terminal 2 ao longo de
    # todo o desenvolvimento -- reproduzido aqui como um Node do launch.
    mavros_node = Node(
        package="mavros",
        executable="mavros_node",
        name="mavros",
        output="screen",
        parameters=[{"fcu_url": LaunchConfiguration("fcu_url")}],
    )

    # --- Bridge de imagem (Gazebo -> ROS 2) ---
    camera_image_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="camera_image_bridge",
        output="screen",
        arguments=[
            f"{CAMERA_IMAGE_TOPIC}@sensor_msgs/msg/Image[gz.msgs.Image"
        ],
    )

    # --- Bridge de camera_info (Gazebo -> ROS 2) ---
    # Usada pelo offboard_control_node so para corrigir o centro da imagem
    # caso a resolucao real da camera difira do assumido (nao bloqueante).
    camera_info_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="camera_info_bridge",
        output="screen",
        arguments=[
            f"{CAMERA_INFO_TOPIC}@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo"
        ],
    )

    # --- Vision node ---
    vision_node = Node(
        package="ufvision_controller",
        executable="vision_node",
        name="vision_node",
        output="screen",
        parameters=[{"camera_topic": LaunchConfiguration("camera_topic")}],
    )

    # --- Offboard control node (maquina de estados da missao) ---
    offboard_control_node = Node(
        package="ufvision_controller",
        executable="offboard_control",
        name="offboard_control_node",
        output="screen",
        parameters=[{
            "alvos": LaunchConfiguration("alvos"),
            "cam_info_topic": CAMERA_INFO_TOPIC,
        }],
    )

    return LaunchDescription([
        alvos_arg,
        fcu_url_arg,
        camera_topic_arg,
        mavros_node,
        camera_image_bridge,
        camera_info_bridge,
        vision_node,
        offboard_control_node,
    ])
