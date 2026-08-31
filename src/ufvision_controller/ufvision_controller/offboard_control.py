#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import math
import time

from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
from geometry_msgs.msg import PoseStamped, Point
from std_msgs.msg import String
from sensor_msgs.msg import CameraInfo


class OffboardControlNode(Node):

    def __init__(self):
        super().__init__("offboard_control_node")

        self.declare_parameter('alvos', ['Circulo', 'Quadrado', 'Hexagono'])
        self.alvos = self.get_parameter('alvos').value
        self.alvo_atual_idx = 0

        self.declare_parameter('kp_centering', 0.004)
        self.declare_parameter('kp_descending', 0.0025)
        self.declare_parameter('kp_x_mult', 1.0)
        self.declare_parameter('kp_y_mult', 1.0)
        self.kp_centering = self.get_parameter('kp_centering').value
        self.kp_descending = self.get_parameter('kp_descending').value
        self.kp_x_mult = self.get_parameter('kp_x_mult').value
        self.kp_y_mult = self.get_parameter('kp_y_mult').value

        self.declare_parameter('cam_swap_xy', True)
        self.declare_parameter('cam_sign_dx', 1.0)
        self.declare_parameter('cam_sign_dy', 1.0)
        self.cam_swap_xy = self.get_parameter('cam_swap_xy').value
        self.cam_sign_dx = self.get_parameter('cam_sign_dx').value
        self.cam_sign_dy = self.get_parameter('cam_sign_dy').value

        self.declare_parameter('img_width', 640)
        self.declare_parameter('img_height', 480)
        self.img_cx = self.get_parameter('img_width').value / 2.0
        self.img_cy = self.get_parameter('img_height').value / 2.0

        # NOVO: assinatura opcional/nao-bloqueante do CameraInfo, so para
        # corrigir o centro da imagem se a resolucao real for diferente do
        # assumido acima. Se nunca chegar, os defaults continuam valendo --
        # ao contrario da tentativa anterior, isso NUNCA trava a correcao.
        self.caminfo_received = False
        self.declare_parameter(
            'cam_info_topic',
            '/world/trainee/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/camera_info'
        )
        cam_info_topic = self.get_parameter('cam_info_topic').value
        self.caminfo_sub = self.create_subscription(CameraInfo, cam_info_topic, self.caminfo_callback, 10)

        self.declare_parameter('deadband_px', 15)
        self.declare_parameter('max_correcao_m', 0.4)
        self.declare_parameter('altitude_busca', 2.5)
        self.declare_parameter('altitude_pouso_final', 0.6)
        self.declare_parameter('raio_busca', 3.5)
        self.declare_parameter('espera_pos_pouso_s', 5.0)

        # NOVO: tolerancia a perda temporaria do alvo, e timeout de
        # seguranca para a troca de modo AUTO.LAND.
        self.declare_parameter('shape_lost_grace_s', 1.2)
        self.declare_parameter('landing_mode_timeout_s', 8.0)

        self.deadband_px = self.get_parameter('deadband_px').value
        self.max_correcao_m = self.get_parameter('max_correcao_m').value
        self.altitude_busca = self.get_parameter('altitude_busca').value
        self.altitude_pouso_final = self.get_parameter('altitude_pouso_final').value
        self.espera_pos_pouso_s = self.get_parameter('espera_pos_pouso_s').value
        self.shape_lost_grace_s = self.get_parameter('shape_lost_grace_s').value
        self.landing_mode_timeout_s = self.get_parameter('landing_mode_timeout_s').value

        self.get_logger().info(f"Iniciando Missao Bouncing. Alvos: {self.alvos}")

        self.timer = self.create_timer(0.05, self.timer_callback)
        self.last_req = self.get_clock().now()
        self.last_debug_log = self.get_clock().now()
        self.landing_time = 0.0
        self.landing_attempt_start = None
        self.shape_lost_since = None

        self.current_state = State()
        self.current_pose = PoseStamped()
        self.mission_state = "INIT"
        self.offboard_setpoints_counter = 0

        self.waypoints = self.gerar_waypoints_busca(
            raio=self.get_parameter('raio_busca').value,
            altitude=self.altitude_busca,
            num_pontos=12
        )
        self.current_wp_idx = 0

        self.detected_shape = "Nenhum"
        self.target_pixel_x = -1.0
        self.target_pixel_y = -1.0

        # Guardados so para o log de debug -- nao afetam o controle.
        self.last_erro_x = 0.0
        self.last_erro_y = 0.0
        self.last_dx = 0.0
        self.last_dy = 0.0

        qos_best_effort = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST, depth=10)
        qos_reliable = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST, depth=10)

        self.state_sub = self.create_subscription(State, "mavros/state", self.state_callback, qos_reliable)
        self.pose_sub = self.create_subscription(PoseStamped, "mavros/local_position/pose", self.pose_callback, qos_best_effort)
        self.vision_sub = self.create_subscription(String, "/ufvision/detected_shape", self.vision_callback, 10)
        self.pixel_sub = self.create_subscription(Point, "/ufvision/detected_shape_pixel", self.pixel_callback, 10)

        self.local_position_pub = self.create_publisher(PoseStamped, "mavros/setpoint_position/local", qos_best_effort)

        self.arming_client = self.create_client(CommandBool, "/mavros/cmd/arming")
        while not self.arming_client.wait_for_service(timeout_sec=5):
            self.get_logger().info("Esperando servico /mavros/cmd/arming...")

        self.set_mode_client = self.create_client(SetMode, "/mavros/set_mode")
        while not self.set_mode_client.wait_for_service(timeout_sec=5):
            self.get_logger().info("Esperando servico /mavros/set_mode...")

    # ------------------------------------------------------------------
    # Utilitarios
    # ------------------------------------------------------------------

    def gerar_waypoints_busca(self, raio, altitude, num_pontos):
        pts = [(0.0, 0.0, altitude)]
        passo = (2 * math.pi) / num_pontos
        for i in range(num_pontos):
            pts.append((raio * math.cos(passo * i), raio * math.sin(passo * i), altitude))
        return pts

    def state_callback(self, msg):
        self.current_state = msg

    def pose_callback(self, msg):
        self.current_pose = msg

    def vision_callback(self, msg):
        self.detected_shape = msg.data

    def pixel_callback(self, msg):
        self.target_pixel_x = msg.x
        self.target_pixel_y = msg.y

    def caminfo_callback(self, msg: CameraInfo):
        if not self.caminfo_received:
            self.caminfo_received = True
            assumido_w, assumido_h = int(self.img_cx * 2), int(self.img_cy * 2)
            if msg.width != assumido_w or msg.height != assumido_h:
                self.get_logger().warn(
                    f"Resolucao real da camera ({msg.width}x{msg.height}) difere do "
                    f"assumido ({assumido_w}x{assumido_h}). Corrigindo centro da imagem "
                    f"-- isso pode explicar um vies de centralizacao que voce estava vendo."
                )
            self.img_cx = msg.width / 2.0
            self.img_cy = msg.height / 2.0

    def calcula_distancia(self, alvo_x, alvo_y, alvo_z):
        dx = alvo_x - self.current_pose.pose.position.x
        dy = alvo_y - self.current_pose.pose.position.y
        dz = alvo_z - self.current_pose.pose.position.z
        return math.sqrt(dx**2 + dy**2 + dz**2)

    def pegar_yaw(self, q):
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def controlador_proporcional(self, kp):
        erro_x_pixel = self.img_cx - self.target_pixel_x
        erro_y_pixel = self.img_cy - self.target_pixel_y

        dx_body = kp * (erro_y_pixel if self.cam_swap_xy else erro_x_pixel) * self.cam_sign_dx
        dy_body = kp * (erro_x_pixel if self.cam_swap_xy else erro_y_pixel) * self.cam_sign_dy

        # NOVO: multiplicadores independentes por eixo, para afinar sem
        # desequilibrar o ganho geral.
        dx_body *= self.kp_x_mult
        dy_body *= self.kp_y_mult

        yaw = self.pegar_yaw(self.current_pose.pose.orientation)
        dx_world = dx_body * math.cos(yaw) - dy_body * math.sin(yaw)
        dy_world = dx_body * math.sin(yaw) + dy_body * math.cos(yaw)

        dx_world = max(-self.max_correcao_m, min(self.max_correcao_m, dx_world))
        dy_world = max(-self.max_correcao_m, min(self.max_correcao_m, dy_world))

        self.last_erro_x, self.last_erro_y = erro_x_pixel, erro_y_pixel
        self.last_dx, self.last_dy = dx_world, dy_world

        return dx_world, dy_world, erro_x_pixel, erro_y_pixel

    def esta_centralizado(self, erro_x_pixel, erro_y_pixel):
        return abs(erro_x_pixel) < self.deadband_px and abs(erro_y_pixel) < self.deadband_px

    def publica_offboard_e_arm(self):
        if self.mission_state in ["LANDING", "WAITING", "DONE"]:
            return
        if self.offboard_setpoints_counter < 100:
            self.offboard_setpoints_counter += 1
            return
        now = self.get_clock().now()
        if (now - self.last_req).nanoseconds / 1e9 > 2.0:
            if self.current_state.mode != "OFFBOARD":
                req = SetMode.Request(custom_mode='OFFBOARD')
                self.set_mode_client.call_async(req)
                self.last_req = now
            elif not self.current_state.armed:
                req = CommandBool.Request(value=True)
                self.arming_client.call_async(req)
                self.last_req = now

    def log_debug_periodico(self):
        now = self.get_clock().now()
        if (now - self.last_debug_log).nanoseconds / 1e9 > 2.0:
            self.last_debug_log = now
            self.get_logger().info(
                f"[DEBUG] estado={self.mission_state} alvo={self.alvos[self.alvo_atual_idx]} "
                f"visto={self.detected_shape} pixel=({self.target_pixel_x:.0f},{self.target_pixel_y:.0f}) "
                f"erro_px=({self.last_erro_x:.0f},{self.last_erro_y:.0f}) correcao_m=({self.last_dx:.3f},{self.last_dy:.3f}) "
                f"pos=({self.current_pose.pose.position.x:.2f},{self.current_pose.pose.position.y:.2f},"
                f"{self.current_pose.pose.position.z:.2f}) modo={self.current_state.mode} armado={self.current_state.armed}"
            )

    # ------------------------------------------------------------------
    # Loop principal
    # ------------------------------------------------------------------

    def timer_callback(self):
        if not self.current_state.connected or self.mission_state == "DONE":
            return

        self.log_debug_periodico()

        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        alvo_procurado = self.alvos[self.alvo_atual_idx]

        if self.mission_state in ["INIT", "TAKEOFF"]:
            wx, wy, wz = self.waypoints[self.current_wp_idx]
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = wx, wy, wz

            if self.current_state.mode == "OFFBOARD" and self.current_state.armed:
                if self.calcula_distancia(wx, wy, wz) < 0.3:
                    self.get_logger().info(f"Decolagem concluida. Buscando alvo {self.alvo_atual_idx + 1}: {alvo_procurado}")
                    self.mission_state = "SEARCHING"

        elif self.mission_state == "SEARCHING":
            if self.detected_shape == alvo_procurado:
                self.get_logger().info(f"{alvo_procurado} avistado! Iniciando centralizacao.")
                self.shape_lost_since = None
                self.mission_state = "CENTERING"
            else:
                wx, wy, wz = self.waypoints[self.current_wp_idx]
                pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = wx, wy, wz
                if self.calcula_distancia(wx, wy, wz) < 0.3:
                    self.current_wp_idx = (self.current_wp_idx + 1) % len(self.waypoints)

        elif self.mission_state == "CENTERING":
            if self.detected_shape != alvo_procurado:
                if not self._trata_perda_de_alvo(pose, proximo_estado_se_recuperar="SEARCHING", volta_para_busca_direto=True):
                    return  # ja tratou (pose preenchida) -- so publica
            else:
                self.shape_lost_since = None
                dx, dy, erro_x, erro_y = self.controlador_proporcional(self.kp_centering)
                if self.esta_centralizado(erro_x, erro_y):
                    self.get_logger().info("Centralizado! Iniciando descida.")
                    self.mission_state = "DESCENDING"
                    pose.pose.position = self.current_pose.pose.position
                else:
                    pose.pose.position.x = self.current_pose.pose.position.x + dx
                    pose.pose.position.y = self.current_pose.pose.position.y + dy
                    pose.pose.position.z = self.altitude_busca

        elif self.mission_state == "DESCENDING":
            if self.detected_shape != alvo_procurado:
                if not self._trata_perda_de_alvo(pose, proximo_estado_se_recuperar="RECOVERING", volta_para_busca_direto=False):
                    self.local_position_pub.publish(pose)
                    self.publica_offboard_e_arm()
                    return
            else:
                self.shape_lost_since = None
                dx, dy, erro_x, erro_y = self.controlador_proporcional(self.kp_descending)
                pose.pose.position.x = self.current_pose.pose.position.x + dx
                pose.pose.position.y = self.current_pose.pose.position.y + dy
                pose.pose.position.z = max(self.altitude_pouso_final, self.current_pose.pose.position.z - 0.06)

                if self.current_pose.pose.position.z <= self.altitude_pouso_final + 0.1:
                    self.get_logger().info("Altitude minima de aproximacao atingida. Acionando AUTO.LAND.")
                    self.mission_state = "LANDING"
                    self.landing_attempt_start = None

        elif self.mission_state == "RECOVERING":
            # NOVO: perdeu o alvo por tempo demais durante a descida --
            # sobe de volta pra altitude de busca (em vez de continuar
            # descendo as cegas ou travar) e retoma a varredura normal.
            pose.pose.position.x = self.current_pose.pose.position.x
            pose.pose.position.y = self.current_pose.pose.position.y
            pose.pose.position.z = self.altitude_busca
            if abs(self.current_pose.pose.position.z - self.altitude_busca) < 0.3:
                self.get_logger().info("Altitude de busca recuperada. Retomando varredura.")
                self.mission_state = "SEARCHING"

        elif self.mission_state == "LANDING":
            pose.pose.position = self.current_pose.pose.position
            if self.landing_attempt_start is None:
                self.landing_attempt_start = time.time()
            tempo_tentando = time.time() - self.landing_attempt_start

            now = self.get_clock().now()
            if (now - self.last_req).nanoseconds / 1e9 > 2.0:
                if self.current_state.mode != "AUTO.LAND":
                    req = SetMode.Request(custom_mode='AUTO.LAND')
                    self.set_mode_client.call_async(req)
                    self.last_req = now
                    if tempo_tentando > self.landing_mode_timeout_s:
                        self.get_logger().error(
                            f"AUTO.LAND nao confirmado ha {tempo_tentando:.0f}s! Isso pode ser a mesma "
                            f"checagem de saude do PX4 (tipo 'No connection to the GCS') que ja vimos "
                            f"bloquear o arm antes. Rode 'commander check' no console do PX4 para confirmar."
                        )
                elif not self.current_state.armed:
                    self.get_logger().info(f"POUSO CONFIRMADO no alvo: {alvo_procurado} (rotores parados).")
                    self.landing_attempt_start = None
                    self.alvo_atual_idx += 1
                    if self.alvo_atual_idx >= len(self.alvos):
                        self.get_logger().info("MISSAO BOUNCING COMPLETA!")
                        self.mission_state = "DONE"
                        return
                    self.landing_time = time.time()
                    self.current_wp_idx = 0
                    self.get_logger().info(f"Aguardando {self.espera_pos_pouso_s}s antes do proximo alvo...")
                    self.mission_state = "WAITING"

        elif self.mission_state == "WAITING":
            pose.pose.position = self.current_pose.pose.position
            if time.time() - self.landing_time > self.espera_pos_pouso_s:
                self.offboard_setpoints_counter = 0
                self.mission_state = "TAKEOFF"

        self.local_position_pub.publish(pose)
        self.publica_offboard_e_arm()

    def _trata_perda_de_alvo(self, pose, proximo_estado_se_recuperar, volta_para_busca_direto):
        """
        Chamado quando o alvo some da visao em CENTERING ou DESCENDING.
        Enquanto dentro do periodo de graca (shape_lost_grace_s), so
        congela a posicao (nao desiste ainda -- pode ser oclusao momentanea).
        Se exceder a graca, decide para onde ir: direto pra SEARCHING
        (perda em CENTERING, ainda em altitude segura) ou via RECOVERING
        (perda em DESCENDING, precisa subir antes de tentar de novo).
        Retorna False se ja publicou a pose e tratou tudo (chamador so
        precisa dar return); True se o chamador deve seguir o fluxo normal.
        """
        if self.shape_lost_since is None:
            self.shape_lost_since = time.time()

        perdido_ha = time.time() - self.shape_lost_since

        if perdido_ha > self.shape_lost_grace_s:
            self.get_logger().warn(
                f"Perdeu o alvo ha mais de {self.shape_lost_grace_s}s. Abortando aproximacao atual."
            )
            self.shape_lost_since = None
            if volta_para_busca_direto:
                wx, wy, wz = self.waypoints[self.current_wp_idx]
                pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = wx, wy, wz
            self.mission_state = proximo_estado_se_recuperar
            return True  # segue o fluxo normal (SEARCHING cuida do resto no proximo ciclo)
        else:
            # Ainda dentro da graca -- so mantem a posicao atual.
            pose.pose.position = self.current_pose.pose.position
            return True


def main(args=None):
    rclpy.init(args=args)
    node = OffboardControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
