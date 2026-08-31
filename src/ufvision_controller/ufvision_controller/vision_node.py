#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from geometry_msgs.msg import Point
from cv_bridge import CvBridge
import cv2
import numpy as np

class VisionNode(Node):
    def __init__(self):
        super().__init__('vision_node')
        
        # Parâmetro para o tópico da câmera, cumprindo o edital de configuração dinâmica
        self.declare_parameter('camera_topic', '/camera/image_raw')
        camera_topic = self.get_parameter('camera_topic').get_parameter_value().string_value
        
        self.subscription = self.create_subscription(Image, camera_topic, self.image_callback, 10)
            
        # Publicadores: Forma (String), Centroide em pixels (Point) e Imagem de Debug (Image)
        self.shape_pub = self.create_publisher(String, '/ufvision/detected_shape', 10)
        self.pixel_pub = self.create_publisher(Point, '/ufvision/detected_shape_pixel', 10)
        self.debug_pub = self.create_publisher(Image, '/ufvision/vision_debug', 10)
        
        self.bridge = CvBridge()
        
        # Mapeamento HSV baseado nas cores sólidas extraídas
        # H (0-179), S e V (0-255). Margem no S e V para tolerar a iluminação do Gazebo.
        self.color_ranges = {
            'Circulo':      ((110, 150, 150), (130, 255, 255)), # Azul puro
            'Cruz':         ((140, 150, 150), (160, 255, 255)), # Magenta
            'Estrela':      ((50, 150, 50),   (70, 255, 200)),  # Verde
            'Hexagono':     ((0, 150, 150),   (10, 255, 255)),  # Vermelho puro
            'Pentagono':    ((0, 150, 50),    (10, 255, 150)),  # Vermelho escuro (Maroon)
            'Quadrado':     ((0, 150, 20),    (10, 255, 70)),   # Marrom bem escuro
            'Seta':         ((5, 150, 150),   (20, 255, 255)),  # Laranja
            'Triangulo':    ((100, 150, 50),  (115, 255, 120))  # Azul marinho escuro
        }
        
        self.get_logger().info("Vision Node iniciado. Operando por classificação de cor HSV.")

    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.get_logger().error(f"Erro no cv_bridge: {e}")
            return

        hsv_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        
        detected_shape_name = "Nenhum"
        best_contour = None
        max_area = 0
        
        for shape_name, (lower, upper) in self.color_ranges.items():
            lower_bound = np.array(lower)
            upper_bound = np.array(upper)
            
            mask = cv2.inRange(hsv_image, lower_bound, upper_bound)
            
            # Operação morfológica para limpar ruídos da textura do chão
            kernel = np.ones((5,5), np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            
            for contour in contours:
                area = cv2.contourArea(contour)
                # Ignora pequenas manchas. Ajuste este valor se o drone voar muito alto.
                if area > 1000 and area > max_area:
                    max_area = area
                    best_contour = contour
                    detected_shape_name = shape_name

        if best_contour is not None:
            # Cálculo dos momentos espaciais para achar o centroide exato
            M = cv2.moments(best_contour)
            if M['m00'] > 0:
                cx = int(M['m10'] / M['m00'])
                cy = int(M['m01'] / M['m00'])
                
                msg_str = String()
                msg_str.data = detected_shape_name
                self.shape_pub.publish(msg_str)
                
                msg_point = Point()
                msg_point.x = float(cx)
                msg_point.y = float(cy)
                msg_point.z = 0.0 
                self.pixel_pub.publish(msg_point)
                
                cv2.drawContours(cv_image, [best_contour], -1, (0, 255, 0), 3)
                cv2.circle(cv_image, (cx, cy), 5, (0, 0, 255), -1)
                cv2.putText(cv_image, detected_shape_name, (cx - 20, cy - 20), 
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)

        try:
            debug_msg = self.bridge.cv2_to_imgmsg(cv_image, "bgr8")
            self.debug_pub.publish(debug_msg)
        except Exception as e:
            self.get_logger().error(f"Erro no debug pub: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
