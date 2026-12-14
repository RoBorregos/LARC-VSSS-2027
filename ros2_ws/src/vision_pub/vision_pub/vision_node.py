import json
from pathlib import Path

import cv2 as cv
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

from vision_pub.detectores import _crear_detector_aruco
from vision_pub.main import dibujar, detectar_objetos

ARCHIVO_CONFIG = Path(get_package_share_directory('vision_pub')) / 'thresholds-vision.yaml'
CLAVES_HSV = ['hmin', 'hmax', 'smin', 'smax', 'vmin', 'vmax']
FPS = 30.0


class VisionTalker(Node):

    def __init__(self):
        super().__init__('vision_talker')

        with open(ARCHIVO_CONFIG) as f:
            self.config = yaml.safe_load(f)
        self.umbrales = {k: self.config[k] for k in CLAVES_HSV}

        self.cap = cv.VideoCapture(self.config['camera_id'])
        self.cap.set(cv.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv.CAP_PROP_FRAME_HEIGHT, 480)
        if not self.cap.isOpened():
            raise RuntimeError(f"No se pudo abrir la cámara {self.config['camera_id']}")

        self.detectar_marcadores = _crear_detector_aruco()
        self.bridge = CvBridge()
        self.publisher_ = self.create_publisher(String, 'vision/detecciones', 10)
        self.pub_imagen = self.create_publisher(Image, 'vision/imagen', 10)
        self.create_timer(1.0 / FPS, self.timer_callback)

    def timer_callback(self):
        ok, frame = self.cap.read()
        if not ok:
            self.get_logger().warn('Frame no disponible')
            return

        objetos, _ = detectar_objetos(frame, self.umbrales, self.config,
                                      self.detectar_marcadores)

        # Datos de detección
        lista = [
            {'tipo': fuente, 'texto': texto, 'bbox': [x0, y0, x1, y1],
             'centro': [(x0 + x1) // 2, (y0 + y1) // 2]}
            for x0, y0, x1, y1, fuente, texto in objetos
        ]
        msg = String()
        msg.data = json.dumps({'objetos': lista})
        self.publisher_.publish(msg)

        # Imagen con las detecciones dibujadas, para visualizarla
        anotada = frame.copy()
        for x0, y0, x1, y1, fuente, texto in objetos:
            dibujar(anotada, (x0, y0, x1, y1), fuente, texto)
        img_msg = self.bridge.cv2_to_imgmsg(anotada, encoding='bgr8')
        img_msg.header.stamp = self.get_clock().now().to_msg()
        img_msg.header.frame_id = 'camara'
        self.pub_imagen.publish(img_msg)


def main(args=None):
    rclpy.init(args=args)
    nodo = VisionTalker()
    try:
        rclpy.spin(nodo)
    finally:
        nodo.cap.release()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()