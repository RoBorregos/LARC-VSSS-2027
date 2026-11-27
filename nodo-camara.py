import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2 as cv


class CameraNode(Node):
    def __init__(self):
        super().__init__('camera_node')
        self.declare_parameter('device_id', 2)
        self.declare_parameter('frame_rate', 30.0)

        dev = self.get_parameter('device_id').value
        fps = self.get_parameter('frame_rate').value

        self.cap = cv.VideoCapture(dev)
        if not self.cap.isOpened():
            raise RuntimeError(f'No se pudo abrir la cámara {dev}')

        self.bridge = CvBridge()
        self.pub = self.create_publisher(Image, '/camera/image_raw', 10)
        self.create_timer(1.0 / fps, self.tick)

    def tick(self):
        ok, frame = self.cap.read()
        if not ok:
            self.get_logger().warn('Frame no disponible')
            return
        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera'
        self.pub.publish(msg)

    def destroy_node(self):
        self.cap.release()
        super().destroy_node()


def main():
    rclpy.init()
    node = CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()