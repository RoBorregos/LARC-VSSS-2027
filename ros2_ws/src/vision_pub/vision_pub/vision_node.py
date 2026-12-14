import rclpy
from rclpy.node import Node
from main import detectar_objetos
from std_msgs.msg import String

class vision_talker(Node):

    def __init__(self):
        super().__init__('vision_talker')
        self.publisher_ = self.create_publisher(String, 'topic', 10)
        timer_period = 0.5  # seconds
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.i = 0

    def timer_callback(self):
        msg = String()
        msg.data = 'Hello World: %d' % self.i
        self.publisher_.publish(msg)
        self.get_logger().info('Publishing: "%s"' % msg.data)
        self.i += 1


def main(args=None):
    rclpy.init(args=args)

    vision_talker = vision_talker()

    rclpy.spin(vision_talker)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    vision_talker.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()