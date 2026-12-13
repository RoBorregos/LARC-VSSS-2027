try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    _ROS_AVAILABLE = True
except ImportError:
    _ROS_AVAILABLE = False


class CmdVelBridge:
    def __init__(self, topic: str = "/robot_0/cmd_vel", node_name: str = "vsss_strategy_bridge"):
        self.enabled = False
        self._node = None
        self._pub = None

        if not _ROS_AVAILABLE:
            return

        if not rclpy.ok():
            rclpy.init()

        self._node = Node(node_name)
        self._pub = self._node.create_publisher(Twist, topic, 10)
        self.enabled = True

    def publish_cmd_vel(self, vx: float, vy: float, wz: float):
        if not self.enabled or self._pub is None:
            return
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = float(wz)
        self._pub.publish(msg)
        rclpy.spin_once(self._node, timeout_sec=0.0)

    def close(self):
        if self._node is not None:
            self._node.destroy_node()
            self._node = None
        self.enabled = False
