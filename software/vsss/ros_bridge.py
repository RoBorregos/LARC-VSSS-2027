"""ROS 2 bridge for publishing velocity commands for multiple VSSS robots."""

from typing import Iterable, Mapping, Tuple

try:
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.node import Node

    _ROS_AVAILABLE = True
except ImportError:
    _ROS_AVAILABLE = False


class MultiRobotCmdVelBridge:
    """Publishes geometry_msgs/Twist (vx, vy, wz) for up to three robots."""

    def __init__(
        self,
        robot_ids: Iterable[int] = (0, 1, 2),
        topic_prefix: str = "/robot_",
        topic_suffix: str = "/cmd_vel",
        node_name: str = "vsss_multi_robot_cmd_vel_bridge",
    ) -> None:
        self.robot_ids = tuple(robot_ids)
        self.topic_prefix = topic_prefix
        self.topic_suffix = topic_suffix
        self.enabled = False
        self._node = None
        self._pubs: dict[int, object] = {}

        if not _ROS_AVAILABLE:
            return

        if not rclpy.ok():
            rclpy.init()

        self._node = Node(node_name)
        for robot_id in self.robot_ids:
            topic = f"{self.topic_prefix}{robot_id}{self.topic_suffix}"
            self._pubs[robot_id] = self._node.create_publisher(Twist, topic, 10)
        self.enabled = True

    def publish_cmd_vel(self, robot_id: int, vx: float, vy: float, wz: float) -> None:
        """Publish a Twist command for a single robot id."""
        if not self.enabled or self._node is None:
            return
        pub = self._pubs.get(robot_id)
        if pub is None:
            return
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = float(wz)
        pub.publish(msg)
        rclpy.spin_once(self._node, timeout_sec=0.0)

    def publish_all(self, commands_by_id: Mapping[int, Tuple[float, float, float]]) -> None:
        """Publish (vx, vy, wz) tuples for all available robot ids."""
        if not self.enabled or self._node is None:
            return
        for robot_id in self.robot_ids:
            if robot_id not in commands_by_id:
                continue
            vx, vy, wz = commands_by_id[robot_id]
            pub = self._pubs.get(robot_id)
            if pub is None:
                continue
            msg = Twist()
            msg.linear.x = float(vx)
            msg.linear.y = float(vy)
            msg.angular.z = float(wz)
            pub.publish(msg)
        rclpy.spin_once(self._node, timeout_sec=0.0)

    def close(self) -> None:
        """Destroy the ROS 2 node and release publishers."""
        if self._node is not None:
            self._node.destroy_node()
            self._node = None
        self._pubs.clear()
        self.enabled = False
