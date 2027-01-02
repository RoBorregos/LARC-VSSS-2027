"""ROS 2 bridge for publishing strategy Target goals for multiple VSSS robots."""

import math
from typing import Iterable

from .world import Target

try:
    import rclpy
    from rclpy.node import Node
    from vsss_msgs.msg import Target as TargetMsg
    from vsss_msgs.msg import Targets as TargetsMsg

    _ROS_AVAILABLE = True
except ImportError:
    _ROS_AVAILABLE = False


def target_to_field(target: Target, im_yellow: bool) -> Target:
    """Undo team perspective rotation (180 deg) so Target is in the real FIELD frame."""
    if not im_yellow:
        return target
    theta_field = None
    if target.theta is not None:
        raw = target.theta + math.pi
        theta_field = math.atan2(math.sin(raw), math.cos(raw))
    return Target(
        id=target.id,
        x=-target.x,
        y=-target.y,
        theta=theta_field,
        pass_through=target.pass_through,
        max_speed=target.max_speed,
    )


class MultiRobotTargetsBridge:
    """Publishes vsss_msgs/msg/Targets on /strategy/targets for own robots."""

    def __init__(
        self,
        topic: str = "/strategy/targets",
        node_name: str = "vsss_strategy_targets_bridge",
    ) -> None:
        self.topic = topic
        self.enabled = False
        self._node = None
        self._pub = None

        if not _ROS_AVAILABLE:
            return

        if not rclpy.ok():
            rclpy.init()

        self._node = Node(node_name)
        self._pub = self._node.create_publisher(TargetsMsg, self.topic, 10)
        self.enabled = True

    def publish_targets(self, targets: Iterable[Target], im_yellow: bool = False) -> None:
        """Convert team-perspective Targets to FIELD frame and publish one Targets message."""
        if not self.enabled or self._node is None or self._pub is None:
            return

        msg = TargetsMsg()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.header.frame_id = "field"

        for t in targets:
            field_t = target_to_field(t, im_yellow)
            item = TargetMsg()
            item.robot_id = int(field_t.id)
            item.x = float(field_t.x)
            item.y = float(field_t.y)
            if field_t.theta is None:
                item.has_theta = False
                item.theta = 0.0
            else:
                item.has_theta = True
                item.theta = float(field_t.theta)
            item.pass_through = bool(field_t.pass_through)
            item.max_speed = 0.0 if field_t.max_speed is None else float(field_t.max_speed)
            msg.targets.append(item)

        self._pub.publish(msg)
        rclpy.spin_once(self._node, timeout_sec=0.0)

    def close(self) -> None:
        """Destroy the ROS 2 node and release publisher."""
        if self._node is not None:
            self._node.destroy_node()
            self._node = None
        self._pub = None
        self.enabled = False
