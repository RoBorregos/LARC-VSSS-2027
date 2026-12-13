from typing import Dict, Iterable, List, Optional

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from vsss.control import follow
from vsss.world import Command, Target, Thing
from vsss_msgs.msg import Targets as TargetsMsg

from vsss_ros.conversions import msg_to_target
from vsss_ros.strategy_node import TARGETS_TOPIC, realtime_qos


class ControlNode(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("control_node", **kwargs)
        self.declare_parameter("omni", True)
        self.declare_parameter("targets_timeout_s", 0.2)

        self._omni = self.get_parameter("omni").get_parameter_value().bool_value
        self._timeout_s = self.get_parameter("targets_timeout_s").get_parameter_value().double_value

        self._latest_targets: Dict[int, Target] = {}
        self._last_stamp: Optional[Time] = None

        self._sub = self.create_subscription(
            TargetsMsg,
            TARGETS_TOPIC,
            self._on_targets,
            realtime_qos(),
        )
        self.get_logger().info(
            f"control_node ready (omni={self._omni}, timeout={self._timeout_s}s, topic={TARGETS_TOPIC})"
        )

    def _on_targets(self, msg: TargetsMsg) -> None:
        if msg.header.frame_id and msg.header.frame_id != "field":
            self.get_logger().warning(
                f"Expected frame_id='field', got '{msg.header.frame_id}'. Ignoring message."
            )
            return

        self._latest_targets = {
            t.robot_id: msg_to_target(t) for t in msg.targets
        }
        # Prefer header.stamp when set so pipeline latency is included in staleness.
        if msg.header.stamp.sec == 0 and msg.header.stamp.nanosec == 0:
            self._last_stamp = self.get_clock().now()
        else:
            self._last_stamp = Time.from_msg(msg.header.stamp)

    def is_stale(self) -> bool:
        if self._last_stamp is None:
            return True
        age_s = (self.get_clock().now() - self._last_stamp).nanoseconds * 1e-9
        return age_s > self._timeout_s

    def compute_commands(self, robots_field: Iterable[Thing]) -> List[Command]:
        """Compute field-frame velocity commands for our robots; stop all if targets are stale."""
        robots = list(robots_field)
        if self.is_stale():
            return [Command(id=r.id, vx=0.0, vy=0.0, w=0.0) for r in robots]

        commands: List[Command] = []
        for robot in robots:
            target = self._latest_targets.get(robot.id)
            if target is None:
                commands.append(Command(id=robot.id, vx=0.0, vy=0.0, w=0.0))
            else:
                commands.append(follow(robot, target, self._omni))
        return commands


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ControlNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
