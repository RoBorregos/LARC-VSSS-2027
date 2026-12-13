import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from vsss.strategies import STRATEGIES
from vsss.world import Target, World
from vsss_msgs.msg import Targets as TargetsMsg

from vsss_ros.conversions import targets_to_msg

TARGETS_TOPIC = "/strategy/targets"


def realtime_qos() -> QoSProfile:
    # Keep only the latest frame so control never executes stale queued targets.
    return QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )


class StrategyNode(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("strategy_node", **kwargs)
        self.declare_parameter("strategy", "basic")
        self.declare_parameter("team", "blue")

        strategy_name = self.get_parameter("strategy").get_parameter_value().string_value
        team = self.get_parameter("team").get_parameter_value().string_value
        if strategy_name not in STRATEGIES:
            raise ValueError(f"Unknown strategy '{strategy_name}'. Available: {list(STRATEGIES)}")

        self._strategy = STRATEGIES[strategy_name]()
        self._im_yellow = team == "yellow"
        self._pub = self.create_publisher(TargetsMsg, TARGETS_TOPIC, realtime_qos())
        self.get_logger().info(
            f"strategy_node ready (strategy={strategy_name}, team={team}, topic={TARGETS_TOPIC})"
        )

    def publish_from_world(self, world: World) -> None:
        """Run strategy on the latest World snapshot and publish Targets in field frame."""
        actions = self._strategy.decide(world)
        targets = [a for a in actions if isinstance(a, Target)]
        msg = targets_to_msg(
            targets=targets,
            stamp=self.get_clock().now().to_msg(),
            im_yellow=self._im_yellow,
        )
        self._pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = StrategyNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
