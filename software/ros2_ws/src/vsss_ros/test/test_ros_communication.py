import math
import time

import pytest
import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter

from vsss.world import Target, Thing, World
from vsss_msgs.msg import Target as TargetMsg
from vsss_msgs.msg import Targets as TargetsMsg
from vsss_ros.control_node import ControlNode
from vsss_ros.conversions import msg_to_target, target_to_msg, targets_to_msg
from vsss_ros.strategy_node import TARGETS_TOPIC, StrategyNode, realtime_qos


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    rclpy.init()
    yield
    rclpy.try_shutdown()


def _wait_for_condition(executor: SingleThreadedExecutor, predicate, timeout_s: float = 2.0) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        executor.spin_once(timeout_sec=0.02)
    return predicate()


def _sample_world() -> World:
    """World in team perspective (attacking toward +x)."""
    return World(
        ball=Thing(x=0.0, y=0.0, theta=0.0, vx=0.0, vy=0.0, w=0.0, id=-1),
        mine=[
            Thing(x=-0.20, y=0.0, theta=0.0, vx=0.0, vy=0.0, w=0.0, id=0),
            Thing(x=-0.40, y=-0.20, theta=0.0, vx=0.0, vy=0.0, w=0.0, id=1),
            Thing(x=-0.65, y=0.0, theta=90.0, vx=0.0, vy=0.0, w=0.0, id=2),
        ],
        rivals=[
            Thing(x=0.65, y=0.05, theta=180.0, vx=0.0, vy=0.0, w=0.0, id=2),
        ],
        length=1.50,
        width=1.30,
        goal_width=0.40,
        omni=True,
        time=0.0,
    )


# --- Unit tests: conversions & team/field perspective ---

def test_blue_target_roundtrip():
    target = Target(id=0, x=0.30, y=-0.20, theta=0.50, pass_through=True, max_speed=0.60)
    msg = target_to_msg(target, im_yellow=False)
    recovered = msg_to_target(msg)

    assert msg.robot_id == 0
    assert msg.has_theta is True
    assert recovered.id == target.id
    assert math.isclose(recovered.x, target.x, abs_tol=1e-5)
    assert math.isclose(recovered.y, target.y, abs_tol=1e-5)
    assert math.isclose(recovered.theta, target.theta, abs_tol=1e-5)
    assert recovered.pass_through is True
    assert math.isclose(recovered.max_speed, target.max_speed, abs_tol=1e-5)


def test_yellow_target_rotates_180_to_field_frame():
    target = Target(id=1, x=0.40, y=-0.25, theta=0.50, pass_through=False, max_speed=None)
    msg = target_to_msg(target, im_yellow=True)
    recovered = msg_to_target(msg)

    expected_theta = math.atan2(math.sin(0.50 + math.pi), math.cos(0.50 + math.pi))
    assert math.isclose(msg.x, -0.40, abs_tol=1e-5)
    assert math.isclose(msg.y, 0.25, abs_tol=1e-5)
    assert msg.has_theta is True
    assert math.isclose(msg.theta, expected_theta, abs_tol=1e-5)
    assert msg.max_speed == 0.0
    assert recovered.max_speed is None


def test_none_theta_never_uses_nan():
    target = Target(id=2, x=-0.60, y=0.10, theta=None, pass_through=False, max_speed=None)
    msg = target_to_msg(target, im_yellow=True)
    recovered = msg_to_target(msg)

    assert msg.has_theta is False
    assert not math.isnan(msg.theta)
    assert msg.theta == 0.0
    assert recovered.theta is None


def test_targets_msg_sets_field_frame():
    stamp = TimeMsg(sec=10, nanosec=250)
    msg = targets_to_msg([Target(id=0, x=0.1, y=0.2)], stamp=stamp, im_yellow=False)
    assert msg.header.frame_id == "field"
    assert msg.header.stamp.sec == 10
    assert len(msg.targets) == 1


# --- Integration tests: real ROS 2 pub/sub over /strategy/targets ---

def test_pubsub_strategy_to_control_yellow_no_double_rotation():
    strategy = StrategyNode(
        parameter_overrides=[
            Parameter("strategy", Parameter.Type.STRING, "basic"),
            Parameter("team", Parameter.Type.STRING, "yellow"),
        ]
    )
    control = ControlNode(
        parameter_overrides=[
            Parameter("omni", Parameter.Type.BOOL, True),
            Parameter("targets_timeout_s", Parameter.Type.DOUBLE, 0.5),
        ]
    )
    executor = SingleThreadedExecutor()
    executor.add_node(strategy)
    executor.add_node(control)

    try:
        assert _wait_for_condition(executor, lambda: strategy._pub.get_subscription_count() > 0)

        # Strategy sees team frame (striker at x=-0.20, ball at x=0.0 -> attacks +x).
        strategy.publish_from_world(_sample_world())
        assert _wait_for_condition(executor, lambda: not control.is_stale())

        # Control sees real field frame: yellow striker is rotated 180 deg (x=+0.20, theta=180).
        robots_field = [
            Thing(x=0.20, y=0.0, theta=180.0, vx=0.0, vy=0.0, w=0.0, id=0),
            Thing(x=0.40, y=0.20, theta=180.0, vx=0.0, vy=0.0, w=0.0, id=1),
            Thing(x=0.65, y=0.0, theta=270.0, vx=0.0, vy=0.0, w=0.0, id=2),
        ]
        commands = {c.id: c for c in control.compute_commands(robots_field)}

        # In field frame, yellow must move toward -x (toward the ball at x=0.0).
        assert commands[0].vx < -0.05
    finally:
        executor.shutdown()
        strategy.destroy_node()
        control.destroy_node()


def test_watchdog_stops_robots_after_timeout():
    publisher_node = Node("test_watchdog_pub")
    pub = publisher_node.create_publisher(TargetsMsg, TARGETS_TOPIC, realtime_qos())
    control = ControlNode(
        parameter_overrides=[
            Parameter("omni", Parameter.Type.BOOL, True),
            Parameter("targets_timeout_s", Parameter.Type.DOUBLE, 0.15),
        ]
    )
    executor = SingleThreadedExecutor()
    executor.add_node(publisher_node)
    executor.add_node(control)

    try:
        assert _wait_for_condition(executor, lambda: pub.get_subscription_count() > 0)

        msg = TargetsMsg()
        msg.header.frame_id = "field"
        msg.header.stamp = publisher_node.get_clock().now().to_msg()
        t = TargetMsg()
        t.robot_id = 0
        t.x = 0.50
        t.y = 0.0
        t.has_theta = False
        msg.targets = [t]
        pub.publish(msg)

        assert _wait_for_condition(executor, lambda: not control.is_stale())

        robots_field = [Thing(x=0.0, y=0.0, theta=0.0, vx=0.0, vy=0.0, w=0.0, id=0)]
        active_cmds = control.compute_commands(robots_field)
        assert active_cmds[0].vx > 0.1

        # Wait past the 150 ms timeout and verify safety stop.
        time.sleep(0.20)
        assert control.is_stale() is True
        stopped_cmds = control.compute_commands(robots_field)
        assert (stopped_cmds[0].vx, stopped_cmds[0].vy, stopped_cmds[0].w) == (0.0, 0.0, 0.0)
    finally:
        executor.shutdown()
        publisher_node.destroy_node()
        control.destroy_node()


def test_invalid_frame_id_is_ignored():
    publisher_node = Node("test_bad_frame_pub")
    pub = publisher_node.create_publisher(TargetsMsg, TARGETS_TOPIC, realtime_qos())
    control = ControlNode()
    executor = SingleThreadedExecutor()
    executor.add_node(publisher_node)
    executor.add_node(control)

    try:
        assert _wait_for_condition(executor, lambda: pub.get_subscription_count() > 0)

        bad_msg = TargetsMsg()
        bad_msg.header.frame_id = "camera"
        bad_msg.header.stamp = publisher_node.get_clock().now().to_msg()
        pub.publish(bad_msg)

        # Spin briefly to ensure the message is processed and discarded.
        for _ in range(10):
            executor.spin_once(timeout_sec=0.02)

        assert control.is_stale() is True
    finally:
        executor.shutdown()
        publisher_node.destroy_node()
        control.destroy_node()
