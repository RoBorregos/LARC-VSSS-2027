import math
from typing import Iterable

from builtin_interfaces.msg import Time as TimeMsg
from vsss.world import Target
from vsss_msgs.msg import Target as TargetMsg
from vsss_msgs.msg import Targets as TargetsMsg


def _wrap_pi(angle_rad: float) -> float:
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def target_to_field(target: Target, im_yellow: bool) -> Target:
    """Undo team perspective rotation so the target is in the real field frame."""
    if not im_yellow:
        return target
    theta = None if target.theta is None else _wrap_pi(target.theta + math.pi)
    return Target(
        id=target.id,
        x=-target.x,
        y=-target.y,
        theta=theta,
        pass_through=target.pass_through,
        max_speed=target.max_speed,
    )


def target_to_msg(target: Target, im_yellow: bool = False) -> TargetMsg:
    """Convert a vsss Target (team frame) into a ROS 2 Target message (field frame)."""
    field_target = target_to_field(target, im_yellow)
    msg = TargetMsg()
    msg.robot_id = int(field_target.id)
    msg.x = float(field_target.x)
    msg.y = float(field_target.y)
    msg.has_theta = field_target.theta is not None
    msg.theta = float(field_target.theta) if field_target.theta is not None else 0.0
    msg.pass_through = bool(field_target.pass_through)
    msg.max_speed = float(field_target.max_speed) if field_target.max_speed is not None else 0.0
    return msg


def msg_to_target(msg: TargetMsg) -> Target:
    """Convert a ROS 2 Target message (field frame) into a vsss Target."""
    return Target(
        id=int(msg.robot_id),
        x=float(msg.x),
        y=float(msg.y),
        theta=float(msg.theta) if msg.has_theta else None,
        pass_through=bool(msg.pass_through),
        max_speed=float(msg.max_speed) if msg.max_speed > 0.0 else None,
    )


def targets_to_msg(
    targets: Iterable[Target],
    stamp: TimeMsg,
    im_yellow: bool = False,
) -> TargetsMsg:
    """Build a vsss_msgs/Targets message stamped in the field frame."""
    msg = TargetsMsg()
    msg.header.stamp = stamp
    msg.header.frame_id = "field"
    msg.targets = [target_to_msg(t, im_yellow=im_yellow) for t in targets]
    return msg
