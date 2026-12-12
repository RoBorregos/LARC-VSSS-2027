"""Position control: decides HOW a robot reaches the Target that strategy chose.

Owned by the control area (reviewer: DDG29). Its tuning parameters (V_MAX,
W_MAX, KP, KP_ANG, GO_TO_STOP_DIST_M) live in vsss/constants.py.

Targets come in RADIANS, but Thing/World are still in DEGREES: follow()
converts in one place, so go_to() and angle_error() keep working in degrees.
"""
import math

from ..constants import GO_TO_STOP_DIST_M, KP, KP_ANG, V_MAX, W_MAX
from ..world import Command, Target, Thing


def angle_error(desired_degrees, current_degrees):
    """Difference between two angles, in radians, in the range [-pi, pi]."""
    # Why do we add 180, take % 360 and then subtract 180?
    d = (desired_degrees - current_degrees + 180) % 360 - 180
    return math.radians(d)


def go_to(robot: Thing, x, y, omni: bool, look_degrees=None, v_max=V_MAX) -> Command:
    """Proportional controller: speed proportional to the distance to the target."""
    ex, ey = x - robot.x, y - robot.y
    dist = math.hypot(ex, ey)
    v = min(v_max, KP * dist)
    vx, vy = (ex / dist * v, ey / dist * v) if dist > GO_TO_STOP_DIST_M else (0.0, 0.0)

    if omni:
        # An omni robot can move in one direction while looking in another.
        target = 0.0 if look_degrees is None else look_degrees
        w = KP_ANG * angle_error(target, robot.theta)
    else:
        # A differential robot must point towards where it goes. It can drive
        # backwards, so we choose the direction that needs less turning.
        # Why does a differential robot need to turn before moving?
        heading = math.degrees(math.atan2(ey, ex))
        err = angle_error(heading, robot.theta)
        if abs(err) > math.pi / 2:
            err = angle_error(heading + 180, robot.theta)
        w = KP_ANG * err
        # If it isn't aligned yet, it moves slower (avoids spiral paths).
        brake = max(0.0, math.cos(err))
        vx, vy = vx * brake, vy * brake

    w = max(-W_MAX, min(W_MAX, w))
    return Command(robot.id, vx, vy, w)


def follow(robot: Thing, target: Target, omni: bool) -> Command:
    """Turns a Target into a Command for this robot (both in my team's perspective).

    - theta (rad) is converted to degrees for go_to(). theta=None keeps the
      current heading: an omni robot gets w = 0. (A differential robot ignores
      the heading anyway: it must point where it goes.)
    - max_speed, if given, caps the linear speed instead of V_MAX.
    - pass_through (omni only): don't slow down near the point; the linear
      speed is the speed cap, in the direction of the target.
    With max_speed=None and pass_through=False it gives exactly the same
    Command as go_to().
    """
    v_cap = V_MAX if target.max_speed is None else target.max_speed
    look_degrees = None if target.theta is None else math.degrees(target.theta)
    cmd = go_to(robot, target.x, target.y, omni, look_degrees=look_degrees, v_max=v_cap)

    if omni and target.theta is None:
        cmd.w = 0.0          # "don't care" about the heading: don't turn

    if omni and target.pass_through:
        # Intermediate point (path waypoint, pushing the ball): keep full speed.
        ex, ey = target.x - robot.x, target.y - robot.y
        dist = math.hypot(ex, ey)
        if dist > GO_TO_STOP_DIST_M:
            cmd.vx, cmd.vy = ex / dist * v_cap, ey / dist * v_cap
    return cmd
