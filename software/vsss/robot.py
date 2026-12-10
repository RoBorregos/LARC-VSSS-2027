"""
Robot kinematics.
Translates a desired movement into how fast each wheel must spin.
The robot's physical constants live in constants.py.
"""

"""
TASKS:
- Make an official documentation of the kinematics behind the simulation
"""
import math

from .constants import (CENTRAL_DIST_WHEEL_M, MAX_W_WHEEL_RAD_S,
                        WHEEL_ANGLES_DEG, WHEEL_RADIUS_M)


# --- Omnidirectional robot ---
def omni_wheels(vx, vy, w):
    """
    Inverse omni kinematics.
    vx, vy: desired velocity [m/s], in the ROBOT's frame (x = robot's front)
    w: angular velocity [rad/s] (positive = counterclockwise)
    Returns [w0, w1, w2] in rad/s, in the order expected by rSim
    """
    wheels = []
    for ang in WHEEL_ANGLES_DEG:
        a = math.radians(ang)
        # How does this work?
        v_wheel = CENTRAL_DIST_WHEEL_M * w - vx * math.sin(a) + vy * math.cos(a)
        wheels.append(v_wheel / WHEEL_RADIUS_M)
    return saturate(wheels)


# --- Classic differential robot ---
# Why do we define the two kinds of movement?
def differential_wheels(v, w):
    """
    v: forward speed [m/s]
    w: angular velocity [rad/s]
    Returns [left, right] in rad/s
    """
    left = (v - w * CENTRAL_DIST_WHEEL_M) / WHEEL_RADIUS_M
    right = (v + w * CENTRAL_DIST_WHEEL_M) / WHEEL_RADIUS_M
    return saturate([left, right])


def saturate(wheels):
    """
    If some wheel needs more speed than the motor can give, scales
    EVERY wheel by the same factor.

    Scaling all of them (instead of only cropping the one that is too big)
    keeps the direction of movement.

    As a result the robot goes slower, but it doesn't lose its direction.
    """
    # How does this single-line for work?
    maximum = max(abs(w) for w in wheels)

    if maximum > MAX_W_WHEEL_RAD_S:
        factor = MAX_W_WHEEL_RAD_S / maximum
        wheels = [w * factor for w in wheels]
    return wheels


def global_to_local(vx_g, vy_g, theta_degrees):
    """Rotates a velocity from the FIELD's frame to the ROBOT's frame."""
    t = math.radians(theta_degrees)
    vx = vx_g * math.cos(t) + vy_g * math.sin(t)
    vy = -vx_g * math.sin(t) + vy_g * math.cos(t)
    return vx, vy
