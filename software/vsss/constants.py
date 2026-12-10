"""
Constants shared by more than one subsystem (simulator, vision, control,
strategy).

The robot values MUST match the ones in rSim/src/robosim/vssconfig.h (team
fork Roborregos-VSSS2-2027/rSim) and the firmware's config.h. If you change
them in the simulator (and recompile) or in the firmware, change them here too.

Tuning gains (V_MAX, W_MAX, KP, ...) do NOT belong here: they live in the
module that uses them.
"""
import math

# --- Robot (physical) ---

# Dimensions [m]
WHEEL_RADIUS_M = 0.026  # WheelRadius
# Why are the two radii different?
CENTRAL_DIST_WHEEL_M = 0.0375 + 0.0025 / 2  # Radius + WheelThickness/2
MAX_RPM = 440  # WheelMotorMaxRPM
MAX_W_WHEEL_RAD_S = MAX_RPM * 2 * math.pi / 60  # max wheel speed [rad/s] (~46)

# Omnidirectional robot
# Are these angles the same as in our real robot?
WHEEL_ANGLES_DEG = (90, 180, 270)  # OmniWheel0/1/2Angle, degrees from the front (T layout)

# --- Rules (LARC VSSS 2026) ---

# ArUco marker IDs of each team.
# Index = robot id in the simulator (0, 1, 2)
ARUCO_IDS = {"blue": [256, 272, 273], "yellow": [955, 771, 939]}

# Field and game elements [m]. 
FIELD_LENGTH_M = 1.50  # playing area, goal to goal (§2.2)
FIELD_WIDTH_M = 1.30  # playing area (§2.2)
GOAL_WIDTH_M = 0.40  # (§2.2)
GOAL_DEPTH_M = 0.10  # (§2.2)
GOAL_AREA_WIDTH_M = 0.70  # goal area rectangle, along the goal line (§2.4)
GOAL_AREA_DEPTH_M = 0.15  # goal area rectangle, into the field (§2.4)
CENTER_CIRCLE_RADIUS_M = 0.20  # (§2.4)
CORNER_TRIANGLE_SIDE_M = 0.07  # corner triangles are 0.07 x 0.07 (§2.3)
BALL_DIAMETER_M = 0.0427  # (§3.1)
ROBOT_MAX_SIZE_M = 0.08  # (§3.2)
MARKER_ARUCO_SIZE_M = 0.070  # ArUco marker itself (§4)
MARKER_MARGIN_M = 0.005  # white margin around the ArUco (§4)
MARKER_TOTAL_SIZE_M = 0.080  # ArUco + margin on both sides (§4)
