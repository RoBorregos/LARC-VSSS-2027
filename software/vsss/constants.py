"""
Constants shared by more than one subsystem (simulator, vision, control,
strategy).

The robot values MUST match the ones in rSim/src/robosim/vssconfig.h (team
fork Roborregos-VSSS2-2027/rSim) and the firmware's config.h. If you change
them in the simulator (and recompile) or in the firmware, change them here too.

By team decision, it also holds the basic strategy's parameters, even though
no other subsystem uses them.

Also by team decision, it holds position control's gains (V_MAX, W_MAX, KP, ...).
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

# --- Strategy: basic ---

STRIKER_ID = 0  # robot id that plays striker
DEFENDER_ID = 1  # robot id that plays defender (any other id is the goalkeeper)
SHOT_Y_OFFSET_M = 0.12  # y offset of the shot from the rival goal's center
STRIKER_BEHIND_BALL_M = 0.08  # distance behind the ball where the striker aligns
STRIKER_ALIGNED_TOL_M = 0.05  # max distance to the 'behind' point to count as aligned
STRIKER_PUSH_PAST_BALL_M = 0.10  # how far past the ball the striker pushes once aligned
DEFENDER_BALL_FRACTION = 0.4  # defender position as fraction of my goal -> ball (dimensionless)
DEFENDER_MAX_X_M = -0.1  # max x the defender may reach (keeps it in my own half)
GOALIE_GOAL_LINE_OFFSET_M = 0.07  # goalkeeper's x offset in front of my goal line
GOALIE_LOOK_DEG = 90  # goalkeeper's heading (looks along +y, across the goal)

# --- Strategy: rrt (RRTStriker and RRTRecoverStriker) ---
# They also use STRIKER_ID, STRIKER_BEHIND_BALL_M and STRIKER_PUSH_PAST_BALL_M.

RRT_ROBOT_RADIUS_M = 0.045  # robot approximated as a circle for planning
RRT_MARGIN_M = 0.01  # extra safety distance around obstacles
RRT_REPLAN_EVERY_STEPS = 10  # replan at least every 10 steps (0.25 s)
RRT_ALIGNED_TOL_M = 0.04  # max distance to the 'behind' point to stop planning and push
RRT_WAYPOINT_REACHED_M = 0.04  # a waypoint closer than this counts as reached
RRT_TARGET_MOVED_M = 0.05  # replan if the plan ends farther than this from the target
# RRTRecoverStriker only
RECOVER_ANGLE_STEP_DEG = 15  # candidate approach points every 15 degrees around the ball
RECOVER_STUCK_STEPS = 40  # window to detect a jam: 40 steps = 1 s
RECOVER_STUCK_MOVE_M = 0.02  # in that window, robot AND ball moved less than this = jam
RECOVER_BAN_STEPS = 80  # a push direction that failed is avoided for 2 s
RECOVER_KEEP_BONUS = 0.3  # preference for the current direction (avoids flickering, dimensionless)
RECOVER_MAX_ATTEMPTS = 3  # directions tried in the same step if RRT finds no path
RECOVER_PUSH_TOL_M = 0.03  # how far off the push line (and past the approach point) still counts as ready

# --- Control: position ---
# Tuning parameters of position control (vsss/control), owned by the control
# area; to be tuned on the real robot.

V_MAX = 0.8      # m/s
W_MAX = 8.0      # rad/s
# What does a proportional controller do, and what happens if KP is too big?
KP = 4.0         # position gain: (m/s) for each meter of error
KP_ANG = 6.0     # angle gain: (rad/s) for each radian of error
# Below this distance the robot is considered at the target and gets zero
# linear speed.
GO_TO_STOP_DIST_M = 1e-3

# Communication constants (UDP / Wi-Fi) 

"""UDP and Wi-Fi communication constants for the three VSSS robots.

Current baseline from team notes and reference code:
- Hardware: ESP32-S3 over Wi-Fi (router / hotspot test)
- Transport: UDP between host computer (running ROS 2) and the 3 robots
- TODO (pending confirmation with Carlos / firmware):
  1. Exact IP addresses and ports for robots 0, 1, and 2 (and local host port)
  2. Exact binary packet sizes and struct layouts for commands and telemetry
  3. Exact handshake values (ping/pong) and watchdog timeout
  4. Exact ROS 2 topic names and message types for sending/receiving data
"""

# --- Robots & Wi-Fi / UDP Endpoints ---
ROBOT_IDS = (0, 1, 2)
DEFAULT_PORT = 5005  # TODO: confirm port with Carlos / ESP32-S3 firmware
LOCAL_LISTEN_PORT = 5006  # TODO: confirm local listen port on host PC

# TODO: replace placeholder IPs/ports once robots connect to Wi-Fi / hotspot
ROBOT_ENDPOINTS = {
    0: {"ip": "127.0.0.1", "port": DEFAULT_PORT},
    1: {"ip": "127.0.0.1", "port": DEFAULT_PORT},
    2: {"ip": "127.0.0.1", "port": DEFAULT_PORT},
}

# --- Socket & Packet Settings ---
SOCKET_BUFFER_SIZE = 2048
SOCKET_TIMEOUT_S = 0.2  # TODO: tune/confirm for Wi-Fi hotspot latency
WATCHDOG_TIME_NS = int(2.0 * 1e9)  # TODO: confirm telemetry timeout with Carlos / firmware

# TODO: confirm whether ESP32-S3 firmware uses ping/pong handshake and exact byte sizes
PING_NUMBER = 50056
PONG_NUMBER = 50057
INIT_PACKET_SIZE = 4
STATE_PACKET_SIZE = 16

# --- ROS 2 Topics (TODO: confirm exact topic names and msg types with Carlos) ---
# TODO: confirm topic name(s) and message type for sending data to all 3 robots
# TODO: confirm topic name(s) and message type for receiving data from all 3 robots