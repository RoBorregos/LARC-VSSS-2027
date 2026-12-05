"""Vision demo: the camera is the simulator.

The match is drawn without a pygame window and every frame goes to the same
detection as the Vision branch scripts (Aruco.py for the robots and
color-detection.py for the ball). What vision finds is drawn on top, in an
OpenCV window.

    python scripts/view_vision.py
    python scripts/view_vision.py --yellow still --duration 30
    python scripts/view_vision.py --yellow-omni --blue-differential
    python scripts/view_vision.py --dict 5x5_1000          # the dictionary Aruco.py uses today
    python scripts/view_vision.py --save vision.png --steps 20   # no window: save one frame

Keys in the window: q quit, m ArUco/colors, space pause.
"""
import argparse
from collections import Counter

import cv2 as cv
import numpy as np

from team_vsss.match import MatchVSS
from team_vsss.render import ARUCO_IDS
from team_vsss.strategies import STRATEGIES

# The rules ask for "ArUco Original". Aruco.py (Vision branch) uses 5X5_1000.
DICTIONARIES = {"original": cv.aruco.DICT_ARUCO_ORIGINAL, "5x5_1000": cv.aruco.DICT_5X5_1000}
OUR_IDS = set(ARUCO_IDS["blue"] + ARUCO_IDS["yellow"])

# Orange range from color-detection.py (HSV, OpenCV: H 0-179)
ORANGE_LOW = np.array([5, 120, 120])
ORANGE_HIGH = np.array([25, 255, 255])

GREEN, RED, WHITE = (0, 255, 0), (0, 0, 255), (255, 255, 255)   # BGR


def detect_robots(frame, detector, canvas):
    """Like Aruco.py: gray image -> detectMarkers -> drawDetectedMarkers.

    Returns the list of IDs found. Also draws an arrow towards the top edge of
    each marker (the robot's front): green if the ID is one of the rules', red
    if it is a foreign ID (a false positive). It looks at 'frame' and draws on
    'canvas', so one detection's drawing doesn't confuse the next one.
    """
    gray = cv.cvtColor(frame, cv.COLOR_BGR2GRAY)
    corners, ids, _ = detector.detectMarkers(gray)
    if ids is None:
        return []
    cv.aruco.drawDetectedMarkers(canvas, corners, ids)
    for c, marker_id in zip(corners, ids.flatten()):
        c = c[0]                                  # 4 corners: TL, TR, BR, BL of the marker
        center = c.mean(axis=0)
        front = center + 1.6 * ((c[0] + c[1]) / 2 - center)
        color = GREEN if marker_id in OUR_IDS else RED
        cv.arrowedLine(canvas, tuple(center.astype(int)), tuple(front.astype(int)), color, 2,
                       tipLength=0.3)
    return [int(i) for i in ids.flatten()]


def detect_ball(frame, canvas):
    """Like color-detection.py: HSV -> orange mask -> box around the mask.

    cv.boundingRect(cv.findNonZero(...)) gives the same box as PIL's getbbox().
    """
    hsv = cv.cvtColor(frame, cv.COLOR_BGR2HSV)
    mask = cv.inRange(hsv, ORANGE_LOW, ORANGE_HIGH)
    points = cv.findNonZero(mask)
    if points is None:
        return None
    x, y, w, h = cv.boundingRect(points)
    cv.rectangle(canvas, (x, y), (x + w, y + h), GREEN, 5)
    return x, y, w, h


def put_status(frame, found, expected, ball):
    missing = sorted(expected - set(found))
    text = f"robots {len(expected) - len(missing)}/{len(expected)}"
    if missing:
        text += " - faltan: " + ", ".join(map(str, missing))
    foreign = sorted(set(found) - OUR_IDS)
    if foreign:
        text += " - IDs ajenos: " + ", ".join(map(str, foreign))
    text += f" - pelota: {'si' if ball else 'no'}"
    h = frame.shape[0]
    (w, th), _ = cv.getTextSize(text, cv.FONT_HERSHEY_SIMPLEX, 0.6, 1)
    cv.rectangle(frame, (6, h - 22 - th), (18 + w, h - 6), (0, 0, 0), -1)
    cv.putText(frame, text, (12, h - 14), cv.FONT_HERSHEY_SIMPLEX, 0.6, WHITE, 1, cv.LINE_AA)


p = argparse.ArgumentParser()
p.add_argument("--blue", default="basic", choices=STRATEGIES)
p.add_argument("--yellow", default="basic", choices=STRATEGIES)
p.add_argument("--blue-differential", action="store_true", help="blue robots with 2 wheels")
p.add_argument("--yellow-omni", action="store_true", help="yellow robots with 3 omni wheels")
p.add_argument("--duration", type=float, default=300, help="match seconds")
p.add_argument("--dict", default="original", choices=DICTIONARIES,
               help="ArUco dictionary for detection (the rules use 'original')")
p.add_argument("--markers", default="aruco", choices=["aruco", "colors"],
               help="how the simulator draws the robots' tops (press m to switch)")
p.add_argument("--save", help="no window: save the frame with detections to this file")
p.add_argument("--steps", type=int, default=20, help="with --save: steps to simulate first")
args = p.parse_args()

blue = STRATEGIES[args.blue]()
yellow = STRATEGIES[args.yellow]()
env = MatchVSS(omni_blue=not args.blue_differential, omni_yellow=args.yellow_omni,
               duration_s=args.duration, render_mode="rgb_array", markers=args.markers)
detector = cv.aruco.ArucoDetector(cv.aruco.getPredefinedDictionary(DICTIONARIES[args.dict]),
                                  cv.aruco.DetectorParameters())
expected = set(ARUCO_IDS["blue"][:env.n_robots_blue] + ARUCO_IDS["yellow"][:env.n_robots_yellow])

seen = Counter()            # marker id -> frames in which it was detected
frames = ball_frames = 0
env.reset()
time_over, paused, step = False, False, 0
try:
    while not time_over:
        if not paused:
            actions = {"blue": blue.decide(env.world("blue")),
                       "yellow": yellow.decide(env.world("yellow"))}
            _, _, play_over, time_over, info = env.step(actions)
            step += 1

            # The "camera": the frame the simulator draws (RGB) -> BGR, like cap.read()
            camera = cv.cvtColor(env.render(), cv.COLOR_RGB2BGR)
            frame = camera.copy()                    # what we show: camera + detections
            found = detect_robots(camera, detector, frame)
            ball = detect_ball(camera, frame)
            put_status(frame, found, expected, ball)
            frames += 1
            ball_frames += ball is not None
            seen.update(set(found))

            if play_over:
                print(f"{info['event']}  ->  {env.goals}")
                env.reset()

        if args.save:
            if step >= args.steps:
                cv.imwrite(args.save, frame)
                break
            continue
        cv.imshow("Vision (simulador)", frame)
        key = cv.waitKey(25) & 0xFF            # 25 ms = one simulation step: real time
        if key == ord("q"):
            break
        if key == ord("m"):
            env.markers = "colors" if env.markers == "aruco" else "aruco"
        if key == ord(" "):
            paused = not paused
except KeyboardInterrupt:
    pass
finally:
    env.close()
    cv.destroyAllWindows()
    if frames:
        print(f"\nFrames analyzed: {frames}  (dictionary: {args.dict})")
        for team in ("blue", "yellow"):
            for i, marker_id in enumerate(ARUCO_IDS[team]):
                if marker_id in expected:
                    print(f"  {team:6} robot {i}  ID {marker_id:4}: "
                          f"{100 * seen[marker_id] / frames:5.1f} % of frames")
        foreign = {k: v for k, v in seen.items() if k not in OUR_IDS}
        print(f"  foreign IDs (false positives): {foreign or 'none'}")
        print(f"  ball: {100 * ball_frames / frames:5.1f} % of frames")
