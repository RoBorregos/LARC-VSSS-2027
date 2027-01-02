"""Watch a match on screen.

Examples:
    python scripts/view_match.py
    python scripts/view_match.py --blue still --yellow still
    python scripts/view_match.py --yellow-omni --duration 60
    python scripts/view_match.py --no-window --duration 120   # fast, scoreboard only
    python scripts/view_match.py --blue rrt --show-rrt        # draw the RRT tree and path
    python scripts/view_match.py --blue rrt --yellow rrt --show-rrt yellow   # only yellow's
    python scripts/view_match.py --markers colors     # color patches instead of ArUco (M key switches)
    python scripts/view_match.py --ros-targets      # publish Targets on /strategy/targets
"""
import argparse

from vsss.match import MatchVSS
from vsss.ros_bridge import MultiRobotTargetsBridge
from vsss.strategies import STRATEGIES
from vsss.world import Target

# Colors for each team's planned path (the tree and obstacles are shared)
PATH_COLOR = {"blue": (80, 180, 255), "yellow": (255, 210, 60)}

p = argparse.ArgumentParser()
p.add_argument("--blue", default="basic", choices=STRATEGIES)
p.add_argument("--yellow", default="basic", choices=STRATEGIES)
p.add_argument("--blue-differential", action="store_true", help="blue robots with 2 wheels")
p.add_argument("--yellow-omni", action="store_true", help="yellow robots with 3 omni wheels")
p.add_argument("--duration", type=float, default=300, help="match seconds")
p.add_argument("--no-window", action="store_true", help="doesn't draw; runs as fast as possible")
p.add_argument("--show-rrt", nargs="?", const="both", choices=["blue", "yellow", "both"],
               help="draw the RRT tree, obstacles and path of this team (default: both)")
p.add_argument("--markers", default="aruco", choices=["aruco", "colors"],
               help="how the robots' tops are drawn (press M in the window to switch)")
p.add_argument("--ros-targets", action="store_true",
               help="publish vsss_msgs/Targets on /strategy/targets for own robots (0, 1, 2)")
p.add_argument("--ros-team", default="blue", choices=["blue", "yellow"],
               help="team whose strategy targets are published to ROS 2 when --ros-targets is set")
args = p.parse_args()

blue = STRATEGIES[args.blue]()
yellow = STRATEGIES[args.yellow]()
omni_blue = not args.blue_differential
omni_yellow = args.yellow_omni
match_args = dict(omni_blue=omni_blue, omni_yellow=omni_yellow,
                  duration_s=args.duration, markers=args.markers,
                  render_mode=None if args.no_window else "human")

env = MatchVSS(**match_args)
ros_bridge = MultiRobotTargetsBridge() if args.ros_targets else None

env.reset()
time_over = False
try:
    while not time_over:
        actions = {
            "blue": blue.decide(env.world("blue")),
            "yellow": yellow.decide(env.world("yellow")),
        }
        if ros_bridge is not None and ros_bridge.enabled:
            team = args.ros_team
            targets = [act for act in actions[team] if isinstance(act, Target)]
            ros_bridge.publish_targets(targets, im_yellow=(team == "yellow"))

        _, _, play_over, time_over, info = env.step(actions)
        if play_over:
            print(f"{info['event']}  ->  {env.goals}")
            env.reset()
except KeyboardInterrupt:
    pass
finally:
    if ros_bridge is not None:
        ros_bridge.close()
    print("Final:", env.goals)
    env.close()
