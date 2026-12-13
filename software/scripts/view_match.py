"""Watch a match on screen.

Examples:
    python scripts/view_match.py
    python scripts/view_match.py --blue still --yellow still
    python scripts/view_match.py --yellow-omni --duration 60
    python scripts/view_match.py --no-window --duration 120   # fast, scoreboard only
    python scripts/view_match.py --blue rrt --show-rrt        # draw the RRT tree and path
    python scripts/view_match.py --blue rrt --yellow rrt --show-rrt yellow   # only yellow's
    python scripts/view_match.py --markers colors     # color patches instead of ArUco (M key switches)
    python scripts/view_match.py --ros-cmd-vel      # publish (vx, vy, wz) for robots 0, 1, 2
"""
import argparse

from vsss import control
from vsss.match import MatchVSS
from vsss.ros_bridge import MultiRobotCmdVelBridge
from vsss.strategies import STRATEGIES
from vsss.world import Command, Target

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
p.add_argument("--ros-cmd-vel", action="store_true",
               help="publish Twist (vx, vy, wz) over ROS 2 for robots 0, 1, and 2")
p.add_argument("--ros-team", default="blue", choices=["blue", "yellow"],
               help="team whose robot commands are published to ROS 2 when --ros-cmd-vel is set")
args = p.parse_args()

blue = STRATEGIES[args.blue]()
yellow = STRATEGIES[args.yellow]()
omni_blue = not args.blue_differential
omni_yellow = args.yellow_omni
match_args = dict(omni_blue=omni_blue, omni_yellow=omni_yellow,
                  duration_s=args.duration, markers=args.markers,
                  render_mode=None if args.no_window else "human")

env = MatchVSS(**match_args)
ros_bridge = MultiRobotCmdVelBridge(robot_ids=(0, 1, 2)) if args.ros_cmd_vel else None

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
            world = env.world(team)
            robots_by_id = {r.id: r for r in world.mine}
            omni = omni_blue if team == "blue" else omni_yellow
            cmds_by_id = {}
            for act in actions[team]:
                if isinstance(act, Command):
                    cmd = act
                elif isinstance(act, Target) and act.id in robots_by_id:
                    cmd = control.follow(robots_by_id[act.id], act, omni)
                else:
                    continue
                cmds_by_id[cmd.id] = (cmd.vx, cmd.vy, cmd.w)
            ros_bridge.publish_all(cmds_by_id)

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
