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
import pygame
from vsss.match import MatchVSS
from vsss.ros_bridge import MultiRobotTargetsBridge
from vsss.strategies import STRATEGIES
from vsss.world import Target

# Colors for each team's planned path (the tree and obstacles are shared)
PATH_COLOR = {"blue": (80, 180, 255), "yellow": (255, 210, 60)}


class MatchWithPlanDrawing(MatchVSS):
    """A MatchVSS that also draws what the RRT planners are thinking.

    planners = {"blue": strategy, "yellow": strategy}. Only the strategies that
    plan (they have .path, .tree_edges and .obstacles, like RRTStriker) are drawn.
    """

    def __init__(self, planners, **kwargs):
        super().__init__(**kwargs)
        self.planners = {team: s for team, s in planners.items() if hasattr(s, "tree_edges")}

    def _render(self):
        super()._render()            # field, robots, scoreboard (already flipped: +y up)
        r = self.field_renderer
        height = self.window_size[1]
        screen = self.window_surface

        for team, planner in self.planners.items():
            # The planner works in its team's perspective. Yellow sees the field
            # rotated 180 degrees, so we undo it: (x, y) -> (-x, -y).
            sign = -1 if team == "yellow" else 1

            def to_px(p):
                # meters (team perspective) -> pixels, with y flipped like MatchVSS does
                x, y = sign * p[0], sign * p[1]
                return int(x * r.scale + r.center_x), int(height - (y * r.scale + r.center_y))

            for ox, oy, rad in planner.obstacles:                      # inflated obstacles
                pygame.draw.circle(screen, (230, 90, 70), to_px((ox, oy)), int(rad * r.scale), 1)
            for a, b in planner.tree_edges:                            # the RRT tree
                pygame.draw.line(screen, (150, 210, 150), to_px(a), to_px(b), 1)
            if planner.path and len(planner.path) > 1:                 # the path being followed
                pygame.draw.lines(screen, PATH_COLOR[team], False,
                                  [to_px(p) for p in planner.path], 3)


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
if args.show_rrt and args.no_window:
    p.error("--show-rrt needs a window (don't use it with --no-window)")

blue = STRATEGIES[args.blue]()
yellow = STRATEGIES[args.yellow]()
omni_blue = not args.blue_differential
omni_yellow = args.yellow_omni
match_args = dict(omni_blue=omni_blue, omni_yellow=omni_yellow,
                  duration_s=args.duration, markers=args.markers,
                  render_mode=None if args.no_window else "human")
if args.show_rrt:
    teams = {"blue": blue, "yellow": yellow}
    if args.show_rrt != "both":
        teams = {args.show_rrt: teams[args.show_rrt]}
    env = MatchWithPlanDrawing(teams, **match_args)
    if not env.planners:
        print(f"--show-rrt {args.show_rrt}: that team doesn't use rrt, nothing extra to draw")
else:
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
