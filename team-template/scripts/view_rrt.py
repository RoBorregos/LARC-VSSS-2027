"""Watch the RRT striker (blue) and draw its tree and path on the field.

    python scripts/view_rrt.py                    # rivals standing still
    python scripts/view_rrt.py --yellow basic     # moving rivals: watch it replan
    python scripts/view_rrt.py --scenario wall    # ball against a wall: rrt gets stuck...
    python scripts/view_rrt.py --scenario wall --blue rrt_recover   # ...rrt_recover doesn't
    python scripts/view_rrt.py --save rrt.png --steps 15   # no window: save one frame
    python scripts/view_rrt.py --markers colors   # color patches instead of ArUco (M key switches)
"""
import argparse

import pygame
from rsoccer_gym.Entities import Ball, Frame, Robot

from team_vsss.match import MatchVSS
from team_vsss.strategies import STRATEGIES


class MatchWithRRTDrawing(MatchVSS):
    """A MatchVSS that also draws what a planner (blue team) is thinking."""

    def __init__(self, planner, scenario="behind", **kwargs):
        super().__init__(**kwargs)
        self.planner = planner
        self.scenario = scenario

    def _get_initial_positions_frame(self):
        if self.scenario == "wall":
            return self._wall_frame()
        return self._behind_frame()

    def _wall_frame(self):
        """Scenario: the ball is against the bottom wall and the point "behind
        the ball" (towards the rival goal) falls outside the field."""
        f = Frame()
        f.ball = Ball(x=-0.60, y=-0.61)
        f.robots_blue[0] = Robot(x=-0.48, y=-0.60, theta=180)
        f.robots_blue[1] = Robot(x=-0.40, y=0.25, theta=0)
        f.robots_blue[2] = Robot(x=-0.65, y=0.0, theta=0)
        f.robots_yellow[0] = Robot(x=0.30, y=-0.20, theta=180)
        f.robots_yellow[1] = Robot(x=0.30, y=0.22, theta=180)
        f.robots_yellow[2] = Robot(x=0.65, y=0.0, theta=180)
        return f

    def _behind_frame(self):
        """Scenario: the blue striker starts on the WRONG side of the ball,
        with rivals around. It has to go around them to get behind the ball."""
        f = Frame()
        f.ball = Ball(x=0.15, y=0.0)
        f.robots_blue[0] = Robot(x=0.50, y=0.10, theta=180)
        f.robots_blue[1] = Robot(x=-0.40, y=-0.25, theta=0)
        f.robots_blue[2] = Robot(x=-0.65, y=0.0, theta=0)
        f.robots_yellow[0] = Robot(x=0.30, y=-0.06, theta=180)
        f.robots_yellow[1] = Robot(x=0.30, y=0.22, theta=180)
        f.robots_yellow[2] = Robot(x=0.65, y=0.0, theta=180)
        return f

    def _render(self):
        super()._render()            # field, robots, scoreboard (already flipped: +y up)
        r = self.field_renderer
        height = self.window_size[1]

        def to_px(p):
            # meters -> pixels. Same as rSoccer, but with y flipped like MatchVSS does.
            return int(p[0] * r.scale + r.center_x), int(height - (p[1] * r.scale + r.center_y))

        screen = self.window_surface
        for ox, oy, rad in self.planner.obstacles:                     # inflated obstacles
            pygame.draw.circle(screen, (230, 90, 70), to_px((ox, oy)), int(rad * r.scale), 1)
        for a, b in self.planner.tree_edges:                           # the RRT tree
            pygame.draw.line(screen, (150, 210, 150), to_px(a), to_px(b), 1)
        if self.planner.path and len(self.planner.path) > 1:           # the path being followed
            pygame.draw.lines(screen, (255, 210, 60), False, [to_px(p) for p in self.planner.path], 3)
        approach = getattr(self.planner, "approach", None)             # rrt_recover: chosen point
        if approach:
            pygame.draw.circle(screen, (90, 200, 255), to_px(approach), 5, 2)


ap = argparse.ArgumentParser()
PLANNERS = {k: v for k, v in STRATEGIES.items() if k.startswith("rrt")}
ap.add_argument("--blue", default="rrt", choices=PLANNERS, help="RRT strategy for blue")
ap.add_argument("--yellow", default="still", choices=STRATEGIES)
ap.add_argument("--scenario", default="behind", choices=["behind", "wall"], help="starting positions")
ap.add_argument("--duration", type=float, default=60)
ap.add_argument("--save", help="no window: save a frame to this file")
ap.add_argument("--steps", type=int, default=15, help="with --save: how many steps to simulate first")
ap.add_argument("--markers", default="aruco", choices=["aruco", "colors"],
                help="how the robots' tops are drawn (press M in the window to switch)")
args = ap.parse_args()

blue = PLANNERS[args.blue]()
yellow = STRATEGIES[args.yellow]()
env = MatchWithRRTDrawing(blue, scenario=args.scenario, duration_s=args.duration,
                          markers=args.markers, render_mode="rgb_array" if args.save else "human")
env.reset()
time_over, step = False, 0
try:
    while not time_over:
        actions = {"blue": blue.decide(env.world("blue")),
                   "yellow": yellow.decide(env.world("yellow"))}
        _, _, play_over, time_over, info = env.step(actions)
        step += 1
        if args.save and step == args.steps:
            img = env.render()
            pygame.image.save(pygame.surfarray.make_surface(img.swapaxes(0, 1)), args.save)
            break
        if play_over:
            print(f"{info['event']}  ->  {env.goals}")
            env.reset()
except KeyboardInterrupt:
    pass
finally:
    print("Final:", env.goals)
    env.close()