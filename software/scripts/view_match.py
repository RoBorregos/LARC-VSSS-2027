"""Watch a match on screen.

Examples:
    python scripts/view_match.py
    python scripts/view_match.py --blue still --yellow still
    python scripts/view_match.py --yellow-omni --duration 60
    python scripts/view_match.py --no-window --duration 120   # fast, scoreboard only
    python scripts/view_match.py --blue rrt --show-rrt        # draw the RRT tree and path
    python scripts/view_match.py --blue rrt --yellow rrt --show-rrt yellow   # only yellow's
    python scripts/view_match.py --markers colors     # color patches instead of ArUco (M key switches)
"""
# What is argparse for?
import argparse

import pygame

from vsss.match import MatchVSS
from vsss.strategies import STRATEGIES

# Colors for each team's planned path (the tree and obstacles are shared)
PATH_COLOR = {"blue": (80, 180, 255), "yellow": (255, 210, 60)}

p = argparse.ArgumentParser()
p.add_argument("--blue", default="still", choices=STRATEGIES)
p.add_argument("--yellow", default="still", choices=STRATEGIES)
p.add_argument("--blue-differential", action="store_true", help="blue robots with 2 wheels")
p.add_argument("--yellow-omni", action="store_true", help="yellow robots with 3 omni wheels")
p.add_argument("--duration", type=float, default=300, help="match seconds")
p.add_argument("--no-window", action="store_true", help="doesn't draw; runs as fast as possible")
p.add_argument("--show-rrt", nargs="?", const="both", choices=["blue", "yellow", "both"],
               help="draw the RRT tree, obstacles and path of this team (default: both)")
p.add_argument("--markers", default="aruco", choices=["aruco", "colors"],
               help="how the robots' tops are drawn (press M in the window to switch)")
args = p.parse_args()

blue = STRATEGIES[args.blue]()
yellow = STRATEGIES[args.yellow]()
match_args = dict(omni_blue=not args.blue_differential, omni_yellow=args.yellow_omni,
                  duration_s=args.duration, markers=args.markers,
                  render_mode=None if args.no_window else "human")

env = MatchVSS(**match_args)

env.reset()
time_over = False
# What do try / except / finally do here?
try:
    while not time_over:
        actions = {
            "blue": blue.decide(env.world("blue")),
            "yellow": yellow.decide(env.world("yellow")),
        }
        _, _, play_over, time_over, info = env.step(actions)
        if play_over:
            print(f"{info['event']}  ->  {env.goals}")
            # Why do we call env.reset() after every goal?
            env.reset()        # back to kick-off (the score is kept)
except KeyboardInterrupt:
    pass
finally:
    print("Final:", env.goals)
    env.close()
