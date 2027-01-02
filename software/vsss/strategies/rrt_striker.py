"""Striker that plans its way to the ball with RRT. The other robots use Basic.

Everything is in "my perspective" (I attack towards +x), like any strategy.
It returns Targets: position control (vsss.control) decides how to reach them.
Intermediate waypoints of the path are sent with pass_through=True, so the
robot doesn't slow down at each one.
"""
import math
import random

from ..constants import (BALL_DIAMETER_M, RRT_ALIGNED_TOL_M, RRT_MARGIN_M,
                         RRT_REPLAN_EVERY_STEPS, RRT_ROBOT_RADIUS_M,
                         RRT_TARGET_MOVED_M, RRT_WAYPOINT_REACHED_M,
                         STRIKER_BEHIND_BALL_M, STRIKER_ID,
                         STRIKER_PUSH_PAST_BALL_M)
from ..planning.rrt import distance, plan_rrt, segment_is_free, shortcut
from ..world import Target, World
from .basic import Basic


class RRTStriker:
    def __init__(self):
        self.basic = Basic()
        self.rng = random.Random(0)    # fixed seed: same match, same result
        self.steps_since_plan = RRT_REPLAN_EVERY_STEPS
        # What the last plan produced (the viewers draw these)
        self.path = None               # smoothed path, list of (x, y)
        self.tree_edges = []
        self.obstacles = []

    def decide(self, m: World) -> list[Target]:
        targets = [t for t in self.basic.decide(m) if t.id != STRIKER_ID]
        me = next((r for r in m.mine if r.id == STRIKER_ID), None)
        if me is None:
            return targets

        # Goal point: behind the ball, on the line ball -> center of the rival goal
        b = m.ball
        dx, dy = m.length / 2 - b.x, -b.y
        d = math.hypot(dx, dy)
        ux, uy = dx / d, dy / d
        behind = (b.x - STRIKER_BEHIND_BALL_M * ux, b.y - STRIKER_BEHIND_BALL_M * uy)
        heading = math.atan2(uy, ux)   # rad
        here = (me.x, me.y)

        # Already behind the ball: push it, no planning needed
        if distance(here, behind) < RRT_ALIGNED_TOL_M:
            self.path = None
            targets.append(Target(me.id, b.x + STRIKER_PUSH_PAST_BALL_M * ux,
                                  b.y + STRIKER_PUSH_PAST_BALL_M * uy, theta=heading))
            return targets

        obstacles = self._obstacles(m, here, behind)
        self.steps_since_plan += 1
        if (self.path is None
                or self.steps_since_plan >= RRT_REPLAN_EVERY_STEPS
                or distance(self.path[-1], behind) > RRT_TARGET_MOVED_M   # the target moved
                or not self._still_free(here, obstacles)):              # something got in the way
            self._plan(here, behind, obstacles, m)

        targets.append(self._follow(me, heading))
        return targets

    # ------------------------------------------------------------------
    def _bounds(self, m: World):
        """Where the robot's CENTER can be: the field minus the robot's radius."""
        return (-m.length / 2 + RRT_ROBOT_RADIUS_M, m.length / 2 - RRT_ROBOT_RADIUS_M,
                -m.width / 2 + RRT_ROBOT_RADIUS_M, m.width / 2 - RRT_ROBOT_RADIUS_M)

    def _obstacles(self, m: World, start, goal):
        """Circles the robot's CENTER must not enter (already inflated)."""
        robot_r = 2 * RRT_ROBOT_RADIUS_M + RRT_MARGIN_M
        circles = [(r.x, r.y, robot_r) for r in m.rivals]
        circles += [(r.x, r.y, robot_r) for r in m.mine if r.id != STRIKER_ID]
        circles.append((m.ball.x, m.ball.y,
                        RRT_ROBOT_RADIUS_M + BALL_DIAMETER_M / 2 + RRT_MARGIN_M))
        # An obstacle that already contains the start or the goal would make
        # planning impossible: ignore it (we are already touching it).
        return [c for c in circles
                if distance(start, c[:2]) > c[2] and distance(goal, c[:2]) > c[2]]

    def _plan(self, start, goal, obstacles, m: World):
        result = plan_rrt(start, goal, obstacles, self._bounds(m), rng=self.rng)
        self.tree_edges = result.edges()
        self.obstacles = obstacles
        self.path = shortcut(result.path, obstacles) if result.path else [start, goal]
        self.steps_since_plan = 0

    def _still_free(self, here, obstacles):
        points = [here] + self.path[1:]
        return all(segment_is_free(a, b, obstacles) for a, b in zip(points, points[1:]))

    def _follow(self, me, heading) -> Target:
        """Target for the next waypoint; drops the waypoints already reached.

        heading is in radians. Every waypoint except the last one is passed
        through at full speed (pass_through; only omni robots use it).
        """
        while len(self.path) > 2 and distance((me.x, me.y), self.path[1]) < RRT_WAYPOINT_REACHED_M:
            self.path.pop(0)
        x, y = self.path[1] if len(self.path) > 1 else self.path[0]
        is_last = len(self.path) <= 2
        return Target(me.id, x, y, theta=heading, pass_through=not is_last)
