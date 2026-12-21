"""RRT striker that doesn't get stuck when the ball is near a wall.

RRTStriker always aims at the point BEHIND the ball (on the line ball -> rival
goal). With the ball near a wall that point can fall outside the field: RRT
can't reach it and the robot ends up pushing against the wall.

This version chooses the approach point on a CIRCLE around the ball:
  - the usual point behind the ball, whenever it can be reached;
  - otherwise, the reachable point of the circle whose push sends the ball
    as close as possible to the direction of the rival goal.
It also detects jams (neither the robot nor the ball move) and failed plans,
and then tries another point of the circle, so the game goes on.

Everything is in "my perspective" (I attack towards +x), like any strategy.
Angles are in degrees inside this file; Targets get them in radians.
"""
import math
from collections import deque

from ..constants import (GOAL_DEPTH_M, RECOVER_ANGLE_STEP_DEG, RECOVER_BAN_STEPS,
                         RECOVER_KEEP_BONUS, RECOVER_MAX_ATTEMPTS,
                         RECOVER_PUSH_TOL_M, RECOVER_STUCK_MOVE_M,
                         RECOVER_STUCK_STEPS, RRT_REPLAN_EVERY_STEPS,
                         RRT_ROBOT_RADIUS_M, RRT_TARGET_MOVED_M,
                         STRIKER_BEHIND_BALL_M, STRIKER_ID,
                         STRIKER_PUSH_PAST_BALL_M)
from ..planning.rrt import inside, plan_rrt, shortcut
from ..world import Target, World
from .rrt_striker import RRTStriker

# Distance from the ball's center to the approach point (m): the same
# "behind the ball" distance as the other strikers.
APPROACH_R = STRIKER_BEHIND_BALL_M


def goal_direction(m: World):
    """Direction (degrees) from the ball to a point inside the rival goal.
    Aiming inside (not at the goal line) matters when the ball is already
    next to the goal line: then the push goes into the goal, not along it."""
    return math.degrees(math.atan2(-m.ball.y, m.length / 2 + GOAL_DEPTH_M - m.ball.x))


def angle_diff(a, b):
    """Difference between two angles in degrees, between 0 and 180."""
    return abs((a - b + 180) % 360 - 180)


class RRTRecoverStriker(RRTStriker):
    def __init__(self):
        super().__init__()
        self.push_angle = None          # direction (degrees) in which the ball will be pushed
        self.approach = None            # chosen approach point (x, y); the viewer draws it
        self.banned = {}                # push angle -> step at which it can be used again
        self.step = 0
        self.history = deque(maxlen=RECOVER_STUCK_STEPS)   # last (robot, ball) positions

    def decide(self, m: World) -> list[Target]:
        self.step += 1
        targets = [t for t in self.basic.decide(m) if t.id != STRIKER_ID]
        me = next((r for r in m.mine if r.id == STRIKER_ID), None)
        if me is None:
            return targets
        here, ball = (me.x, me.y), (m.ball.x, m.ball.y)

        # 1. Jam? Then the current direction doesn't work: forbid it for a while.
        if self._stuck(here, ball):
            self._ban(self.push_angle)

        for _ in range(RECOVER_MAX_ATTEMPTS):
            # 2. Choose the push direction and its approach point.
            self.push_angle = self._choose_push_angle(m)
            if self.push_angle is None:
                break
            a = math.radians(self.push_angle)
            ux, uy = math.cos(a), math.sin(a)
            self.approach = (ball[0] - APPROACH_R * ux, ball[1] - APPROACH_R * uy)

            # 3. Already behind the ball (for this direction): push it.
            if self._ready_to_push(here, ball, ux, uy):
                self.path = None
                targets.append(Target(me.id, ball[0] + STRIKER_PUSH_PAST_BALL_M * ux,
                                      ball[1] + STRIKER_PUSH_PAST_BALL_M * uy, theta=a))
                return targets

            # 4. Otherwise, plan a path to the approach point (like RRTStriker).
            obstacles = self._obstacles(m, here, self.approach)
            self.steps_since_plan += 1
            needs_plan = (self.path is None
                          or self.steps_since_plan >= RRT_REPLAN_EVERY_STEPS
                          or math.dist(self.path[-1], self.approach) > RRT_TARGET_MOVED_M
                          or not self._still_free(here, obstacles))
            if not needs_plan or self._plan(here, self.approach, obstacles, m):
                targets.append(self._follow(me, a))
                return targets
            # RRT found no path to that point: forbid it and try another one.
            self._ban(self.push_angle)

        # 5. Nothing reachable (e.g. surrounded in a corner): push the ball
        #    from wherever we are, so the game goes on.
        self.path, self.approach = None, None
        targets.append(Target(me.id, ball[0], ball[1], theta=math.radians(goal_direction(m))))
        return targets

    # ------------------------------------------------------------------
    def _choose_push_angle(self, m: World):
        """The best push direction whose approach point is inside the field,
        not inside another robot, and not forbidden. None if there is none."""
        b = m.ball
        goal_angle = goal_direction(m)
        bounds = self._bounds(m)
        others = ([(r.x, r.y) for r in m.rivals]
                  + [(r.x, r.y) for r in m.mine if r.id != STRIKER_ID])
        active = [a for a, until in self.banned.items() if until > self.step]

        candidates = [goal_angle] + [goal_angle + k for k in
                                     range(RECOVER_ANGLE_STEP_DEG, 360, RECOVER_ANGLE_STEP_DEG)]
        best, best_score = None, -math.inf
        for ang in candidates:
            a = math.radians(ang)
            p = (b.x - APPROACH_R * math.cos(a), b.y - APPROACH_R * math.sin(a))
            if not inside(p, bounds):
                continue                                   # the approach point is off the field
            if any(math.dist(p, o) < 2 * RRT_ROBOT_RADIUS_M for o in others):
                continue                                   # another robot is standing there
            if any(angle_diff(ang, x) < RECOVER_ANGLE_STEP_DEG for x in active):
                continue                                   # this direction already failed
            # Score: how well the push points at the rival goal (1 = straight at it)...
            score = math.cos(math.radians(ang - goal_angle))
            # ...plus a small preference for keeping the current direction.
            if (self.push_angle is not None
                    and angle_diff(ang, self.push_angle) < RECOVER_ANGLE_STEP_DEG):
                score += RECOVER_KEEP_BONUS
            if score > best_score:
                best, best_score = ang, score
        return best

    def _ready_to_push(self, here, ball, ux, uy):
        """True if the robot is behind the ball for the push direction (ux, uy):
        the ball is in front of it, at most a few cm off the push line."""
        rx, ry = ball[0] - here[0], ball[1] - here[1]
        along = rx * ux + ry * uy                   # how far ahead the ball is
        lateral = abs(rx * uy - ry * ux)           # how far off the line it is
        return 0.0 < along < APPROACH_R + RECOVER_PUSH_TOL_M and lateral < RECOVER_PUSH_TOL_M

    def _stuck(self, here, ball):
        """Jam: during the last second neither the robot nor the ball moved."""
        self.history.append((here, ball))
        if len(self.history) < RECOVER_STUCK_STEPS:
            return False
        (r0, b0), (r1, b1) = self.history[0], self.history[-1]
        if math.dist(r0, r1) < RECOVER_STUCK_MOVE_M and math.dist(b0, b1) < RECOVER_STUCK_MOVE_M:
            self.history.clear()
            return True
        return False

    def _ban(self, angle):
        if angle is not None:
            self.banned[angle] = self.step + RECOVER_BAN_STEPS
            self.path = None                        # forces a new plan

    def _plan(self, start, goal, obstacles, m: World):
        """Like RRTStriker._plan, but reports failure instead of sending the
        robot in a straight line to a point it can't reach."""
        result = plan_rrt(start, goal, obstacles, self._bounds(m), rng=self.rng)
        self.tree_edges = result.edges()
        self.obstacles = obstacles
        self.steps_since_plan = 0
        if result.path is None:
            self.path = None
            return False
        self.path = shortcut(result.path, obstacles)
        return True
