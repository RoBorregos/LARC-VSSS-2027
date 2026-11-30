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
"""
import math
from collections import deque

from ..planning.rrt import inside, plan_rrt, shortcut
from ..world import Command, World
from .basic import go_to
from .rrt_striker import REPLAN_EVERY, ROBOT_R, RRTStriker

APPROACH_R = 0.08        # distance from the ball's center to the approach point (m)
ANGLE_STEP = 15          # candidate points every 15 degrees around the ball
STUCK_STEPS = 40         # window to detect a jam: 40 steps = 1 s
STUCK_MOVE = 0.02        # in that window, robot AND ball moved less than 2 cm = jam
BAN_STEPS = 80           # a push direction that failed is avoided for 2 s
KEEP_BONUS = 0.3         # preference for the current direction (avoids flickering)
MAX_ATTEMPTS = 3         # directions tried in the same step if RRT finds no path
GOAL_DEPTH = 0.10        # we aim INSIDE the rival goal, not at its line (m)


def goal_direction(m: World):
    """Direction (degrees) from the ball to a point inside the rival goal.
    Aiming inside (not at the goal line) matters when the ball is already
    next to the goal line: then the push goes into the goal, not along it."""
    return math.degrees(math.atan2(-m.ball.y, m.length / 2 + GOAL_DEPTH - m.ball.x))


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
        self.history = deque(maxlen=STUCK_STEPS)   # last (robot, ball) positions

    def decide(self, m: World) -> list[Command]:
        self.step += 1
        commands = [c for c in self.basic.decide(m) if c.id != 0]
        me = next((r for r in m.mine if r.id == 0), None)
        if me is None:
            return commands
        here, ball = (me.x, me.y), (m.ball.x, m.ball.y)

        # 1. Jam? Then the current direction doesn't work: forbid it for a while.
        if self._stuck(here, ball):
            self._ban(self.push_angle)

        for _ in range(MAX_ATTEMPTS):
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
                commands.append(go_to(me, ball[0] + 0.10 * ux, ball[1] + 0.10 * uy,
                                      m.omni, look_degrees=self.push_angle))
                return commands

            # 4. Otherwise, plan a path to the approach point (like RRTStriker).
            obstacles = self._obstacles(m, here, self.approach)
            self.steps_since_plan += 1
            needs_plan = (self.path is None
                          or self.steps_since_plan >= REPLAN_EVERY
                          or math.dist(self.path[-1], self.approach) > 0.05
                          or not self._still_free(here, obstacles))
            if not needs_plan or self._plan(here, self.approach, obstacles, m):
                commands.append(self._follow(me, m.omni, self.push_angle))
                return commands
            # RRT found no path to that point: forbid it and try another one.
            self._ban(self.push_angle)

        # 5. Nothing reachable (e.g. surrounded in a corner): push the ball
        #    from wherever we are, so the game goes on.
        self.path, self.approach = None, None
        goal_angle = goal_direction(m)
        commands.append(go_to(me, ball[0], ball[1], m.omni, look_degrees=goal_angle))
        return commands


    # ------------------------------------------------------------------
    def _bounds(self, m: World):
        """Where the robot's CENTER can be: the field minus the robot's radius."""
        return (-m.length / 2 + ROBOT_R, m.length / 2 - ROBOT_R,
                -m.width / 2 + ROBOT_R, m.width / 2 - ROBOT_R)

    def _choose_push_angle(self, m: World):
        """The best push direction whose approach point is inside the field,
        not inside another robot, and not forbidden. None if there is none."""
        b = m.ball
        goal_angle = goal_direction(m)
        bounds = self._bounds(m)
        others = [(r.x, r.y) for r in m.rivals] + [(r.x, r.y) for r in m.mine if r.id != 0]
        active = [a for a, until in self.banned.items() if until > self.step]

        candidates = [goal_angle] + [goal_angle + k for k in range(ANGLE_STEP, 360, ANGLE_STEP)]
        best, best_score = None, -math.inf
        for ang in candidates:
            a = math.radians(ang)
            p = (b.x - APPROACH_R * math.cos(a), b.y - APPROACH_R * math.sin(a))
            if not inside(p, bounds):
                continue                                   # the approach point is off the field
            if any(math.dist(p, o) < 2 * ROBOT_R for o in others):
                continue                                   # another robot is standing there
            if any(angle_diff(ang, x) < ANGLE_STEP for x in active):
                continue                                   # this direction already failed
            # Score: how well the push points at the rival goal (1 = straight at it)...
            score = math.cos(math.radians(ang - goal_angle))
            # ...plus a small preference for keeping the current direction.
            if self.push_angle is not None and angle_diff(ang, self.push_angle) < ANGLE_STEP:
                score += KEEP_BONUS
            if score > best_score:
                best, best_score = ang, score
        return best

    def _ready_to_push(self, here, ball, ux, uy):
        """True if the robot is behind the ball for the push direction (ux, uy):
        the ball is in front of it, at most a few cm off the push line."""
        rx, ry = ball[0] - here[0], ball[1] - here[1]
        along = rx * ux + ry * uy                   # how far ahead the ball is
        lateral = abs(rx * uy - ry * ux)           # how far off the line it is
        return 0.0 < along < APPROACH_R + 0.03 and lateral < 0.03

    def _stuck(self, here, ball):
        """Jam: during the last second neither the robot nor the ball moved."""
        self.history.append((here, ball))
        if len(self.history) < STUCK_STEPS:
            return False
        (r0, b0), (r1, b1) = self.history[0], self.history[-1]
        if math.dist(r0, r1) < STUCK_MOVE and math.dist(b0, b1) < STUCK_MOVE:
            self.history.clear()
            return True
        return False

    def _ban(self, angle):
        if angle is not None:
            self.banned[angle] = self.step + BAN_STEPS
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
