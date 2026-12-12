"""Example strategy: striker, defender and goalkeeper.

Everything is from "my perspective": I always attack towards +x,
my own goal is at x = -length/2.
"""
import math

from ..constants import (DEFENDER_BALL_FRACTION, DEFENDER_ID, DEFENDER_MAX_X_M,
                         GOALIE_GOAL_LINE_OFFSET_M, GOALIE_LOOK_DEG,
                         SHOT_Y_OFFSET_M, STRIKER_ALIGNED_TOL_M,
                         STRIKER_BEHIND_BALL_M, STRIKER_ID,
                         STRIKER_PUSH_PAST_BALL_M)
from ..world import Target, World


class Basic:
    def decide(self, m: World) -> list[Target]:
        targets = []
        rival_goal = (m.length / 2, 0.0)
        my_goal = (-m.length / 2, 0.0)
        b = m.ball

        # Aim at the side of the goal that the rival goalkeeper leaves free
        # (the rival closest to its own goal).
        # What does min(..., key=lambda ...) do?
        keeper = min(m.rivals, key=lambda r: abs(r.x - rival_goal[0]), default=None)
        y_shot = SHOT_Y_OFFSET_M if (keeper is None or keeper.y < 0) else -SHOT_Y_OFFSET_M

        for r in m.mine:
            if r.id == STRIKER_ID:      # --- striker: gets behind the ball and pushes ---
                dx, dy = rival_goal[0] - b.x, y_shot - b.y
                d = math.hypot(dx, dy)
                ux, uy = dx / d, dy / d                     # direction ball -> rival goal
                # What is the 'behind' point, and why 8 cm?
                behind = (b.x - STRIKER_BEHIND_BALL_M * ux, b.y - STRIKER_BEHIND_BALL_M * uy)
                if math.hypot(r.x - behind[0], r.y - behind[1]) < STRIKER_ALIGNED_TOL_M:
                    target = (b.x + STRIKER_PUSH_PAST_BALL_M * ux,
                              b.y + STRIKER_PUSH_PAST_BALL_M * uy)   # aligned: push!
                else:
                    target = behind
                targets.append(Target(r.id, *target, theta=math.atan2(uy, ux)))

            elif r.id == DEFENDER_ID:    # --- defender: between the ball and my goal, not past midfield ---
                x = my_goal[0] + DEFENDER_BALL_FRACTION * (b.x - my_goal[0])
                y = my_goal[1] + DEFENDER_BALL_FRACTION * (b.y - my_goal[1])
                # theta=0.0: an omni defender looks towards the rival goal (+x).
                targets.append(Target(r.id, min(x, DEFENDER_MAX_X_M), y, theta=0.0))

            else:              # --- goalkeeper: follows the ball's y in front of the goal ---
                y = max(-m.goal_width / 2, min(m.goal_width / 2, b.y))
                targets.append(Target(r.id, my_goal[0] + GOALIE_GOAL_LINE_OFFSET_M, y,
                                      theta=math.radians(GOALIE_LOOK_DEG)))

        return targets
