# Goal for ONE own robot, computed by strategy for position control.
# Frame: real FIELD frame (see README), NOT the team perspective of vsss.world.World.

uint8   robot_id      # own team's robot, 0..2 (same ids as the simulator)
float32 x             # m, FIELD frame (see README)
float32 y             # m, FIELD frame
bool    has_theta     # false = "don't care": control chooses the heading
float32 theta         # rad, FIELD frame, counterclockwise; only valid if has_theta
bool    pass_through  # true = don't stop at this point (path waypoint, pushing the ball)
float32 max_speed     # m/s; 0 = use control's default
