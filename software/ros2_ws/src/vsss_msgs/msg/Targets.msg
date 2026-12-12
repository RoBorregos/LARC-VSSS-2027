# Goals for all own robots in one message, so they arrive together.
# Published by strategy on /strategy/targets, once per processed camera frame.

std_msgs/Header header  # stamp = when strategy computed them; frame_id = "field"
Target[] targets        # one entry per own robot that has a goal
