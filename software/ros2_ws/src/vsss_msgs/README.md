# vsss_msgs

ROS 2 (Jazzy) interface package with the contract between **Strategy** and
**Position control**:

    Vision ──pose──► Strategy ──Target──► Position control ──(vx, vy, ω)──► WiFi ──► robot

It only defines messages: it has **no nodes**.

| Message | What it is |
|---|---|
| `vsss_msgs/msg/Target` | The goal for ONE own robot. |
| `vsss_msgs/msg/Targets` | The goals for all own robots in one message, so they arrive together. |

See the comments in [msg/Target.msg](msg/Target.msg) and
[msg/Targets.msg](msg/Targets.msg) for every field.

## Topic

| Topic | Type | Publisher | Rate |
|---|---|---|---|
| `/strategy/targets` | `vsss_msgs/msg/Targets` | strategy | vision rate: one message per processed camera frame |

`header.stamp` = when strategy computed the targets; `header.frame_id` = `"field"`.

## Frame

All positions and headings are in the real **FIELD frame**, NOT the team
perspective used inside `vsss.world.World` (where each team always attacks
towards +x):

- Origin at the field center.
- x along the field length, y along the width.
- theta counterclockwise from +x.
- +x points towards a fixed goal (TODO: which one, with vision).
- +y is +x rotated 90° counterclockwise, seen from the camera (above the field).

Strategy converts from its team perspective to the field frame before
publishing (like `command_to_field` in `software/vsss/world.py`), so control
and vision never need to know the team color.

TODO: confirm which side is +x with vision (its calibration is not defined yet).

## Units

SI: meters, radians, m/s. Careful: `vsss.world` uses degrees for angles, so
convert to radians before publishing.

## Optional fields

ROS messages have no "None", so these values mean "not set":

- `has_theta = false`: "don't care", control chooses the heading (`theta` is ignored).
- `max_speed = 0`: use control's default speed.

Do NOT use NaN for "don't care".

## Staleness

Control must stop the robots if the newest `Targets` is older than a short
timeout (suggested 200 ms, tunable). This way a crashed or frozen strategy node
never leaves the robots running.

## Build and inspect

```bash
cd software/ros2_ws
colcon build --packages-select vsss_msgs
source install/setup.bash
ros2 interface show vsss_msgs/msg/Targets
```

Publish once and watch it (two terminals, both with `install/setup.bash` sourced):

```bash
ros2 topic echo /strategy/targets
```

```bash
ros2 topic pub --once /strategy/targets vsss_msgs/msg/Targets \
  "{header: {frame_id: field}, targets: [{robot_id: 0, x: 0.3, y: 0.1, has_theta: true, theta: 1.57, pass_through: false, max_speed: 0.0}]}"
```
