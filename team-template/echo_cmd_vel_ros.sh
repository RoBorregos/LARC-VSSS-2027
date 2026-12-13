#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
exec ros2 topic echo /robot_0/cmd_vel
