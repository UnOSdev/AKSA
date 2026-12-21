#!/bin/bash
# Source ROS 2 and the AKSA workspace, then run the given command (default: an interactive shell).
source /opt/ros/humble/setup.bash
source /root/workspace/ros2_ws/install/setup.bash
exec "$@"
