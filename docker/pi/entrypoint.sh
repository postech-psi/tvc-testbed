#!/bin/bash
# Source ROS, the PX4 messages and, once built, this repo's own workspace.
set -e
source /opt/ros/jazzy/setup.bash
source /opt/px4_ws/install/setup.bash
if [ -f /workspace/install/setup.bash ]; then
    source /workspace/install/setup.bash
fi
exec "$@"
