#!/bin/bash
# Build the ROS packages in a Linux workspace and run the Gazebo simulation headless.
# For a Linux shell that has ROS 2 Jazzy and Gazebo Harmonic: WSL Ubuntu, or the dev container.
# (tools/sim/run_gazebo_docker.sh does the same inside the project's Docker image.)
#
#   bash tools/sim/run_gazebo_linux.sh [csv name] [wall seconds] [launch arguments...]
#
#   bash tools/sim/run_gazebo_linux.sh gazebo_flight.csv 60
#   bash tools/sim/run_gazebo_linux.sh gazebo_stop.csv 40 stop_after_s:=10
#   bash tools/sim/run_gazebo_linux.sh gazebo_recover.csv 40 scenario:=recover vehicle_sensors:=false
#
# From Windows:  wsl -d Ubuntu-24.04 -- bash /mnt/c/Users/<you>/CODE/tvc-testbed/tools/sim/run_gazebo_linux.sh ...
#
# The source is copied to $TVC_WS (default ~/tvc_ws) and built there, so the Linux build never
# touches this checkout's build/ and install/. If $TVC_WS already holds a built px4_msgs it is
# used, and the vehicle's nodes (px4_bridge_node ...) are built too. The CSV and the launch's
# output land in out/. Wall seconds is real time: the run is stopped with Ctrl+C after that long.
set -e
NAME=${1:-gazebo.csv}
WALL=${2:-45}
[ $# -ge 2 ] && shift 2 || shift $#
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
WS=${TVC_WS:-$HOME/tvc_ws}
set +u
source /opt/ros/jazzy/setup.bash
mkdir -p "$WS/src" "$ROOT/out"
rm -rf "$WS/src/tvc_control" "$WS/src/tvc_msgs"
cp -r "$ROOT/src/tvc_control" "$ROOT/src/tvc_msgs" "$WS/src/"
find "$WS/src/tvc_control" "$WS/src/tvc_msgs" -name __pycache__ -prune -exec rm -rf {} +
cd "$WS"
[ -f install/px4_msgs/share/px4_msgs/package.xml ] && source install/setup.bash
colcon build --packages-select tvc_msgs tvc_control > "$ROOT/out/${NAME%.csv}.build.log" 2>&1 \
    || { tail -30 "$ROOT/out/${NAME%.csv}.build.log"; exit 1; }
source install/setup.bash
# ROS's own Gazebo packages hide the system's `gz sim`; this brings it back (as in the Dockerfile).
export GZ_CONFIG_PATH=${GZ_CONFIG_PATH:+$GZ_CONFIG_PATH:}/usr/share/gz
timeout -s INT "$WALL" ros2 launch tvc_control gazebo.launch.py gui:=false \
    log_path:="$ROOT/out/$NAME" "$@" > "$ROOT/out/${NAME%.csv}.log" 2>&1 || true
# Gazebo's server does not always end with the launch.
pkill -f "gz sim" 2>/dev/null || true
grep -E "STOP|armed|landed|unpaused|ERROR|Traceback|controller_node:|gazebo_bridge_node:" \
    "$ROOT/out/${NAME%.csv}.log" | head -30
echo "log: out/${NAME%.csv}.log   csv: out/$NAME ($(wc -l < "$ROOT/out/$NAME" 2>/dev/null || echo 0) lines)"
