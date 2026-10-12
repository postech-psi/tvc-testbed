#!/bin/sh
# Build the ROS package in the project's Docker image and run the Gazebo simulation headless.
#
#   sh tools/sim/run_gazebo_docker.sh [csv name] [wall seconds] [launch arguments...]
#
#   sh tools/sim/run_gazebo_docker.sh gazebo_flight.csv 60
#   sh tools/sim/run_gazebo_docker.sh gazebo_recover.csv 60 scenario:=recover vehicle_sensors:=false
#
# The image is built once from this repository:
#   docker build -f docker/dev/Dockerfile -t tvc-testbed:build-fix .
#
# The CSV lands in out/ (the folder is mounted into the container). The source is copied into the
# container and built there, so the Linux build never touches this checkout's build/ and install/.
# Wall seconds is real time: the run stops with Ctrl+C after that long, which closes the CSV. The
# simulation may run slower than real time, so check the last time
# in the CSV before comparing. Set TVC_IMAGE to use another image.
set -e
IMAGE=${TVC_IMAGE:-tvc-testbed:build-fix}
NAME=${1:-gazebo.csv}
WALL=${2:-60}
[ $# -ge 2 ] && shift 2 || shift $#
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
case "$(uname -s)" in MINGW*|MSYS*) ROOT=$(cd "$ROOT" && pwd -W) ;; esac
mkdir -p "$ROOT/out"
MSYS_NO_PATHCONV=1 docker run --rm -v "$ROOT:/host:ro" -v "$ROOT/out:/out" "$IMAGE" bash -c "
set -e
source /opt/ros/jazzy/setup.bash
mkdir -p ~/ws/src && cd ~/ws
cp -r /host/src/tvc_control /host/src/tvc_msgs src/
find src -name __pycache__ -prune -exec rm -rf {} +
colcon build --symlink-install >/tmp/build.log 2>&1 || { tail -30 /tmp/build.log; exit 1; }
source install/setup.bash
timeout -s INT $WALL ros2 launch tvc_control gazebo.launch.py gui:=false log_path:=/out/$NAME $* || true
"
