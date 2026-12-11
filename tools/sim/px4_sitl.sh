#!/bin/bash
# Run the real PX4 firmware (software build, v1.17.0) with the DDS agent, so the vehicle's own
# programs can be tested against PX4 without the vehicle. For a Linux shell with ROS 2 Jazzy:
# WSL Ubuntu or the dev container.
#
#   bash tools/sim/px4_sitl.sh start      start PX4 and the agent in the background
#   bash tools/sim/px4_sitl.sh stop       stop both
#   bash tools/sim/px4_sitl.sh shell CMD  run a PX4 shell command, e.g. shell commander status
#   bash tools/sim/px4_sitl.sh run CMD    run CMD with ROS, PX4's messages and this repo's packages
#                                     sourced, e.g. run ros2 run tvc_control px4_status
#
# Needs, once:
#   git clone --depth 1 -b v1.17.0 --recurse-submodules --shallow-submodules \
#       https://github.com/PX4/PX4-Autopilot.git ~/px4-v1.17.0
#   CMAKE_BUILD_PARALLEL_LEVEL=4 make -C ~/px4-v1.17.0 px4_sitl_nolockstep
#   a workspace $TVC_WS (default ~/tvc_ws) holding px4_msgs release/1.17, built with colcon
#   MicroXRCEAgent on the PATH (Micro-XRCE-DDS-Agent v2.4.3)
#
# PX4 runs its built-in quadrotor simulation ("SIH"), NOT this vehicle: the vehicle's thrust
# and gimbal do nothing sensible to it. What is real is everything between the controller and
# the autopilot: the v1.17 messages, arming and its checks, Offboard mode, the offboard-loss
# failsafe, forced disarm, and the timing figures. The vehicle's dynamics are the business of
# the Gazebo scenario and the Python rehearsal.
# Use PX4's supported no-lockstep build: this suite and the ROS nodes use wall time.
# SIH lockstep advances a synthetic clock by fixed steps; scheduler oversleep in WSL
# accumulates drift and resets DDS timesync, invalidating genuine source timestamps.
# TVC_SITL_BUILD may name another build directory with CONFIG_BOARD_NOLOCKSTEP=1.
#
# The parameters that matter for those tests are set as on the Pixhawk (config/px4/*.params).
# DDS is isolated from the real vehicle: domain 28 by default, localhost only.
# Override with TVC_SITL_DOMAIN_ID=1..232 (never 0), consistently for all helpers.
set -e
SITL_DOMAIN_ID=${TVC_SITL_DOMAIN_ID:-28}
if ! [[ "$SITL_DOMAIN_ID" =~ ^[1-9][0-9]{0,2}$ ]] || [ "$SITL_DOMAIN_ID" -gt 232 ]; then
    echo "TVC_SITL_DOMAIN_ID must be an integer from 1 to 232; domain 0 is reserved for hardware" >&2
    exit 2
fi
readonly SITL_DOMAIN_ID

isolate_domain() {
    export TVC_SITL_DOMAIN_ID="$SITL_DOMAIN_ID"
    export ROS_DOMAIN_ID="$SITL_DOMAIN_ID" ROS_LOCALHOST_ONLY=1
    # PX4 v1.17 rcS reads ROS_DOMAIN_ID and PX4_PARAM_* BEFORE starting DDS.
    # The client requests the Agent's participant in that domain, on loopback.
    export PX4_PARAM_UXRCE_DDS_PTCFG=1
    # Same estimator contract as the vehicle, set before EKF/DDS startup.
    export PX4_PARAM_SYS_HAS_MAG=1 PX4_PARAM_EKF2_MAG_TYPE=0
    export PX4_PARAM_EKF2_GPS_CTRL=5 PX4_PARAM_EKF2_HGT_REF=0
    export PX4_PARAM_SENS_IMU_MODE=1 PX4_PARAM_SENS_MAG_MODE=1
    export PX4_PARAM_EKF2_MULTI_IMU=0 PX4_PARAM_EKF2_MULTI_MAG=0
    # Positive-heading test fixture, simulator only. v1.17 uses HEAD_NOISE when
    # resetting yaw covariance; changing it after initialization does not reset
    # the stationary covariance. Keep the production 10-degree quality gate.
    export PX4_PARAM_EKF2_HEAD_NOISE=0.15
}
isolate_domain
PX4_DIR=${PX4_DIR:-$HOME/px4-v1.17.0}
BUILD=${TVC_SITL_BUILD:-$PX4_DIR/build/px4_sitl_nolockstep}
WS=${TVC_WS:-$HOME/tvc_ws}
RUN=${TVC_SITL_RUN:-/tmp/tvc-px4-sitl-$SITL_DOMAIN_ID}
export TVC_SITL_RUN="$RUN"
ROOT=$(cd "$(dirname "$0")/../.." && pwd)

environment() {
    set +u
    # ROS and Ubuntu SciPy share the system NumPy ABI. User-site packages may
    # belong to unrelated notebooks and use a different NumPy major version.
    export PYTHONNOUSERSITE=1
    source /opt/ros/jazzy/setup.bash
    [ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
    isolate_domain                 # workspace setup must not change the domain
}

owned_pid() {
    local name=$1 pid expected
    [ -f "$RUN/$name.pid" ] || return 1
    read -r pid < "$RUN/$name.pid"
    [[ "$pid" =~ ^[1-9][0-9]*$ ]] && kill -0 "$pid" 2>/dev/null || return 1
    [ "$(readlink -f "/proc/$pid/cwd")" = "$(readlink -f "$RUN")" ] || return 1
    expected=px4
    [ "$name" = agent ] && expected=MicroXRCEAgent
    [ "$(cat "/proc/$pid/comm")" = "$expected" ] || return 1
    echo "$pid"
}

stop_owned() {
    local name pid
    for name in px4 agent; do
        if pid=$(owned_pid "$name"); then kill "$pid" 2>/dev/null || true; fi
        rm -f "$RUN/$name.pid"
    done
    rm -f "$RUN/domain_id"
}

check_isolation() {
    local running_pid
    running_pid=$(owned_pid px4) && owned_pid agent > /dev/null \
        && [ "$(readlink -f "/proc/$running_pid/exe")" = "$(readlink -f "$BUILD/bin/px4")" ] \
        && [ "$(cat "$RUN/domain_id" 2>/dev/null)" = "$SITL_DOMAIN_ID" ] \
        && "$BUILD/bin/px4-param" compare UXRCE_DDS_DOM_ID "$SITL_DOMAIN_ID" > /dev/null \
        && "$BUILD/bin/px4-param" compare UXRCE_DDS_PTCFG 1 > /dev/null \
        && "$BUILD/bin/px4-uxrce_dds_client" status | grep -q "Localhost only: *yes" \
        || { echo "SITL isolation is not verified for domain $SITL_DOMAIN_ID; refusing command" >&2; return 1; }
}

case "${1:-}" in
start)
    [ -x "$BUILD/bin/px4" ] || { echo "no PX4 build at $BUILD (see the top of this file)"; exit 1; }
    grep -q '^#define CONFIG_BOARD_NOLOCKSTEP 1$' "$BUILD/px4_boardconfig.h" 2>/dev/null \
        || { echo "SITL wall-clock tests require a no-lockstep PX4 build; refusing start" >&2; exit 1; }
    # Fail BEFORE starting any process if this build lacks v1.17's startup hooks.
    awk '
      /"PX4_PARAM_"\*/ {parameters=NR}
      /param set UXRCE_DDS_DOM_ID \$ROS_DOMAIN_ID/ {domain=NR}
      /^[[:space:]]*uxrce_dds_client start/ {client=NR; exit}
      END {exit !(parameters && domain && client && parameters<client && domain<client)}
    ' "$BUILD/etc/init.d-posix/rcS" || { echo "PX4 startup does not prove DDS isolation before client start" >&2; exit 1; }
    if pgrep -x px4 > /dev/null || pgrep -x MicroXRCEAgent > /dev/null; then
        echo "A local PX4 or DDS Agent is already running; refusing to share it" >&2
        exit 1
    fi
    mkdir -p "$RUN"
    cd "$RUN"
    # Start from PX4's own defaults every time: a parameter set in an earlier run would stay.
    rm -f "$RUN"/parameters*.bson
    PX4_SIM_MODEL=sihsim_quadx nohup "$BUILD/bin/px4" -d "$BUILD/etc" > "$RUN/px4.log" 2>&1 &
    echo $! > "$RUN/px4.pid"
    nohup MicroXRCEAgent udp4 -p 8888 > "$RUN/agent.log" 2>&1 &
    echo $! > "$RUN/agent.pid"
    echo "$SITL_DOMAIN_ID" > "$RUN/domain_id"
    sleep 8
    if ! check_isolation; then stop_owned; exit 1; fi
    # As on the Pixhawk: disarm when the offboard signal is lost for 0.5 s, disarm on RC loss.
    # No transmitter here: accept arming without one (COM_RC_IN_MODE 4 = no manual control needed).
    # COM_DISARM_PRFLT and COM_DISARM_LAND are 0 on the Pixhawk: with their defaults PX4 disarms
    # 10 s after arming, because it never sees this vehicle take off.
    for setting in "COM_OBL_RC_ACT 7" "COM_OF_LOSS_T 0.5" "NAV_RCL_ACT 6" "COM_RC_IN_MODE 4" \
                   "COM_KILL_DISARM 5" "NAV_DLL_ACT 0" "COM_DISARM_PRFLT 0" "COM_DISARM_LAND 0" \
                   "PWM_MAIN_FUNC5 201" "PWM_MAIN_FUNC6 202"; do
        "$BUILD/bin/px4-param" set $setting > /dev/null
    done
    echo "PX4 SITL isolated on DDS domain $SITL_DOMAIN_ID, localhost only (log $RUN/px4.log); agent UDP 8888"
    ;;
stop)
    stop_owned
    echo "stopped"
    ;;
check)
    check_isolation
    echo "SITL isolation verified: domain $SITL_DOMAIN_ID, localhost only"
    ;;
shell)
    shift
    check_isolation
    command=$1
    shift
    "$BUILD/bin/px4-$command" "$@"
    ;;
run)
    shift
    environment
    exec "$@"
    ;;
build)
    # Copy this checkout's packages into the workspace and build them next to px4_msgs.
    environment
    mkdir -p "$WS/src"
    rm -rf "$WS/src/tvc_control" "$WS/src/tvc_msgs"
    cp -r "$ROOT/src/tvc_control" "$ROOT/src/tvc_msgs" "$WS/src/"
    find "$WS/src/tvc_control" "$WS/src/tvc_msgs" -name __pycache__ -prune -exec rm -rf {} +
    cd "$WS" && colcon build --packages-select tvc_msgs tvc_control
    ;;
*)
    sed -n '2,12p' "$0"
    exit 1
    ;;
esac
