#!/bin/bash
# Test the vehicle's programs against the real PX4 firmware in software (see tools/sim/px4_sitl.sh).
#
#   bash tools/sim/px4_sitl_tests.sh            all cases
#   bash tools/sim/px4_sitl_tests.sh stop tilt  only these cases
#
# Each case starts px4_bridge_node and controller_node with vehicle.launch.py, selects Offboard
# and arms through px4_command, does one thing, and checks what PX4 and the bridge did:
#
#   flight      a whole flight in height mode runs to its end and the bridge disarms PX4;
#               arming again starts the next flight with nothing to reset
#   stop        situation 1, someone stops it: px4_command action:=stop in mid-flight
#   kill        situation 1, someone stops it: a transmitter is simulated, the thrust follows
#               its stick, and its kill switch channel ends the flight
#   tip         situation 2, it tips over: the motors are enabled and PX4's simulated quadrotor
#               falls over
#   controller  situation 3, a link is lost: the controller is killed in mid-flight
#   pi          situation 3, a link is lost: the bridge is killed too; PX4's own failsafe disarms
#
# PX4 simulates a quadrotor here, not this vehicle: nothing flies. The cases test the messages,
# arming, the stops and the timing.
#
# Results and every program's output are in out/sitl/. PASS means the expected lines were
# found; read the logs before trusting a PASS for anything else.
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
T="$ROOT/tools/sim/px4_sitl.sh"
# No ROS command, including the simulated RC publisher, runs before this check.
export TVC_SITL_DOMAIN_ID=${TVC_SITL_DOMAIN_ID:-28}
bash "$T" check || exit 2
export ROS_DOMAIN_ID="$TVC_SITL_DOMAIN_ID" ROS_LOCALHOST_ONLY=1
OUT="$ROOT/out/sitl"
LOGS=/tmp/tvc-sitl-logs
PX4_LOG=${TVC_SITL_RUN:-/tmp/tvc-px4-sitl-$TVC_SITL_DOMAIN_ID}/px4.log
mkdir -p "$OUT" "$LOGS"
CASES=${@:-flight stop kill controller pi tip}
FAILED=0

run() { bash "$T" run "$@"; }
command() { run ros2 run tvc_control px4_command --ros-args -p action:="$1" "${@:2}" 2>&1 | grep -v "^\[" ; }
is_armed() { run timeout 15 ros2 run tvc_control px4_status 2>/dev/null | grep -q "^armed: *True"; }

start_nodes() {         # $1 case name, rest: launch arguments
    CASE=$1
    shift
    bash "$T" shell param set COM_RC_IN_MODE 4 > /dev/null
    # Not through run(): $! must be the launch itself, so that Ctrl+C reaches it.
    setsid bash "$T" run ros2 launch tvc_control vehicle.launch.py logs:=$LOGS run:=$CASE record:=false "$@" \
        > "$OUT/$CASE.log" 2>&1 &
    LAUNCH=$!
    sleep 6
}

stop_nodes() {
    [ -n "${LAUNCH:-}" ] || return 0
    # TERM, not INT: a background job of a script has Ctrl+C switched off.
    kill -TERM -- "-$LAUNCH" 2>/dev/null || true
    for _ in 1 2 3 4 5 6 7 8 9 10; do kill -0 -- "-$LAUNCH" 2>/dev/null || break; sleep 1; done
    kill -KILL -- "-$LAUNCH" 2>/dev/null || true
    LAUNCH=""
    cp "$(ls -dt $LOGS/*_$CASE | head -1)/controller.csv" "$OUT/$CASE.csv" 2>/dev/null
    sleep 2
}

kill_node() {
    local pid
    for pid in $(pgrep -g "$LAUNCH" -f "lib/tvc_control/$1"); do kill -KILL "$pid"; done
}

cleanup() {
    if [ -n "${RC:-}" ]; then kill -TERM -- "-$RC" 2>/dev/null || true; RC=""; fi
    stop_nodes
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

expect() {              # $1 what, $2 pattern, $3 file
    if grep -q -E "$2" "$3"; then
        echo "  PASS  $1"
    else
        echo "  FAIL  $1   (no /$2/ in $3)"
        FAILED=$((FAILED + 1))
    fi
}

expect_disarmed() {
    if is_armed; then
        echo "  FAIL  PX4 is still armed"
        FAILED=$((FAILED + 1))
        command stop > /dev/null
    else
        echo "  PASS  PX4 is disarmed"
    fi
}

arm() {
    command offboard > "$OUT/$CASE.commands.log"
    command arm "$@" >> "$OUT/$CASE.commands.log"
    # px4_command prints the state it saw after the command; a later look could already be
    # after the stop the case is waiting for.
    expect "armed in Offboard" "arm: answer .*accepted.*armed=True mode=Offboard" "$OUT/$CASE.commands.log"
}

for CASE_NAME in $CASES; do
    echo "== $CASE_NAME"
    MARK=$(wc -l < "$PX4_LOG")
    case $CASE_NAME in
    flight)
        start_nodes flight motors_enabled:=false vertical:=height height_m:=0.3 hold_s:=3
        arm -p allow_no_rc:=true
        sleep 22
        expect "controller ran the height flight" "controller_node: flight, holding 0.30 m" "$OUT/flight.log"
        expect "flight ended by landing" "landed: disarming" "$OUT/flight.log"
        expect "bridge saw PX4 disarm" "PX4 disarmed: external command" "$OUT/flight.log"
        expect_disarmed
        command arm -p allow_no_rc:=true > "$OUT/flight.rearm.log"
        expect "armed again with nothing to reset" "arm: answer .*accepted.*armed=True" "$OUT/flight.rearm.log"
        command stop > /dev/null
        stop_nodes
        run python3 "$ROOT/tools/analysis/flight_report.py" "$OUT/flight.csv" > "$OUT/flight.report.log" 2>&1
        expect "sequence went through climb, fly and land" "climb .*fly .*land " <(tr '\n' ' ' < "$OUT/flight.report.log")
        ;;
    stop)
        start_nodes stop motors_enabled:=false vertical:=fraction thrust_fraction:=0.9 hold_s:=30
        arm -p allow_no_rc:=true
        sleep 5
        command stop > "$OUT/stop.stop.log"
        sleep 1
        expect "bridge ended the flight on the stop command" "STOP: operator stop" "$OUT/stop.log"
        expect_disarmed
        stop_nodes
        ;;
    kill)
        start_nodes kill motors_enabled:=false vertical:=stick
        bash "$T" shell param set COM_RC_IN_MODE 1 > /dev/null
        # Stick at the bottom, then mid-stick (just under the weight), then the kill switch.
        setsid bash "$T" run python3 "$ROOT/tools/sim/sitl_rc.py" "0:throttle=-1,aux1=-1" "12:throttle=0" "20:aux1=1" \
            > "$OUT/kill.transmitter.log" 2>&1 &
        RC=$!
        sleep 4
        run timeout 15 ros2 run tvc_control px4_status > "$OUT/kill.status.log" 2>&1
        expect "PX4 passes the sticks and the kill channel on" "aux channels: *1=-1.00" "$OUT/kill.status.log"
        arm
        sleep 20
        expect "bridge ended the flight on the kill switch" "STOP: kill switch" "$OUT/kill.log"
        expect_disarmed
        kill -TERM -- "-$RC" 2>/dev/null || true
        RC=""
        stop_nodes
        run python3 "$ROOT/tools/analysis/flight_report.py" "$OUT/kill.csv" > "$OUT/kill.report.log" 2>&1
        expect "the stick set the thrust" "attitude loop on" "$OUT/kill.report.log"
        bash "$T" shell param set COM_RC_IN_MODE 4 > /dev/null
        ;;
    tip)
        start_nodes tip motors_enabled:=true vertical:=fraction thrust_fraction:=0.9 hold_s:=30
        arm -p allow_no_rc:=true
        sleep 14
        expect "bridge ended the flight when it tipped over" "STOP: tipped over" "$OUT/tip.log"
        expect_disarmed
        stop_nodes
        # The simulated quadrotor now lies on its side: start PX4 afresh for whatever follows.
        bash "$T" stop > /dev/null
        bash "$T" start > /dev/null
        ;;
    controller)
        start_nodes controller motors_enabled:=false vertical:=fraction thrust_fraction:=0.9 hold_s:=30
        arm -p allow_no_rc:=true
        sleep 5
        kill_node controller_node
        sleep 2
        expect "bridge ended the flight on the lost link" "STOP: link lost" "$OUT/controller.log"
        expect_disarmed
        stop_nodes
        ;;
    pi)
        start_nodes pi motors_enabled:=false vertical:=fraction thrust_fraction:=0.9 hold_s:=30
        arm -p allow_no_rc:=true
        sleep 5
        kill_node controller_node
        kill_node px4_bridge_node
        sleep 3
        tail -n +$MARK "$PX4_LOG" > "$OUT/pi.px4.log"
        expect "PX4 disarmed by its own failsafe" "[Dd]isarmed by failsafe|Failsafe activated" "$OUT/pi.px4.log"
        expect_disarmed
        stop_nodes
        ;;
    *)
        echo "unknown case $CASE_NAME"
        ;;
    esac
    grep -h -E "state .* Hz; state age" "$OUT/$CASE_NAME.log" | tail -1 | sed 's/.*\]: /  timing: /'
done
echo "failed checks: $FAILED"
exit $FAILED
