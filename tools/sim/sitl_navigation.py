"""Exercise GPS HOLD through real ROS messages on isolated PX4 SITL, disarmed.

Run via px4_sitl.sh run while vehicle.launch.py is running with motors disabled.
No arm or actuator command is sent. The helper initializes a declared low-variance
heading fixture before EKF startup; the production heading gate is unchanged.
This test briefly removes the simulator's GPS fix and restores its original parameter.
"""
from collections import deque
import math
import os
from pathlib import Path
import subprocess
import time
import re

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from tvc_msgs.msg import AutopilotState, ControlDebug

OBSERVER_HISTORY_S = 0.5  # Cover the production source-age window, not a GPS readiness delay.


def capture_distance(target_xy, positions, requested_at):
    """Nearest independently received usable XY around this particular ON request."""
    distances = [math.dist(target_xy, (x, y)) for received, x, y in positions
                 if requested_at - OBSERVER_HISTORY_S <= received <= requested_at + OBSERVER_HISTORY_S
                 and all(math.isfinite(value) for value in (*target_xy, x, y))]
    return min(distances, default=math.inf)


def main():
    domain = os.environ.get('ROS_DOMAIN_ID', '0')
    if not domain.isdigit() or not 1 <= int(domain) <= 232 or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise SystemExit('SITL navigation test requires an isolated nonzero localhost DDS domain')
    helper = str(Path(__file__).with_name('px4_sitl.sh'))
    subprocess.run(['bash', helper, 'check'], check=True)
    def read_parameter(name):
        output = subprocess.check_output(['bash', helper, 'shell', 'param', 'show', name], text=True)
        match = re.search(re.escape(name) + r'[^\n]*:\s*([-+0-9.eE]+)', output)
        if not match:
            raise RuntimeError('cannot read simulator parameter ' + name)
        return match.group(1)

    # HEAD_NOISE seeds yaw covariance at alignment; regular v1.17 magnetic
    # observations use MAG_NOISE. Runtime HEAD_NOISE tuning cannot recreate a
    # freshly aligned good-heading case. Require the helper's startup fixture.
    if abs(float(read_parameter('EKF2_HEAD_NOISE')) - 0.15) > 1e-5:
        raise RuntimeError('restart isolated SITL with the helper to initialize the heading fixture')
    old_gps_used = read_parameter('SIM_GPS_USED')
    rclpy.init()
    node = Node('sitl_navigation_check')
    seen = {}
    positions = deque(maxlen=300)

    def on_autopilot(message):
        seen['ap'] = message
        if (message.position_valid and message.heading_valid and message.gps_valid
                and math.isfinite(message.navigation_x_m) and math.isfinite(message.navigation_y_m)):
            positions.append((time.monotonic(), message.navigation_x_m, message.navigation_y_m))

    node.create_subscription(ControlDebug, '/tvc/debug', lambda m: seen.update(debug=m), 10)
    node.create_subscription(AutopilotState, '/tvc/autopilot', on_autopilot, 10)
    publisher = node.create_publisher(String, '/tvc/position_hold', 10)

    def wait_for(label, predicate, timeout=60, details=None):
        end = time.monotonic() + timeout
        previous = None
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
            if seen.get('ap') is not None and seen['ap'].armed:
                raise RuntimeError('navigation test expects the simulator disarmed')
            debug = seen.get('debug')
            if debug:
                status = (debug.position_hold_state, debug.position_hold_reason)
                if status != previous:
                    print('  state:', *status, flush=True)
                previous = status
                if predicate(debug):
                    print('  PASS', label, flush=True)
                    return debug
        raise RuntimeError('%s: timed out; last state %r%s' % (
            label, previous, '; ' + details() if details else ''))

    def select(value):
        publisher.publish(String(data=value))

    def target(debug):
        return (debug.position_reference_x_m, debug.position_reference_y_m)

    def capture(label):
        # READY may be the first debug callback, before this observer has serviced
        # any independent AutopilotState callbacks. Observe the possible input-age
        # window before ON so its exact captured sample can be checked independently.
        wait_for('navigation observer has current source history',
                 lambda d: d.position_hold_ready and d.position_hold_state == 'ready'
                 and len(positions) >= 2
                 and positions[-1][0] - positions[0][0] >= OBSERVER_HISTORY_S
                 and time.monotonic() - positions[-1][0] <= OBSERVER_HISTORY_S, 5)
        requested = time.monotonic()
        select('on')
        debug = wait_for(label, lambda d: d.position_hold_enabled and d.position_hold_state == 'on', 5)
        captured = target(debug)
        # Debug and AP use separate DDS subscriptions. The confirming debug sample
        # can be serviced before the AP sample that supplied the controller's XY.
        wait_for('ON target matches an independently observed current local-position sample',
                 lambda d: d.position_hold_enabled and target(d) == captured
                 and capture_distance(captured, positions, requested) < 1e-4, 1,
                 details=lambda: 'target=%r observed=%d nearest_distance_m=%g' % (
                     captured, len(positions), capture_distance(captured, positions, requested)))
        print('  captured target:', *target(debug), flush=True)
        return debug

    try:
        wait_for('current usable GPS navigation ready', lambda d: d.position_hold_ready
                 and d.position_hold_state == 'ready')
        first = capture('ON confirmed at current local position')
        select('on')
        repeated = wait_for('repeated ON keeps selected target', lambda d: d.position_hold_enabled, 5)
        assert target(repeated) == target(first)
        select('off')
        wait_for('OFF confirmed by controller', lambda d: not d.position_hold_enabled, 5)
        again = capture('new ON captures current local position')
        reference = target(again)
        reset_key = (seen['ap'].xy_reset_counter, seen['ap'].vxy_reset_counter,
                     seen['ap'].heading_reset_counter)
        # v1.17 sensor_gps_sim emits fix_type=0 below four satellites. Restore as
        # soon as the bridge/controller observes it, before an EKF outage reset.
        subprocess.run(['bash', helper, 'shell', 'param', 'set', 'SIM_GPS_USED', '0'], check=True)
        paused = wait_for('GPS quality loss suspends correction while keeping ON',
                          lambda d: d.position_hold_state == 'suspended'
                          and d.position_hold_enabled and not seen['ap'].gps_valid, 5)
        assert target(paused) == reference
        subprocess.run(['bash', helper, 'shell', 'param', 'set', 'SIM_GPS_USED', old_gps_used], check=True)
        restored = wait_for('fresh valid GPS resumes the same selected target',
                            lambda d: d.position_hold_state == 'on' and d.position_hold_enabled, 20)
        assert target(restored) == reference
        assert reset_key == (seen['ap'].xy_reset_counter, seen['ap'].vxy_reset_counter,
                             seen['ap'].heading_reset_counter), 'transient fixture must not reset the estimator'
    finally:
        try:
            publisher.publish(String(data='off'))
        finally:
            try:
                subprocess.run(['bash', helper, 'shell', 'param', 'set', 'SIM_GPS_USED',
                                old_gps_used], check=True)
            finally:
                node.destroy_node()
                rclpy.shutdown()


if __name__ == '__main__':
    main()
