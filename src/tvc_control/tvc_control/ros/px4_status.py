"""Print the PX4 state seen over the uXRCE-DDS link: arming, mode, checks, battery, RC.

Read-only. Waits for one message of each topic (or the timeout) and prints a summary.
"""
import rclpy
from px4_msgs.msg import (BatteryStatus, FailsafeFlags, ManualControlSetpoint, VehicleControlMode,
                          VehicleLocalPosition, VehicleStatus)
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

NAV_STATES = {
    0: 'Manual', 1: 'Altitude', 2: 'Position', 3: 'Mission', 4: 'Hold', 5: 'Return',
    10: 'Acro', 12: 'Descend', 13: 'Termination', 14: 'Offboard', 15: 'Stabilized',
    17: 'Takeoff', 18: 'Land', 22: 'Orbit',
}

TOPICS = {
    'status': ('/fmu/out/vehicle_status_v1', VehicleStatus),
    'flags': ('/fmu/out/failsafe_flags', FailsafeFlags),
    'battery': ('/fmu/out/battery_status_v1', BatteryStatus),
    'rc': ('/fmu/out/manual_control_setpoint', ManualControlSetpoint),
    'mode': ('/fmu/out/vehicle_control_mode', VehicleControlMode),
    'height': ('/fmu/out/vehicle_local_position_v1', VehicleLocalPosition),
}


def px4_qos():
    """QoS that matches the topics published by PX4's uXRCE-DDS client."""
    return QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      history=HistoryPolicy.KEEP_LAST, depth=1)


def collect(node, timeout_s):
    """Return the latest message of each topic in TOPICS; topics that stay silent are absent."""
    got = {}
    for key, (topic, msg_type) in TOPICS.items():
        node.create_subscription(msg_type, topic, lambda m, k=key: got.__setitem__(k, m),
                                 px4_qos())
    end = node.get_clock().now().nanoseconds + int(timeout_s * 1e9)
    while rclpy.ok() and len(got) < len(TOPICS) and node.get_clock().now().nanoseconds < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    return got


def flags_set(flags):
    """Names of the boolean failsafe flags that are true (true means a problem)."""
    return [name for name in flags.get_fields_and_field_types()
            if isinstance(getattr(flags, name), bool) and getattr(flags, name)]


def report(got):
    """Format the collected messages as lines of text."""
    status = got.get('status')
    if status is None:
        return ['no vehicle_status received: is the DDS agent running and the Pixhawk powered?']
    lines = [
        'armed:             %s' % (status.arming_state == VehicleStatus.ARMING_STATE_ARMED),
        'mode:              %s (requested: %s)' % (
            NAV_STATES.get(status.nav_state, status.nav_state),
            NAV_STATES.get(status.nav_state_user_intention, status.nav_state_user_intention)),
        'checks, this mode: %s' % ('pass' if status.pre_flight_checks_pass else 'FAIL'),
        'failsafe active:   %s' % status.failsafe,
        'safety button:     available=%s off=%s' % (status.safety_button_available,
                                                    status.safety_off),
        'power input valid: %s, usb connected: %s' % (status.power_input_valid,
                                                      status.usb_connected),
    ]
    flags = got.get('flags')
    if flags is not None:
        lines.append('flags set:         %s' % (', '.join(flags_set(flags)) or 'none'))
    battery = got.get('battery')
    if battery is not None:
        lines.append('battery:           connected=%s %.2f V %.2f A cells=%d' % (
            battery.connected, battery.voltage_v, battery.current_a, battery.cell_count))
    rc = got.get('rc')
    if rc is None:
        lines.append('manual control:    no message (transmitter off or receiver not powered)')
    else:
        lines.append('manual control:    valid=%s roll=%+.2f pitch=%+.2f yaw=%+.2f throttle=%+.2f' % (
            rc.valid, rc.roll, rc.pitch, rc.yaw, rc.throttle))
        # aux1..6 carry RC channels passed on by RC_MAP_AUXn; NaN means not mapped. The kill
        # switch channel should appear here (settings/px4.yaml, rc.kill_aux).
        lines.append('aux channels:      %s' % ' '.join(
            '%d=%+.2f' % (i, getattr(rc, 'aux%d' % i)) for i in range(1, 7)))
    mode = got.get('mode')
    if mode is not None:
        lines.append('control mode:      offboard=%s manual=%s' % (
            mode.flag_control_offboard_enabled, mode.flag_control_manual_enabled))
    height = got.get('height')
    if height is not None:
        lines.append('height estimate:   z_valid=%s v_z_valid=%s height=%+.2f m (position: xy_valid=%s)' % (
            height.z_valid, height.v_z_valid, -height.z, height.xy_valid))
    return lines


def main(args=None):
    """ROS 2 entry point for `ros2 run tvc_control px4_status`."""
    rclpy.init(args=args)
    node = Node('px4_status')
    timeout_s = float(node.declare_parameter('timeout_s', 4.0).value)
    try:
        for line in report(collect(node, timeout_s)):
            print(line)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
