"""Print the vehicle's live state as one JSON object per line, and take a stop on standard input.

Made to be run through SSH, so the ground station needs no open port and no network setting
on the laptop:

    ssh ugrp3-wifi "cd ~/tvc-testbed/docker/pi && docker compose run --rm -T ros \\
        ros2 run tvc_control telemetry_stream"

Each line has the newest AutopilotState ("ap"), ControlDebug ("ctl") and ActuatorCommand
("cmd"); a part is missing until its first message arrives. Lines typed into standard input:

    stop [reason]    end the flight: motors off, gimbal centred, disarm

This is a convenience, not the safety path: it depends on Wi-Fi. The transmitter's kill
switch does not.
"""
import json
import math
import sys
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from tvc_control.ros.lifecycle import spin
from tvc_msgs.msg import ActuatorCommand, AutopilotState, ControlDebug


def clean(value, digits=4):
    """A float JSON can carry: rounded, and None instead of NaN or infinity."""
    value = float(value)
    return round(value, digits) if math.isfinite(value) else None


def autopilot_dict(m: AutopilotState):
    return dict(armed=m.armed, offboard=m.offboard, preflight_ok=m.preflight_ok, mode=m.mode,
                height_valid=m.height_valid, rc=m.rc_valid, throttle=clean(m.throttle),
                sticks=[clean(m.stick_roll), clean(m.stick_pitch), clean(m.stick_yaw)],
                kill_visible=m.kill_switch_visible, kill=m.kill_switch,
                battery_v=clean(m.battery_v, 2), battery_a=clean(m.battery_a, 2),
                stopping=m.stopping, end_reason=m.end_reason,
                state_age_ms=clean(1e3 * m.state_age_s, 2), loop_ms=clean(1e3 * m.loop_s, 2))


def debug_dict(m: ControlDebug):
    return dict(phase=m.phase, note=m.note, att=[clean(v, 3) for v in m.attitude_deg],
                err=[clean(v, 3) for v in m.error_deg], rate=[clean(v, 2) for v in m.rate_dps],
                rate_target=[clean(v, 2) for v in m.rate_target_dps], tilt=clean(m.tilt_deg, 3),
                height=clean(m.height_m, 3), height_target=clean(m.height_target_m, 3),
                climb=clean(m.climb_mps, 3),
                thrust=clean(m.thrust_n, 3), hold=m.hold_integrators, dt_ms=clean(1e3 * m.dt_s, 2),
                age_ms=clean(1e3 * m.state_age_s, 2), compute_ms=clean(1e3 * m.compute_s, 3))


def command_dict(m: ActuatorCommand):
    return dict(inner=clean(math.degrees(m.gimbal_inner_rad), 3),
                outer=clean(math.degrees(m.gimbal_outer_rad), 3),
                motor_a=clean(m.motor_a), motor_b=clean(m.motor_b), tau_p=clean(m.tau_p_nm, 5),
                sat=[m.sat_gimbal, m.sat_roll, m.sat_thrust])


class TelemetryStream(Node):
    """Collect the newest messages and print them at a fixed rate."""

    def __init__(self):
        super().__init__('telemetry_stream')
        rate_hz = float(self.declare_parameter('rate_hz', 20.0).value)
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        events = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                            history=HistoryPolicy.KEEP_LAST, depth=10)
        self.latest = {}
        self.create_subscription(AutopilotState, '/tvc/autopilot',
                                 lambda m: self.latest.__setitem__('ap', autopilot_dict(m)), qos)
        self.create_subscription(ControlDebug, '/tvc/debug',
                                 lambda m: self.latest.__setitem__('ctl', debug_dict(m)), qos)
        self.create_subscription(ActuatorCommand, '/tvc/command',
                                 lambda m: self.latest.__setitem__('cmd', command_dict(m)), qos)
        self.stop_pub = self.create_publisher(String, '/tvc/stop', events)
        self.create_timer(1.0 / rate_hz, self.emit)

    def emit(self):
        line = dict(t=round(self.get_clock().now().nanoseconds * 1e-9, 3), **self.latest)
        try:
            sys.stdout.write(json.dumps(line, separators=(',', ':')) + '\n')
            sys.stdout.flush()
        except (BrokenPipeError, OSError):
            raise SystemExit(0)             # the reader went away
        self.latest = {key: value for key, value in self.latest.items() if key == 'ap'}

    def on_line(self, text):
        """One line from standard input. (Not `handle`: that name is rclpy's own.)"""
        word, _, rest = text.strip().partition(' ')
        if word == 'stop':
            self.stop_pub.publish(String(data=rest.strip() or 'operator stop (ground station)'))


def main(args=None):
    """ROS 2 entry point for `ros2 run tvc_control telemetry_stream`."""
    rclpy.init(args=args)
    node = TelemetryStream()

    def read_input():
        for text in sys.stdin:
            node.on_line(text)

    threading.Thread(target=read_input, daemon=True).start()
    spin(node)


if __name__ == '__main__':
    main()
