"""Publish a fixed, sinusoidal or swept ActuatorCommand for bench tests, in place of the controller."""
import csv
from contextlib import suppress
import math
from pathlib import Path

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from tvc_msgs.msg import ActuatorCommand, AutopilotState
from tvc_control.ros.lifecycle import refuse_a_second, shut_down


def sweep_phase(t, f0, f1, duration):
    """Phase [rad] of a logarithmic sweep from f0 to f1 Hz over `duration` seconds, at time t."""
    if f1 <= 0.0 or f1 == f0:
        return 2.0 * math.pi * f0 * t
    k = math.log(f1 / f0) / duration
    return 2.0 * math.pi * f0 * (math.exp(k * t) - 1.0) / k


class BenchCommandNode(Node):
    """Hold gimbal angles and motor commands for a set time, then stop publishing.

    The sine can be a sweep (sweep_to_hz) on one ring (ring: inner, outer or both), and each
    state that arrives can be written to a file next to the command of that moment
    (log_path): that is the measurement of how the vehicle answers the gimbal.
    With wait_for_arm the clock starts one second after the autopilot is armed.
    """

    def __init__(self):
        super().__init__('bench_command')

        self.declare_parameter('inner_deg', 0.0)
        self.declare_parameter('outer_deg', 0.0)
        # A sine of this amplitude is added to the rings' fixed angles when non-zero.
        self.declare_parameter('sine_deg', 0.0)
        self.declare_parameter('sine_hz', 0.5)
        self.declare_parameter('sweep_to_hz', 0.0)      # above zero: sweep from sine_hz to this
        self.declare_parameter('ring', 'both')
        self.declare_parameter('motor_a', 0.0)
        self.declare_parameter('motor_b', 0.0)
        self.declare_parameter('duration_s', 5.0)
        self.declare_parameter('rate_hz', 50.0)
        self.declare_parameter('wait_for_arm', False)
        self.declare_parameter('log_path', '')

        self.p = {name: float(self.get_parameter(name).value) for name in (
            'inner_deg', 'outer_deg', 'sine_deg', 'sine_hz', 'sweep_to_hz', 'motor_a', 'motor_b',
            'duration_s', 'rate_hz')}
        self.ring = str(self.get_parameter('ring').value)
        if self.ring not in ('inner', 'outer', 'both'):
            raise ValueError("ring must be inner, outer or both, got %r" % self.ring)
        self.wait_for_arm = bool(self.get_parameter('wait_for_arm').value)
        self.done = False
        self._t0 = None
        self._armed = False
        self._command = (0.0, 0.0, -1.0)        # inner, outer [deg], time in the test [s]

        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.pub = self.create_publisher(ActuatorCommand, '/tvc/command', qos)
        self.create_subscription(AutopilotState, '/tvc/autopilot', self.on_autopilot, qos)
        self._log_file = self._log = None
        log_path = self.get_parameter('log_path').value
        if log_path:
            Path(log_path).parent.mkdir(parents=True, exist_ok=True)
            self._log_file = open(log_path, 'w', newline='', encoding='utf-8')
            self._log = csv.writer(self._log_file)
            self._log.writerow(('stamp_s', 't_s', 'armed', 'inner_cmd_deg', 'outer_cmd_deg',
                                'rate_x_dps', 'rate_y_dps', 'rate_z_dps', 'qw', 'qx', 'qy', 'qz'))
            self.create_subscription(Odometry, '/tvc/state', self.on_state, qos)
        self.create_timer(1.0 / self.p['rate_hz'], self.step)
        self.get_logger().info(
            'bench_command for %.1f s: inner %.2f deg, outer %.2f deg, sine %.2f deg at %.2f Hz%s on '
            '%s, motor a %.2f, motor b %.2f' % (
                self.p['duration_s'], self.p['inner_deg'], self.p['outer_deg'],
                self.p['sine_deg'], self.p['sine_hz'],
                ' to %.1f Hz' % self.p['sweep_to_hz'] if self.p['sweep_to_hz'] > 0.0 else '',
                self.ring, self.p['motor_a'], self.p['motor_b']))

    def on_autopilot(self, msg):
        self._armed = bool(msg.armed)

    def on_state(self, msg):
        if self._log is None:
            return
        w, q = msg.twist.twist.angular, msg.pose.pose.orientation
        inner, outer, t = self._command
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        try:
            self._log.writerow(('%.6f' % stamp, '%.4f' % t, int(self._armed), '%.4f' % inner,
                                '%.4f' % outer, '%.4f' % math.degrees(w.x), '%.4f' % math.degrees(w.y),
                                '%.4f' % math.degrees(w.z), '%.6f' % q.w, '%.6f' % q.x, '%.6f' % q.y,
                                '%.6f' % q.z))
        except (OSError, csv.Error) as error:
            self.get_logger().error('Bench CSV recording stopped: %s' % error)
            self.close()

    def step(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self._t0 is None and (self._armed or not self.wait_for_arm):
            self._t0 = now + (1.0 if self.wait_for_arm else 0.0)
        t = -1.0 if self._t0 is None else now - self._t0
        if t >= self.p['duration_s']:
            self.done = True
            return
        sine = 0.0
        if t >= 0.0:
            sine = self.p['sine_deg'] * math.sin(sweep_phase(
                t, self.p['sine_hz'], self.p['sweep_to_hz'], self.p['duration_s']))
        inner = self.p['inner_deg'] + (sine if self.ring in ('inner', 'both') else 0.0)
        outer = self.p['outer_deg'] + (sine if self.ring in ('outer', 'both') else 0.0)
        self._command = (inner, outer, t)
        msg = ActuatorCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'body'
        msg.axis_convention = ActuatorCommand.AXIS_CONVENTION_ROCKET_V2
        msg.gimbal_inner_rad = math.radians(inner)
        msg.gimbal_outer_rad = math.radians(outer)
        msg.motor_a = self.p['motor_a']
        msg.motor_b = self.p['motor_b']
        self.pub.publish(msg)

    def close(self):
        if self._log_file is not None:
            with suppress(OSError):
                self._log_file.close()
            self._log_file = self._log = None


def main(args=None):
    """ROS 2 entry point for `ros2 run tvc_control bench_command`."""
    rclpy.init(args=args)
    refuse_a_second('/tvc/command', 'a controller')
    node = BenchCommandNode()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.close()
        shut_down(node)


if __name__ == '__main__':
    main()
