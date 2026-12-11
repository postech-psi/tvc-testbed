"""Send one PX4 command over the uXRCE-DDS link and print PX4's answer.

Actions (parameter `action`):
  actuator_test  drive one output while disarmed, like the sliders on QGroundControl's
                 Actuators page. Parameters: output (motor1, motor2, servo1, servo2),
                 value, duration_s.
  offboard       select Offboard mode (needs the bridge's offboard signal).
  arm, disarm    arm or disarm; PX4 runs its arming checks. Arming is refused here while the
                 RC link is down (override: allow_no_rc), because PX4 itself accepts it in
                 Offboard and then ignores RC loss for that flight.
  stop           end the flight now: motors off, gimbal centred, disarmed without checks.
                 Sent to the bridge and straight to PX4 as well, in case the bridge is not
                 running. Parameter: reason.
  reboot         reboot the autopilot (PX4 refuses while armed).

The actuator test is hold-to-run: the command is repeated and PX4 stops the output 0.5 s after
the last one, so the output also stops if this program or the link dies.
"""
import rclpy
from px4_msgs.msg import FailsafeFlags, VehicleCommand, VehicleCommandAck, VehicleStatus
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from tvc_msgs.msg import AutopilotState
from tvc_control.ros.px4_status import NAV_STATES, px4_qos

RESULTS = {0: 'accepted', 1: 'temporarily rejected', 2: 'denied', 3: 'unsupported', 4: 'failed',
           5: 'in progress', 6: 'cancelled'}
# MAVLink ACTUATOR_OUTPUT_FUNCTION numbers, as expected by VEHICLE_CMD_ACTUATOR_TEST.
FIRST_MOTOR, FIRST_SERVO = 1, 33
FORCE = 21196.0                 # PX4's value for "skip the checks" in the arm/disarm command
OFFBOARD_MAIN_MODE = 6.0        # PX4_CUSTOM_MAIN_MODE_OFFBOARD
TEST_HOLD_S = 0.5               # PX4 stops a tested output this long after the last command
TEST_PERIOD_S = 0.1


def output_function(name):
    """Return (MAVLink output function, is_motor) for a name such as motor2 or servo1."""
    for prefix, first in (('motor', FIRST_MOTOR), ('servo', FIRST_SERVO)):
        if name.startswith(prefix) and name[len(prefix):].isdigit():
            return first + int(name[len(prefix):]) - 1, prefix == 'motor'
    raise SystemExit('output must be motorN or servoN, got %r' % name)


def vehicle_command(timestamp_us, command, p1=0.0, p2=0.0, p5=0.0):
    """Build the same ordinary PX4 command for CLI and station callers."""
    msg = VehicleCommand()
    msg.timestamp = timestamp_us
    msg.command = command
    msg.param1, msg.param2, msg.param5 = float(p1), float(p2), float(p5)
    msg.target_system = msg.target_component = 1
    msg.source_system = msg.source_component = 1
    msg.from_external = True
    return msg


class Px4CommandNode(Node):
    """Publish VehicleCommand messages and collect the acknowledgements."""

    def __init__(self):
        super().__init__('px4_command')
        self.declare_parameter('action', '')
        self.declare_parameter('output', '')
        self.declare_parameter('value', 0.0)
        self.declare_parameter('duration_s', 2.0)
        # Motor tests above this value are refused; raise it deliberately.
        self.declare_parameter('motor_limit', 0.3)
        self.declare_parameter('allow_no_rc', False)
        self.declare_parameter('reason', 'operator stop (px4_command)')

        self.acks = []
        self.status = None
        self.flags = None
        self.bridge = None
        self.stop_pub = self.create_publisher(String, '/tvc/stop', QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10))
        self.create_subscription(
            AutopilotState, '/tvc/autopilot', lambda m: setattr(self, 'bridge', m),
            QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1))
        self.pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', px4_qos())
        self.create_subscription(VehicleCommandAck, '/fmu/out/vehicle_command_ack',
                                 self.acks.append, px4_qos())
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1',
                                 lambda m: setattr(self, 'status', m), px4_qos())
        self.create_subscription(FailsafeFlags, '/fmu/out/failsafe_flags',
                                 lambda m: setattr(self, 'flags', m), px4_qos())

    def spin_for(self, seconds):
        end = self.get_clock().now().nanoseconds + int(seconds * 1e9)
        while rclpy.ok() and self.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait_for_link(self, timeout_s=5.0):
        """Wait until the DDS agent has matched the command topic and PX4 status arrives."""
        end = self.get_clock().now().nanoseconds + int(timeout_s * 1e9)
        while self.get_clock().now().nanoseconds < end:
            if self.pub.get_subscription_count() > 0 and self.status is not None:
                self.spin_for(0.3)
                return
            rclpy.spin_once(self, timeout_sec=0.05)
        raise SystemExit('no link to PX4: is the DDS agent running and the Pixhawk powered?')

    def send(self, command, p1=0.0, p2=0.0, p5=0.0):
        self.pub.publish(vehicle_command(
            self.get_clock().now().nanoseconds // 1000, command, p1, p2, p5))

    def results(self, command):
        """Count the acknowledgements received for a command, by result text."""
        counts = {}
        for ack in self.acks:
            if ack.command == command:
                text = RESULTS.get(ack.result, str(ack.result))
                counts[text] = counts.get(text, 0) + 1
        return counts

    def state(self):
        return 'armed=%s mode=%s' % (
            self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED,
            NAV_STATES.get(self.status.nav_state, self.status.nav_state))

    def actuator_test(self):
        function, is_motor = output_function(self.get_parameter('output').value)
        value = float(self.get_parameter('value').value)
        duration_s = float(self.get_parameter('duration_s').value)
        limit = float(self.get_parameter('motor_limit').value)
        if is_motor and not 0.0 <= value <= limit:
            raise SystemExit('motor value %.2f is outside 0 to motor_limit (%.2f)' % (value, limit))
        if not is_motor and not -1.0 <= value <= 1.0:
            raise SystemExit('servo value %.2f is outside -1 to 1' % value)
        command = VehicleCommand.VEHICLE_CMD_ACTUATOR_TEST
        sent = 0
        end = self.get_clock().now().nanoseconds + int(duration_s * 1e9)
        try:
            while rclpy.ok() and self.get_clock().now().nanoseconds < end:
                self.send(command, p1=value, p2=TEST_HOLD_S, p5=function)
                sent += 1
                self.spin_for(TEST_PERIOD_S)
        finally:
            self.send(command, p1=0.0, p2=0.0, p5=function)     # timeout 0 releases the output
            self.spin_for(0.5)
        print('actuator_test %s value %+.2f for %.1f s: %d commands sent, answers %s' % (
            self.get_parameter('output').value, value, duration_s, sent + 1, self.results(command)))

    def arm(self):
        # PX4 sends its failsafe flags five times a second: wait for one before judging the RC link.
        end = self.get_clock().now().nanoseconds + int(2e9)
        while self.flags is None and self.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        rc_lost = self.flags is None or self.flags.manual_control_signal_lost
        if rc_lost and not bool(self.get_parameter('allow_no_rc').value):
            raise SystemExit('arm refused: no RC link. Switch the transmitter on, or pass '
                             '-p allow_no_rc:=true for a bench test without RC protection.')
        if self.bridge is not None and self.bridge.kill_switch:
            raise SystemExit('arm refused: the RC kill switch is engaged.')
        self.single(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, p1=1.0)

    def tell_bridge(self, text):
        """Publish on /tvc/stop once the bridge is listening. False if no bridge appears."""
        end = self.get_clock().now().nanoseconds + int(2e9)
        while self.stop_pub.get_subscription_count() == 0:
            if self.get_clock().now().nanoseconds > end:
                return False
            rclpy.spin_once(self, timeout_sec=0.05)
        self.stop_pub.publish(String(data=text))
        return True

    def stop(self):
        """Stop through the bridge, and a forced disarm straight to PX4."""
        reason = self.get_parameter('reason').value
        # PX4 first: it must not wait for the bridge to be found.
        self.send(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, p1=0.0, p2=FORCE)
        heard = self.tell_bridge(reason)
        self.send(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, p1=0.0, p2=FORCE)
        self.spin_for(1.0)
        print('stop: forced disarm sent to PX4; bridge %s; now %s' % (
            'told' if heard else 'not found', self.state()))

    def single(self, command, **params):
        # The link to PX4 is best effort and a command sent just after this program has joined
        # it can be lost (three of seven arm commands on 2026-10-06): repeat it until PX4
        # answers. Every command sent this way may be repeated without harm.
        for _ in range(4):
            self.send(command, **params)
            end = self.get_clock().now().nanoseconds + int(0.8e9)
            while not self.results(command) and self.get_clock().now().nanoseconds < end:
                rclpy.spin_once(self, timeout_sec=0.02)
            if self.results(command):
                break
        self.spin_for(0.5)
        print('%s: answer %s, now %s' % (self.get_parameter('action').value,
                                         self.results(command) or 'none', self.state()))

    def run(self):
        action = self.get_parameter('action').value
        self.wait_for_link()
        print('before: %s' % self.state())
        arm = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
        if action == 'actuator_test':
            self.actuator_test()
        elif action == 'offboard':
            self.single(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, p1=1.0, p2=OFFBOARD_MAIN_MODE)
        elif action == 'arm':
            self.arm()
        elif action == 'disarm':
            self.single(arm, p1=0.0)
        elif action == 'stop':
            self.stop()
        elif action == 'reboot':
            self.single(VehicleCommand.VEHICLE_CMD_PREFLIGHT_REBOOT_SHUTDOWN, p1=1.0)
        else:
            raise SystemExit('unknown action %r; see the module docstring' % action)


def main(args=None):
    """ROS 2 entry point for `ros2 run tvc_control px4_command`."""
    rclpy.init(args=args)
    node = Px4CommandNode()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
