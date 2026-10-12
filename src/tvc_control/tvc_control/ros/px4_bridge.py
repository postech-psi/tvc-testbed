"""PX4 on one side, the controller's topics on the other.

PX4 odometry becomes nav_msgs/Odometry in this project's frames, and PX4's status, RC and
battery become one AutopilotState. ActuatorCommand becomes PX4 direct actuator setpoints.

This node never arms the vehicle and never selects a mode. It does end a flight, in three
situations (control/stops.py): someone stops it (the kill switch, or a message on /tvc/stop),
it has tipped over, or the controller's commands have stopped arriving. Ending a flight means
motors to their disarmed pulse, gimbal centred, and a forced disarm sent to PX4 until PX4
reports disarmed. The controller ends a normal flight the same way, with `landed` on /tvc/stop.
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from px4_msgs.msg import (ActuatorMotors, ActuatorServos, BatteryStatus, ManualControlSetpoint,
                          OffboardControlMode, VehicleCommand, VehicleLocalPosition,
                          VehicleOdometry, VehicleStatus)
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String

from tvc_msgs.msg import ActuatorCommand, AutopilotState
from tvc_control.ros.lifecycle import refuse_a_second, spin
from tvc_control.config import load_px4, load_stop_limits, load_vehicle_params
from tvc_control.control.mathx import quat_rotate_inv
from tvc_control.control.stops import LANDED, Stops
from tvc_control.ros.px4_convert import (frame_matrix, motor_value, px4_heading, servo_value,
                                         state_from_px4, stick_to_throttle)
from tvc_control.ros.px4_status import NAV_STATES, TOPICS, px4_qos

NAN = float('nan')
FORCE = 21196.0                 # PX4's value for "skip the checks" in the arm/disarm command
RC_FRESH_S = 0.5                # RC older than this counts as lost (PX4's COM_RC_LOSS_T)
HEIGHT_FRESH_S = 0.5            # PX4's verdict on its height estimate older than this is not used
CLOCK_SLACK_S = 0.5             # PX4 stamps further than this from our clock are not trusted
DISARM_REASONS = {0: 'transition to standby', 1: 'stick gesture', 2: 'RC switch',
                  3: 'internal command', 4: 'external command', 5: 'mission start',
                  6: 'safety button', 7: 'auto disarm after landing', 8: 'auto disarm before takeoff',
                  9: 'kill switch', 10: 'lockdown', 11: 'failure detector', 12: 'shutdown'}


class Average:
    """Mean and largest value of a quantity since the last report."""

    def __init__(self):
        self.last = NAN
        self.reset()

    def reset(self):
        self.n, self.total, self.largest = 0, 0.0, 0.0

    def add(self, value):
        self.n += 1
        self.total += value
        self.largest = max(self.largest, value)
        self.last = value

    def text(self):
        if not self.n:
            return 'no data'
        return 'mean %.1f ms, max %.1f ms' % (1e3 * self.total / self.n, 1e3 * self.largest)


class Px4BridgeNode(Node):
    """Translate between PX4's uXRCE-DDS topics and the controller's topics, and end the
    flight when one of the three stop situations arises."""

    def __init__(self):
        super().__init__('px4_bridge_node')

        # Motors stay at their disarmed pulse until enabled, so gimbal tests can run armed.
        self.declare_parameter('motors_enabled', False)
        self.declare_parameter('motor_limit', 1.0)
        self.declare_parameter('heartbeat_hz', 50.0)

        self.motors_enabled = bool(self.get_parameter('motors_enabled').value)
        self.motor_limit = float(self.get_parameter('motor_limit').value)

        self.axes = load_vehicle_params().gimbal_axes
        px4 = load_px4()
        self.servos = px4['servos']
        self.motors = px4['motors']
        self.kill_aux = int(px4.get('rc', {}).get('kill_aux', 0))
        self.kill_threshold = float(px4.get('rc', {}).get('kill_threshold', 0.5))
        self.mounting_rad = math.radians(px4['mounting']['forward_to_body_x_deg'])
        self.body_from_px4 = frame_matrix(self.mounting_rad)
        self.world_from_px4 = None if px4['heading_reference'] == 'start' else frame_matrix(0.0)

        self.stops = Stops(load_stop_limits())
        self._last_cmd_s = None             # arrival of the controller's newest command
        self._streaming = False             # the offboard signal is being sent to PX4
        self._status = None
        self._rc = None
        self._rc_s = None
        self._battery = None
        self._height = None                 # PX4's own verdict on its height estimate
        self._height_s = None
        self._kill_seen = False
        self._warned_clock = False
        self._state_age = Average()
        self._loop = Average()
        self._arrivals = {}                 # state stamp [us] -> arrival time [s], newest few
        self._odom_count = 0

        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        events = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                            history=HistoryPolicy.KEEP_LAST, depth=10)

        self.odom_pub = self.create_publisher(Odometry, '/tvc/state', qos)
        self.state_pub = self.create_publisher(AutopilotState, '/tvc/autopilot', qos)
        self.mode_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', px4_qos())
        self.motor_pub = self.create_publisher(ActuatorMotors, '/fmu/in/actuator_motors', px4_qos())
        self.servo_pub = self.create_publisher(ActuatorServos, '/fmu/in/actuator_servos', px4_qos())
        self.command_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', px4_qos())

        self.create_subscription(VehicleOdometry, '/fmu/out/vehicle_odometry',
                                 self.on_px4_odometry, px4_qos())
        self.create_subscription(VehicleStatus, TOPICS['status'][0], self.on_status, px4_qos())
        self.create_subscription(ManualControlSetpoint, TOPICS['rc'][0], self.on_rc, px4_qos())
        self.create_subscription(BatteryStatus, TOPICS['battery'][0],
                                 lambda m: setattr(self, '_battery', m), px4_qos())
        self.create_subscription(VehicleLocalPosition, TOPICS['height'][0], self.on_height, px4_qos())
        self.create_subscription(ActuatorCommand, '/tvc/command', self.on_cmd, qos)
        self.create_subscription(String, '/tvc/stop', self.on_stop_request, events)
        self.create_timer(1.0 / float(self.get_parameter('heartbeat_hz').value), self.heartbeat)
        self.create_timer(10.0, self.report)

        limits = self.stops.limits
        self.get_logger().info(
            'px4_bridge_node: motors %s (limit %.2f), mounting %.1f deg. A flight ends when '
            'someone stops it, when it tips past %.0f deg, or when no command arrives for %.1f s'
            % ('ENABLED' if self.motors_enabled else 'held at disarmed pulse', self.motor_limit,
               px4['mounting']['forward_to_body_x_deg'], limits.max_tilt_deg, limits.link_timeout_s))

    # --- small helpers -------------------------------------------------------------------
    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def now_us(self):
        return self.get_clock().now().nanoseconds // 1000

    @property
    def armed(self):
        return self._status is not None and self._status.arming_state == VehicleStatus.ARMING_STATE_ARMED

    @property
    def offboard(self):
        return self._status is not None and self._status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD

    def stop(self, reason):
        """End the flight and say so once. Does nothing while disarmed."""
        if self.stops.stop(reason):
            self.announce()

    def announce(self):
        if self.stops.reason == LANDED:
            self.get_logger().info('landed: disarming')
        else:
            self.get_logger().error('STOP: %s. Motors off, disarming.' % self.stops.reason)

    # --- PX4 -> controller -----------------------------------------------------------------
    def on_px4_odometry(self, msg: VehicleOdometry):
        """Convert one PX4 odometry sample and publish it for the controller."""
        q = tuple(float(v) for v in msg.q)
        if not all(math.isfinite(v) for v in q):
            return
        now = self.get_clock().now()
        arrived = now.nanoseconds * 1e-9
        self._odom_count += 1
        if self.world_from_px4 is None:
            # World x is where BODY x points now, so the roll angle starts at zero: the
            # Pixhawk's heading plus the angle from its arrow to body x.
            heading = px4_heading(q) + self.mounting_rad
            self.world_from_px4 = frame_matrix(heading)
            self.get_logger().info(
                'heading reference set: world x is PX4 heading %.1f deg' % math.degrees(heading))

        pos_i, vel_i, quat, omega_b, _ = state_from_px4(
            q, msg.angular_velocity, msg.position, msg.velocity,
            msg.velocity_frame == VehicleOdometry.VELOCITY_FRAME_BODY_FRD,
            self.body_from_px4, self.world_from_px4)
        if self.stops.check_tilt(quat):             # situation 2: it has tipped over
            self.announce()

        # The stamp is the instant PX4 sampled its sensors, which the DDS link has already
        # converted to this computer's clock. Fall back to the arrival time if it is not
        # plausible (clocks not yet synchronised), and say so.
        age = arrived - msg.timestamp_sample * 1e-6
        if abs(age) < CLOCK_SLACK_S:
            stamp = Time(nanoseconds=int(msg.timestamp_sample) * 1000, clock_type=now.clock_type)
            self._state_age.add(age)
        else:
            stamp = now
            if not self._warned_clock:
                self._warned_clock = True
                self.get_logger().warn(
                    'PX4 sample time is %.3f s from this clock: time synchronisation is not '
                    'working, state age and loop delay are not measured' % age)

        # Remember when this state arrived, to time the command that answers it. The key is
        # the stamp to the nearest microsecond: it comes back through a float of seconds.
        self._arrivals[round(stamp.nanoseconds / 1000)] = arrived
        if len(self._arrivals) > 64:
            del self._arrivals[min(self._arrivals)]

        out = Odometry()
        out.header.stamp = stamp.to_msg()
        out.header.frame_id = 'world'
        out.child_frame_id = 'body'
        p, o = out.pose.pose.position, out.pose.pose.orientation
        p.x, p.y, p.z = pos_i
        o.w, o.x, o.y, o.z = quat
        # nav_msgs/Odometry carries the twist in the body frame.
        v, w = out.twist.twist.linear, out.twist.twist.angular
        v.x, v.y, v.z = quat_rotate_inv(quat, vel_i)
        w.x, w.y, w.z = omega_b
        self.odom_pub.publish(out)

    def on_status(self, msg: VehicleStatus):
        """Follow PX4's armed state and mode; report why it disarmed."""
        was_armed = self.armed
        self._status = msg
        self.stops.set_armed(self.armed)
        if was_armed and not self.armed:
            self.get_logger().warn('PX4 disarmed: %s' % DISARM_REASONS.get(
                msg.latest_disarming_reason, 'reason %d' % msg.latest_disarming_reason))

    def on_rc(self, msg: ManualControlSetpoint):
        """Keep the pilot's sticks, and act on the kill switch if its channel is passed on."""
        self._rc, self._rc_s = msg, self.now_s()
        if self.kill_aux:
            value = float(getattr(msg, 'aux%d' % self.kill_aux))
            self._kill_seen = math.isfinite(value)
            if self._kill_seen and value > self.kill_threshold:
                self.stop('kill switch')            # situation 1: someone stops it

    def on_height(self, msg: VehicleLocalPosition):
        self._height, self._height_s = bool(msg.z_valid and msg.v_z_valid), self.now_s()

    def on_stop_request(self, msg: String):
        """Situation 1: someone stops it. Also how the controller ends a normal flight."""
        self.stop(msg.data.strip() or 'stop requested')

    def autopilot_state(self):
        """Everything the controller and the ground station need, in one message."""
        out = AutopilotState()
        now = self.now_s()
        out.header.stamp = self.get_clock().now().to_msg()
        status = self._status
        out.armed, out.offboard = self.armed, self.offboard
        out.preflight_ok = bool(status is not None and status.pre_flight_checks_pass)
        out.mode = str(NAV_STATES.get(status.nav_state, status.nav_state)) if status is not None else ''
        out.height_valid = bool(self._height and now - self._height_s < HEIGHT_FRESH_S)
        rc = self._rc
        out.rc_valid = bool(rc is not None and rc.valid and now - self._rc_s < RC_FRESH_S)
        out.throttle = stick_to_throttle(rc.throttle) if out.rc_valid else NAN
        out.stick_roll, out.stick_pitch, out.stick_yaw = (
            (float(rc.roll), float(rc.pitch), float(rc.yaw)) if out.rc_valid else (NAN, NAN, NAN))
        out.kill_switch_visible = bool(out.rc_valid and self._kill_seen)
        out.kill_switch = bool(out.kill_switch_visible and float(
            getattr(rc, 'aux%d' % self.kill_aux)) > self.kill_threshold)
        battery = self._battery
        out.battery_v = float(battery.voltage_v) if battery is not None and battery.connected else NAN
        out.battery_a = float(battery.current_a) if battery is not None and battery.connected else NAN
        out.stopping, out.end_reason = self.stops.active, self.stops.reason
        out.state_age_s, out.loop_s = self._state_age.last, self._loop.last
        return out

    # --- controller -> PX4 -----------------------------------------------------------------
    def on_cmd(self, msg: ActuatorCommand):
        """Publish one controller command as PX4 motor and servo setpoints."""
        if msg.axis_convention != ActuatorCommand.AXIS_CONVENTION_ROCKET_V2:
            raise SystemExit(
                'axis convention mismatch: controller sent %d, this bridge speaks %d. '
                'See docs/GUIDE.md.'
                % (msg.axis_convention, ActuatorCommand.AXIS_CONVENTION_ROCKET_V2))
        now = self.now_s()
        self._last_cmd_s = now
        if self.stops.active:
            return
        self._streaming = True

        servos = {}
        for ring, angle in (('inner', msg.gimbal_inner_rad), ('outer', msg.gimbal_outer_rad)):
            out = self.servos[ring]
            servos[out['servo']] = servo_value(
                angle, self.axes[ring], out['pwm_min'], out['pwm_center'], out['pwm_max'])
        motors = {}
        if self.motors_enabled:
            motors[self.motors['a']] = motor_value(msg.motor_a, self.motor_limit)
            motors[self.motors['b']] = motor_value(msg.motor_b, self.motor_limit)
        sample_us = round(Time.from_msg(msg.state_stamp).nanoseconds / 1000)
        arrived = self._arrivals.get(sample_us)
        if arrived is not None:
            self._loop.add(now - arrived)
        self.publish_actuators(motors, servos, sample_us)

    def publish_actuators(self, motors, servos, sample_us=0):
        """Send values keyed by PX4 function number (Motor n, Servo n); the rest stay NaN.

        timestamp_sample carries the stamp of the state the command was computed from, so
        PX4's own log holds the delay from sensor sample to command."""
        stamp = self.now_us()
        m = ActuatorMotors()
        m.timestamp, m.timestamp_sample = stamp, sample_us or stamp
        m.control = [float(motors.get(i + 1, NAN)) for i in range(len(m.control))]
        s = ActuatorServos()
        s.timestamp, s.timestamp_sample = stamp, sample_us or stamp
        s.control = [float(servos.get(i + 1, NAN)) for i in range(len(s.control))]
        self.motor_pub.publish(m)
        self.servo_pub.publish(s)

    def publish_neutral(self):
        """Motors at their disarmed pulse, gimbal centred."""
        self.publish_actuators({}, {out['servo']: 0.0 for out in self.servos.values()})

    def offboard_signal(self):
        mode = OffboardControlMode()
        mode.timestamp = self.now_us()
        mode.direct_actuator = True
        self.mode_pub.publish(mode)

    def force_disarm(self):
        msg = VehicleCommand()
        msg.timestamp = self.now_us()
        msg.command = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
        msg.param1, msg.param2 = 0.0, FORCE
        msg.target_system = msg.target_component = 1
        msg.source_system = msg.source_component = 1
        msg.from_external = True
        self.command_pub.publish(msg)

    def heartbeat(self):
        """Watch the controller's commands, carry out a stop, and tell PX4 that setpoints
        are flowing while they are."""
        now = self.now_s()
        silent_s = now - self._last_cmd_s if self._streaming else 0.0
        if self.stops.check_link(silent_s):         # situation 3: a link is lost
            self.announce()
        elif not self.armed and silent_s > self.stops.limits.link_timeout_s:
            # Disarmed: nothing to protect. Centre once and go quiet, so PX4 sees the
            # offboard signal end.
            self._streaming = False
            self.publish_neutral()
            self.get_logger().info('command source stopped: offboard signal withdrawn')

        if self.stops.active:
            # Keep the outputs neutral and keep asking PX4 to disarm until it has. The
            # offboard signal stays up meanwhile, so PX4 goes on applying the neutral outputs.
            self.publish_neutral()
            self.offboard_signal()
            self.force_disarm()
        elif self._streaming:
            self.offboard_signal()
        self.state_pub.publish(self.autopilot_state())

    def report(self):
        """Every ten seconds: the rates and delays seen on the link."""
        if self._odom_count:
            self.get_logger().info(
                'state %.1f Hz; state age (needs synchronised clocks) %s; state in to command out %s'
                % (self._odom_count / 10.0, self._state_age.text(), self._loop.text()))
        self._odom_count = 0
        self._state_age.reset()
        self._loop.reset()


def main(args=None):
    """ROS 2 entry point for `ros2 run tvc_control px4_bridge_node`."""
    rclpy.init(args=args)
    refuse_a_second('/tvc/state', 'a bridge')
    node = Px4BridgeNode()
    spin(node)


if __name__ == '__main__':
    main()
