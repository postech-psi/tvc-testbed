"""Stand in for the vehicle's PX4 bridge in Gazebo.

To the controller this node looks like px4_bridge_node: it publishes the state and the
AutopilotState, takes ActuatorCommand, and ends a flight in the same three situations.
Behind it sits Gazebo instead of PX4:

  state     Gazebo's exact odometry, sampled at the vehicle's state rate and passed through
            the vehicle's sensor model (noise, bias, a barometer's idea of height, transport
            delay; physics/sensors.py) unless vehicle_sensors is false.
  commands  the two motor commands go through the measured thrust surface, then, with
            match_python_actuators, through the transport delay, the gimbal dead time and the
            motor lag of the Python simulation, and reach Gazebo as joint angles and rotor speeds.
  autopilot "armed in Offboard" arm_after_s after the first state, and disarmed when a
            flight ends. Before arming and after the end the motors are off.
"""
import math
from collections import deque

import rclpy
from actuator_msgs.msg import Actuators
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64, String

from tvc_msgs.msg import ActuatorCommand, AutopilotState
from tvc_control.ros.lifecycle import refuse_a_second, spin
from tvc_control.config import load, load_flight, load_flight_profile, load_stop_limits, load_vehicle_params
from tvc_control.control.mathx import clamp, quat_rotate, quat_rotate_inv
from tvc_control.control.position import PositionHoldSettings
from tvc_control.control.sequence import HeightReference
from tvc_control.control.stops import LANDED, Stops
from tvc_control.physics.actuators import ActuatorChain, FixedStepActuators
from tvc_control.physics.battery import BatteryState
from tvc_control.physics.sensors import PerfectEstimator, SensorSettings, VehicleEstimator

NAN = float('nan')


def rotor_speeds(thrust_n, tau_p_nm, motor_constant, moment_constant,
                 max_rot_velocity):
    """Convert thrust/roll moment to plugin speeds; these are not physical RPM."""
    split = tau_p_nm / moment_constant
    t_a = 0.5 * (thrust_n - split)
    t_b = 0.5 * (thrust_n + split)
    wa = math.sqrt(max(t_a, 0.0) / motor_constant)
    wb = math.sqrt(max(t_b, 0.0) / motor_constant)
    return (min(wa, max_rot_velocity), min(wb, max_rot_velocity))


class GazeboBridgeNode(Node):
    """The controller's counterpart in Gazebo: state out, commands in, the stops between."""

    def __init__(self):
        super().__init__('gazebo_bridge_node')
        self.declare_parameter('match_python_actuators', True)
        self.declare_parameter('actuator_rate_hz', 500.0)
        self.declare_parameter('vehicle_sensors', True)
        self.declare_parameter('sensor_seed', 0)
        self.declare_parameter('battery_sag', False)
        # Seconds of simulated time after the first state before the autopilot "arms".
        self.declare_parameter('arm_after_s', 0.0)
        self.declare_parameter('height_reference_preflight', False)
        # Test hooks, in seconds after the first state; negative: never.
        self.declare_parameter('freeze_state_after_s', -1.0)    # the state stops arriving
        self.declare_parameter('stop_after_s', -1.0)            # someone stops it

        self.params = load_vehicle_params()
        self.weight_n = self.params.m * self.params.g
        vehicle = load()
        rotors = vehicle.raw['rotors']
        self.motor_constant = rotors['motor_constant']
        self.moment_constant = rotors['moment_constant']
        self.max_rot_velocity = rotors['max_rot_velocity']
        self.lo = self.params.delta_min
        self.hi = self.params.delta_max
        self.arm_after_s = float(self.get_parameter('arm_after_s').value)
        self.freeze_after_s = float(self.get_parameter('freeze_state_after_s').value)
        self.stop_after_s = float(self.get_parameter('stop_after_s').value)

        self.sensors = SensorSettings.from_yaml(vehicle.raw['sensors'])
        self.exact = not self.get_parameter('vehicle_sensors').value
        self.estimator = PerfectEstimator() if self.exact else VehicleEstimator(
            self.sensors, int(self.get_parameter('sensor_seed').value))
        self.state_delay_s = 0.0 if self.exact else self.sensors.state_delay_s
        self.height_reference = None
        self._height_ready_since = None
        self._height_ready_margin_s = 0.0
        if self.get_parameter('height_reference_preflight').value:
            settings = load_flight()
            profile = load_flight_profile(settings)
            self.stationarity = PositionHoldSettings(**settings.get('navigation', {}))
            if profile.ground_reference_s > 0:
                self.height_reference = HeightReference(profile.ground_reference_s,
                    profile.ground_reference_max_gap_s, profile.ground_reference_max_range_m)
                # Let the same qualifying states reach the ROS controller first.
                self._height_ready_margin_s = profile.ground_reference_max_gap_s + self.state_delay_s
                self.arm_after_s = max(self.arm_after_s,
                    profile.ground_reference_s + self._height_ready_margin_s)
        self.stops = Stops(load_stop_limits())

        md = vehicle.motor_dynamics
        self.actuators = None
        self.battery = None
        step = 1.0 / float(self.get_parameter('actuator_rate_hz').value)
        if self.get_parameter('match_python_actuators').value:
            if self.get_parameter('battery_sag').value:
                b = md['battery']
                self.battery = BatteryState(v_full=b['v_full_v'], v_per_mah=b['v_per_mah'],
                                            capacity_mah=b['capacity_mah'],
                                            thrust_sensitivity_n_per_v=b['thrust_sensitivity_n_per_v'])
            self.actuators = FixedStepActuators(
                ActuatorChain(self.params, motor_model=md['model'], motor_tau_s=md['tau_s'],
                              motor_deadtime_s=md['deadtime_s'], battery=self.battery,
                              current_per_n=md.get('peak_current_a', 34.7) / self.params.T_max), step)

        self._cmd = None
        self._cmd_s = None
        self._commands = deque()            # (time it takes effect, command) in transit
        self._states = deque()              # (time it arrives, Odometry) in transit
        self._last_time = None
        self._first_state_s = None
        self._next_sample_s = None
        self._armed = False
        self._has_armed = False
        self._was_armed = False
        self._skip = 3
        self._thrust = 0.0

        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        events = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                            history=HistoryPolicy.KEEP_LAST, depth=10)

        self.delta1_pub = self.create_publisher(
            Float64, '/tvc_vehicle/gimbal_inner_cmd', qos)
        self.delta2_pub = self.create_publisher(
            Float64, '/tvc_vehicle/gimbal_outer_cmd', qos)
        self.motor_pub = self.create_publisher(
            Actuators, '/tvc_vehicle/command/motor_speed', qos)
        self.odom_pub = self.create_publisher(Odometry, '/tvc/state', qos)
        self.state_pub = self.create_publisher(AutopilotState, '/tvc/autopilot', qos)

        self.create_subscription(Odometry, '/gz/odometry', self.on_truth, qos)
        self.create_subscription(ActuatorCommand, '/tvc/command', self.on_cmd, qos)
        self.create_subscription(String, '/tvc/stop', self.on_stop_request, events)
        self.create_timer(step, self.tick)

        self.get_logger().info(
            'gazebo_bridge_node: gimbal travel inner %.2f..%.2f, outer %.2f..%.2f deg; %s; %s'
            % (math.degrees(self.lo[0]), math.degrees(self.hi[0]),
               math.degrees(self.lo[1]), math.degrees(self.hi[1]),
               'Python actuator lag and delay applied' if self.actuators
               else 'commands passed to Gazebo unchanged',
               'exact state' if self.exact else 'vehicle sensor model (%.0f Hz, %.0f ms late)' % (
                   self.sensors.rate_hz, 1e3 * self.sensors.state_delay_s)))

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def stop(self, reason):
        if self.stops.stop(reason):
            self.announce()

    def announce(self):
        if self.stops.reason == LANDED:
            self.get_logger().info('landed: disarmed')
        else:
            self.get_logger().error('STOP: %s. Motors off, disarmed.' % self.stops.reason)

    # --- Gazebo -> controller --------------------------------------------------------------
    def on_truth(self, msg: Odometry):
        """Turn Gazebo's exact odometry into what the vehicle's controller would be given."""
        # Gazebo's odometry publisher differences the pose against zero on its first iterations
        # and reports speeds of hundreds of m/s: drop those samples.
        if self._skip > 0:
            self._skip -= 1
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self._first_state_s is None:
            self._first_state_s = self._next_sample_s = t
        if self.freeze_after_s >= 0.0 and t - self._first_state_s >= self.freeze_after_s:
            return
        if t + 1e-9 < self._next_sample_s:
            return
        self._next_sample_s += 1.0 / self.sensors.rate_hz
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        quat = (q.w, q.x, q.y, q.z)
        # The twist is in the body frame; the sensor model works on the world velocity.
        est = self.estimator.estimate((p.x, p.y, p.z), quat_rotate(quat, (v.x, v.y, v.z)), quat,
                                      (w.x, w.y, w.z), t, motors_on=self._thrust > 0.3,
                                      thrust_fraction=self._thrust / self.weight_n)
        if self.height_reference is not None:
            body_rate = math.hypot(*est.omega_b)
            stationary = (math.isfinite(body_rate) and math.isfinite(est.vel_i[2])
                          and body_rate <= math.radians(self.stationarity.stationary_rate_dps)
                          and abs(est.vel_i[2]) <= self.stationarity.stationary_vertical_speed_mps)
            self.height_reference.update(t, est.pos_i[2], stationary, not self._armed)
            if not self.height_reference.ready:
                self._height_ready_since = None
            elif self._height_ready_since is None:
                self._height_ready_since = t
        if self.stops.check_tilt(est.quat):             # situation 2: it has tipped over
            self.announce()
        p.x, p.y, p.z = est.pos_i
        q.w, q.x, q.y, q.z = est.quat
        v.x, v.y, v.z = quat_rotate_inv(est.quat, est.vel_i)
        w.x, w.y, w.z = est.omega_b
        self._states.append((t + self.state_delay_s, msg))

    def on_stop_request(self, msg: String):
        self.stop(msg.data.strip() or 'stop requested')

    def autopilot_state(self):
        out = AutopilotState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.armed = out.offboard = self._armed
        out.preflight_ok = out.height_valid = True
        out.height_sample_s = self.now_s()
        out.mode = 'Offboard (simulated)'
        out.rc_valid = False
        out.throttle = out.stick_roll = out.stick_pitch = out.stick_yaw = NAN
        out.battery_v = float(self.battery.voltage) if self.battery is not None else NAN
        out.battery_a = NAN
        out.stopping, out.end_reason = self.stops.active, self.stops.reason
        out.state_age_s = self.state_delay_s
        out.loop_s = NAN
        return out

    # --- controller -> Gazebo --------------------------------------------------------------
    def on_cmd(self, msg: ActuatorCommand):
        """Queue the command; it takes effect after the transport delay."""
        if msg.axis_convention != ActuatorCommand.AXIS_CONVENTION_ROCKET_V2:
            self.get_logger().error(
                'Ignoring actuator command with axis convention %d (expected %d)'
                % (msg.axis_convention, ActuatorCommand.AXIS_CONVENTION_ROCKET_V2),
                throttle_duration_sec=1.0)
            return
        if not all(map(math.isfinite, (msg.gimbal_inner_rad, msg.gimbal_outer_rad, msg.motor_a, msg.motor_b))):
            self.get_logger().warning('Ignoring invalid actuator command', throttle_duration_sec=1.0)
            return
        now = self.now_s()
        self._cmd_s = now
        delay = self.sensors.command_delay_s if self.actuators is not None else 0.0
        self._commands.append((now + delay, msg))

    def tick(self):
        """Simulated-time timer: deliver delayed states and commands, run the actuators."""
        clock_now = self.get_clock().now()
        now = clock_now.nanoseconds * 1e-9
        while self._states and self._states[0][0] <= now + 1e-9:
            self.odom_pub.publish(self._states.popleft()[1])
        while self._commands and self._commands[0][0] <= now + 1e-9:
            self._cmd = self._commands.popleft()[1]

        # The autopilot: arm once; disarm when the flight ends.
        if self._first_state_s is not None:
            since = now - self._first_state_s
            reference_ready = (self.height_reference is None or
                (self.height_reference.ready and self._height_ready_since is not None
                 and now - self._height_ready_since >= self._height_ready_margin_s))
            if (not self._has_armed and self._cmd is not None and since >= self.arm_after_s
                    and reference_ready):
                self._armed = self._has_armed = True
                self.get_logger().info('simulated autopilot: armed in Offboard')
            self.stops.set_armed(self._armed)
            if self.stop_after_s >= 0.0 and since >= self.stop_after_s:
                self.stop('operator stop')              # situation 1: someone stops it
            if self._cmd_s is not None and self.stops.check_link(now - self._cmd_s):
                self.announce()                         # situation 3: a link is lost
            if self.stops.active:
                self._armed = False
        self.state_pub.publish(self.autopilot_state())

        if self._cmd is None:
            return
        if self._armed:
            c = self._cmd
            thrust, tau_p = self.params.surface.forward_norm(2.0 * c.motor_a - 1.0, 2.0 * c.motor_b - 1.0)
            target = ((c.gimbal_inner_rad, c.gimbal_outer_rad), max(thrust, 0.0), tau_p)
            self._was_armed = True
        else:
            target = ((0.0, 0.0), 0.0, 0.0)
        if not self._was_armed:
            # Not armed yet: nothing to lag. The actuator model starts settled on the first
            # command it is given, which must be the first real one (an airborne start
            # would otherwise begin with the motors spinning up from rest).
            self.send(0.0, 0.0, 0.0, 0.0, clock_now.to_msg())
            return
        if self.actuators is not None:
            elapsed = 0.0 if self._last_time is None else now - self._last_time
            self._last_time = now
            delta, thrust, tau_p = self.actuators.advance(elapsed, *target)
        else:
            delta, thrust, tau_p = target
        self._thrust = thrust
        self.send(delta[0], delta[1], thrust, tau_p, clock_now.to_msg())

    def send(self, inner_rad, outer_rad, thrust_n, tau_p_nm, stamp):
        """Clamp per ring, then publish the two joint commands and the rotor speeds."""
        # The allocator already scales the pair to preserve the torque direction; this clamp
        # is the last line of defence against a command the joint stop would truncate.
        d1 = clamp(inner_rad, self.lo[0], self.hi[0])
        d2 = clamp(outer_rad, self.lo[1], self.hi[1])
        self.delta1_pub.publish(Float64(data=float(d1)))
        self.delta2_pub.publish(Float64(data=float(d2)))

        act = Actuators()
        act.header.stamp = stamp
        wa, wb = rotor_speeds(
            thrust_n, tau_p_nm, self.motor_constant,
            self.moment_constant, self.max_rot_velocity)
        act.velocity = [float(wa), float(wb)]
        self.motor_pub.publish(act)


def main(args=None):
    """ROS 2 entry point for `ros2 run tvc_control gazebo_bridge_node`."""
    rclpy.init(args=args)
    refuse_a_second('/tvc/state', 'a bridge')
    node = GazeboBridgeNode()
    spin(node)


if __name__ == '__main__':
    main()
