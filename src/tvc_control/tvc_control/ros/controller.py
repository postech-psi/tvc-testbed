"""State in, the flight logic of control/, actuator commands and a CSV log out."""
import csv
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String

from tvc_msgs.msg import ActuatorCommand, AutopilotState, ControlDebug
from tvc_control.ros.lifecycle import refuse_a_second, spin
from tvc_control.config import load_flight, load_flight_profile, load_gains, load_vehicle_params
from tvc_control.control.controller import TvcController
from tvc_control.control.flight import FlightController, Pilot
from tvc_control.control.mathx import quat_rotate, quat_to_euler, tilt_angle
from tvc_control.control.sequence import HEIGHT, IDLE, PHASES
from tvc_control.control.stops import LANDED
from tvc_control.control.types import ControlMode, EstimatedState, Setpoint

NAN = float('nan')
LOG_COLUMNS = (
    't_s', 'z_m', 'x_m', 'y_m', 'pitch_deg', 'yaw_deg', 'roll_deg',
    'gimbal_outer_deg', 'gimbal_inner_deg', 'thrust_N', 'tau_p_Nm',
    'rate_x_dps', 'rate_y_dps', 'rate_z_dps', 'err_x_deg', 'err_y_deg', 'err_z_deg',
    'rate_target_x_dps', 'rate_target_y_dps', 'rate_target_z_dps', 'tilt_deg',
    'height_m', 'height_target_m', 'climb_mps',
    'motor_a', 'motor_b', 'sat_gimbal', 'sat_roll', 'sat_thrust', 'phase',
    'armed', 'offboard', 'throttle', 'stick_right', 'stick_forward', 'battery_V', 'battery_A',
    'dt_s', 'state_age_s', 'compute_s', 'stamp_s')


class ControllerNode(Node):
    """Runs one control step for every state that arrives and publishes one ActuatorCommand
    for it. Owns no control math.

    What it runs (parameter `task`):
      flight  one flight as settings/flight.yaml describes it: spool up, climb, hold the
              attitude and the height, land. Started by the autopilot being armed in Offboard.
      hold    attitude, altitude and position hold with fixed targets and no sequence. Only
              for comparing Gazebo with the quick Python simulation.

    No state, no command: when the state stops arriving this node goes silent, and the bridge
    ends the flight for the lost link.
    """

    def __init__(self):
        super().__init__('controller_node')

        self.declare_parameter('task', 'flight')
        self.declare_parameter('rate_hz', 100.0)        # the rate the state is expected at
        self.declare_parameter('gain_profile', '')
        self.declare_parameter('log_path', '')
        # Overrides of settings/flight.yaml, section flight; empty or negative: as in the file.
        self.declare_parameter('vertical', '')
        self.declare_parameter('height_m', -1.0)
        self.declare_parameter('hold_s', -1.0)
        self.declare_parameter('thrust_fraction', -1.0)
        # Overrides of section control; empty or negative: as in the file.
        self.declare_parameter('pilot_lean_supported', '')
        self.declare_parameter('pilot_lean_deg', -1.0)
        # Targets of the hold task.
        self.declare_parameter('att_pitch_des_deg', 0.0)
        self.declare_parameter('att_yaw_des_deg', 0.0)
        self.declare_parameter('att_roll_des_deg', 0.0)
        self.declare_parameter('altitude_hold', False)
        self.declare_parameter('position_hold', False)
        self.declare_parameter('z_des', 2.0)
        self.declare_parameter('x_des', 0.0)
        self.declare_parameter('y_des', 0.0)

        self.nominal_dt = 1.0 / float(self.get_parameter('rate_hz').value)
        task = self.get_parameter('task').value
        if task not in ('flight', 'hold'):
            raise SystemExit("task must be 'flight' or 'hold', got %r" % task)
        gain_profile = self.get_parameter('gain_profile').value or None

        self.params = load_vehicle_params()
        gains = load_gains(gain_profile)
        self.flight = None
        if task == 'flight':
            settings = load_flight()
            overrides = {}
            if self.get_parameter('vertical').value:
                overrides['vertical'] = self.get_parameter('vertical').value
            for name in ('height_m', 'hold_s', 'thrust_fraction'):
                if float(self.get_parameter(name).value) >= 0.0:
                    overrides[name] = float(self.get_parameter(name).value)
            profile = load_flight_profile(settings, **overrides)
            control = dict(settings['control'])
            supported = self.get_parameter('pilot_lean_supported').value.lower()
            if supported not in ('', 'true', 'false'):
                raise SystemExit("pilot_lean_supported must be true, false or empty, got %r" % supported)
            if supported:
                control['pilot_lean_supported'] = supported == 'true'
            if float(self.get_parameter('pilot_lean_deg').value) >= 0.0:
                control['pilot_lean_deg'] = float(self.get_parameter('pilot_lean_deg').value)
            self.flight = FlightController(self.params, gains, profile, **control)
            self.flight.warm_up()
            self.controller = self.flight.controller
            what = {'height': 'holding %.2f m' % profile.height_m, 'stick': 'thrust from the throttle stick',
                    'fraction': 'thrust held at %.2f of the weight' % profile.thrust_fraction}
            task_text = 'flight, ' + what[profile.vertical]
            if control.get('pilot_lean_supported'):
                task_text += '; the stick leans a supported vehicle too'
        else:
            position_hold = bool(self.get_parameter('position_hold').value)
            self.controller = TvcController(self.params, gains, ControlMode(
                altitude_hold=bool(self.get_parameter('altitude_hold').value),
                position_hold=position_hold, level_thrust=position_hold))
            self.controller.warm_up()
            task_text = 'hold, altitude_hold=%s, position_hold=%s' % (
                self.controller.mode.altitude_hold, self.controller.mode.position_hold)
        self.setpoint = Setpoint(
            pitch_des=np.deg2rad(self.get_parameter('att_pitch_des_deg').value),
            yaw_des=np.deg2rad(self.get_parameter('att_yaw_des_deg').value),
            roll_des=np.deg2rad(self.get_parameter('att_roll_des_deg').value),
            z_des=float(self.get_parameter('z_des').value),
            pos_des=(float(self.get_parameter('x_des').value),
                     float(self.get_parameter('y_des').value), 0.0),
        )

        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        events = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                            history=HistoryPolicy.KEEP_LAST, depth=10)

        self._last_stamp = None
        self._autopilot = None
        self._landed_sent = False
        self._log_start = None
        self._log_file = None
        log_path = self.get_parameter('log_path').value
        if log_path:
            Path(log_path).parent.mkdir(parents=True, exist_ok=True)
            self._log_file = open(log_path, 'w', newline='', encoding='utf-8')
            self._log_file.write('# axis_convention: rocket_v2\n')
            self._log = csv.writer(self._log_file)
            self._log.writerow(LOG_COLUMNS)
            self._last_flush = 0.0
        self.create_subscription(Odometry, '/tvc/state', self.on_state, qos)
        self.create_subscription(AutopilotState, '/tvc/autopilot',
                                 lambda m: setattr(self, '_autopilot', m), qos)
        self.cmd_pub = self.create_publisher(ActuatorCommand, '/tvc/command', qos)
        self.debug_pub = self.create_publisher(ControlDebug, '/tvc/debug', qos)
        self.stop_pub = self.create_publisher(String, '/tvc/stop', events)

        self.get_logger().info('controller_node: %s; gains=%s'
                               % (task_text, gain_profile or '<file default>'))

    def on_state(self, msg: Odometry):
        """One state in, one control step, one command out."""
        started = time.perf_counter()
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        # ROS stores quaternion fields x/y/z/w; control uses w/x/y/z. The twist is in the
        # body frame; the controller wants the linear velocity in the world frame.
        quat = (q.w, q.x, q.y, q.z)
        state = EstimatedState(
            pos_i=(p.x, p.y, p.z), vel_i=quat_rotate(quat, (v.x, v.y, v.z)),
            quat=quat, omega_b=(w.x, w.y, w.z),
            stamp_s=msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)

        # The step is the time between two states' sensor samples, kept inside a sane band:
        # a paused simulator or a gap in the stream must not become one enormous step.
        dt = self.nominal_dt if self._last_stamp is None else state.stamp_s - self._last_stamp
        dt = min(max(dt, 0.2 * self.nominal_dt), 5.0 * self.nominal_dt)
        self._last_stamp = state.stamp_s

        autopilot = self._autopilot
        phase, note, hold = '', '', False
        height = height_target = NAN
        pilot = Pilot()
        if self.flight is not None:
            engaged = bool(autopilot is not None and autopilot.armed and autopilot.offboard
                           and not autopilot.stopping)
            if autopilot is not None and autopilot.rc_valid:
                if math.isfinite(autopilot.throttle):
                    pilot.throttle = float(autopilot.throttle)
                if math.isfinite(autopilot.stick_roll) and math.isfinite(autopilot.stick_pitch):
                    pilot.right, pilot.forward = float(autopilot.stick_roll), float(autopilot.stick_pitch)
            cmd, seq = self.flight.step(state, dt, engaged, pilot,
                                        height_valid=bool(autopilot is not None and autopilot.height_valid))
            phase, note, hold = seq.phase, seq.note, seq.hold_integrators
            height = state.pos_i[2] - self.flight.sequence.ground_z
            if seq.mode == HEIGHT:
                height_target = self.flight.height_m
            if seq.finished and not self._landed_sent:
                self._landed_sent = True
                self.stop_pub.publish(String(data=LANDED))
            elif seq.phase == IDLE:
                self._landed_sent = False       # disarmed: the next arming is a new flight
        else:
            cmd = self.controller.update(state, self.setpoint, dt)

        stamp = self.get_clock().now().to_msg()
        out = ActuatorCommand()
        out.header.stamp = stamp
        out.header.frame_id = 'body'
        out.state_stamp = Time(nanoseconds=int(round(state.stamp_s * 1e9))).to_msg()
        out.axis_convention = ActuatorCommand.AXIS_CONVENTION_ROCKET_V2
        out.gimbal_inner_rad = float(cmd.gimbal_inner_rad)
        out.gimbal_outer_rad = float(cmd.gimbal_outer_rad)
        out.motor_a = float(cmd.motor_a)
        out.motor_b = float(cmd.motor_b)
        out.thrust_n = float(cmd.thrust_n)
        out.tau_p_nm = float(cmd.tau_p_nm)
        out.sat_gimbal = bool(cmd.sat_gimbal)
        out.sat_roll = bool(cmd.sat_roll)
        out.sat_thrust = bool(cmd.sat_thrust)
        self.cmd_pub.publish(out)
        compute = time.perf_counter() - started

        attitude = self.controller.attitude
        euler = [math.degrees(a) for a in quat_to_euler(state.quat)]
        rates = [math.degrees(r) for r in state.omega_b]
        error = [math.degrees(e) for e in attitude.last_error]
        rate_target = [math.degrees(r) for r in attitude.last_rate_des]
        tilt = math.degrees(tilt_angle(state.quat))
        age = self.get_clock().now().nanoseconds * 1e-9 - state.stamp_s

        debug = ControlDebug()
        debug.header.stamp = stamp
        debug.phase, debug.note, debug.hold_integrators = phase, note, bool(hold)
        debug.attitude_deg, debug.error_deg = euler, error
        debug.rate_dps, debug.rate_target_dps = rates, rate_target
        debug.tilt_deg, debug.thrust_n = tilt, float(cmd.thrust_n)
        debug.height_m, debug.height_target_m, debug.climb_mps = height, height_target, state.vel_i[2]
        debug.dt_s, debug.state_age_s, debug.compute_s = dt, age, compute
        self.debug_pub.publish(debug)

        if self._log_file is not None:
            if self._log_start is None:
                self._log_start = state.stamp_s
            t = state.stamp_s - self._log_start
            x, y, z = state.pos_i
            self._log.writerow([
                '%.4f' % t, z, x, y, euler[0], euler[1], euler[2],
                math.degrees(cmd.gimbal_outer_rad), math.degrees(cmd.gimbal_inner_rad),
                cmd.thrust_n, cmd.tau_p_nm, rates[0], rates[1], rates[2],
                error[0], error[1], error[2], rate_target[0], rate_target[1], rate_target[2], tilt,
                height, height_target, state.vel_i[2],
                cmd.motor_a, cmd.motor_b, int(cmd.sat_gimbal), int(cmd.sat_roll), int(cmd.sat_thrust),
                PHASES.index(phase) if phase else -1,
                int(autopilot.armed) if autopilot else -1, int(autopilot.offboard) if autopilot else -1,
                pilot.throttle if pilot.throttle is not None else NAN, pilot.right, pilot.forward,
                autopilot.battery_v if autopilot else NAN, autopilot.battery_a if autopilot else NAN,
                '%.5f' % dt, '%.5f' % age, '%.6f' % compute, '%.6f' % state.stamp_s])
            if t - self._last_flush >= 1.0:
                self._log_file.flush()
                self._last_flush = t

    def destroy_node(self):
        if self._log_file is not None:
            self._log_file.close()
            self._log_file = None
        return super().destroy_node()


def main(args=None):
    """ROS 2 entry point for `ros2 run tvc_control controller_node`."""
    rclpy.init(args=args)
    refuse_a_second('/tvc/command', 'a controller')
    node = ControllerNode()
    spin(node)


if __name__ == '__main__':
    main()
