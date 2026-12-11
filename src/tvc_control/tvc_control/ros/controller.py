"""State in, the flight logic of control/, actuator commands and a CSV log out."""
import csv
from contextlib import suppress
import json
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from tvc_msgs.msg import ActuatorCommand, AutopilotState, ControlDebug
from tvc_control.ros.lifecycle import refuse_a_second, spin
from tvc_control.ros.px4_convert import valid_stamp
from tvc_control.config import load_flight, load_flight_profile, load_gains, load_vehicle_params
from tvc_control.control.controller import TvcController
from tvc_control.control.flight import FlightController, Pilot
from tvc_control.control.mathx import quat_rotate, quat_to_euler, tilt_angle
from tvc_control.control.motion import FLIGHT_TEST_PATTERNS, HOVER_PATTERNS
from tvc_control.control.attitude_candidates import CONTROLLER_NAMES
from tvc_control.control.position import NavigationSample, PositionHoldSettings
from tvc_control.control.sequence import AltitudeHoldSettings, LandingSettings, HEIGHT, IDLE, PHASES
from tvc_control.control.stops import LANDED
from tvc_control.control.types import ControlMode, EstimatedState, Setpoint

NAN = float('nan')
MAX_OPERATOR_REQUEST = 256
LOG_COLUMNS = (
    't_s', 'z_m', 'x_m', 'y_m', 'pitch_deg', 'yaw_deg', 'roll_deg',
    'gimbal_outer_deg', 'gimbal_inner_deg', 'thrust_N', 'tau_p_Nm',
    'rate_x_dps', 'rate_y_dps', 'rate_z_dps', 'err_x_deg', 'err_y_deg', 'err_z_deg',
    'rate_target_x_dps', 'rate_target_y_dps', 'rate_target_z_dps', 'tilt_deg',
    'height_m', 'height_target_m', 'climb_mps',
    'motor_a', 'motor_b', 'sat_gimbal', 'sat_roll', 'sat_thrust', 'phase',
    'armed', 'offboard', 'throttle', 'stick_right', 'stick_forward', 'battery_V', 'battery_A',
    'dt_s', 'state_age_s', 'compute_s', 'stamp_s',
    'position_hold_state', 'position_hold_enabled', 'position_hold_ready',
    'position_error_x_m', 'position_error_y_m',
    'position_reference_x_m', 'position_reference_y_m',
    'altitude_hold_state', 'altitude_hold_enabled', 'altitude_hold_active',
    'altitude_hold_target_m', 'altitude_reference_ready',
    'position_test_state', 'position_test_pattern', 'position_test_active',
    'position_test_ready', 'position_test_leg', 'position_test_legs',
    'position_target_x_m', 'position_target_y_m', 'attitude_candidate_authority',
    'model_ring_inner_deg', 'model_ring_outer_deg', 'model_thrust_N',
    'eso_accel_x_rad_s2', 'eso_accel_y_rad_s2',
    'landing_enabled', 'landing_active', 'landing_descend_mps',
    'residual_ax_mps2', 'residual_ay_mps2', 'residual_az_mps2',
    'residual_alphax_rad_s2', 'residual_alphay_rad_s2', 'residual_alphaz_rad_s2',
    'residual_inner_adjust_deg', 'residual_outer_adjust_deg',
    'residual_motor_a_adjust', 'residual_motor_b_adjust', 'residual_updates',
    'eso_accel_z_rad_s2', 'eso_trans_ax_mps2', 'eso_trans_ay_mps2', 'eso_trans_az_mps2',
    # 2026-11-29: run identity per row (switchable) and controller internals.
    'controller', 'gains', 'auto_land', 'protect_reason',
    'lateral_i_x_rad_s2', 'lateral_i_y_rad_s2', 'lqr_trim_inner_deg', 'lqr_trim_outer_deg',
    'eso_tilt_ff_x_deg', 'eso_tilt_ff_y_deg', 'eso_vertical_ff_mps2',
    'vz_des_mps', 'altitude_i', 'gps_i_x_deg', 'gps_i_y_deg', 'battery_warning', 'flight_time_low',
    'pitch_target_deg', 'yaw_target_deg', 'test_ref_vx_mps', 'test_ref_vy_mps',
    'test_ref_ax_mps2', 'test_ref_ay_mps2', 'test_origin_x_m', 'test_origin_y_m',
    'test_path_elapsed_s',
    # 2026-12-04: learned thrust-direction offset of the horizontal ESO (body x, y) and its
    # qualifying hover time; the feedforward is applied only once it is ready.
    'eso_trim_bx_mps2', 'eso_trim_by_mps2', 'eso_trim_learned_s',
    'eso_map_ax_mps2', 'eso_map_ay_mps2', 'eso_map_az_mps2',
    'eso_comp_ax_mps2', 'eso_comp_ay_mps2', 'eso_comp_az_mps2',
    'eso_horizontal_authority', 'eso_horizontal_enabled', 'force_specific_z_mps2',
    'force_raw_pitch_deg', 'force_raw_yaw_deg', 'applied_pitch_deg', 'applied_yaw_deg',
    'outer_supported_pitch_deg', 'outer_supported_yaw_deg',
    # 2026-12-11: XZ paths; height reference = altitude_hold_target_m + xz_offset_m.
    'xz_offset_m', 'test_ref_vz_mps')
# Keep the CSV codes for archived flights; code 1 was the removed GPS calibration state.
POSITION_STATES = ('off', None, 'ready', 'on', 'unavailable', 'suspended')
ALTITUDE_STATES = ('off', 'ready', 'on', 'unavailable')
POSITION_TEST_STATES = ('idle', 'running', 'settling', 'complete', 'stopped')


def operator_fields(data):
    if len(data) > MAX_OPERATOR_REQUEST:
        raise ValueError('operator request is too long')
    fields = json.loads(data)
    if not isinstance(fields, dict):
        raise ValueError('expected an object')
    return fields


STRING_COLUMNS = ('controller', 'gains', 'protect_reason')   # every other CSV column is numeric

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
        self.declare_parameter('attitude_controller', 'pi')
        self.declare_parameter('motors_enabled', True)
        self.declare_parameter('motor_limit', 1.0)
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
        method = self.get_parameter('attitude_controller').value
        gain_profile = self.get_parameter('gain_profile').value or ('sim_tuned' if method != 'pi' else None)

        self.params = load_vehicle_params()
        settings = self._settings = load_flight()
        self.navigation_settings = PositionHoldSettings(**settings.get('navigation', {}))
        self.altitude_hold_settings = AltitudeHoldSettings(**settings.get('altitude_hold', {}))
        self.landing_settings = LandingSettings(**settings.get('landing', {}))
        self.flight = None
        if task == 'flight':
            task_text = self._build_flight(method, gain_profile)
        else:
            position_hold = bool(self.get_parameter('position_hold').value)
            self.controller = TvcController(self.params, load_gains(gain_profile), ControlMode(
                altitude_hold=bool(self.get_parameter('altitude_hold').value),
                position_hold=position_hold, level_thrust=position_hold),
                **self._attitude_options(method))
            self.controller.warm_up()
            self.method, self.gain_profile = method, gain_profile or ''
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
        self._protect_reason = ''
        self._residual_reset_key = None
        self._last_state_arrival_s = None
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
        self.create_subscription(String, '/tvc/position_hold', self.on_position_hold, events)
        self.create_subscription(String, '/tvc/altitude_hold', self.on_altitude_hold, events)
        self.create_subscription(String, '/tvc/position_test', self.on_position_test, events)
        self.create_subscription(String, '/tvc/landing', self.on_landing, events)
        self.create_subscription(String, '/tvc/controller', self.on_controller, events)
        self.cmd_pub = self.create_publisher(ActuatorCommand, '/tvc/command', qos)
        self.debug_pub = self.create_publisher(ControlDebug, '/tvc/debug', qos)
        self.stop_pub = self.create_publisher(String, '/tvc/stop', events)
        self.operator_result_pub = self.create_publisher(String, '/tvc/operator_result', events)

        self.get_logger().info('controller_node: %s; attitude=%s; gains=%s'
                               % (task_text, method, gain_profile or '<file default>'))

    def _attitude_options(self, method):
        return dict(attitude_controller=method, candidate_settings=self._settings.get('attitude_candidates'),
                    motor_limit=float(self.get_parameter('motor_limit').value),
                    motors_enabled=bool(self.get_parameter('motors_enabled').value))

    def _build_flight(self, method, gain_profile):
        """Build the flight controller for one law and gain profile; also used to switch."""
        settings = self._settings
        gains = load_gains(gain_profile)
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
        flight = FlightController(self.params, gains, profile,
            position_hold_settings=self.navigation_settings,
            altitude_hold_settings=self.altitude_hold_settings, landing_settings=self.landing_settings,
            **control, **self._attitude_options(method))
        flight.warm_up()
        self.flight, self.controller = flight, flight.controller
        self.method, self.gain_profile = method, gain_profile or ''
        what = {'height': 'holding %.2f m' % profile.height_m, 'stick': 'thrust from the throttle stick',
                'fraction': 'thrust held at %.2f of the weight' % profile.thrust_fraction}
        text = 'flight, ' + what[profile.vertical]
        if control.get('pilot_lean_supported'):
            text += '; the stick leans a supported vehicle too'
        return text

    def on_controller(self, msg):
        """Switch the attitude law and gain profile without relaunching; only while disarmed."""
        try:
            request = operator_fields(msg.data)
            method, gains = request['attitude_controller'], request['gains']
            if method not in CONTROLLER_NAMES or not isinstance(gains, str):
                raise ValueError
        except (KeyError, TypeError, ValueError):
            self._operator_result('CONTROLLER: unsupported request')
            return
        if self.flight is None:
            self._operator_result('CONTROLLER refused: switching is for the flight task')
            return
        autopilot = self._autopilot
        if autopilot is None or autopilot.armed:
            self._operator_result('CONTROLLER refused: disarm first')
            return
        previous = (self.method, self.gain_profile)
        try:
            self._build_flight(method, gains)
        except (KeyError, ValueError) as error:
            self._operator_result('CONTROLLER refused: %s' % error)
            return
        self._operator_result('CONTROLLER %s+%s: accepted (was %s+%s)' % (method, gains, *previous), True)

    def _operator_result(self, text, accepted=False):
        """Report every request outcome to both the vehicle log and connected operator."""
        logger = self.get_logger()
        # rclpy ties the log level to the call site.
        if accepted:
            logger.info(text)
        else:
            logger.warning(text)
        self.operator_result_pub.publish(String(data=text))

    def on_position_hold(self, msg: String):
        """A deliberate request; the next debug message reports the actual mode."""
        action = msg.data.strip().lower() if len(msg.data) <= MAX_OPERATOR_REQUEST else ''
        if self.flight is None or action not in ('on', 'off'):
            self._operator_result('GPS HOLD: unsupported request')
            return
        now_s = self.get_clock().now().nanoseconds * 1e-9
        if action == 'on' and (self._last_state_arrival_s is None
                or now_s - self._last_state_arrival_s > self.flight.position_hold.settings.max_sample_age_s):
            self._operator_result('GPS HOLD refused: controller state is stale')
            return
        accepted, reason = self.flight.request_position_hold(action == 'on', now_s=now_s)
        self._operator_result('GPS HOLD %s: %s (%s)' % (
            action, 'accepted' if accepted else 'refused', reason), accepted)

    def _fresh(self, stamp_s, now_s):
        p = self.navigation_settings
        return (stamp_s is not None and math.isfinite(stamp_s)
                and -p.max_future_s <= now_s - stamp_s <= p.max_sample_age_s)

    def _fresh_autopilot(self, autopilot, now_s):
        if autopilot is None or not valid_stamp(autopilot.header.stamp):
            return False
        stamp = autopilot.header.stamp
        return self._fresh(stamp.sec + stamp.nanosec * 1e-9, now_s)

    def on_altitude_hold(self, msg: String):
        """Enable, retarget or release runtime height hold."""
        try:
            request = operator_fields(msg.data)
            if set(request) == {'target_m'}:
                action = 'target'
            elif request.get('enabled') is True and set(request) == {'enabled', 'target_m'}:
                action = 'on'
            elif request.get('enabled') is False and set(request) == {'enabled'}:
                action = 'off'
            else:
                raise ValueError('invalid altitude hold command')
            target = request.get('target_m')
            if action != 'off' and not self.altitude_hold_settings.valid_target(target):
                raise ValueError('target must be a configured height preset')
        except (TypeError, ValueError):
            self._operator_result('ALT HOLD: unsupported request')
            return
        if self.flight is None:
            self._operator_result('ALT HOLD: unavailable outside the flight task')
            return
        if action != 'off':
            now_s = self.get_clock().now().nanoseconds * 1e-9
            autopilot = self._autopilot
            if not self._fresh(self._last_state_arrival_s, now_s) or not self._fresh(self._last_stamp, now_s):
                self._operator_result('ALT HOLD refused: controller state is stale')
                return
            if (not self._fresh_autopilot(autopilot, now_s)
                    or not self._fresh(autopilot.height_sample_s, now_s) or not autopilot.height_valid):
                self._operator_result('ALT HOLD refused: height estimate is unavailable or stale')
                return
            if (not autopilot.armed or not autopilot.offboard or autopilot.stopping
                    or not autopilot.rc_valid or not math.isfinite(autopilot.throttle)):
                self._operator_result('ALT HOLD refused: manual flight and valid transmitter required')
                return
        if action == 'target':
            accepted, reason = self.flight.change_altitude_target(target)
        else:
            accepted, reason = self.flight.request_altitude_hold(action == 'on', target)
        label = action if target is None else '%s %.1f m' % (action, target)
        self._operator_result('ALT HOLD %s: %s (%s)' % (
            label, 'accepted' if accepted else 'refused', reason), accepted)

    def on_landing(self, msg: String):
        """Operator requests constant descent or returns vertical control to RC."""
        try:
            fields = operator_fields(msg.data)
            if set(fields) != {'enabled'} or not isinstance(fields['enabled'], bool):
                raise ValueError('Expected a boolean landing selection')
        except (TypeError, ValueError):
            self._operator_result('LAND: unsupported request')
            return
        if self.flight is None:
            self._operator_result('LAND: unavailable outside the flight task')
            return
        enabled = fields['enabled']
        if enabled:
            now_s = self.get_clock().now().nanoseconds * 1e-9
            ap = self._autopilot
            if not self._fresh(self._last_state_arrival_s, now_s) or not self._fresh(self._last_stamp, now_s):
                self._operator_result('LAND refused: controller state is stale')
                return
            if (not self._fresh_autopilot(ap, now_s) or not ap.height_valid
                    or not self._fresh(ap.height_sample_s, now_s)):
                self._operator_result('LAND refused: vertical estimate is unavailable or stale')
                return
            if (not ap.armed or not ap.offboard or ap.stopping or not ap.rc_valid
                    or not math.isfinite(ap.throttle)):
                self._operator_result('LAND refused: armed Offboard and valid transmitter required')
                return
        accepted, reason = self.flight.request_landing(enabled)
        self._operator_result('LAND %s: %s (%s)' % (
            'on' if enabled else 'off', 'accepted' if accepted else 'refused', reason), accepted)

    def on_position_test(self, msg: String):
        """Start a timed reference test or cancel it without issuing flight STOP."""
        try:
            request = operator_fields(msg.data)
            stop = set(request) == {'stop'} and request['stop'] is True
            pattern = request.get('pattern')
            if not stop and (set(request) != {'pattern'} or not isinstance(pattern, str)
                             or pattern not in FLIGHT_TEST_PATTERNS):
                raise ValueError('unknown test pattern')
        except (TypeError, ValueError):
            self._operator_result('GPS TEST: unsupported request')
            return
        if self.flight is None:
            self._operator_result('GPS TEST: unavailable outside the flight task')
            return
        if stop:
            accepted, reason = self.flight.stop_test()
        else:
            if self.flight.landing_status()['enabled']:
                self._operator_result('GPS TEST refused: LAND is active')
                return
            now_s = self.get_clock().now().nanoseconds * 1e-9
            autopilot = self._autopilot
            if (not self._fresh(self._last_state_arrival_s, now_s)
                    or not self._fresh(self._last_stamp, now_s)):
                self._operator_result('GPS TEST refused: controller state is stale')
                return
            if (not self._fresh_autopilot(autopilot, now_s)
                    or autopilot.stopping or not autopilot.rc_valid):
                self._operator_result('GPS TEST refused: live autopilot and transmitter required')
                return
            if pattern in HOVER_PATTERNS and (not autopilot.armed or not autopilot.offboard
                    or not autopilot.height_valid or not self._fresh(autopilot.height_sample_s, now_s)):
                self._operator_result('GPS TEST refused: programmed maneuver requires armed Offboard and fresh height')
                return
            if pattern not in HOVER_PATTERNS and (not self._fresh(autopilot.navigation_stamp_s, now_s)
                    or not self._fresh(autopilot.gps_stamp_s, now_s)
                    or not autopilot.position_valid or not autopilot.heading_valid or not autopilot.gps_valid):
                self._operator_result('GPS TEST refused: current navigation and transmitter required')
                return
            accepted, reason = self.flight.request_test(pattern)
        self._operator_result('GPS TEST %s: %s (%s)' % (
            'stop' if stop else pattern, 'accepted' if accepted else 'refused', reason), accepted)

    def on_state(self, msg: Odometry):
        """One state in, one control step, one command out."""
        started = time.perf_counter()
        now_s = self.get_clock().now().nanoseconds * 1e-9
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        # ROS stores quaternion fields x/y/z/w; control uses w/x/y/z. The twist is in the
        # body frame; the controller wants the linear velocity in the world frame.
        quat = (q.w, q.x, q.y, q.z)
        if (not valid_stamp(msg.header.stamp) or not math.isclose(math.hypot(*quat), 1.0, abs_tol=0.01)
                or math.isinf(p.z)
                or not all(map(math.isfinite, (p.x, p.y, v.x, v.y, v.z, w.x, w.y, w.z)))):
            self.get_logger().warning('Ignoring invalid state sample', throttle_duration_sec=1.0)
            return
        self._last_state_arrival_s = now_s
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
        autopilot_fresh = self._fresh_autopilot(autopilot, now_s)
        self.controller.battery_voltage = autopilot.battery_v if autopilot_fresh else None
        horizontal_valid = bool(autopilot_fresh and autopilot.position_valid
                                and autopilot.heading_valid and autopilot.gps_valid)
        vertical_valid = bool(autopilot_fresh and autopilot.height_valid)
        reset_key = ((autopilot.xy_reset_counter, autopilot.vxy_reset_counter,
                      autopilot.heading_reset_counter, autopilot.height_reset_counter)
                     if autopilot_fresh else None)
        continuous = reset_key is not None and reset_key == getattr(self, '_residual_reset_key', None)
        self._residual_reset_key = reset_key
        self.controller.residual_validity = (horizontal_valid and continuous,
                                            horizontal_valid and continuous,
                                            vertical_valid and continuous, True, True, True)
        self.controller.residual_translation_axes = (horizontal_valid, horizontal_valid, vertical_valid)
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
            navigation = None
            if autopilot is not None:
                navigation = NavigationSample(
                    stamp_s=autopilot.navigation_stamp_s, gps_stamp_s=autopilot.gps_stamp_s,
                    x=autopilot.navigation_x_m, y=autopilot.navigation_y_m,
                    vx=autopilot.navigation_vx_mps, vy=autopilot.navigation_vy_mps,
                    position_valid=autopilot.position_valid, heading_valid=autopilot.heading_valid,
                    gps_valid=autopilot.gps_valid, horizontal_accuracy_m=autopilot.horizontal_accuracy_m,
                    xy_reset_counter=autopilot.xy_reset_counter,
                    vxy_reset_counter=autopilot.vxy_reset_counter,
                    heading_reset_counter=autopilot.heading_reset_counter)
            # Only transmitter loss starts automatic LAND. PX4's battery warnings are
            # recorded and sounded by the Pixhawk's buzzer; the pilot decides when to land
            # (team, 2026-12-04).
            protect = ''
            if autopilot_fresh and engaged and not autopilot.rc_valid:
                protect = 'transmitter lost'
            self._protect_reason = protect
            cmd, seq = self.flight.step(state, dt, engaged, pilot, protect_reason=protect,
                height_valid=bool(autopilot_fresh and autopilot.height_valid),
                navigation=navigation, now_s=now_s,
                armed=bool(not autopilot_fresh or autopilot.armed),
                height_reset_counter=autopilot.height_reset_counter if autopilot else 0,
                height_stamp_s=autopilot.height_sample_s if autopilot else 0.0)
            phase, note, hold = seq.phase, seq.note, seq.hold_integrators
            if getattr(self.flight, 'auto_land_event', ''):
                self._operator_result(self.flight.auto_land_event, True)
            height = state.pos_i[2] - self.flight.sequence.ground_z
            if seq.mode == HEIGHT and seq.vz_target is None:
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
        out.state_stamp = msg.header.stamp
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
        position_status = self.flight.position_hold.status() if self.flight else {}
        debug.position_hold_state = position_status.get('state', 'off')
        debug.position_hold_reason = position_status.get('reason', '')
        debug.position_hold_enabled = bool(position_status.get('enabled', False))
        debug.position_hold_ready = bool(position_status.get('ready', False))
        debug.position_error_x_m, debug.position_error_y_m = position_status.get('error_xy') or (NAN, NAN)
        debug.position_reference_x_m, debug.position_reference_y_m = position_status.get('reference_xy') or (NAN, NAN)
        altitude_status = self.flight.altitude_hold_status() if self.flight else {}
        debug.altitude_hold_state = altitude_status.get('state', 'off')
        debug.altitude_hold_reason = altitude_status.get('reason', '')
        debug.altitude_hold_enabled = bool(altitude_status.get('enabled', False))
        debug.altitude_hold_active = bool(altitude_status.get('active', False))
        debug.altitude_hold_target_m = float(altitude_status.get('target_m', NAN))
        debug.altitude_reference_ready = bool(altitude_status.get('reference_ready', False))
        landing = self.flight.landing_status() if self.flight else {}
        debug.landing_state = landing.get('state', 'unavailable')
        debug.landing_reason = landing.get('reason', '')
        debug.landing_enabled = bool(landing.get('enabled', False))
        debug.landing_active = bool(landing.get('active', False))
        debug.landing_descend_mps = float(landing.get('descend_mps', NAN))
        motion_status = self.flight.test_status() if self.flight else {}
        debug.position_test_state = motion_status.get('state', 'idle')
        debug.position_test_reason = motion_status.get('reason', '')
        debug.position_test_pattern = motion_status.get('pattern') or ''
        debug.position_test_active = bool(motion_status.get('active', False))
        debug.position_test_ready = bool(motion_status.get('ready', False))
        debug.position_test_leg = int(motion_status.get('leg', 0))
        debug.position_test_legs = int(motion_status.get('legs', 0))
        debug.position_target_x_m, debug.position_target_y_m = motion_status.get('target_xy') or (NAN, NAN)
        debug.xz_offset_m = float(getattr(self.flight, 'xz_offset_m', 0.0)) if self.flight else 0.0
        debug.position_test_origin_x_m, debug.position_test_origin_y_m = motion_status.get('origin_xy') or (NAN, NAN)
        debug.xz_start_reason = getattr(self.flight, 'xz_start_reason', 'unavailable') if self.flight else 'unavailable'
        self.debug_pub.publish(debug)

        if self._log_file is not None:
            if self._log_start is None:
                self._log_start = state.stamp_s
            t = state.stamp_s - self._log_start
            x, y, z = state.pos_i
            attitude = self.controller.attitude
            model = getattr(attitude, 'model', None)
            candidate_log = (0.0, NAN, NAN, NAN, NAN, NAN)
            if model is not None:
                candidate_log = (attitude.authority, *map(math.degrees, model.chain.gimbal.delta),
                                 model.chain.motor.T, *attitude.eso.disturbance)
            residual = getattr(self.controller, 'residual', None)
            residual_log = (NAN,) * 6 + (0.0,) * 4 + (0,)
            if residual is not None:
                changes = residual.diagnostics()
                residual_log = (*residual.filtered, changes['inner_adjust_deg'],
                                changes['outer_adjust_deg'], changes['motor_a_adjust'],
                                changes['motor_b_adjust'], changes['adaptive_updates'])
            self._write_log_row(t, [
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
                '%.5f' % dt, '%.5f' % age, '%.6f' % compute, '%.6f' % state.stamp_s,
                POSITION_STATES.index(debug.position_hold_state),
                int(debug.position_hold_enabled), int(debug.position_hold_ready),
                debug.position_error_x_m, debug.position_error_y_m,
                debug.position_reference_x_m, debug.position_reference_y_m,
                ALTITUDE_STATES.index(debug.altitude_hold_state),
                int(debug.altitude_hold_enabled), int(debug.altitude_hold_active),
                debug.altitude_hold_target_m, int(debug.altitude_reference_ready),
                POSITION_TEST_STATES.index(debug.position_test_state),
                FLIGHT_TEST_PATTERNS.index(debug.position_test_pattern) if debug.position_test_pattern else -1,
                int(debug.position_test_active), int(debug.position_test_ready),
                debug.position_test_leg, debug.position_test_legs,
                debug.position_target_x_m, debug.position_target_y_m, *candidate_log,
                int(debug.landing_enabled), int(debug.landing_active), debug.landing_descend_mps,
                *residual_log,
                getattr(attitude, 'axial_disturbance', NAN) if model is not None else NAN,
                *getattr(self.controller, 'translation_disturbance', (NAN, NAN, NAN)),
                *self._internals(autopilot), *self._test_references(),
                *getattr(self.controller, 'horizontal_trim_body', (NAN, NAN)),
                getattr(self.controller, 'horizontal_trim_learned_s', NAN),
                *self._force_internals(),
                debug.xz_offset_m,
                getattr(getattr(getattr(self.flight, 'position_hold', None), 'motion', None), 'velocity_z', NAN)])

    def _force_internals(self):
        controller = self.controller
        mapping = getattr(controller, 'translation_map', None)
        return [*(mapping.disturbance if mapping is not None else (NAN,)*3),
                *controller.translation_compensation, controller.horizontal_authority,
                int(controller.horizontal_enabled), controller.horizontal_specific_z,
                *[math.degrees(x) for x in controller.horizontal_raw_target],
                *[math.degrees(x) for x in controller.applied_pitch_yaw],
                *[math.degrees(x) for x in controller.horizontal_supported_target]]

    def _test_references(self):
        target = self.flight.setpoint if self.flight else self.setpoint
        motion = self.flight.position_hold.motion if self.flight else None
        derivatives = (*motion.velocity_xy, *motion.acceleration_xy) if motion else (0.,) * 4
        origin = motion.origin_xy if motion and motion.origin_xy is not None else (NAN, NAN)
        elapsed = motion.elapsed_s if motion and motion.origin_xy is not None else NAN
        return math.degrees(target.pitch_des), math.degrees(target.yaw_des), *derivatives, *origin, elapsed

    def _internals(self, autopilot):
        """Controller internals for the run CSV; NaN where a law has no such state."""
        controller = self.controller
        attitude = getattr(controller, 'attitude', None)
        lateral = getattr(attitude, 'lateral_integral_rad_s2', (NAN, NAN))
        trim = [math.degrees(v) for v in getattr(attitude, 'last_trim', (NAN, NAN))]
        tilt_ff = [math.degrees(v) for v in getattr(controller, 'horizontal_tilt_ff', (NAN, NAN))]
        altitude = getattr(controller, 'altitude', None)
        if hasattr(altitude, 'pid_vz'):
            altitude_i = altitude.pid_vz.ki * altitude.pid_vz.integral
        else:
            altitude_i = getattr(altitude, 'integral', NAN)
        flight = self.flight
        hold = getattr(flight, 'position_hold', None)
        gps_i = [math.degrees(v) for v in getattr(hold, 'integral_xy', (NAN, NAN))]
        auto = int(bool(flight and getattr(flight, '_landing_auto', False)))
        return [getattr(self, 'method', ''), getattr(self, 'gain_profile', ''), auto,
                getattr(self, '_protect_reason', ''), *lateral, *trim, *tilt_ff,
                getattr(controller, 'last_accel_bias', NAN), getattr(altitude, 'vz_des', NAN), altitude_i,
                *gps_i, getattr(autopilot, 'battery_warning', -1) if autopilot else -1,
                int(bool(getattr(autopilot, 'flight_time_low', False))) if autopilot else -1]

    def _write_log_row(self, elapsed_s, row):
        try:
            self._log.writerow(row)
            if elapsed_s - self._last_flush >= 1.0:
                self._log_file.flush()
                self._last_flush = elapsed_s
        except (OSError, csv.Error) as error:
            self.get_logger().error('Controller CSV recording stopped: %s' % error)
            self._close_log()

    def _close_log(self):
        if self._log_file is not None:
            with suppress(OSError):
                self._log_file.close()
            self._log_file = self._log = None

    def destroy_node(self):
        self._close_log()
        return super().destroy_node()


def main(args=None):
    """ROS 2 entry point for `ros2 run tvc_control controller_node`."""
    rclpy.init(args=args)
    refuse_a_second('/tvc/command', 'a controller')
    node = ControllerNode()
    spin(node)


if __name__ == '__main__':
    main()
