"""The control law: position, altitude, attitude and allocation, in that order."""

import math

import numpy as np

from .types import ActuatorSetpoint, ControlMode, EstimatedState, Setpoint
from .mathx import euler_to_quat, quat_to_rotmat, thrust_axis
from .attitude import AttitudeController
from .experimental import ExperimentalAttitudeController
from .altitude import AltitudeController
from .position import PositionController
from .translation import NominalMap, horizontal_target, supported_target, limit_target


class TvcController:
    """Flight code. Owns no clock, no I/O, and no plant."""

    def __init__(self, params, gains, mode=None, *, attitude_controller='pi',
                 candidate_settings=None, motor_limit=1.0, motors_enabled=True):
        self.p = params
        self.gains = gains
        self.mode = mode or ControlMode()
        self.method = attitude_controller
        self.residual = None
        self.battery_voltage = None
        self.residual_validity = (True,) * 6
        self.residual_translation_axes = (True,) * 3
        self._residual_time = 0.0

        # A gain profile that bounds the integral's contribution asks for the candidate
        # lateral loop; every other profile runs the baseline.
        if attitude_controller != 'pi':
            from .attitude_candidates import CONTROLLER_NAMES, CandidateAttitudeController, CandidateSettings

            if attitude_controller not in CONTROLLER_NAMES:
                raise ValueError('Unknown attitude controller %r' % attitude_controller)
            if not 0.0 <= motor_limit <= 1.0:
                raise ValueError('Motor limit must be in [0, 1]')
            base_method = ('lqr_eso' if attitude_controller in
                           ('lqr_eso_fixed', 'lqr_eso_adaptive') else attitude_controller)
            effective_settings = dict(candidate_settings or {})
            overrides = effective_settings.get('method_overrides') or {}
            effective_settings.update(overrides.get(attitude_controller, {}))
            options = CandidateSettings(**effective_settings)
            self.attitude = CandidateAttitudeController(params, gains, base_method,
                options, motor_limit, motors_enabled)
        elif gains.i_accel_limit is None:
            self.attitude = AttitudeController(params, gains)
        else:
            self.attitude = ExperimentalAttitudeController(
                params, gains, integral_limit_rad_s2=gains.i_accel_limit)
        self.altitude = AltitudeController(params, gains,
                                           tilt_compensation=self.mode.tilt_compensation)
        self.position = PositionController(gains)
        # Six-channel ESO: translational channels on the inertial velocity, fed by the
        # attitude observer's delayed, lagged thrust vector. Translate its residual
        # to the altitude-prioritized lean input through the same discrete ESO kernel.
        self.translation_eso = None
        self.translation_map = None
        self.horizontal_tilt_ff = (0.0, 0.0)
        self.horizontal_authority = 0.0
        self.horizontal_enabled = False
        self.applied_pitch_yaw = self.horizontal_raw_target = (0.0, 0.0)
        self.horizontal_supported_target = (0.0, 0.0)
        self.horizontal_specific_z = 0.0
        self.horizontal_acceleration_correction = (0.0, 0.0)
        self.last_accel_bias = 0.0
        # Learned thrust-direction offset, body x/y [m/s^2], and seconds of qualifying hover.
        # Kept across reset(): it belongs to the vehicle as flown in this run, not to one flight.
        self.horizontal_trim_body = np.zeros(2)
        self.horizontal_trim_learned_s = 0.0
        self._trim_settings = (0.0, 0.0, 0.0)
        if attitude_controller != 'pi':
            if options.eso_channels == 6 and self.attitude.uses_eso:
                from .actuator_observer import RateESO
                self.translation_eso = RateESO(
                    (options.eso_horizontal_hz, options.eso_horizontal_hz, options.eso_vertical_hz),
                    (options.eso_horizontal_limit_mps2, options.eso_horizontal_limit_mps2,
                     options.eso_vertical_limit_mps2), channels=3)
                self.translation_map = NominalMap(self.translation_eso.bandwidth_hz)
                self.horizontal_enabled = options.eso_horizontal_enabled
                if self.horizontal_enabled and self.mode.level_thrust and any(self.static_trim()):
                    raise ValueError('Six-channel force ESO requires level_thrust=false; '
                                     'its nominal-map correction already includes gimbal trim')
                self._trim_settings = (options.eso_horizontal_trim_tau_s,
                                       options.eso_horizontal_trim_ready_s,
                                       options.eso_horizontal_trim_speed_mps)
            if options.lqr_scope == 'full' and base_method in ('lqr', 'lqr_eso'):
                from .full_lqr import LqrAltitudeController
                attitude = self.attitude
                self.altitude = LqrAltitudeController(
                    params, gains, options, lambda: attitude.model.chain.motor.T,
                    tilt_compensation=self.mode.tilt_compensation)

        # Last commanded gimbal deflection. The servos give no position feedback, so this
        # is the flight code's only knowledge of where the gimbal is.
        self._delta_cmd = (0.0, 0.0)
        if attitude_controller in ('lqr_eso_fixed', 'lqr_eso_adaptive'):
            if not options.residual:
                raise ValueError('Residual controller requires the recorded residual model settings')
            from .residual_model import restore
            self._residual_settings = options.residual
            record = dict(options.residual['head'])
            record['kind'] = 'adaptive_residual' if attitude_controller.endswith('_adaptive') else 'learned'
            self._residual_head = restore(record)
            model = self._residual_head.model
            if (model is None or model.weights.shape[1] != 6
                    or len(options.residual['scale']) != 6):
                raise ValueError('Residual controller needs a six-output fitted model')
            self._residual_source = self.attitude.eso
            self._motor_limit = motor_limit if motors_enabled else 0.0
            self._reset_residual(options)

    def _reset_residual(self, options=None):
        from .residual import Augmentation
        options = options or self.attitude.settings
        data = self._residual_settings
        online = data['online'] if self.method.endswith('_adaptive') else None
        self.attitude.eso = self._residual_source
        variant = 'adaptive' if online is not None else 'fixed'
        self.residual = Augmentation(self, options, (0., 0., 0., 0.),
                                    self._residual_head, data['scale'], online,
                                    data['control'][variant], data['reference_voltage_v'],
                                    self._motor_limit, True)
        self._residual_time = 0.0

    def static_trim(self):
        """Gimbal angles (inner, outer) [rad] that put the thrust line through the CG the
        allocation believes in. Zero when the CG offset is not compensated."""
        return (self.p.cg_trim_x / self.p.L, -self.p.cg_trim_y / self.p.L)

    @property
    def translation_disturbance(self):
        """Estimated inertial disturbance acceleration (x, y, z) [m/s^2]; zeros without it."""
        if self.translation_eso is None:
            return (0.0, 0.0, 0.0)
        return tuple(float(value) for value in self.translation_eso.disturbance)

    @property
    def horizontal_trim_ready(self):
        """True once the thrust-direction offset was learned long enough to trust the
        horizontal feedforward; always True when learning is disabled."""
        tau, ready_s, _ = self._trim_settings
        return tau <= 0.0 or self.horizontal_trim_learned_s >= ready_s

    @property
    def translation_compensation(self):
        """Residual expressed in the outer force input, including learned/model terms."""
        if self.translation_eso is None:
            return (0.0, 0.0, 0.0)
        return tuple(self.translation_eso.disturbance + self.translation_map.disturbance)

    def _observe_translation(self, state, learn_trim):
        """Advance the translational ESO after the attitude observer reached this sample.

        learn_trim: the caller's flight state allows learning the thrust-direction offset
        (height hold, not LAND). Speed and validity are checked here."""
        observer = self.translation_eso
        attitude = self.attitude
        if not attitude.estimating:
            observer.rate = None
            observer.disturbance *= 0.98
            self.translation_map.reset()
            return
        rotation = np.array(quat_to_rotmat(state.quat))
        # The learned offset is part of the thrust model: a body-fixed horizontal acceleration
        # the commanded ring angles do not explain (2026-12-04).
        trim_body = np.array((*self.horizontal_trim_body, 0.0))
        force = rotation @ attitude.model.nominal_force_body / self.p.m
        learned = rotation @ trim_body
        nominal = force + learned - (0.0, 0.0, self.p.g)
        # The altitude loop owns vertical force; horizontal virtual input is body
        # lean at that force. Match the map's filter instead of subtracting raw rings.
        axis = rotation[:, 2]
        virtual = force[2] * axis / max(axis[2], self.altitude.cos_min)
        virtual[2] -= self.p.g
        velocity = np.asarray(state.vel_i, float)
        valid = np.asarray(self.residual_validity[:3], dtype=bool) & np.isfinite(velocity)
        valid[:2] &= axis[2] >= self.altitude.cos_min
        # A lost/reset observation cannot carry an old world-frame bias into recovery.
        observer.disturbance[~valid] = 0.0
        self.translation_map.observer.disturbance[~valid] = 0.0
        observer.update(np.where(np.isfinite(velocity), velocity, 0.0), nominal, self._last_dt,
                        valid=valid)
        self.translation_map.update(nominal, virtual, self._last_dt, valid)
        tau, _, max_speed = self._trim_settings
        if (tau > 0.0 and learn_trim and valid[0] and valid[1]
                and math.hypot(velocity[0], velocity[1]) <= max_speed):
            # Move the steady part of the horizontal estimate into the model, in body axes so it
            # turns with the vehicle. Slow against the observer (seconds against ~0.2 s).
            d = observer.disturbance
            d_body = rotation.T @ np.array((d[0], d[1], 0.0))
            gain = min(1.0, self._last_dt / tau)
            limit = observer.limit[0]
            learned = np.clip(self.horizontal_trim_body + gain * d_body[:2], -limit, limit)
            step = learned - self.horizontal_trim_body
            self.horizontal_trim_body = learned
            # Repartition all affected world channels without removing steady correction.
            transfer = rotation @ np.array((*step, 0.0))
            observer.disturbance -= transfer
            self.translation_map.transfer(transfer)
            self.horizontal_trim_learned_s += self._last_dt

    def reset(self):
        """Return every loop to its start-of-run state."""
        self.attitude.reset()
        self.altitude.reset()
        if self.translation_eso is not None:
            self.translation_eso.reset()
            self.translation_map.reset()
        self.horizontal_tilt_ff = (0.0, 0.0)
        self.horizontal_authority = 0.0
        self.applied_pitch_yaw = self.horizontal_raw_target = (0.0, 0.0)
        self.horizontal_supported_target = (0.0, 0.0)
        self.horizontal_specific_z = 0.0
        self.horizontal_acceleration_correction = (0.0, 0.0)
        self._delta_cmd = (0.0, 0.0)
        if self.residual is not None:
            self._reset_residual()

    def warm_up(self):
        """Run one update on a nominal state, then reset.

        The first update builds the allocator's lookup tables, about 170 ms on a laptop. On a
        clock that is already running that stalls the first control period and the vehicle
        goes without commands. Call this before the clock starts."""
        q = euler_to_quat(0.02, -0.02, 0.02)
        self.update(EstimatedState(pos_i=(0.0, 0.0, 1.0), quat=q), Setpoint(z_des=1.0), 0.01)
        self.reset()

    def update(self, state: EstimatedState, setpoint: Setpoint, dt, gimbal_rad=None,
               hold_integrators=False, lean=1.0, vz_limits=None, thrust_max=None,
               thrust_min=None, vz_target=None, horizontal_limit=None,
               horizontal_slew=None, previous_target=None) -> ActuatorSetpoint:
        """One control step. Returns what to send to the actuators.

        gimbal_rad        the achieved gimbal deflection, if the caller knows it (a simulation
                          does, the vehicle does not); otherwise the last command is used
        hold_integrators  freeze the rate integrators for this step. Set while the vehicle
                          stands on its legs: an integrator charging against the floor would
                          release as a hard-over gimbal at lift-off
        lean              how much of the level-thrust lean to apply, 0 to 1
        vz_limits         altitude hold: slowest and fastest climb rate [m/s]
        thrust_max        altitude hold: the most thrust allowed on this step [N]
        thrust_min        altitude hold: the least thrust allowed on this step [N]
        vz_target         explicit climb rate for LAND; None uses altitude error [m/s]
        """
        pitch_des, yaw_des = setpoint.pitch_des, setpoint.yaw_des

        # --- 1. position -> attitude setpoint --------------------------------
        if self.mode.position_hold:
            pitch_des, yaw_des = self.position.update(
                state.pos_i, state.vel_i, setpoint.pos_des)

        disturbance = self.translation_compensation
        accel_bias = (disturbance[2] if self.translation_eso is not None
                      and self.residual_translation_axes[2] else 0.0)
        self.last_accel_bias = accel_bias if self.mode.altitude_hold else 0.0

        # --- 2. altitude -> thrust -------------------------------------------
        delta = self._delta_cmd if gimbal_rad is None else gimbal_rad
        if self.mode.altitude_hold:
            T_cmd = self.altitude.update(state.pos_i[2], state.vel_i[2], state.quat, delta,
                                         setpoint.z_des, dt, vz_limits=vz_limits,
                                         thrust_max=thrust_max, thrust_min=thrust_min, vz_target=vz_target,
                                         accel_bias=accel_bias)
        elif setpoint.thrust_n is not None:
            T_cmd = setpoint.thrust_n
        else:
            # No altitude loop and no thrust given: the vehicle's weight. Not zero: the
            # allocator's feasible set depends on the thrust.
            T_cmd = self.p.m * self.p.g

        # Same force input as the matched observer map. Vertical control retains
        # priority and its calibrated gimbal projection; no independent ring inversion.
        requested = (pitch_des, yaw_des)
        enabled = (self.horizontal_enabled and all(self.residual_translation_axes[:2])
                   and all(self.residual_validity[:2]) and self.horizontal_trim_ready
                   and not hold_integrators and self.attitude.estimating
                   if self.translation_eso is not None else False)
        if not all(self.residual_translation_axes[:2]):
            self.horizontal_authority = 0.0  # Flight's manual filter starts at last applied lean.
        elif self.translation_eso is not None:
            step = dt / self.attitude.settings.transfer_s
            self.horizontal_authority = (min(1.0, self.horizontal_authority+step) if enabled
                                         else max(0.0, self.horizontal_authority-step))
        rotation = np.asarray(quat_to_rotmat(state.quat))
        projection = (max(float(rotation[2] @ thrust_axis(delta)), self.altitude.cos_min)
                      if self.mode.tilt_compensation else 1.0)
        specific_z = max(T_cmd * projection / self.p.m, 1e-6)
        correction = self.horizontal_authority * np.asarray(disturbance[:2])
        self.horizontal_specific_z = specific_z
        self.horizontal_acceleration_correction = tuple(correction)
        raw = horizontal_target(requested, specific_z, correction, setpoint.roll_des)
        self.horizontal_raw_target = raw
        self.horizontal_tilt_ff = (raw[1]-requested[1], requested[0]-raw[0])
        if horizontal_limit is not None:
            applied = limit_target(raw, self.applied_pitch_yaw if previous_target is None else previous_target,
                                   horizontal_limit, math.inf if horizontal_slew is None else horizontal_slew, dt)
        elif self.mode.position_hold or (self.translation_eso is not None and all(self.residual_translation_axes[:2])):
            applied = limit_target(raw, self.applied_pitch_yaw, self.gains.max_tilt, math.inf, dt)
        else:
            applied = raw
        self.applied_pitch_yaw = applied
        self.horizontal_supported_target = (requested if applied == raw else
            supported_target(applied, specific_z, correction, setpoint.roll_des))
        pitch_des, yaw_des = applied

        # --- level thrust ----------------------------------------------------
        # With the CG off the thrust line the gimbal holds a trim angle, and a level BODY
        # then means a tilted THRUST: the vehicle accelerates sideways (0.38 m/s^2 for the
        # measured 3.7 mm). Lean the body by the trim instead, so that a zero tilt target
        # means vertical thrust. The lean belongs to the body, not to the world: it is added
        # to the tilt error in body axes, so it stays right when the vehicle turns about its
        # thrust axis.
        tilt_offset = (0.0, 0.0)
        if self.mode.level_thrust:
            trim = self.static_trim()
            tilt_offset = (-lean * trim[1],     # outer ring tilts the thrust about body x
                           -lean * trim[0])     # inner ring about body y

        # --- 3 & 4. attitude cascade and allocation --------------------------
        if self.residual is not None:
            voltage_valid = self.battery_voltage is not None and math.isfinite(self.battery_voltage)
            if voltage_valid:
                self.residual.voltage = self.battery_voltage
            state_finite = all(math.isfinite(value) for value in
                               (*state.pos_i, *state.vel_i, *state.quat, *state.omega_b))
            enabled = (voltage_valid and state_finite and all(self.residual_validity[:3])
                       and not hold_integrators
                       and T_cmd >= self.attitude.settings.min_thrust_fraction * self.p.m * self.p.g
                       and self.attitude.model.chain.motor.T >=
                       self.attitude.settings.min_thrust_fraction * self.p.m * self.p.g)
            self._residual_time = self._residual_time + dt if enabled else 0.0
            self.residual.observe(state, self._residual_time, dt, enabled=enabled,
                                  validity=self.residual_validity)
        delta_cmd = self.attitude.update(state.quat, state.omega_b,
                                         pitch_des, yaw_des, T_cmd, dt,
                                         roll_des=setpoint.roll_des,
                                         roll_hold=self.mode.roll_hold,
                                         hold_integrators=hold_integrators,
                                         tilt_offset=tilt_offset)
        alloc = self.attitude.last_alloc
        self._delta_cmd = (float(delta_cmd[0]), float(delta_cmd[1]))
        if self.translation_eso is not None:
            self._last_dt = dt
            self._observe_translation(state, self.mode.altitude_hold and vz_target is None)

        command = ActuatorSetpoint(
            motor_a=alloc.u_a,
            motor_b=alloc.u_b,
            gimbal_inner_rad=float(delta_cmd[0]),
            gimbal_outer_rad=float(delta_cmd[1]),
            thrust_n=alloc.T_cmd,
            tau_p_nm=alloc.tau_p,
            sat_gimbal=alloc.gimbal_saturated,
            sat_roll=alloc.roll_saturated,
            sat_thrust=alloc.thrust_saturated or self.altitude.thrust_saturated,
        )
        if self.residual is not None:
            lower = self.p.T_min if thrust_min is None else max(self.p.T_min, thrust_min)
            upper = self.p.T_max if thrust_max is None else min(self.p.T_max, thrust_max)
            if not self.mode.altitude_hold:
                lower = upper = command.thrust_n
            command = self.residual.apply(command, state, upper, lower,
                                          self.residual_translation_axes)
        return command
