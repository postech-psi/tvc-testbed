"""Selectable lateral laws using the existing flight sequence and axial controller."""

from dataclasses import dataclass
import math

import numpy as np

from .actuator_observer import ActuatorObserver, RateESO
from .allocation import allocate, allocate_ring_target
from .experimental import ExperimentalAttitudeController
from .hover_lqr import design_lqr, lowpass_factor
from .lowpass import LowPass


# Every implemented law. The station offers the selected subset (settings/station.yaml);
# lqr (no ESO), lqr_eso_fixed and indi remain as research baselines.
CONTROLLER_NAMES = ('pi', 'pi_eso', 'lqr', 'lqr_eso', 'lqr_eso_fixed', 'lqr_eso_adaptive', 'indi')


@dataclass(frozen=True)
class CandidateSettings:
    actuator_step_s: float
    transport_delay_s: float
    motor_tau_s: float
    min_thrust_fraction: float
    transfer_s: float
    eso_bandwidth_hz: float
    eso_limit_rad_s2: float
    indi_filter_hz: float
    indi_gain_scale: float
    lqr_period_s: float
    lqr_tilt_scale_deg: float
    lqr_ring_scale_deg: float
    lqr_rate_weight: float
    lqr_ring_weight: float
    lqr_ring_rate_weight: float
    lqr_effort_weight: float
    residual: dict = None
    method_overrides: dict = None
    # ESO scope: 2 = the two lateral angular channels; 6 = also the axial angular
    # channel and the three inertial translational channels (vehicle_eso in controller.py).
    eso_channels: int = 2
    eso_axial_hz: float = 0.5
    eso_axial_limit_rad_s2: float = 2.0
    eso_horizontal_hz: float = 0.3
    eso_horizontal_limit_mps2: float = 0.8
    eso_horizontal_enabled: bool = True  # Withhold XY correction only; keep angular/vertical ESO.
    eso_vertical_hz: float = 0.3
    eso_vertical_limit_mps2: float = 2.0
    # Learned thrust-direction offset for the horizontal translational channels (2026-12-04).
    # The thrust model uses the commanded ring angles; when the rings or the IMU are off by a
    # day-to-day trim, the residual can include a body-fixed effective acceleration bias.
    # Learning repartitions the model and residual; their total correction is conserved.
    # It cannot distinguish wind from ring error. 0 disables learning.
    eso_horizontal_trim_tau_s: float = 0.0
    # Qualifying hover before the horizontal feedforward is applied at all (per run).
    eso_horizontal_trim_ready_s: float = 3.0
    # Learning stops above this horizontal speed, so a real drift is not learned.
    eso_horizontal_trim_speed_mps: float = 0.5
    # LQR scope: 'gimbal' = lateral rings only (altitude and axial rate keep their PID);
    # 'full' = also height/climb rate through thrust and axial rate through motor torque.
    # Ring-command low-pass inside the gimbal LQR [Hz], part of its design model; 0 is none.
    # It limits the response near the 10-13 Hz ring/stack resonance the model lacks.
    lqr_command_lowpass_hz: float = 0.0
    # Integral of the tilt error inside the gimbal LQR (LQI), 1/s^2 per (tilt scale)^2; 0 is none.
    # Removes the steady tilt error that ESO trim alone leaves under model mismatch (flight 2026-11-29).
    lqr_tilt_integral_weight: float = 0.0
    lqr_scope: str = 'gimbal'
    lqr_height_scale_m: float = 0.2
    lqr_vz_weight: float = 2.0
    lqr_height_integral_weight: float = 1.0
    lqr_thrust_scale_n: float = 2.0
    lqr_thrust_effort_weight: float = 1.0
    lqr_axial_rate_scale_dps: float = 10.0
    lqr_axial_integral_weight: float = 1.0
    lqr_axial_torque_scale_nm: float = 0.05
    lqr_axial_effort_weight: float = 1.0

    _NONNEGATIVE = ('lqr_height_integral_weight', 'lqr_axial_integral_weight', 'lqr_command_lowpass_hz',
                    'lqr_tilt_integral_weight', 'eso_horizontal_trim_tau_s')
    _OTHER = ('residual', 'method_overrides', 'eso_channels', 'lqr_scope', 'eso_horizontal_enabled')

    def __post_init__(self):
        if (any(not math.isfinite(value) or value < 0.0 or (value == 0.0 and name not in self._NONNEGATIVE)
                for name, value in vars(self).items() if name not in self._OTHER)
                or self.min_thrust_fraction >= 1.0 or self.actuator_step_s > self.lqr_period_s
                or self.eso_channels not in (2, 6) or self.lqr_scope not in ('gimbal', 'full')
                or not isinstance(self.eso_horizontal_enabled, bool)):
            raise ValueError('Invalid attitude candidate settings')


class CandidateAttitudeController(ExperimentalAttitudeController):
    def __init__(self, params, gains, name, settings, motor_limit, motors_enabled):
        if gains.i_accel_limit is None:
            raise ValueError('Attitude candidates need a gain profile with a lateral acceleration limit')
        super().__init__(params, gains, integral_limit_rad_s2=gains.i_accel_limit)
        self.name = name
        self.settings = settings
        self.model = ActuatorObserver(params, settings, motor_limit, motors_enabled)
        self.eso = RateESO(settings.eso_bandwidth_hz, settings.eso_limit_rad_s2)
        self.uses_eso = name in ('pi_eso', 'lqr_eso')
        # Six-channel scope: the axial angular channel lives here, translation in TvcController.
        self.axial_eso = (RateESO(settings.eso_axial_hz, settings.eso_axial_limit_rad_s2, channels=1)
                          if self.uses_eso and settings.eso_channels == 6 else None)
        # The axial estimate follows the raw gyro: filter its correction like the roll loop's
        # output so the 30 Hz frame vibration stays off the motors.
        self.axial_correction_lowpass = LowPass(gains.command_lowpass_hz_roll)
        self.axial_lqr = None
        if name in ('lqr', 'lqr_eso'):
            self.gain, self.effectiveness, self.queue, self.pole_radius = design_lqr(self.model, settings)
            if settings.lqr_scope == 'full':
                from .full_lqr import AxialLqr
                self.axial_lqr = AxialLqr(params, settings, gains.command_lowpass_hz_roll)
                self.lowpass_z_lqr = LowPass(gains.command_lowpass_hz_roll)
        self.reset()

    def reset(self):
        super().reset()
        self.model.reset()
        self.eso.reset()
        if self.axial_eso is not None:
            self.axial_eso.reset()
        self.axial_correction_lowpass.reset()
        if self.axial_lqr is not None:
            self.axial_lqr.reset()
            self.lowpass_z_lqr.reset()
        self.authority = 0.0
        self.estimating = False
        self.last_trim = (math.nan, math.nan)
        self.lqr_integral = np.zeros(2)

    @property
    def axial_disturbance(self):
        return 0.0 if self.axial_eso is None else float(self.axial_eso.disturbance[0])

    def update(self, q, omega, pitch_des, yaw_des, T_des, dt, roll_des=0.0,
               roll_hold=True, hold_integrators=False, tilt_offset=(0.0, 0.0)):
        nominal = self.model.advance(omega, dt)
        minimum = self.settings.min_thrust_fraction * self.p.m * self.p.g
        thrust = self.model.chain.motor.T
        enabled = not hold_integrators and thrust >= minimum and T_des >= minimum
        change = dt / self.settings.transfer_s
        self.authority = min(1.0, self.authority + change) if enabled else max(0.0, self.authority - change)
        self.estimating = enabled
        if self.uses_eso:
            estimators = [(self.eso, omega[:2], nominal)]
            if self.axial_eso is not None:
                estimators.append((self.axial_eso, omega[2:], self.model.nominal_angular[2:]))
            for observer, measured, prediction in estimators:
                if enabled:
                    observer.update(measured, prediction, dt)
                else:
                    # Forget rate innovation accumulated while the ground supports the vehicle.
                    observer.rate = None
                    observer.disturbance *= max(0.0, 1.0 - change)

        correction = -self.authority * self.eso.disturbance if self.name == 'pi_eso' else (0.0, 0.0)
        moment = self.desired_moment(q, omega, pitch_des, yaw_des, roll_des, dt,
                                     roll_hold, hold_integrators, tilt_offset,
                                     lateral_correction=correction,
                                     freeze_lateral=self.name != 'pi_eso' and self.authority > 0.0)
        if self.axial_lqr is not None:
            # Full LQR: replace the axial rate PID's moment with the LQR's, blended in
            # with the same authority as the lateral rings.
            torque = self.axial_lqr.update(omega[2] - self.last_rate_des[2], self.model.chain.motor.tau_p,
                                           dt, freeze=self.last_alloc.roll_saturated or not enabled,
                                           bias=self.axial_correction_lowpass.update(
                                               self.p.Iz * self.axial_disturbance, dt))
            torque = self.lowpass_z_lqr.update(torque, dt)
            moment = (moment[0], moment[1],
                      (1.0 - self.authority) * moment[2] + self.authority * torque)
        elif self.axial_eso is not None:
            correction = self.axial_correction_lowpass.update(self.p.Iz * self.axial_disturbance, dt)
            moment = (moment[0], moment[1], moment[2] - self.authority * correction)
        if self.name == 'pi_eso' or self.authority < 1.0:
            self.last_alloc = allocate(moment, T_des, self.p)
        if self.name != 'pi_eso' and self.authority > 0.0:
            target = self._lqr_target(omega) if self.name in ('lqr', 'lqr_eso') else self._indi_target(omega, minimum)
            if self.authority < 1.0:
                target = (1.0 - self.authority) * np.asarray(self.last_alloc.delta_cmd) + self.authority * target
            self.last_alloc = allocate_ring_target(target, moment[2], T_des, self.p)
        self.model.record(self.last_alloc)
        if self.axial_lqr is not None:
            self.axial_lqr.record(self.last_alloc.tau_p)
        return self.last_alloc.delta_cmd

    def _lqr_target(self, omega):
        p = self.p
        thrust = p.m * p.g
        drift = self.model.inverse_inertia @ np.array((-p.cg_trim_y * thrust, p.cg_trim_x * thrust, 0.0))
        trim = np.linalg.solve(self.effectiveness, -drift[:2] - self.eso.disturbance)
        trim = np.clip(trim, p.delta_min, p.delta_max)
        period = self.settings.lqr_period_s
        past = np.asarray([self.model.past_rings(age * period) for age in range(self.queue, 0, -1)])
        tilt = -np.asarray(self.last_error[:2])
        integral = []
        if self.settings.lqr_tilt_integral_weight > 0.0:
            # Integrate only with full LQR authority and rings inside their limits (anti-windup);
            # bound the integral's ring contribution to the ring scale.
            if self.authority >= 1.0 and not self.last_alloc.gimbal_saturated:
                self.lqr_integral = self.lqr_integral + period * tilt
            gain_i = np.abs(self.gain[:, 8:10]).max()
            if gain_i > 0.0:
                limit = math.radians(self.settings.lqr_ring_scale_deg) / gain_i
                self.lqr_integral = np.clip(self.lqr_integral, -limit, limit)
            integral = self.lqr_integral
        error = np.r_[tilt, omega[:2], self.model.chain.gimbal.delta - trim, self.model.chain.gimbal.rate,
                      integral, (past - trim).ravel()]
        self.last_trim = (float(trim[0]), float(trim[1]))
        command = trim - self.gain @ error
        hold = lowpass_factor(self.settings.lqr_command_lowpass_hz, period)
        return hold * np.asarray(past[-1]) + (1.0 - hold) * command if hold else command

    def _indi_target(self, omega, minimum):
        measured_x, measured_y, inner, outer, thrust, torque = self.model.filtered
        rings = (inner, outer)
        effectiveness = self.model.ring_effectiveness(rings, max(thrust, minimum), torque)
        error = np.asarray(self.last_rate_des[:2]) - omega[:2]
        virtual = self.settings.indi_gain_scale * self.gains.kp_rate * error
        return rings + np.linalg.pinv(effectiveness, rcond=1e-6) @ (virtual - (measured_x, measured_y))
