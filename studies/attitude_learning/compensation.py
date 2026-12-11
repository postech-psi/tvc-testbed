"""Research-only bias ownership and bumpless transfer for the frozen v1 study.

The original wrappers remain reproducible in ``controllers.py``. This revision
changes only how their estimated disturbance enters the existing attitude
cascade. It does not change the vehicle controller, estimator, learned weights,
gains, actuator map, or actuator limits.

The observer's residual is a *model mismatch*: its nominal model already has CG
and gyroscopic moments, while the flown allocator does not compensate CG.
Therefore it cannot replace the integral with minus that absolute residual.
Instead capture the baseline integral b0 and residual r0 at engagement and use
one bounded total bias b = b0 - C (r-r0). C maps full-inertia acceleration into
the diagonal-inertia feedback coordinates used by the existing cascade.
The old PID integrals are frozen; their contributions are replaced, not added.
The replacement enters before the original notch and command low-pass.

This is anchored differential residual compensation, NOT a complete classical
INDI actuator-increment implementation. A wrong initial trim remains if the
estimated residual stays constant. The captured integral can contain transient
error and is not claimed to be an identified physical CG trim.
"""
from __future__ import annotations

import numpy as np

from tvc_control.control.allocation import allocate
from tvc_control.control.mathx import attitude_error, euler_to_quat

from .controllers import KINDS, ResearchController


class CompensationController(ResearchController):
    """Same causal observer API with a single, explicitly owned lateral bias.

    The first active call executes the unmodified baseline step exactly. It
    then transfers that step's integral and current estimate into a constant
    anchor. Thus both the first allocated command and all command-filter states
    equal a baseline continuation from the same measured initial condition.

    Conditional anti-windup blocks a change that points farther into the prior
    allocator's unmet demand. In that case the anchor tracks the held bias so
    rejected estimator changes do not build a hidden command backlog. The
    bounded bias and anchor are diagnostics, not additional accumulating I terms.
    """

    def __init__(self, attitude, kind, model_path=None, observer_settings=None):
        super().__init__(attitude, kind, model_path, observer_settings)
        if not hasattr(self.inner, 'notch_x') or not hasattr(self.inner, 'integral_limit_rad_s2'):
            raise TypeError('This study requires the bounded experimental attitude cascade')
        self._bias_limits = np.asarray(self.inner.integral_limit_rad_s2, dtype=float)
        self._feedback_map = self.observer.inertia[:2, :2] / np.array(
            (self.inner.p.Ix, self.inner.p.Iy))[:, None]
        self._compensation_active = False
        self._captured_integral = np.zeros(2)
        self._initial_residual = np.zeros(2)
        self._bias_anchor = np.zeros(2)
        self._total_bias = np.zeros(2)

    def _old_integral(self):
        return np.array([pid.ki * pid.integral for pid in
                         (self.inner.pid_pitch_rate, self.inner.pid_yaw_rate)])

    def _update_bias(self, residual, hold_integrators):
        requested = self._bias_anchor - residual
        allocation_residual = np.asarray(self.inner.allocation_residual_rad_s2)
        change = requested - self._total_bias
        outward = ((np.abs(allocation_residual) > 1e-9)
                   & (change * allocation_residual > 0.))
        inhibited = outward | bool(hold_integrators)
        bounded = np.clip(requested, -self._bias_limits, self._bias_limits)
        next_bias = np.where(inhibited, self._total_bias, bounded)
        # Tracking anti-windup: rejected changes and output projection must not
        # store unreachable bias behind the bound or a period without authority.
        projected = np.abs(bounded - requested) > 1e-12
        tracking = inhibited | projected
        self._bias_anchor = np.where(tracking, next_bias + residual, self._bias_anchor)
        self._total_bias = next_bias
        return inhibited, projected

    def _desired_moment(self, q, omega, pitch_des, yaw_des, roll_des, dt,
                        roll_hold, hold_integrators, tilt_offset):
        inner = self.inner
        error = attitude_error(q, euler_to_quat(pitch_des, yaw_des, roll_des))
        error = (error[0] + tilt_offset[0], error[1] + tilt_offset[1], error[2])
        inner.last_error = error
        rates = (inner.pid_pitch_angle.update(error[0], dt),
                 inner.pid_yaw_angle.update(error[1], dt),
                 inner.pid_roll_angle.update(error[2], dt) if roll_hold else 0.)
        inner.last_rate_des = rates
        alpha = []
        for axis, pid in enumerate((inner.pid_pitch_rate, inner.pid_yaw_rate)):
            # Keep derivative memory up to date, but the transferred legacy I
            # never accumulates alongside the new bias owner.
            legacy = pid.update(rates[axis] - omega[axis], dt, freeze=True)
            alpha.append(legacy - pid.ki * pid.integral + self._total_bias[axis])
        inner.last_integral_inhibited = (True, True)
        filtered_x = inner.lowpass_x.update(inner.notch_x.update(alpha[0], dt), dt)
        filtered_y = inner.lowpass_y.update(inner.notch_y.update(alpha[1], dt), dt)
        alpha_z = inner.pid_roll_rate.update(rates[2] - omega[2], dt,
                    freeze=inner.last_alloc.roll_saturated or hold_integrators)
        filtered_z = inner.lowpass_z.update(alpha_z, dt)
        moment = (inner.p.Ix * filtered_x, inner.p.Iy * filtered_y,
                  inner.p.Iz * filtered_z)
        nominal = inner.p.lateral_moment_response.solve(moment[:2])
        inner.last_requested_moment = (*nominal, moment[2])
        return moment, np.asarray(alpha)

    def update(self, q, omega, pitch_des, yaw_des, T_des, dt, roll_des=0.,
               roll_hold=True, hold_integrators=False, tilt_offset=(0., 0.)):
        if self.kind == 'baseline':
            result = super().update(q, omega, pitch_des, yaw_des, T_des, dt,
                                   roll_des, roll_hold, hold_integrators, tilt_offset)
            self._diagnostics.update(compensation_active=False,
                first_active_sample=False, total_bias_acceleration=self._old_integral(),
                old_integral_acceleration=self._old_integral())
            return result

        self.thrust = float(T_des)
        self.reference = (float(pitch_des), float(yaw_des))
        self._tracking_roll = float(roll_des)
        self._tracking_offset = tuple(tilt_offset)
        diagnostic = self.observe(q, omega, dt, allow_adaptation=not hold_integrators)
        residual = self._feedback_map @ diagnostic['applied_residual']
        first = not self._compensation_active
        if first:
            previous_errors = [pid.prev_err for pid in
                               (self.inner.pid_pitch_rate, self.inner.pid_yaw_rate)]
            result = self.inner.update(q, omega, pitch_des, yaw_des, T_des, dt,
                                      roll_des, roll_hold, hold_integrators, tilt_offset)
            self._captured_integral = self._old_integral()
            self._initial_residual = residual.copy()
            self._total_bias = self._captured_integral.copy()
            self._bias_anchor = self._captured_integral + residual
            self._compensation_active = True
            inhibited = projected = np.zeros(2, dtype=bool)
            # Read the completed PID terms without advancing any state twice.
            prefilter = np.asarray([pid.kp * pid.prev_err + pid.ki * pid.integral
                + (pid.kd * (pid.prev_err - previous_errors[axis]) / dt if dt > 0 else 0.)
                for axis, pid in enumerate((self.inner.pid_pitch_rate, self.inner.pid_yaw_rate))])
        else:
            inhibited, projected = self._update_bias(residual, hold_integrators)
            moment, prefilter = self._desired_moment(q, omega, pitch_des, yaw_des,
                                  roll_des, dt, roll_hold, hold_integrators, tilt_offset)
            self.inner.last_alloc = allocate(moment, T_des, self.inner.p)
            result = self.inner.last_alloc.delta_cmd
        self._diagnostics.update(compensation_active=True, first_active_sample=first,
            old_integral_acceleration=self._old_integral(),
            captured_integral_acceleration=self._captured_integral.copy(),
            initial_residual_feedback_acceleration=self._initial_residual.copy(),
            estimated_residual_feedback_acceleration=residual.copy(),
            total_bias_acceleration=self._total_bias.copy(),
            bias_anchor_acceleration=self._bias_anchor.copy(),
            bias_inhibited=inhibited.copy(), bias_projected=projected.copy(),
            prefilter_acceleration=prefilter.copy(),
            requested_moment=np.asarray(self.inner.last_alloc.requested_moment))
        self.set_previous_allocation(self.inner.last_alloc)
        return result

    def reset(self):
        super().reset()
        self._compensation_active = False
        self._captured_integral[:] = 0.
        self._initial_residual[:] = 0.
        self._bias_anchor[:] = 0.
        self._total_bias[:] = 0.


def make_controller(attitude, kind='baseline', model_path=None, observer_settings=None):
    """Construct a research-only replacement; no caller-owned object is edited."""
    return CompensationController(attitude, kind, model_path, observer_settings)
