"""Post-hoc research variant: coordinate PID I and differential compensation.

The frozen ``compensation.py`` experiment deliberately removed ongoing PID I;
that is not a neutral transfer of the useful baseline feedback. This variant
retains the original I gain in ONE shared bounded bias state:

    b[k] = clip(b[k-1] + Ki*rate_error*dt - C*(r[k]-r[k-1]), +/-3).

Without clipping/conditional hold, b = b0 + sum(Ki*e*dt) - C*(r-r0).
There is no separately added absolute residual or legacy integral output. The
estimator and error feedback still perform overlapping disturbance rejection;
this is coordinated PID + disturbance-observer augmentation, not a claim that
all dynamic interaction between adaptation and integral feedback disappears.

The same gains, estimator, learned representation, notch, command low-pass and
allocator are reused. First engagement is exactly baseline. With a constant
residual estimate, the complete baseline continuation is exactly reproduced.
``adaptive_tracking`` is excluded because its head is itself an error-driven
integrator and adding it would duplicate that error update without a new design.
No production vehicle code imports this research module.
"""
from __future__ import annotations

import numpy as np

from tvc_control.control.allocation import allocate
from tvc_control.control.mathx import attitude_error, euler_to_quat, clamp

from .compensation import CompensationController
from .controllers import KINDS as V1_KINDS

KINDS = tuple(kind for kind in V1_KINDS if kind != 'adaptive_tracking')


class SharedBiasController(CompensationController):
    """Single bias owner with combined-increment directional anti-windup.

    Internally store b/Ki in the baseline integral coordinates. This preserves
    the baseline operation order and floating-point trajectory when residual
    changes are zero. The private legacy PID integral is frozen after the first
    sample and is never added to the shared bias.
    """

    def __init__(self, attitude, kind, model_path=None, observer_settings=None):
        if kind not in KINDS:
            raise ValueError('Shared bias supports residual estimators only; adaptive_tracking is excluded')
        super().__init__(attitude, kind, model_path, observer_settings)
        self._ki = np.asarray([self.inner.pid_pitch_rate.ki, self.inner.pid_yaw_rate.ki])
        if np.any(self._ki <= 0.) or not np.isfinite(self._ki).all():
            raise ValueError('The frozen baseline requires positive lateral I gains')
        self._shared_integral = np.zeros(2)
        self._previous_residual = np.zeros(2)
        self._shared_ready = False

    def update(self, q, omega, pitch_des, yaw_des, T_des, dt, roll_des=0.,
               roll_hold=True, hold_integrators=False, tilt_offset=(0., 0.)):
        if self.kind == 'baseline':
            return super().update(q, omega, pitch_des, yaw_des, T_des, dt,
                                 roll_des, roll_hold, hold_integrators, tilt_offset)
        if not self._shared_ready:
            result = super().update(q, omega, pitch_des, yaw_des, T_des, dt,
                                    roll_des, roll_hold, hold_integrators, tilt_offset)
            self._shared_integral = np.asarray([self.inner.pid_pitch_rate.integral,
                                                self.inner.pid_yaw_rate.integral])
            self._previous_residual = self._diagnostics['estimated_residual_feedback_acceleration'].copy()
            self._shared_ready = True
            self._diagnostics.update(shared_bias=True, shared_integral_coordinate=self._shared_integral.copy(),
                feedback_bias_increment=np.zeros(2), residual_bias_increment=np.zeros(2),
                requested_bias_increment=np.zeros(2), applied_bias_increment=np.zeros(2))
            return result

        self.thrust = float(T_des)
        self.reference = (float(pitch_des), float(yaw_des))
        self._tracking_roll = float(roll_des)
        self._tracking_offset = tuple(tilt_offset)
        diagnostic = self.observe(q, omega, dt, allow_adaptation=not hold_integrators)
        residual = self._feedback_map @ diagnostic['applied_residual']
        residual_change = residual - self._previous_residual
        inner = self.inner
        error = attitude_error(q, euler_to_quat(pitch_des, yaw_des, roll_des))
        error = (error[0] + tilt_offset[0], error[1] + tilt_offset[1], error[2])
        inner.last_error = error
        rates = (inner.pid_pitch_angle.update(error[0], dt),
                 inner.pid_yaw_angle.update(error[1], dt),
                 inner.pid_roll_angle.update(error[2], dt) if roll_hold else 0.)
        inner.last_rate_des = rates
        rate_error = np.asarray(rates[:2]) - np.asarray(omega[:2])
        feedback_increment = self._ki * rate_error * dt
        requested_increment = feedback_increment - residual_change
        allocation_residual = np.asarray(inner.allocation_residual_rad_s2)
        outward = ((np.abs(allocation_residual) > 1e-9)
                   & (requested_increment * allocation_residual > 0.))
        inhibited = outward | bool(hold_integrators)
        previous_bias = self._total_bias.copy()
        alpha, projected = [], []
        for axis, pid in enumerate((inner.pid_pitch_rate, inner.pid_yaw_rate)):
            proposed = (self._shared_integral[axis] + rate_error[axis]*dt
                        - residual_change[axis]/pid.ki)
            bounded = clamp(proposed, -pid.i_limit, pid.i_limit)
            projected.append(not inhibited[axis] and bounded != proposed)
            if not inhibited[axis]:
                self._shared_integral[axis] = bounded
            self._total_bias[axis] = pid.ki * self._shared_integral[axis]
            derivative = (rate_error[axis] - pid.prev_err)/dt if dt > 0 else 0.
            pid.prev_err = rate_error[axis]
            # Same arithmetic order as PID.update. Its old integral remains
            # a frozen record of transfer, not an independently summed term.
            alpha.append(pid.kp*rate_error[axis] + self._total_bias[axis] + pid.kd*derivative)
        inner.last_integral_inhibited = (True, True)
        filtered_x = inner.lowpass_x.update(inner.notch_x.update(alpha[0], dt), dt)
        filtered_y = inner.lowpass_y.update(inner.notch_y.update(alpha[1], dt), dt)
        alpha_z = inner.pid_roll_rate.update(rates[2] - omega[2], dt,
                    freeze=inner.last_alloc.roll_saturated or hold_integrators)
        filtered_z = inner.lowpass_z.update(alpha_z, dt)
        moment = (inner.p.Ix*filtered_x, inner.p.Iy*filtered_y, inner.p.Iz*filtered_z)
        nominal = inner.p.lateral_moment_response.solve(moment[:2])
        inner.last_requested_moment = (*nominal, moment[2])
        inner.last_alloc = allocate(moment, T_des, inner.p)
        # Always advance the estimate origin, including saturation/hold. A
        # rejected increment cannot accumulate as a later release-time jump.
        self._previous_residual = residual.copy()
        self._diagnostics.update(compensation_active=True, first_active_sample=False,
            shared_bias=True, shared_integral_coordinate=self._shared_integral.copy(),
            old_integral_acceleration=self._old_integral(),
            captured_integral_acceleration=self._captured_integral.copy(),
            initial_residual_feedback_acceleration=self._initial_residual.copy(),
            estimated_residual_feedback_acceleration=residual.copy(),
            total_bias_acceleration=self._total_bias.copy(),
            feedback_bias_increment=feedback_increment.copy(),
            residual_bias_increment=-residual_change.copy(),
            requested_bias_increment=requested_increment.copy(),
            applied_bias_increment=self._total_bias - previous_bias,
            bias_inhibited=inhibited.copy(), bias_projected=np.asarray(projected),
            prefilter_acceleration=np.asarray(alpha), requested_moment=np.asarray(moment))
        self.set_previous_allocation(inner.last_alloc)
        return inner.last_alloc.delta_cmd

    def reset(self):
        super().reset()
        self._shared_integral[:] = 0.
        self._previous_residual[:] = 0.
        self._shared_ready = False


def make_controller(attitude, kind='baseline', model_path=None, observer_settings=None):
    """Create the explicitly post-hoc research variant without changing v1/v2."""
    return SharedBiasController(attitude, kind, model_path, observer_settings)
