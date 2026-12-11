"""Opt-in lateral-control candidate, not the flight default.

The baseline controller remains in attitude.py. This candidate limits the lateral
integral's acceleration contribution and allows it to unwind during allocation
saturation. It optionally adds a notch before the existing command low-pass.
Neither the bounds nor the optional notch constitute a validated flight setting.

On the vehicle it runs only when the gain profile sets attitude.i_accel_limit
(settings/gains.yaml, e.g. `fast_plus`; control/controller.py). The notch is
reachable from the offline comparisons alone.
"""

import math
from dataclasses import replace

from .attitude import AttitudeController
from .mathx import attitude_error, euler_to_quat
from .lateral_response import LateralMomentResponse


_CONFIGURED_RESPONSE = object()


class Notch:
    """Second-order notch with an uneven-step trapezoidal state-variable form.

    ``depth`` is the gain at ``frequency_hz``: zero removes the centre frequency,
    one is bypass. ``q`` sets the denominator bandwidth. Frequency zero bypasses
    the filter. Both states are reset with the rest of the attitude controller.
    """

    def __init__(self, frequency_hz=0.0, q=2.0, depth=0.0):
        self.frequency_hz = float(frequency_hz)
        self.q = float(q)
        self.depth = float(depth)
        if not (math.isfinite(self.frequency_hz) and self.frequency_hz >= 0.0
                and math.isfinite(self.q) and self.q > 0.0
                and math.isfinite(self.depth) and 0.0 <= self.depth <= 1.0):
            raise ValueError("notch needs finite frequency >= 0, q > 0 and depth in [0, 1]")
        self.reset()

    def reset(self):
        self._s1 = self._s2 = 0.0

    def update(self, value, dt):
        if self.frequency_hz <= 0.0 or self.depth == 1.0 or dt <= 0.0:
            return value
        g = math.tan(min(math.pi * self.frequency_hz * dt, 1.5))
        k = 1.0 / self.q
        v1 = (self._s1 + g * (value - self._s2)) / (1.0 + g * (g + k))
        v2 = self._s2 + g * v1
        self._s1, self._s2 = 2.0 * v1 - self._s1, 2.0 * v2 - self._s2
        return value + (self.depth - 1.0) * k * v1


class ExperimentalAttitudeController(AttitudeController):
    """Baseline cascade with bounded, direction-aware lateral integral action.

    ``integral_limit_rad_s2`` is a required scalar or pair (body x, body y),
    bounding the *output contribution* ki*integral in rad/s². The baseline's
    ``gains.i_limit`` instead bounds its raw error integral. No gains, CG belief,
    attitude target or integration-enable condition are selected here: callers
    supply those exactly as they do for the baseline.

    Anti-windup uses the previous allocated, filtered moment's signed residual
    in BODY axes. The actual ring angles are not measured: this residual only
    describes the allocator's geometric limits, not actuator lag or motion.
    Filter lag alone must not inhibit learning. On true allocation saturation,
    an integral increment farther into unmet demand is blocked; an increment
    in the opposite direction is allowed. Pair scaling can affect both axes.

    Optional command path: PID -> notch -> existing low-pass -> allocation.
    The axial (body z) controller retains the baseline behavior.

    ``moment_response`` optionally describes a fixed 2x2 belief mapping nominal
    allocator lateral moment to actual BODY lateral moment. It overrides this
    controller's private params for compatibility with offline comparisons;
    allocation alone inverts the map. If omitted, the configured params map is
    used. This is a supplied hypothesis, not an online identification or access
    to the simulated plant's true map.
    """

    def __init__(self, params, gains, *, integral_limit_rad_s2,
                 notch_hz=0.0, notch_q=2.0, notch_depth=0.0,
                 moment_response=_CONFIGURED_RESPONSE):
        if moment_response is not _CONFIGURED_RESPONSE:
            response = (moment_response if isinstance(moment_response, LateralMomentResponse)
                        else LateralMomentResponse(moment_response))
            params = replace(params, lateral_moment_response=response)
        super().__init__(params, gains)
        if isinstance(integral_limit_rad_s2, (int, float)):
            limits = (float(integral_limit_rad_s2),) * 2
        else:
            limits = tuple(float(value) for value in integral_limit_rad_s2)
        if len(limits) != 2 or any(not math.isfinite(value) or value < 0.0 for value in limits):
            raise ValueError("integral_limit_rad_s2 must be a finite nonnegative scalar or pair")
        self.integral_limit_rad_s2 = limits
        for pid, limit in zip((self.pid_pitch_rate, self.pid_yaw_rate), limits):
            pid.i_limit = limit / abs(pid.ki) if pid.ki else 0.0
        self.notch_x = Notch(notch_hz, notch_q, notch_depth)
        self.notch_y = Notch(notch_hz, notch_q, notch_depth)
        self.moment_response = self.p.lateral_moment_response.matrix
        self.last_requested_moment = (0.0, 0.0, 0.0)
        self.last_integral_inhibited = (False, False)

    @property
    def lateral_integral_rad_s2(self):
        return tuple(pid.ki * pid.integral
                     for pid in (self.pid_pitch_rate, self.pid_yaw_rate))

    @property
    def allocation_residual_rad_s2(self):
        """Previous filtered request minus allocated moment, in feedback axes.

        The allocator already subtracts BODY CG feedforward and applies its
        response map to the exact bounded-angle moment. No second map belongs
        here, and filter lag alone is not an allocation saturation.
        """
        alloc = self.last_alloc
        if not alloc.gimbal_saturated:
            return (0.0, 0.0)
        residual = alloc.moment_residual
        return (residual[0] / self.p.Ix, residual[1] / self.p.Iy)

    def reset(self):
        super().reset()
        self.notch_x.reset()
        self.notch_y.reset()
        self.last_requested_moment = (0.0, 0.0, 0.0)
        self.last_integral_inhibited = (False, False)

    def desired_moment(self, q, omega, pitch_des, yaw_des, roll_des, dt,
                       roll_hold=True, hold_integrators=False, tilt_offset=(0.0, 0.0), *,
                       lateral_correction=(0.0, 0.0), freeze_lateral=False):
        # Read the prior allocation residual before replacing its matching request.
        residual = self.allocation_residual_rad_s2
        error = attitude_error(q, euler_to_quat(pitch_des, yaw_des, roll_des))
        error = (error[0] + tilt_offset[0], error[1] + tilt_offset[1], error[2])
        self.last_error = error
        rates = (self.pid_pitch_angle.update(error[0], dt),
                 self.pid_yaw_angle.update(error[1], dt),
                 self.pid_roll_angle.update(error[2], dt) if roll_hold else 0.0)
        self.last_rate_des = rates
        alpha, inhibited = [], []
        for axis, pid in enumerate((self.pid_pitch_rate, self.pid_yaw_rate)):
            rate_error = rates[axis] - omega[axis]
            # Ignore residual roundoff; compare directions in acceleration units.
            outward = abs(residual[axis]) > 1e-9 and pid.ki * rate_error * residual[axis] > 0.0
            freeze = hold_integrators or freeze_lateral or outward
            inhibited.append(freeze)
            acceleration = pid.update(rate_error, dt, freeze=freeze)
            # PI and ESO share the existing lateral bias budget.
            correction = lateral_correction[axis]
            if correction:
                bias = pid.ki * pid.integral
                limit = self.integral_limit_rad_s2[axis]
                correction = min(limit - bias, max(-limit - bias, correction))
            alpha.append(acceleration + correction)
        self.last_integral_inhibited = tuple(inhibited)
        alpha_x = self.lowpass_x.update(self.notch_x.update(alpha[0], dt), dt)
        alpha_y = self.lowpass_y.update(self.notch_y.update(alpha[1], dt), dt)
        alpha_z = self.pid_roll_rate.update(rates[2] - omega[2], dt,
                                           freeze=self.last_alloc.roll_saturated or hold_integrators)
        alpha_z = self.lowpass_z.update(alpha_z, dt)
        mx, my = self.p.Ix * alpha_x, self.p.Iy * alpha_y
        # Preserve the offline diagnostic's nominal feedback coordinates. The
        # public return value is BODY moment, matching AttitudeController's API.
        nominal = self.p.lateral_moment_response.solve((mx, my))
        self.last_requested_moment = (*nominal, self.p.Iz * alpha_z)
        return (mx, my, self.p.Iz * alpha_z)
