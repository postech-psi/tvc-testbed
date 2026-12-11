"""Vertical and thrust-axis LQR for the full-state LQR choice.

The gimbal LQR in hover_lqr.py controls the two lateral axes through the rings.
Here the remaining two axes get the same treatment through the motors: height
and climb rate through total thrust, and the rate about the thrust axis through
the motors' differential torque. Each design includes the motor's first-order
lag and the transport delay as states, so the gain sees what the vehicle can
deliver. Horizontal position stays in PositionHold, which supplies the tilt
target, so GPS HOLD, its tests and its operator logic are unchanged.
"""

from collections import deque
import math

import numpy as np

from .mathx import clamp, isclose, quat_to_rotmat, thrust_axis


def design_axis_lqr(dt, delay_s, lag_s, inertia, weights, effort_weight, *, position):
    """Discrete LQR for one axis driven through a lagged, delayed actuator.

    States: [position error (optional), rate, actuator output, integral, past commands].
    ``inertia`` maps actuator output to rate change (mass or moment of inertia).
    ``weights`` are (position, rate, integral) state weights; position is ignored when
    ``position`` is False. Returns the gain row and the number of queued commands."""
    from scipy.linalg import expm, solve_discrete_are

    whole = int(math.floor(delay_s / dt + 1e-10))
    fraction = max(0.0, delay_s - whole * dt)
    fractional = fraction > 1e-10
    if whole < 1:
        raise ValueError('Axis LQR requires at least one sample of delay')
    queue = whole + int(fractional)

    # Continuous states [p?, rate, actuator, integral]; the input drives the actuator.
    if position:
        names = 4
        Ac = np.zeros((4, 4))
        Ac[0, 1] = 1.0                 # p' = rate
        Ac[1, 2] = 1.0 / inertia       # rate' = actuator / inertia
        Ac[2, 2] = -1.0 / lag_s        # actuator' = (u - actuator) / lag
        Ac[3, 0] = 1.0                 # integral of position error
        Bc = np.array([0.0, 0.0, 1.0 / lag_s, 0.0])
        q = (weights[0], weights[1], 0.0, weights[2])
    else:
        names = 3
        Ac = np.zeros((3, 3))
        Ac[0, 1] = 1.0 / inertia
        Ac[1, 1] = -1.0 / lag_s
        Ac[2, 0] = 1.0                 # integral of rate error
        Bc = np.array([0.0, 1.0 / lag_s, 0.0])
        q = (weights[1], 0.0, weights[2])
    block = np.zeros((names + 1, names + 1))
    block[:names, :names] = Ac
    block[:names, names] = Bc

    # Queue holds the past commands, oldest first; the new command enters at the end.
    size = names + queue
    A = np.zeros((size, size))
    B = np.zeros((size, 1))
    discrete = expm(block * dt)
    A[:names, :names] = discrete[:names, :names]
    if fractional:
        recent = expm(block * (dt - fraction))
        A[:names, names] = recent[:names, :names] @ expm(block * fraction)[:names, names]
        A[:names, names + 1] = recent[:names, names]
    else:
        A[:names, names] = discrete[:names, names]
    A[names:-1, names + 1:] = np.eye(queue - 1)
    B[-1, 0] = 1.0

    Q = np.diag(np.r_[q, np.zeros(queue)])
    R = np.array([[effort_weight]])
    # Without an integral weight the integral state is unweighted and marginal: design
    # without it and give it zero gain, keeping the runtime state layout.
    keep = np.ones(size, dtype=bool)
    if weights[2] == 0.0:
        keep[names - 1] = False
    Ak, Bk, Qk = A[np.ix_(keep, keep)], B[keep], Q[np.ix_(keep, keep)]
    P = solve_discrete_are(Ak, Bk, Qk, R)
    reduced = np.linalg.solve(R + Bk.T @ P @ Bk, Bk.T @ P @ Ak)
    radius = max(abs(np.linalg.eigvals(Ak - Bk @ reduced)))
    if not radius < 1.0:
        raise ValueError('Axis LQR design is not stable at the configured sample period')
    gain = np.zeros(size)
    gain[keep] = reduced[0]
    return gain, queue


class LqrAltitudeController:
    """Height and climb rate to total thrust through a lagged, delayed motor model.

    Same interface as AltitudeController. The height error is limited so that the
    gain's implied climb rate respects ``vz_limits``; an explicit ``vz_target``
    (LAND) regulates climb rate with the height error held at zero. ``accel_bias``
    is an estimated vertical disturbance [m/s^2] to cancel as feedforward."""

    def __init__(self, params, gains, settings, thrust_estimate, cos_min=0.7,
                 tilt_compensation=True):
        self.p = params
        self.gains = gains
        self.cos_min = cos_min
        self.tilt_compensation = tilt_compensation
        self.thrust_estimate = thrust_estimate
        height_scale = settings.lqr_height_scale_m
        thrust_scale = settings.lqr_thrust_scale_n
        self.gain, self.queue = design_axis_lqr(
            settings.lqr_period_s, settings.transport_delay_s, settings.motor_tau_s, params.m,
            (1.0 / height_scale**2, settings.lqr_vz_weight, settings.lqr_height_integral_weight),
            settings.lqr_thrust_effort_weight / thrust_scale**2, position=True)
        if self.gain[0] <= 0.0 or self.gain[1] <= 0.0:
            raise ValueError('Vertical LQR gain has the wrong sign')
        self.velocity_per_height = self.gain[0] / self.gain[1]
        self.use_integral = settings.lqr_height_integral_weight > 0.0
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.past = deque([0.0] * self.queue, maxlen=self.queue)
        self.thrust_saturated = False
        self.vz_des = 0.0

    def update(self, z, vz, q, delta, z_des, dt, vz_limits=None, thrust_max=None, thrust_min=None,
               vz_target=None, accel_bias=0.0):
        p = self.p
        lo, hi = vz_limits or (-self.gains.vz_max, self.gains.vz_max)
        if self.tilt_compensation:
            r2 = quat_to_rotmat(q)[2]
            n = thrust_axis(delta)
            proj = max(r2[0] * n[0] + r2[1] * n[1] + r2[2] * n[2], self.cos_min)
        else:
            proj = 1.0
        weight = p.m * p.g
        force = self.thrust_estimate() * proj - weight
        if vz_target is None:
            ratio = self.velocity_per_height
            height_error = clamp(z - z_des, -hi / ratio, -lo / ratio)
            self.vz_des = clamp(-ratio * height_error, lo, hi)
            rate_error = vz
            if self.use_integral and not self.thrust_saturated:
                self.integral += height_error * dt
        else:
            self.vz_des = clamp(vz_target, lo, hi)
            height_error = 0.0
            rate_error = vz - self.vz_des
        state = np.r_[height_error, rate_error, force, self.integral, list(self.past)]
        command = -float(self.gain @ state) - p.m * accel_bias
        T_cmd = (weight + command) / proj
        T_top = p.T_max if thrust_max is None else min(thrust_max, p.T_max)
        T_bottom = p.T_min if thrust_min is None else max(thrust_min, p.T_min)
        T_top = max(T_top, p.T_min)
        T_clipped = clamp(T_cmd, min(T_bottom, T_top), T_top)
        self.thrust_saturated = not isclose(T_clipped, T_cmd)
        self.past.append(T_clipped * proj - weight + p.m * accel_bias)
        return T_clipped


class AxialLqr:
    """Rate about the thrust axis to motor torque through the motors' lag and delay.

    The existing 5 Hz output low-pass (it keeps the 30 Hz frame vibration off the
    motors) is lumped into the actuator lag of the design."""

    def __init__(self, params, settings, lowpass_hz):
        lag = settings.motor_tau_s + 1.0 / (2.0 * math.pi * lowpass_hz)
        rate_scale = math.radians(settings.lqr_axial_rate_scale_dps)
        torque_scale = settings.lqr_axial_torque_scale_nm
        self.gain, self.queue = design_axis_lqr(
            settings.lqr_period_s, settings.transport_delay_s, lag, params.Iz,
            (0.0, 1.0 / rate_scale**2, settings.lqr_axial_integral_weight / rate_scale**2),
            settings.lqr_axial_effort_weight / torque_scale**2, position=False)
        self.use_integral = settings.lqr_axial_integral_weight > 0.0
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.past = deque([0.0] * self.queue, maxlen=self.queue)

    def update(self, rate_error, torque, dt, freeze=False, bias=0.0):
        """Rate error [rad/s] and current torque estimate [N m] -> torque command [N m]."""
        if self.use_integral and not freeze:
            self.integral += rate_error * dt
        state = np.r_[rate_error, torque, self.integral, list(self.past)]
        return -float(self.gain @ state) - bias

    def record(self, torque_command):
        self.past.append(float(torque_command))
