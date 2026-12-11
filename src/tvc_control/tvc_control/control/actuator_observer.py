"""Causal ring and thrust estimates from issued commands and measured body rates."""

from collections import deque
import math

import numpy as np

from .lowpass import LowPass
from .mathx import thrust_axis
from ..physics.actuators import ActuatorChain


class ActuatorObserver:
    def __init__(self, params, settings, motor_limit, motors_enabled):
        self.p = params
        self.step = settings.actuator_step_s
        self.delay = settings.transport_delay_s
        self.history_s = self.delay + params.gimbal_deadtime_s + settings.lqr_period_s
        self.motor_limit = motor_limit if motors_enabled else 0.0
        self.chain = ActuatorChain(params, motor_tau_s=settings.motor_tau_s)
        self.inertia = np.array(((params.Ix, params.Ixy, params.Ixz),
                                (params.Ixy, params.Iy, params.Iyz),
                                (params.Ixz, params.Iyz, params.Iz)))
        self.inverse_inertia = np.linalg.inv(self.inertia)
        self.filters = [LowPass(settings.indi_filter_hz) for _ in range(6)]
        self.reset()

    def reset(self):
        self.chain.reset()
        self.chain.motor.T = 0.0
        self.time = self.clock = 0.0
        self.previous_rate = None
        self.history = deque()
        self.pending = deque()
        self.active = ((0.0, 0.0), 0.0, 0.0)
        self.filtered = np.zeros(6)
        self.nominal_angular = np.zeros(3)
        self.nominal_force_body = np.zeros(3)
        for filt in self.filters:
            filt.reset()

    def record(self, alloc):
        """Record the chosen rings and the propulsion the bridge can actually send."""
        surface = self.p.surface
        thrust, torque = 0.0, 0.0
        if self.motor_limit and surface is not None:
            a, b = np.clip((alloc.u_a, alloc.u_b), 0.0, self.motor_limit)
            if max(a, b) > 0.0:
                span = surface.pwm_max - surface.pwm_min
                a, b = ((surface.pwm_min + span * u - surface.offset) / surface.scale
                        for u in (a, b))
                thrust, torque = surface.forward_norm(a, b)
        elif self.motor_limit:
            thrust, torque = alloc.T_cmd * self.motor_limit, alloc.tau_p * self.motor_limit
        self.history.append((self.time, alloc.delta_cmd))
        self.pending.append((self.time + self.delay, (alloc.delta_cmd, max(0.0, thrust), torque)))
        while len(self.history) > 1 and self.history[1][0] <= self.time - self.history_s:
            self.history.popleft()

    def past_rings(self, age):
        for stamp, rings in reversed(self.history):
            if stamp <= self.time - age + 1e-10:
                return rings
        return (0.0, 0.0)

    def advance(self, omega, dt):
        """Advance previous commands to the current sample, before computing the next command."""
        end = self.time + dt
        totals = np.zeros(7)  # rings, thrust, torque, nominal body moment
        force = np.zeros(3)   # nominal body thrust vector
        count = 0
        while self.clock + self.step <= end + 1e-10:
            while self.pending and self.pending[0][0] <= self.clock + 1e-10:
                _, self.active = self.pending.popleft()
            rings, thrust, torque = self.chain.update(*self.active, self.step)
            nx, ny, nz = thrust_axis(rings)
            mx, my = self.p.lateral_moment_response.apply((
                self.p.L * thrust * ny + torque * nx, -self.p.L * thrust * nx + torque * ny))
            j1, j2 = self.p.delta_reaction_inertia
            fx, fy, fz = thrust * nx, thrust * ny, thrust * nz
            mx -= self.p.cg_trim_y * fz + j2 * self.chain.gimbal.accel[1]
            my += self.p.cg_trim_x * fz - j1 * self.chain.gimbal.accel[0]
            mz = torque * nz + self.p.cg_trim_y * fx - self.p.cg_trim_x * fy
            totals += (*rings, thrust, torque, mx, my, mz)
            force += (fx, fy, fz)
            count += 1
            self.clock += self.step
        self.time = end
        current_rate = np.asarray(omega)
        previous = current_rate if self.previous_rate is None else self.previous_rate
        measured = (current_rate - previous) / dt
        self.previous_rate = current_rate
        if count:
            totals /= count
            self.nominal_force_body = force / count
        else:
            totals[:4] = (*self.chain.gimbal.delta, self.chain.motor.T, self.chain.motor.tau_p)
        midpoint = 0.5 * (previous + current_rate)
        self.filtered = np.array([filt.update(value, dt) for filt, value in
                                  zip(self.filters, (*measured[:2], *totals[:4]))])
        self.nominal_angular = self.inverse_inertia @ (totals[4:] - np.cross(midpoint, self.inertia @ midpoint))
        return self.nominal_angular[:2]

    def ring_effectiveness(self, rings, thrust, torque):
        """Derivative of nominal body angular acceleration with respect to ring angle."""
        inner, outer = rings
        si, ci, so, co = math.sin(inner), math.cos(inner), math.sin(outer), math.cos(outer)
        dn = np.array(((ci, 0.0), (so * si, -co * ci), (-co * si, -so * ci)))
        lateral = np.array(((torque, thrust * self.p.L, 0.0), (-thrust * self.p.L, torque, 0.0))) @ dn
        dx, dy = -self.p.cg_trim_x, -self.p.cg_trim_y
        moment = np.vstack((np.asarray(self.p.lateral_moment_response.matrix) @ lateral,
                            np.zeros(2)))
        moment += np.array(((0.0, 0.0, thrust * dy), (0.0, 0.0, -thrust * dx),
                           (-thrust * dy, thrust * dx, torque))) @ dn
        return (self.inverse_inertia @ moment)[:2]


class RateESO:
    """Discrete observer with a bounded constant-acceleration disturbance per channel.

    Each channel tracks a measured rate (body rate or inertial velocity) from its
    nominal acceleration. ``bandwidth_hz`` and ``limit`` are scalars or one value
    per channel."""

    def __init__(self, bandwidth_hz, limit, channels=2):
        self.channels = int(channels)
        self.bandwidth_hz = np.broadcast_to(np.asarray(bandwidth_hz, float), (self.channels,)).copy()
        self.limit = np.broadcast_to(np.asarray(limit, float), (self.channels,)).copy()
        self.reset()

    def reset(self):
        self.rate = None
        self.disturbance = np.zeros(self.channels)

    def update(self, measured_rate, nominal_acceleration, dt, valid=None):
        """``valid`` (one flag per channel) freezes the disturbance of unusable channels."""
        rate = np.asarray(measured_rate[:self.channels], float)
        if self.rate is None:
            self.rate = rate.copy()
            return
        stale = ~np.isfinite(self.rate)
        self.rate = np.where(stale, rate, self.rate)
        z = np.exp(-2.0 * math.pi * self.bandwidth_hz * dt)
        predicted = self.rate + dt * (np.asarray(nominal_acceleration)[:self.channels] + self.disturbance)
        innovation = rate - predicted
        estimate = predicted + (1.0 - z * z) * innovation
        disturbance = np.clip(self.disturbance + (1.0 - z)**2 / dt * innovation,
                              -self.limit, self.limit)
        if valid is not None:
            keep = ~np.asarray(valid, dtype=bool)
            estimate[keep] = rate[keep]
            disturbance[keep] = self.disturbance[keep]
        self.rate, self.disturbance = estimate, disturbance
