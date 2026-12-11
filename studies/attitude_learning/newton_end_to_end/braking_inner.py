"""Research braking target and batched copy of the archived attitude/altitude loops."""

from functools import lru_cache
import math

import numpy as np
import torch

from .batch import rotate_inverse, training_templates
from .task import DT, MOTOR_MAX
from tvc_control.control.allocation import motor_setpoint, roll_limits


TILT_CAP = math.radians(18.)
TARGET_SLEW = math.radians(55.)
TARGET_RESIDUAL = 2.4


def lean_target(error, velocity, action, previous):
    """World-horizontal braking reference, plus a learned acceleration correction."""
    accel = -.54 * error - 1.55 * velocity + TARGET_RESIDUAL * action.clamp(-1., 1.)
    ax, ay = accel.unbind(-1)
    roll = -torch.atan2(ay, torch.hypot(ax, torch.full_like(ax, 9.81)))
    pitch = torch.atan2(ax, torch.full_like(ax, 9.81))
    target = torch.stack((roll, pitch), -1)
    target = target * (TILT_CAP / target.norm(dim=-1, keepdim=True).clamp_min(TILT_CAP))
    change = target - previous
    step = TARGET_SLEW * DT
    return previous + change * (step / change.norm(dim=-1, keepdim=True).clamp_min(step))


@lru_cache(maxsize=1)
def motor_grid():
    params = training_templates()[0]['p']
    cutoff = min(params.T_max, 1.25 * params.m * params.g)
    t = np.linspace(params.T_min, cutoff, 121)
    q = np.linspace(-params.tau_p_max, params.tau_p_max, 65)
    lo, hi = np.asarray([roll_limits(v, params) for v in t]).T
    motors = np.asarray([[motor_setpoint(v, np.clip(w, a, b), params)[:2] for w in q]
                         for v, a, b in zip(t, lo, hi, strict=True)])
    return motors, lo, hi


def inner_memory(case):
    inner = case['inner']
    altitude = case['flight'].controller.altitude
    return dict(i=[p.integral for p in (inner.pid_pitch_rate, inner.pid_yaw_rate, inner.pid_roll_rate)],
                fp1=[f._s1 for f in (inner.lowpass_x, inner.lowpass_y, inner.lowpass_z)],
                fp2=[f._s2 for f in (inner.lowpass_x, inner.lowpass_y, inner.lowpass_z)],
                vertical=altitude.pid_vz.integral, thrust=case['previous'][2], lean=case['flight']._lean)


class BatchedInner:
    """Port of the fast_plus inner feedback in the airborne altitude-hold regime.

    Final evaluation calls the archived scalar controller. The batched model uses
    a regular motor-inverse table and the same constrained ring solve.
    """

    def __init__(self, env):
        case = training_templates()[0]
        self.params = p = case['p']
        inner = case['inner']
        self.gains = g = inner.gains
        if p.lateral_moment_response.matrix != ((1., 0.), (0., 1.)) or any((p.cg_trim_x, p.cg_trim_y)):
            raise ValueError('Batched port expects the archived identity response and zero trim')
        self.maps = env.maps
        self.weight = p.m * p.g
        self.cap = min(p.T_max, 1.25*self.weight)
        self.profile = case['flight'].sequence.p
        self.thrust_step = self.profile.thrust_slew_n_per_s * DT
        self.ki = env.tensor([g.ki_rate, g.ki_rate, g.ki_rate_roll])
        self.kp = env.tensor([g.kp_rate, g.kp_rate, g.kp_rate_roll])
        self.integral_cap = env.tensor([inner.pid_pitch_rate.i_limit, inner.pid_yaw_rate.i_limit, g.i_limit_roll])
        self.inertia = env.tensor([p.Ix, p.Iy, p.Iz])
        self.lowpass_g = env.tensor([math.tan(math.pi*f.cutoff_hz*DT) for f in
                                    (inner.lowpass_x, inner.lowpass_y, inner.lowpass_z)])
        self.damping = env.tensor([f.k for f in (inner.lowpass_x, inner.lowpass_y, inner.lowpass_z)])
        self.motor_grid, self.q_min, self.q_max = [env.tensor(x) for x in motor_grid()]
        self.motor_knots, self.torque_knots = self.motor_grid.shape[:2]
        memories = [inner_memory(template) for template in training_templates()]
        self.memory = {key: env.tensor([m[key] for m in memories]) for key in memories[0]}
        n = env.num_envs
        self.integral, self.fp1, self.fp2 = (env.zeros(n, 3) for _ in range(3))
        self.previous_residual = env.zeros(n, 2)
        self.lean = env.zeros(n, 2)
        self.vertical = env.zeros(n)
        self.thrust = env.zeros(n)
        self.thrust_sat = torch.zeros(n, dtype=torch.bool, device=env.device)
        self.roll_sat = torch.zeros_like(self.thrust_sat)

    def reset(self, ids, key):
        self.integral[ids], self.fp1[ids], self.fp2[ids] = [self.memory[k][key] for k in ('i', 'fp1', 'fp2')]
        self.lean[ids] = self.memory['lean'][key]
        self.vertical[ids], self.thrust[ids] = [self.memory[k][key] for k in ('vertical', 'thrust')]
        self.previous_residual[ids] = 0.
        self.thrust_sat[ids] = False
        self.roll_sat[ids] = False

    def command(self, state, target, action, previous_rings):
        p, g = self.params, self.gains
        error = state[:, :3] - target
        self.lean = lean_target(error[:, :2], state[:, 3:5], action, self.lean)
        q = state[:, [7, 8, 9, 6]]
        desired_pitch, desired_yaw = self.lean.unbind(-1)
        desired_axis = torch.stack((desired_yaw.sin()*desired_pitch.cos(), -desired_pitch.sin(),
                                    desired_yaw.cos()*desired_pitch.cos()), -1)
        direction = rotate_inverse(q, desired_axis)
        horizontal = direction[:, :2].norm(dim=-1)
        ratio = torch.atan2(horizontal, direction[:, 2]) / horizontal.clamp_min(1e-7)
        wanted = torch.stack((-direction[:, 1]*ratio, direction[:, 0]*ratio, torch.zeros_like(ratio)), -1)
        rate_error = wanted * g.kp_angle - state[:, 10:13]
        outward = self.previous_residual * rate_error[:, :2] * self.ki[:2] > 0.
        freeze = torch.cat((outward, self.roll_sat[:, None]), dim=-1)
        integrated = (self.integral + rate_error*DT).clamp(-self.integral_cap, self.integral_cap)
        self.integral = torch.where(freeze, self.integral, integrated)
        alpha = self.kp*rate_error + self.ki*self.integral
        f = self.lowpass_g
        v1 = (self.fp1 + f*(alpha-self.fp2)) / (1.+f*(f+self.damping))
        v2 = self.fp2 + f*v1
        self.fp1, self.fp2 = 2.*v1-self.fp1, 2.*v2-self.fp2
        moment = v2 * self.inertia

        d1, d2 = previous_rings.unbind(-1)
        thrust_axis = torch.stack((d1.sin(), -d2.sin()*d1.cos(), d2.cos()*d1.cos()), -1)
        world_up = torch.zeros_like(thrust_axis)
        world_up[:, 2] = 1.
        projection = (rotate_inverse(q, world_up) * thrust_axis).sum(-1).clamp_min(.7)
        vref = (-g.kp_alt * error[:, 2]).clamp(-self.profile.descend_mps, self.profile.climb_mps)
        err_v = vref - state[:, 5]
        integral = (self.vertical + err_v*DT).clamp(-g.i_limit_vz, g.i_limit_vz)
        self.vertical = torch.where(self.thrust_sat, self.vertical, integral)
        request = p.m * (p.g + g.kp_vz*err_v + g.ki_vz*self.vertical) / projection
        lo = (self.thrust-self.thrust_step).clamp(p.T_min, self.cap)
        hi = (self.thrust+self.thrust_step).clamp(p.T_min, self.cap)
        total = request.clamp(lo, hi)
        self.thrust_sat = (request-total).abs() > (1e-8+1e-5*request.abs())
        self.thrust = total
        ti = (total-p.T_min) * (self.motor_knots-1) / (self.cap-p.T_min)
        ti0 = ti.long().clamp(0, self.motor_knots-2)
        frac_t = ti-ti0
        q_lo = torch.lerp(self.q_min[ti0], self.q_min[ti0+1], frac_t)
        q_hi = torch.lerp(self.q_max[ti0], self.q_max[ti0+1], frac_t)
        mx, my, mz = moment.unbind(-1)
        self.roll_sat = (mz < q_lo) | (mz > q_hi)
        torque = mz.clamp(q_lo, q_hi)
        tl = total * p.L
        inner, outer = self.ring_angles(mx, my, tl, torque)
        for _ in range(2):
            cosine = (inner.cos()*outer.cos()).clamp_min(1e-6)
            torque = (mz/cosine).clamp(q_lo, q_hi)
            inner, outer = self.ring_angles(mx, my, tl, torque)
        rings = torch.stack((inner, outer), -1)
        available = torch.where(rings >= 0., self.maps.high, -self.maps.low)
        scale = (available/rings.abs().clamp_min(1e-10)).amin(-1).clamp(max=1.)
        rings = rings * scale[:, None]
        inner, outer = rings.unbind(-1)
        achieved_x = -tl*outer.sin()*inner.cos()+torque*inner.sin()
        achieved_y = -tl*inner.sin()-torque*outer.sin()*inner.cos()
        self.previous_residual = torch.where((scale < 1.)[:, None],
            (moment[:, :2]-torch.stack((achieved_x, achieved_y), -1))/self.inertia[:2], 0.)
        qi = (torque+p.tau_p_max) * (self.torque_knots-1) / (2*p.tau_p_max)
        qi0 = qi.long().clamp(0, self.torque_knots-2)
        frac_q = (qi-qi0)[:, None]
        g0 = torch.lerp(self.motor_grid[ti0, qi0], self.motor_grid[ti0, qi0+1], frac_q)
        g1 = torch.lerp(self.motor_grid[ti0+1, qi0], self.motor_grid[ti0+1, qi0+1], frac_q)
        motors = torch.lerp(g0, g1, frac_t[:, None]).clamp(0., MOTOR_MAX)
        thrust, torque = self.maps.surface(motors).unbind(-1)
        return torch.cat((motors, rings), -1), thrust, torque

    @staticmethod
    def ring_angles(mx, my, tl, tau):
        norm = tl.square()+tau.square()
        a = (tau*mx-tl*my)/norm
        b = (-tl*mx-tau*my)/norm
        for _ in range(3):
            s1, c1, s2, c2 = a.sin(), a.cos(), b.sin(), b.cos()
            g1 = -tl*s2*c1+tau*s1-mx
            g2 = -tl*s1-tau*s2*c1-my
            j11, j12 = tl*s2*s1+tau*c1, -tl*c2*c1
            j21, j22 = -tl*c1+tau*s2*s1, -tau*c2*c1
            det = j11*j22-j12*j21
            safe = torch.where(det.abs() > 1e-5, det, -norm)
            a, b = a - (g1*j22-g2*j12)/safe, b - (j11*g2-j21*g1)/safe
        return a, b
