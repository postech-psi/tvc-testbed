"""Actuator bounds, policy observations and exact reference-backend evaluation."""

from collections import deque
import math

import numpy as np
import torch

from studies.attitude_learning.rl_recovery.env import ACTION_TICKS, DT, LIMITS, SUBSTEP, HoverRecovery, engine
from tvc_control.control.allocation import motor_setpoint
from tvc_control.control.mathx import quat_to_rotmat


HISTORY = 4
OBS_SIZE = 3 + 3 + 6 + 3 + 1 + 4 * HISTORY
MOTOR_MAX = LIMITS['motor_max']


class MotorMap:
    """Decode absolute PWM requests and project them into the historical envelope."""

    def __init__(self, params, device):
        self.p = params
        self.device = device
        self.array = lambda value: torch.as_tensor(value, dtype=torch.float32, device=device)
        self.coeff = self.array([params.surface.c_T, params.surface.c_Q]).T.contiguous()
        self.center = self.array(motor_setpoint(params.m * params.g, 0., params)[:2])
        self.low = self.array(params.delta_min)
        self.high = self.array(params.delta_max)
        self.thrust_cap = min(params.T_max, params.m * params.g * LIMITS['cap_fraction'])
        self.torque_cap = float(params.tau_p_max)
        voltage = engine.base.VOLTAGE
        self.grid = self.array(voltage.v.flatten())
        if not (np.array_equal(voltage.a, np.arange(1000, 2001, 100)) and np.array_equal(voltage.a, voltage.b)):
            raise ValueError('Unexpected voltage grid coordinates')
        self.voltage_slope = float(voltage.thrust(1., 1850., 1850., 12., anchor='1850')
                                   - voltage.thrust(1., 1850., 1850., 11., anchor='1850'))

    def surface(self, motors):
        a, b = (2. * motors - 1.).unbind(-1)
        return torch.stack((torch.ones_like(a), a, b, a*a, a*b, b*b, a*a*a, a*a*b, a*b*b, b*b*b), -1) @ self.coeff

    def voltage_reference(self, motors):
        a, b = (10. * motors).unbind(-1)
        ia, ib = a.long().clamp(0, 9), b.long().clamp(0, 9)
        index = 11 * ia + ib
        x0 = torch.lerp(self.grid[index], self.grid[index+1], b-ib)
        x1 = torch.lerp(self.grid[index+11], self.grid[index+12], b-ib)
        return torch.lerp(x0, x1, a-ia)

    def project(self, requested):
        requested = requested.clamp(0., MOTOR_MAX)
        mapped = self.surface(requested)
        feasible = (mapped[..., 0] <= self.thrust_cap) & (mapped[..., 1].abs() <= self.torque_cap)
        delta = requested - self.center
        lo, hi = torch.zeros_like(mapped[..., 0]), torch.ones_like(mapped[..., 0])
        for _ in range(12):
            middle = .5 * (lo + hi)
            probe = self.surface(self.center + middle[..., None] * delta)
            valid = (probe[..., 0] <= self.thrust_cap) & (probe[..., 1].abs() <= self.torque_cap)
            lo = torch.where(valid, middle, lo)
            hi = torch.where(valid, hi, middle)
        motors = torch.where(feasible[..., None], requested, self.center + lo[..., None] * delta)
        return motors, ~feasible

    def decode(self, action, voltage):
        a = action.clamp(-1., 1.)
        motor_action, ring_action = a[..., :2], a[..., 2:]
        room = MOTOR_MAX - self.center
        request = self.center + room * motor_action - (self.center - room) * motor_action.clamp(max=0.).square()
        motors, projected = self.project(request)
        rings = torch.where(ring_action >= 0., self.high, -self.low) * ring_action
        nominal, torque = self.surface(motors).unbind(-1)
        thrust = (nominal + self.voltage_slope * (voltage - self.voltage_reference(motors))).clamp(min=0.)
        issued = torch.cat((motors, rings), dim=-1)
        return issued, torch.stack((thrust, torque), -1), nominal, projected


def command_prefix(case):
    """Four issued (motor A, motor B, inner, outer) samples, newest first."""
    rows = case['ctx']['d']
    origin = case['origin_index']
    times = rows.arm_s.to_numpy()
    idx = np.minimum(origin-1, np.searchsorted(times, case['origin'] - DT - ACTION_TICKS * DT * np.arange(HISTORY),
                                                 side='right') - 1)
    sample = rows.iloc[idx]
    return np.column_stack((sample.motor_a, sample.motor_b, np.radians(sample.gimbal_inner_deg),
                            np.radians(sample.gimbal_outer_deg)))


def rotation_features(q):
    """First two rotation columns from a unit quaternion in wxyz order."""
    w, x, y, z = q.unbind(-1)
    return torch.stack((1-2*(y*y+z*z), 2*(x*y+w*z), 2*(x*z-w*y),
                        2*(x*y-w*z), 1-2*(x*x+z*z), 2*(y*z+w*x)), -1)


def observation(x, target, voltage, history):
    motor_history = (history[..., :2] - .74) / .2
    ring_history = history[..., 2:] / .12
    normalized_history = torch.cat((motor_history, ring_history), dim=-1).flatten(start_dim=-2)
    return torch.cat(((x[..., :3] - target) / .6, x[..., 3:6] / .8, rotation_features(x[..., 6:10]),
                      x[..., 10:13] / 2., ((voltage-11.) / .8)[..., None], normalized_history), -1).clamp(-8., 8.)


class DirectRecovery(HoverRecovery):
    """Reference scenario and measurement path, with no flight control in step()."""

    def __init__(self, scenario, advance):
        super().__init__(method='direct', scenario=scenario, trace=True, advance=advance)
        self.action_space = self.action_space.__class__(-1., 1., (4,), np.float32)
        self.observation_space = self.observation_space.__class__(-8., 8., (OBS_SIZE,), np.float32)
        self.motor_map = None

    def reset(self, *, seed=None, options=None):
        self.issued_history = None
        super().reset(seed=seed, options=options)
        if self.motor_map is None:
            self.motor_map = MotorMap(self.case['p'], 'cpu')
        self.issued_history = deque(command_prefix(self.case)[::-1], maxlen=HISTORY)
        self.last_projected = False
        self.previous_motors = tuple(self.issued_history[-1][:2])
        self.trace[0].update(motor_a=self.previous_motors[0], motor_b=self.previous_motors[1], projected=False)
        return self._observation(), {}

    def _observation(self):
        if self.issued_history is None:
            return np.zeros(OBS_SIZE, dtype=np.float32)
        history = np.stack(tuple(reversed(self.issued_history)))
        return observation(torch.tensor(self.observed, dtype=torch.float32), torch.tensor(self.target, dtype=torch.float32),
                           torch.tensor(self.voltage, dtype=torch.float32), torch.tensor(history, dtype=torch.float32)).numpy()

    def step(self, action):
        issued, physical, nominal, projected = self.motor_map.decode(torch.as_tensor(action, dtype=torch.float32),
                                                                      torch.tensor(self.voltage, dtype=torch.float32))
        a, b, inner, outer = issued.tolist()
        self.previous_motors = a, b
        self.previous_rings = inner, outer
        self.last_thrust = float(nominal)
        self.last_projected = bool(projected)
        self.command = (self.previous_rings, float(physical[0]) * self.thrust_scale, float(physical[1]))
        self.issued_history.append(issued.numpy())
        return super().step(action)

    def _tick(self):
        now = self.case['origin'] + self.tick * DT
        self.x = self.advance(self.x, self.chain, self.case['pending'], now, DT, self.command,
                              self.case['delay'], self.plant, self.disturbance, step=SUBSTEP)
        self.tick += 1
        self.observed = self._measure()
        p = self.case['p']
        sat_ring = any(min(angle-lo, hi-angle) < math.radians(.05)
                       for angle, lo, hi in zip(self.previous_rings, p.delta_min, p.delta_max, strict=True))
        sat_thrust = self.last_thrust >= self.motor_map.thrust_cap - 1e-4 or max(self.previous_motors) >= MOTOR_MAX-1e-5
        return dict(self._metrics(sat_ring, sat_thrust), motor_a=self.previous_motors[0],
                    motor_b=self.previous_motors[1], projected=self.last_projected)
