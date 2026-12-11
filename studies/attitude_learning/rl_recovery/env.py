"""Gymnasium task built on the archived flight loops and TVC actuator model."""

from __future__ import annotations

import copy
from collections import deque
from functools import lru_cache
import math
from types import SimpleNamespace

import gymnasium as gym
import numpy as np

from studies.attitude_learning.sequential_campaign import engine
from tvc_control.control.allocation import allocate, motor_setpoint
from tvc_control.control.mathx import attitude_error, euler_to_quat, quat_to_rotmat


DT = .01
SUBSTEP = .002
ACTION_TICKS = 4
MOMENT_LIMIT = .035
MOMENT_SLEW = .50
HISTORY_AGES = (4, 8, 12, 16)
LIMITS = engine.LIMITS[0]
G = gym.spaces.Box


@lru_cache(maxsize=1)
def training_templates():
    return tuple(engine.prepare_case(job, LIMITS) for job in engine.DEV)


class ResidualController:
    """Apply a bounded body-moment correction before the archived allocator."""

    def __init__(self, inner):
        self.inner = inner
        self.action = np.zeros(2)
        self.moment = np.zeros(2)

    def __getattr__(self, name):
        return getattr(self.inner, name)

    def reset(self):
        self.inner.reset()
        self.action.fill(0.)
        self.moment.fill(0.)

    def update(self, q, omega, pitch, yaw, thrust, dt, roll_des=0., roll_hold=True,
               hold_integrators=False, tilt_offset=(0., 0.)):
        moment = self.inner.desired_moment(q, omega, pitch, yaw, roll_des, dt,
                                           roll_hold, hold_integrators, tilt_offset)
        desired = np.zeros(2) if hold_integrators else self.action * MOMENT_LIMIT
        self.moment += np.clip(desired - self.moment, -MOMENT_SLEW * dt, MOMENT_SLEW * dt)
        mx, my = np.asarray(moment[:2]) + self.moment
        self.inner.last_alloc = allocate((mx, my, moment[2]), thrust, self.inner.p)
        return self.inner.last_alloc.delta_cmd


class Disturbance:
    def __init__(self, origin, force, moment, scenario):
        self.start = origin + scenario.get('push_start', 0.)
        self.duration = scenario.get('push_duration', .2)
        self.force = np.asarray(force)
        self.moment = np.asarray(moment)
        direction = float(scenario.get('direction', 0.))
        amplitude = scenario.get('push_n', 0.)
        self.push_force = amplitude * np.array([math.cos(direction), math.sin(direction), -.12])
        self.push_arm = scenario.get('push_arm_m', .20)

    def wrench(self, t, _position, _velocity, rotation, _rate):
        elapsed = t - self.start
        if not 0. < elapsed < self.duration:
            return self.force, self.moment
        push = math.sin(math.pi * elapsed / self.duration) * self.push_force
        body_x, body_y, _ = np.asarray(rotation).T @ push
        return self.force + push, self.moment + self.push_arm * np.array([-body_y, body_x, 0.])


def sample_scenario(rng):
    """Episode settings drawn only from the synthetic training distribution."""
    return dict(
        template=int(rng.integers(2)), duration=3., height=float(rng.uniform(.65, 1.35)),
        attitude_scale=float(rng.uniform(.15, 1.)), voltage=float(rng.uniform(10.45, 11.65)),
        direction=float(rng.uniform(-math.pi, math.pi)), push_n=float(rng.uniform(0., 4.5)),
        push_start=float(rng.uniform(.12, .72)), push_duration=float(rng.uniform(.12, .27)),
        push_arm_m=float(rng.uniform(.15, .26)), extra_delay_s=float(rng.uniform(0., .024)),
        lever_scale=float(rng.uniform(.62, 1.08)), model=int(rng.integers(3)),
        servo_scale=float(rng.uniform(.83, 1.14)), thrust_scale=float(rng.uniform(.96, 1.04)),
        noise_seed=int(rng.integers(2**31)), noise=float(rng.uniform(0., 1.)),
    )


class HoverRecovery(gym.Env):
    """Shared actuator limits and measurements for PPO, PID and ESO runs."""

    metadata = {'render_modes': []}

    def __init__(self, history=False, method='residual', scenario=None, trace=False, advance=None):
        self.history_enabled = history
        self.method = method
        self.scenario = scenario
        self.trace_enabled = trace
        self.advance = engine.base.advance if advance is None else advance
        self.action_space = G(-1., 1., (2,), np.float32)
        self.observation_space = G(-8., 8., (18 if history else 10,), np.float32)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        setup = self.scenario if self.scenario is not None else sample_scenario(self.np_random)
        if 'measured' in setup:
            case = engine.prepare_case(setup['measured'], LIMITS)
        else:
            original = training_templates()[setup['template']]
            # Large read-only log frames are shared by all episodes.
            case = copy.deepcopy(original, {id(original['ctx']): original['ctx']})
            scale = setup['attitude_scale']
            from tvc_control.control.mathx import quat_to_euler
            case['x'][6:10] = euler_to_quat(*(scale * np.asarray(quat_to_euler(case['x'][6:10]))))
            case['x'][10:13] *= scale
            case['x'][2] = case['ref'][2] = setup['height']
        self.case = case
        self.x = case['x'].copy()
        self.target = case['ref'][:3].copy()
        self.voltage = setup.get('voltage', case['voltage'])
        case['voltage'] = self.voltage
        self.duration = round(setup['duration'] / DT)
        self.thrust_scale = setup.get('thrust_scale', 1.)
        self.noise = setup.get('noise', 0.)
        self.sensor_rng = np.random.default_rng(setup.get('noise_seed', 0))
        self.plant = copy.deepcopy(case['p'])
        model = engine.MODELS[setup['model']]
        self.plant.L *= setup.get('lever_scale', model['lever_scale'])
        servo_scale = setup.get('servo_scale', 1.)
        for name in ('inner', 'outer'):
            self.plant.gimbal_axes[name].natural_hz *= servo_scale
        self.chain = case['chain']
        self.chain.gimbal.p = self.plant
        delay = setup.get('extra_delay_s', 0.)
        old_queue = self.chain.gimbal._pending
        if delay and old_queue:
            old_queue[:0] = [old_queue[0]] * round(delay / SUBSTEP)
        self.plant.gimbal_deadtime_s += delay
        self.disturbance = Disturbance(case['origin'], case['force'], model['moment_body_Nm'], setup)
        self.flight = case['flight']
        self.inner = engine.configure_gains(case['inner'], None)
        self.residual = None
        controller = self.inner
        if self.method == 'eso':
            controller = engine.make_inner(self.inner, dict(kind='reactive', controller='dob',
                config={'dob_bandwidth_hz': .5}), case)
        if self.method == 'residual':
            self.residual = ResidualController(self.inner)
            controller = self.residual
        self.controller = controller
        self.flight.controller.attitude = controller
        self.flight.position_hold.reference_xy = tuple(self.target[:2] + case['offset'][:2])
        self.flight.position_hold.motion.target_xy = None
        self.flight._altitude_target = float(self.target[2])
        self.previous_rings = case['previous'][:2].copy()
        prefix = case['prefix_u'][-max(HISTORY_AGES):, :2]
        self.history = deque(prefix, maxlen=max(HISTORY_AGES))
        self.last_thrust = float(case['previous'][2])
        self.observed = self._measure()
        self.feet = engine.archive.feet(case['ctx']['vehicle'])
        self.floor_offset = float(self.feet[:, 2].min())
        self.tick = 0
        self.reason = 'window_end'
        self.trace = []
        self.stats = self._metrics(False, False)
        if self.trace_enabled:
            self.trace.append(self.stats)
        return self._observation(), {}

    def _measure(self):
        measured = self.x.copy()
        if self.noise:
            noise_scale = np.array([.008, .008, .012, .012, .012, .017])
            measured[:6] += self.noise * self.sensor_rng.normal(0., noise_scale)
            measured[10:13] += self.noise * self.sensor_rng.normal(0., .006, 3)
        return measured

    def _observation(self):
        state = self.observed
        orientation = euler_to_quat(*self.flight._lean, 0.)
        tilt = attitude_error(state[6:10], orientation)[:2]
        features = [*(np.asarray(tilt) / .2), *(state[10:12] / 2.),
                    *((state[:2] - self.target[:2]) / .8), *(state[3:5] / .7),
                    (state[2] - self.target[2]) / .4, self.last_thrust / self.flight.weight_n - 1.]
        if self.history_enabled:
            features.extend(value / .12 for age in HISTORY_AGES for value in self.history[-age])
        return np.clip(np.asarray(features, np.float32), -8., 8.)

    def _metrics(self, sat_gimbal, sat_thrust):
        rotation = np.asarray(quat_to_rotmat(self.x[6:10]))
        tilt = math.acos(min(1., max(-1., rotation[2, 2])))
        error = self.x[:3] - self.target
        return dict(time_s=self.tick * DT, x_m=self.x[0], y_m=self.x[1], z_m=self.x[2],
                    xy_m=math.hypot(*error[:2]), height_error_m=error[2],
                    clearance_m=self.x[2] + min(rotation[2] @ self.feet.T) - self.floor_offset,
                    tilt_deg=math.degrees(tilt), speed_mps=math.hypot(*self.x[3:5]),
                    vz_mps=self.x[5], gimbal_limit=sat_gimbal, thrust_limit=sat_thrust,
                    inner_deg=math.degrees(self.previous_rings[0]), outer_deg=math.degrees(self.previous_rings[1]),
                    thrust_n=self.last_thrust)

    def _tick(self):
        now = self.case['origin'] + self.tick * DT
        if self.method == 'eso':
            self.controller.set_context(thrust=self.last_thrust, voltage=self.voltage, dt=DT,
                                        reference=tuple(self.flight._lean))
        state = self.observed.copy()
        state[:3] += self.case['offset']
        row = SimpleNamespace(arm_s=now, dt_s=DT, throttle=self.case['throttle'],
                              stick_right=self.case['stick_right'], stick_forward=self.case['stick_forward'])
        cmd = engine.base.control_step(self.flight, state, row, None, observed=False)
        self.last_thrust = min(cmd.thrust_n, self.case['spec']['thrust_max'])
        motors = np.clip(motor_setpoint(self.last_thrust, cmd.tau_p_nm, self.case['p'])[:2], 0., LIMITS['motor_max'])
        self.previous_rings = (cmd.gimbal_inner_rad, cmd.gimbal_outer_rad)
        self.history.append(self.previous_rings)
        rings, thrust, torque = engine.mapped_command(self.case['p'], motors, self.previous_rings,
                                                        self.voltage, LIMITS['motor_max'])
        self.x = self.advance(self.x, self.chain, self.case['pending'], now, DT,
                              (rings, thrust * self.thrust_scale, torque), self.case['delay'],
                              self.plant, self.disturbance, step=SUBSTEP)
        self.tick += 1
        self.observed = self._measure()
        gimbal_limit = bool(cmd.sat_gimbal)
        thrust_limit = bool(self.last_thrust >= self.case['spec']['thrust_max'] - 1e-4 or max(motors) >= .9 - 1e-5)
        return self._metrics(gimbal_limit, thrust_limit)

    def step(self, action):
        if self.residual is not None:
            self.residual.action[:] = np.clip(action, -1., 1.)
        reward = 0.
        terminated = False
        for _ in range(min(ACTION_TICKS, self.duration - self.tick)):
            m = self._tick()
            self.stats = m
            if self.trace_enabled:
                self.trace.append(m)
            if not np.isfinite(self.x).all():
                self.reason = 'nonfinite'
            elif m['clearance_m'] <= 0.:
                self.reason = 'ground_proxy'
            elif m['tilt_deg'] >= 45.:
                self.reason = 'tilt45'
            terminated = self.reason != 'window_end'
            if terminated:
                reward -= 15.
                break
            moment = self.residual.moment if self.residual is not None else (0., 0.)
            cost = ((m['xy_m'] / .6)**2 + .35 * (m['speed_mps'] / .6)**2
                    + 2. * (max(0., -m['height_error_m']) / .25)**2
                    + .5 * (m['tilt_deg'] / 12.)**2 + .12 * (m['gimbal_limit'] + m['thrust_limit'])
                    + .04 * sum((v / MOMENT_LIMIT)**2 for v in moment))
            reward += DT * (1. - min(cost, 15.))
        truncated = self.tick == self.duration and not terminated
        return self._observation(), reward, terminated, truncated, {'reason': self.reason}
