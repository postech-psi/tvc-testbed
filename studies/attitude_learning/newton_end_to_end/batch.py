"""Batched Newton rigid bodies and calibrated delayed actuators on CUDA."""

import math

import newton
import numpy as np
import torch
import warp as wp
from rsl_rl.env import VecEnv
from tensordict import TensorDict

from .task import ACTION_TICKS, DT, HISTORY, SUBSTEP, MotorMap, command_prefix, engine, observation
from studies.attitude_learning.rl_recovery.env import training_templates


QUEUE = 64
SUBSTEPS = round(DT / SUBSTEP)
PHYSICS_STEPS = ACTION_TICKS * SUBSTEPS
CONTROL_PERIOD = ACTION_TICKS * DT
TRANSPORT_STEPS = 7


@wp.kernel
def actuator_wrench(
    pose: wp.array(dtype=wp.transform), wrench: wp.array(dtype=wp.spatial_vector),
    command: wp.array2d(dtype=float), state: wp.array2d(dtype=float), transport: wp.array3d(dtype=float),
    rings: wp.array3d(dtype=float), episode: wp.array(dtype=wp.int32),
    settings: wp.array2d(dtype=float), physics: wp.array(dtype=float), substep: int,
):
    i = wp.tid()
    tick = episode[i] * 20 + substep
    now = float(tick) * 0.002
    send_slot = tick % 64
    read_slot = (tick + 64 - 7) % 64
    for k in range(4):
        transport[i, send_slot, k] = command[i, k]
    ring_delay = int(settings[i, 13])
    target_slot = (tick + 64 - ring_delay) % 64
    reaction = wp.vec3(0.)
    for k in range(2):
        rings[i, send_slot, k] = transport[i, read_slot, k]
        target = wp.clamp(rings[i, target_slot, k], physics[k], physics[k+2])
        angle = state[i, k]
        prev_rate = state[i, k+2]
        wn = physics[k+6] * settings[i, 14]
        acceleration = wn * wn * (target-angle) - 2.0 * physics[k+8] * wn * prev_rate
        rate = wp.clamp(prev_rate + .002 * acceleration, -physics[k+4], physics[k+4])
        next_angle = wp.clamp(angle + .002 * rate, physics[k], physics[k+2])
        actual_rate = (next_angle-angle) / .002
        reaction[1-k] = -physics[k+10] * (actual_rate-prev_rate) / .002
        state[i, k] = next_angle
        state[i, k+2] = actual_rate
        state[i, k+4] += physics[12] * (transport[i, read_slot, k+2] - state[i, k+4])
    a = state[i, 0]
    b = state[i, 1]
    axis = wp.vec3(wp.sin(a), -wp.sin(b)*wp.cos(a), wp.cos(a)*wp.cos(b))
    force_body = state[i, 4] * axis
    moment = wp.cross(wp.vec3(physics[13], physics[14], -settings[i, 12]), force_body)
    moment += state[i, 5] * axis + reaction + wp.vec3(settings[i, 3], settings[i, 4], settings[i, 5])
    q = wp.transform_get_rotation(pose[i])
    world_force = wp.vec3(settings[i, 0], settings[i, 1], settings[i, 2]) + wp.quat_rotate(q, force_body)
    phase = (now-settings[i, 9]) / settings[i, 10]
    if phase > 0.0 and phase < 1.0:
        push = wp.sin(3.141592653589793 * phase) * wp.vec3(settings[i, 6], settings[i, 7], settings[i, 8])
        world_force += push
        moment += wp.cross(wp.vec3(0.0, 0.0, settings[i, 11]), wp.quat_rotate_inv(q, push))
    wrench[i] = wp.spatial_vector(world_force, wp.quat_rotate(q, moment))


@wp.kernel
def check_domain(poses: wp.array(dtype=wp.transform), feet: wp.array(dtype=wp.vec3),
                 terminated: wp.array(dtype=wp.int32)):
    i = wp.tid()
    pose = poses[i]
    q = wp.transform_get_rotation(pose)
    pos = wp.transform_get_translation(pose)
    up = wp.quat_rotate(q, wp.vec3(0., 0., 1.))
    ground = float(100.)
    for k in range(3):
        foot = wp.quat_rotate(q, feet[k])
        ground = wp.min(ground, foot[2] - feet[k][2])
    if up[2] <= 0.70710678 or pos[2] + ground <= 0.0:
        terminated[i] = 1


def template_data(case):
    origin = case['origin']
    chain = case['chain']
    # Populate virtual ticks -7 to -1 by sampling the original transport queue.
    pending = list(case['pending'])
    values = np.zeros((QUEUE, 4))
    for k in range(TRANSPORT_STEPS):
        threshold = origin + k * SUBSTEP - case['delay']
        command = pending[0][1]
        for timestamp, candidate in pending[1:]:
            if timestamp <= threshold:
                command = candidate
        values[QUEUE-TRANSPORT_STEPS+k] = (*command[0], *command[1:])
    return dict(x=case['x'], state=np.r_[chain.gimbal.delta, chain.gimbal.rate, chain.motor.T, chain.motor.tau_p],
                transport=values, rings=np.array(chain.gimbal._pending), force=case['force'], history=command_prefix(case))


def rotate_inverse(q, vector):
    twice_cross = 2. * torch.linalg.cross(q[..., :3], vector)
    return vector - q[..., 3:4] * twice_cross + torch.linalg.cross(q[..., :3], twice_cross)


class NewtonTvc(VecEnv):
    """Batched direct-control training with a seeded curriculum and on-device state."""

    def __init__(self, num_envs, seed, device='cuda:0'):
        self.device = device
        self.num_envs = num_envs
        self.num_actions = 4
        self.max_episode_length = 125
        self.cfg = dict(num_envs=num_envs, control_dt=CONTROL_PERIOD, physics_dt=SUBSTEP)
        self.generator = torch.Generator(device=device).manual_seed(seed)
        self.total_decisions = 0
        self.progress = 0.
        self.tensor = lambda value: torch.as_tensor(np.asarray(value), dtype=torch.float32, device=device)
        self.zeros = lambda *shape: torch.zeros(shape, dtype=torch.float32, device=device)
        p = engine.archive.static_context()['p']
        config = engine.archive.static_context()['vehicle']
        self.maps = MotorMap(p, device)
        self.mass = p.m
        self.lever = p.L
        self.ring_delay = round(p.gimbal_deadtime_s / SUBSTEP)
        self.episode_length_buf = torch.zeros(num_envs, dtype=torch.int32, device=device)
        self.terminated = torch.zeros_like(self.episode_length_buf)
        self.target = self.zeros(num_envs, 3)
        self.history = self.zeros(num_envs, HISTORY, 4)
        self.voltage = self.zeros(num_envs)
        self.thrust_scale = self.zeros(num_envs)
        self.noise = self.zeros(num_envs)
        self.state = self.zeros(num_envs, 6)
        self.settings = self.zeros(num_envs, 15)
        self.command = self.zeros(num_envs, 4)
        self.rings = self.zeros(num_envs, QUEUE, 2)
        self.transport = self.zeros(num_envs, QUEUE, 4)
        self.slot = torch.arange(QUEUE, device=device)

        builder = newton.ModelBuilder(gravity=wp.vec3(0., 0., -p.g))
        inertia = wp.mat33(p.Ix, p.Ixy, p.Ixz, p.Ixy, p.Iy, p.Iyz, p.Ixz, p.Iyz, p.Iz)
        # Bodies have no contacts or joints, so separate bodies have no interactions.
        for index in range(num_envs):
            builder.add_link(mass=p.m, inertia=inertia, lock_inertia=True, label=f'tvc_{index}')
        model = builder.finalize(device=device)
        self.solver = newton.solvers.SolverSemiImplicit(model, angular_damping=0.)
        self.a, self.b = model.state(), model.state()
        self.pose, self.twist = wp.to_torch(self.a.body_q), wp.to_torch(self.a.body_qd)
        self.feet = wp.array(engine.archive.feet(config), dtype=wp.vec3, device=device)
        physical = self.tensor([*p.delta_min, *p.delta_max, *p.delta_rate_max, *np.multiply(2.*math.pi, p.delta_natural_hz),
                                *p.delta_damping, *p.delta_reaction_inertia, SUBSTEP/(.10+SUBSTEP), p.dx, p.dy])
        self.kernel_args = [wp.from_torch(t) for t in (self.command, self.state, self.transport, self.rings,
                                                       self.episode_length_buf, self.settings, physical)]
        self.terminal_flag = wp.from_torch(self.terminated)
        presets = [template_data(case) for case in training_templates()]
        self.templates = {key: self.tensor([preset[key] for preset in presets]) for key in presets[0]}
        self.biases = self.tensor([m['moment_body_Nm'] for m in engine.MODELS])
        wp.load_module(device=device)
        self._advance()
        with wp.ScopedCapture(device=device) as capture:
            self._advance()
        self.graph = capture.graph
        self.reset(torch.arange(num_envs, device=device))

    def _advance(self):
        a, b = self.a, self.b
        for k in range(PHYSICS_STEPS):
            wp.launch(actuator_wrench, self.num_envs, [a.body_q, a.body_f, *self.kernel_args, k], device=self.device)
            self.solver.step(a, b, None, None, SUBSTEP)
            a, b = b, a
            if (k+1) % SUBSTEPS == 0:
                wp.launch(check_domain, self.num_envs, [a.body_q, self.feet, self.terminal_flag], device=self.device)

    def _uniform(self, n, lo, hi):
        return lo + (hi-lo) * torch.rand(n, device=self.device, generator=self.generator)

    def _gaussian(self, n, dim):
        return torch.randn((n, dim), generator=self.generator, device=self.device)

    def reset(self, ids):
        n = len(ids)
        if n == 0:
            return
        sample = lambda lo, hi: self._uniform(n, lo, hi)
        template = torch.randint(2, (n,), device=self.device, generator=self.generator)
        t = {key: value[template] for key, value in self.templates.items()}
        hard = sample(0., 1.) < .85
        level = self.progress * hard
        position = self._gaussian(n, 3) * self.tensor([.12, .12, .07]) * level[:, None]
        goal_height = sample(.75, 1.30)
        self.target[ids, 2] = goal_height
        position[:, 2] += goal_height
        velocity = self._gaussian(n, 3) * self.tensor([.36, .36, .18]) * level[:, None]
        q = t['x'][:, [7, 8, 9, 6]].clone()
        q[:, :3] *= .15 + .85 * level[:, None]
        # Uniform axial heading teaches the motor/gimbal policy to work in the navigation frame.
        yaw = sample(-math.pi, math.pi) * level
        s, c = torch.sin(.5*yaw), torch.cos(.5*yaw)
        a, b, z, w = q.unbind(-1)
        q = torch.stack((c*a-s*b, c*b+s*a, c*z+s*w, c*w-s*z), -1)
        q = torch.nn.functional.normalize(q, dim=-1)
        omega = t['x'][:, 10:13] * level[:, None] + self._gaussian(n, 3) * (.33*level[:, None])
        self.pose[ids] = torch.cat((position, q), dim=-1)
        flipped = torch.cat((-q[:, :3], q[:, 3:]), dim=-1)
        self.twist[ids] = torch.cat((velocity, rotate_inverse(flipped, omega)), dim=-1)
        self.episode_length_buf[ids] = 0
        self.terminated[ids] = 0
        self.voltage[ids] = 11.15 + (sample(10.30, 11.75)-11.15) * (.15+.85*level)
        self.thrust_scale[ids] = 1. + sample(-.05, .05) * level
        self.noise[ids] = sample(0., 1.) * level
        self.history[ids] = t['history']
        self.state[ids] = t['state']
        self.transport[ids] = t['transport']
        delay = self.ring_delay + torch.round(sample(0., .040) * level / SUBSTEP).long()
        gather = (self.slot[None, :] - QUEUE + delay[:, None]).clamp(0, self.ring_delay-1)
        self.rings[ids] = torch.gather(t['rings'], 1, gather[..., None].expand(-1, -1, 2))
        model = torch.randint(len(self.biases), (n,), device=self.device, generator=self.generator)
        angle = sample(-math.pi, math.pi)
        push = sample(0., 4.7) * level
        self.settings[ids] = torch.cat((t['force'], self.biases[model],
            torch.stack((push*torch.cos(angle), push*torch.sin(angle), -.12*push, sample(.22, 1.45),
                         sample(.12, .27), sample(.14, .27), self.lever * (1.+sample(-.49, .08)*level),
                         delay, 1.+sample(-.19, .15)*level), -1)), dim=-1)

    def _state(self):
        q = self.pose[:, 3:7]
        return torch.cat((self.pose[:, :3], self.twist[:, :3], q[:, [3, 0, 1, 2]],
                          rotate_inverse(q, self.twist[:, 3:])), dim=-1)

    def get_observations(self):
        x = self._state()
        x[:, :6] += self.noise[:, None] * self._gaussian(self.num_envs, 6) * self.tensor([.008, .008, .012, .012, .012, .017])
        x[:, 10:13] += self.noise[:, None] * .006 * self._gaussian(self.num_envs, 3)
        return TensorDict({'policy': observation(x, self.target, self.voltage, self.history)}, batch_size=[self.num_envs])

    def step(self, actions):
        self.total_decisions += self.num_envs
        # Keep the final training distribution fixed after the curriculum ramp.
        self.progress = min(1., self.total_decisions / 700_000.)
        issued, wrench, _, _ = self.maps.decode(actions, self.voltage)
        self.command[:, :2] = issued[:, 2:]
        self.command[:, 2] = wrench[:, 0] * self.thrust_scale
        self.command[:, 3] = wrench[:, 1]
        difference = (issued - self.history[:, 0]) / self.tensor([.15, .15, .12, .12])
        self.history = torch.cat((issued[:, None], self.history[:, :-1]), dim=1)
        self.terminated.zero_()
        wp.capture_launch(self.graph)
        self.episode_length_buf += 1
        timeout = self.episode_length_buf >= self.max_episode_length
        x = self._state()
        error = x[:, :3] - self.target
        tilt = (1. - 2. * x[:, 7:9].square().sum(-1)).clamp(-1., 1.).acos()
        penalty = ((error[:, :2]/.7).square().sum(-1) + 1.6*(error[:, 2]/.25).square()
                   + .45*(x[:, 3:5]/.8).square().sum(-1) + .3*(x[:, 5]/.55).square()
                   + .6*(tilt/.25).square() + .06*x[:, 10:12].square().sum(-1) + .08*x[:, 12].square()
                   + .013*difference.square().sum(-1))
        terminal = self.terminated.bool() | ~torch.isfinite(x).all(-1)
        positive = 1.1 * torch.exp(-.40 * penalty)
        reward = (positive - .12 * penalty.clamp(max=15.)) * CONTROL_PERIOD - 4.5 * terminal
        reward = torch.nan_to_num(reward, nan=-4.5)
        dones = terminal | timeout
        self.reset(dones.nonzero(as_tuple=True)[0])
        logs = {'Metrics/tilt_deg': float(torch.rad2deg(tilt).mean()),
                'Metrics/position_error_m': float(error.norm(dim=-1).mean()), 'Curriculum/level': self.progress}
        return self.get_observations(), reward, dones, {'time_outs': timeout & ~terminal, 'log': logs}
