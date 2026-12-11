"""Run the calibrated TVC actuator chain with Newton's GPU rigid-body solver."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import newton
import numpy as np
import pandas as pd
import warp as wp

from .campaign import N_ENVS, OUT, PPO as PPO_SETTINGS, episode, score
from .env import DT, SUBSTEP, HoverRecovery, engine, quat_to_rotmat


SUBSTEPS = round(DT / SUBSTEP)


@wp.kernel
def apply_wrench(poses: wp.array(dtype=wp.transform),
                 wrench: wp.array(dtype=wp.spatial_vector),
                 commands: wp.array(dtype=wp.float32, ndim=2),
                 step: int):
    q = wp.transform_get_rotation(poses[0])
    inner = commands[step, 0]
    outer = commands[step, 1]
    axis = wp.vec3(wp.sin(inner), -wp.sin(outer) * wp.cos(inner), wp.cos(outer) * wp.cos(inner))
    thrust = axis * commands[step, 2]
    pivot = wp.vec3(commands[step, 4], commands[step, 5], commands[step, 6])
    bias_force = wp.vec3(commands[step, 7], commands[step, 8], commands[step, 9])
    push = wp.vec3(commands[step, 10], commands[step, 11], commands[step, 12])
    moment = wp.vec3(commands[step, 13], commands[step, 14], commands[step, 15])
    reaction = wp.vec3(commands[step, 16], commands[step, 17], 0.)
    push_body = wp.quat_rotate_inv(q, push)
    push_moment = wp.cross(wp.vec3(0., 0., commands[step, 18]), push_body)
    total = wp.cross(pivot, thrust) + axis * commands[step, 3] + moment + reaction + push_moment
    wrench[0] = wp.spatial_vector(wp.quat_rotate(q, thrust) + bias_force + push, wp.quat_rotate(q, total))


class NewtonAdvance:
    """Retain TVC actuation and replace the 6-DoF integrator for one trajectory."""

    def __init__(self, params, device='cuda:0'):
        p = params
        if p.aero_enabled:
            raise ValueError('This case requires the archived aero-disabled plant')
        self.device = wp.get_device(device)
        builder = newton.ModelBuilder(gravity=wp.vec3(0., 0., -p.g))
        inertia = wp.mat33(p.Ix, p.Ixy, p.Ixz, p.Ixy, p.Iy, p.Iyz, p.Ixz, p.Iyz, p.Iz)
        builder.add_link(mass=p.m, inertia=inertia, lock_inertia=True, label='tvc_body')
        model = builder.finalize(device=self.device)
        self.solver = newton.solvers.SolverSemiImplicit(model, angular_damping=0.)
        self.a, self.b = model.state(), model.state()
        self.commands = wp.zeros((SUBSTEPS, 19), dtype=wp.float32, device=self.device)
        self.staging = wp.zeros((SUBSTEPS, 19), dtype=wp.float32, device='cpu', pinned=self.device.is_cuda)
        self.pose = wp.zeros(1, dtype=wp.transform, device='cpu', pinned=self.device.is_cuda)
        self.velocity = wp.zeros(1, dtype=wp.spatial_vector, device='cpu', pinned=self.device.is_cuda)
        self.staged = self.staging.numpy()
        self.pending = None
        self.graph = None
        if self.device.is_cuda:
            wp.load_module(device=self.device)
            self._integrate(self.a, self.b)
            with wp.ScopedCapture(device=self.device) as captured:
                self._integrate(self.a, self.b)
            self.graph = captured.graph

    def _integrate(self, incoming, outgoing):
        wp.copy(self.commands, self.staging)
        for index in range(SUBSTEPS):
            wp.launch(apply_wrench, 1, [incoming.body_q, incoming.body_f, self.commands, index], device=self.device)
            self.solver.step(incoming, outgoing, None, None, SUBSTEP)
            incoming, outgoing = outgoing, incoming
        wp.copy(self.pose, incoming.body_q)
        wp.copy(self.velocity, incoming.body_qd)

    def __call__(self, x, chain, pending, time, elapsed, command, delay, p, disturbance, step):
        if elapsed != DT or step != SUBSTEP:
            raise ValueError('Newton graph expects the declared fixed time step')
        if self.pending is not pending:
            q = np.concatenate((x[:3], x[7:10], x[6:7]))[None, :]
            velocity = np.r_[x[3:6], np.asarray(quat_to_rotmat(x[6:10])) @ x[10:13]][None, :]
            self.a.body_q.assign(q.astype(np.float32))
            self.a.body_qd.assign(velocity.astype(np.float32))
            self.pending = pending
        pending.append((time, command))
        j1, j2 = p.delta_reaction_inertia
        for index in range(SUBSTEPS):
            now = time + index * SUBSTEP
            while len(pending) > 1 and pending[1][0] <= now - delay:
                pending.popleft()
            rings, thrust, torque = pending[0][1]
            delta, thrust, torque = chain.update(rings, thrust, torque, SUBSTEP)
            phase = (now - disturbance.start) / disturbance.duration
            push = math.sin(math.pi * phase) * disturbance.push_force if 0. < phase < 1. else np.zeros(3)
            self.staged[index] = (*delta, thrust, torque, p.dx, p.dy, -p.L, *disturbance.force, *push,
                                  *disturbance.moment, -j2 * chain.gimbal.accel[1],
                                  -j1 * chain.gimbal.accel[0], disturbance.push_arm)
        if self.graph is None:
            self._integrate(self.a, self.b)
        else:
            wp.capture_launch(self.graph)
            wp.synchronize_device(self.device)
        if SUBSTEPS % 2:
            # The captured graph always reads a first. Copy the final buffers back.
            wp.copy(self.a.body_q, self.b.body_q)
            wp.copy(self.a.body_qd, self.b.body_qd)
        pose = self.pose.numpy()[0].astype(float)
        velocity = self.velocity.numpy()[0].astype(float)
        q = pose[[6, 3, 4, 5]]
        return np.r_[pose[:3], velocity[:3], q, np.asarray(quat_to_rotmat(q)).T @ velocity[3:]]


def compare(data, out, device):
    from stable_baselines3 import PPO
    import torch

    torch.set_num_threads(1)
    out.mkdir(parents=True, exist_ok=True)
    protocol = json.loads((data / 'protocol.json').read_text(encoding='utf-8'))
    policies = json.loads((data / 'policies.json').read_text(encoding='utf-8'))
    candidates = [('pid', 0, None), ('eso', 0, None)]
    for policy in policies:
        method, seed = policy['variant'], policy['seed']
        checkpoint = data / 'training' / f'{method}_{seed}' / 'policy.zip'
        if engine.sha(checkpoint) != policy['sha256']:
            raise RuntimeError(f'Checkpoint hash mismatch: {checkpoint}')
        candidates.append((method, seed, PPO.load(checkpoint, device='cpu')))
    backend = NewtonAdvance(engine.archive.static_context()['p'], device=device)
    rows = []
    for scenario in protocol['scenarios']:
        for method, seed, policy in candidates:
            predict = None if policy is None else lambda obs: policy.predict(obs, deterministic=True)[0]
            trace, reason, reward = episode(scenario, method, predict, advance=backend)
            name = f'{scenario["id"]}__{method}_{seed}'
            base = pd.read_csv(data / 'traces' / f'{name}.csv')
            common = trace.merge(base, on='time_s', suffixes=('_newton', '_python'))
            position_error = np.stack([common[f'{axis}_m_newton'] - common[f'{axis}_m_python'] for axis in 'xyz'], axis=1)
            rows.append(dict(scenario=scenario['id'], group=scenario['group'], method=method, seed=seed,
                             integrator_pos_rmse_m=float(np.sqrt(np.mean(np.sum(position_error**2, axis=1)))),
                             integrator_tilt_rmse_deg=float(np.sqrt(np.mean((common.tilt_deg_newton-common.tilt_deg_python)**2))),
                             **score(trace, reason, reward, scenario)))
            trace.to_csv(out / f'{name}.csv', index=False, lineterminator='\n')
        print(f'Newton replay {scenario["id"]}', flush=True)
    pd.DataFrame(rows).to_csv(out / 'metrics.csv', index=False, lineterminator='\n')
    engine.dump(out / 'complete.json', dict(branches=len(rows), newton=newton.__version__, solver='SemiImplicit',
                warp=wp.__version__, device=str(backend.device), source_sha256=engine.sha(Path(__file__))))


def train(data, variant, seed, steps, device):
    """Independent Newton-trained policy, using the same task and PPO settings."""
    from stable_baselines3 import PPO
    from stable_baselines3.common.monitor import Monitor
    from stable_baselines3.common.vec_env import DummyVecEnv
    import torch

    torch.set_num_threads(1)
    torch.set_num_interop_threads(1)
    protocol_path = data / 'protocol.json'
    protocol = json.loads(protocol_path.read_text(encoding='utf-8'))
    out = data / 'newton_training' / f'{variant}_{seed}'
    out.mkdir(parents=True, exist_ok=True)
    checkpoint = out / 'policy.zip'
    receipt = out / 'complete.json'
    if receipt.exists() or checkpoint.exists():
        raise FileExistsError(out)
    engine.dump(out / 'protocol.json', dict(variant=variant, seed=seed, steps=steps, device=device,
                ppo=PPO_SETTINGS, simulator='Newton SemiImplicit', source_sha256=engine.sha(Path(__file__)),
                shared_campaign_sha256=engine.sha(protocol_path)))
    params = engine.archive.static_context()['p']
    vec = DummyVecEnv([lambda index=index: Monitor(HoverRecovery(variant == 'ppo_history',
                        advance=NewtonAdvance(params, device)), filename=str(out / f'episodes_{index}'))
                       for index in range(N_ENVS)])
    model = PPO('MlpPolicy', vec, seed=seed, device='cpu', policy_kwargs=dict(net_arch=dict(pi=[64, 64], vf=[64, 64]),
                activation_fn=torch.nn.Tanh, log_std_init=-1.2), **PPO_SETTINGS)
    with torch.no_grad():
        model.policy.action_net.weight.zero_()
        model.policy.action_net.bias.zero_()
    model.learn(total_timesteps=steps)
    model.save(checkpoint)
    vec.close()
    print(f'Trained {variant} on Newton: {model.num_timesteps:,} steps', flush=True)
    predictor = lambda obs: model.predict(obs, deterministic=True)[0]
    runner = NewtonAdvance(params, device=device)
    rows = []
    for scenario in protocol['scenarios']:
        for backend, advance in (('newton', runner), ('python', None)):
            trace, reason, reward = episode(scenario, variant, predictor, advance=advance)
            rows.append(dict(scenario=scenario['id'], group=scenario['group'], backend=backend,
                             method=variant, seed=seed, **score(trace, reason, reward, scenario)))
    pd.DataFrame(rows).to_csv(out / 'metrics.csv', index=False, lineterminator='\n')
    engine.dump(receipt, dict(variant=variant, seed=seed, steps=model.num_timesteps,
                policy_sha256=engine.sha(checkpoint), evaluation_rows=len(rows)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', choices=('compare', 'train'), nargs='?', default='compare')
    parser.add_argument('--data', type=Path, default=OUT)
    parser.add_argument('--device', default='cuda:0')
    parser.add_argument('--variant', choices=('ppo_current', 'ppo_history'), default='ppo_history')
    parser.add_argument('--seed', type=int, default=70)
    parser.add_argument('--steps', type=int, default=65_536)
    args = parser.parse_args()
    if args.stage == 'train':
        if args.steps <= 0 or args.steps % (PPO_SETTINGS['n_steps'] * N_ENVS):
            parser.error('--steps must be a positive multiple of 2048')
        train(args.data, args.variant, args.seed, args.steps, args.device)
    else:
        compare(args.data, args.data / 'newton', args.device)


if __name__ == '__main__':
    main()
