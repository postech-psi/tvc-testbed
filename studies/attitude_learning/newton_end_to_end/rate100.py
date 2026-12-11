"""Fine-tune the four-output actor at the flight controller's 100 Hz rate."""

import argparse
import copy
import math
from collections import deque
from pathlib import Path

import numpy as np
import pandas as pd
import torch
import warp as wp
from rsl_rl.runners import OnPolicyRunner
from tensordict import TensorDict

from .batch import QUEUE, SUBSTEPS, actuator_wrench, check_domain, training_templates
from .continuation import OUTPUT as START, RecoveryCurriculum
from .run import CONFIG, OUT, engine, episode, global_path, read, score
from .task import DT, MOTOR_MAX, SUBSTEP, DirectRecovery, observation
from studies.attitude_learning.rl_recovery.newton_backend import NewtonAdvance


OUTPUT = OUT.parent / 'newton_end_to_end_100hz_20261114'
SEED = 490811
ENVIRONMENTS = 131_072
ITERATIONS = 256
ROLLOUT = 32
HISTORY_TICKS = 16
HISTORY_OFFSETS = (0, 4, 8, 12)
CHECKPOINTS = (64, 128, 192)


def dense_prefix(case):
    rows = case['ctx']['d']
    times = rows.arm_s.to_numpy()
    taps = (case['origin'] - DT * (1 + np.arange(HISTORY_TICKS)))
    keys = np.minimum(case['origin_index'] - 1, np.searchsorted(times, taps, side='right') - 1)
    sample = rows.iloc[keys]
    return np.column_stack((sample.motor_a, sample.motor_b, np.radians(sample.gimbal_inner_deg),
                            np.radians(sample.gimbal_outer_deg)))


class Newton100(RecoveryCurriculum):
    """Use five Newton substeps per policy decision and retain command age in seconds."""

    def __init__(self, count, seed=SEED):
        self.control_count = 0
        self.phase = 0
        self.dense = None
        super().__init__(count, seed)
        self.cfg['control_dt'] = DT
        self.max_episode_length = round(5. / DT)
        self.dense = self.tensor([dense_prefix(case) for case in training_templates()])
        self.history_dense = self.zeros(count, HISTORY_TICKS, 4)
        self.noise_scale = self.tensor([.008, .008, .012, .012, .012, .017])
        self.command_scale = self.tensor([.16, .16, .12, .12])
        self.graphs = [self.graph]
        for phase in (1, 2, 3):
            self.phase = phase
            with wp.ScopedCapture(device=self.device) as capture:
                self._advance()
            self.graphs.append(capture.graph)
        self.reset(torch.arange(count, device=self.device))

    def _advance(self):
        if not hasattr(self, 'clock'):
            self.clock = torch.zeros_like(self.episode_length_buf)
            self.clock_arg = wp.from_torch(self.clock)
        args = self.kernel_args.copy()
        args[4] = self.clock_arg
        a, b = self.a, self.b
        for sub in range(SUBSTEPS):
            wp.launch(actuator_wrench, self.num_envs, [a.body_q, a.body_f, *args,
                      self.phase * SUBSTEPS + sub], device=self.device)
            self.solver.step(a, b, None, None, SUBSTEP)
            a, b = b, a
        wp.launch(check_domain, self.num_envs, [a.body_q, self.feet, self.terminal_flag], device=self.device)
        wp.copy(self.a.body_q, a.body_q)
        wp.copy(self.a.body_qd, a.body_qd)

    def reset(self, ids):
        super().reset(ids)
        if self.dense is None or not len(ids):
            return
        n = len(ids)
        sample = lambda lo, hi: self._uniform(n, lo, hi)
        key = (self.history[ids, 0, None] - self.templates['history'][None, :, 0]).square().sum(-1).argmin(-1)
        self.history_dense[ids] = self.dense[key]
        # Anchor the inherited per-episode queues to the shared absolute substep index.
        shift = (self.control_count * SUBSTEPS) % QUEUE
        self.transport[ids] = torch.roll(self.transport[ids], shift, dims=1)
        self.rings[ids] = torch.roll(self.rings[ids], shift, dims=1)
        category = sample(0., 1.)
        near = category < .14
        severe = category >= .64
        amplitude = torch.where(near, 0., torch.where(severe, sample(2.65, 5.55), sample(.55, 3.35)))
        angle = sample(-math.pi, math.pi)
        self.settings[ids, 6:9] = torch.stack((amplitude * angle.cos(), amplitude * angle.sin(), -.12 * amplitude), -1)
        self.settings[ids, 9] = self.control_count * DT + sample(.16, .95)
        self.settings[ids, 10] = sample(.12, .245)
        self.settings[ids, 11] = torch.where(severe, sample(.155, .24), sample(.14, .20))

    def get_observations(self):
        x = self._state()
        x[:, :6] += self.noise[:, None] * self._gaussian(self.num_envs, 6) * self.noise_scale
        x[:, 10:13] += self.noise[:, None] * .006 * self._gaussian(self.num_envs, 3)
        features = observation(x, self.target, self.voltage, self.history_dense[:, HISTORY_OFFSETS])
        return TensorDict({'policy': features}, batch_size=[self.num_envs])

    def step(self, actions):
        issued, wrench, _, _ = self.maps.decode(actions, self.voltage)
        self.command[:, :2] = issued[:, 2:]
        self.command[:, 2] = wrench[:, 0] * self.thrust_scale
        self.command[:, 3] = wrench[:, 1]
        change = (issued - self.history_dense[:, 0]) / self.command_scale
        self.history_dense = torch.cat((issued[:, None], self.history_dense[:, :-1]), dim=1)
        self.terminated.zero_()
        self.clock.fill_(self.control_count // 4)
        wp.capture_launch(self.graphs[self.control_count % 4])
        self.control_count += 1
        self.total_decisions += self.num_envs
        self.episode_length_buf += 1
        timeout = self.episode_length_buf >= self.max_episode_length
        x = self._state()
        error = x[:, :3] - self.target
        tilt = (1. - 2. * x[:, 7:9].square().sum(-1)).clamp(-1., 1.).acos()
        terminal = self.terminated.bool() | ~torch.isfinite(x).all(-1)
        cost = (1.45 * (error[:, :2] / .65).square().sum(-1) + 1.15 * (x[:, 3:5] / .85).square().sum(-1)
                + 1.25 * (error[:, 2] / .27).square() + .30 * (x[:, 5] / .55).square()
                + 1.05 * (tilt / .27).square() + .16 * (x[:, 10:12] / 1.4).square().sum(-1)
                + .035 * x[:, 12].square() + .025 * change.square().sum(-1))
        reward = DT * (1.25 * torch.exp(-.30 * cost) + .30 - .075 * cost.clamp(max=14.)) - 4. * terminal
        dones = terminal | timeout
        logs = {'Metrics/tilt_deg': torch.rad2deg(tilt).mean(), 'Metrics/position_error_m': error.norm(dim=-1).mean(),
                'Metrics/episode_completion': (timeout & ~terminal).sum() / dones.sum().clamp(min=1)}
        self.reset(dones.nonzero(as_tuple=True)[0])
        return self.get_observations(), torch.nan_to_num(reward, nan=-4.), dones, {'time_outs': timeout & ~terminal, 'log': logs}


class Direct100(DirectRecovery):
    """Same replay plant and scores, with one state update and command every 10 ms."""

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed, options=options)
        self.issued_history = deque(dense_prefix(self.case)[::-1], maxlen=HISTORY_TICKS)
        return self._observation(), {}

    def _observation(self):
        if self.issued_history is None or len(self.issued_history) < HISTORY_TICKS:
            return super()._observation()
        history = np.stack([self.issued_history[-1 - k] for k in HISTORY_OFFSETS])
        return observation(torch.as_tensor(self.observed, dtype=torch.float32), torch.as_tensor(self.target, dtype=torch.float32),
                           torch.as_tensor(self.voltage, dtype=torch.float32), torch.as_tensor(history, dtype=torch.float32)).numpy()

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
        m = self._tick()
        self.trace.append(m)
        if not np.isfinite(self.x).all():
            self.reason = 'nonfinite'
        elif m['clearance_m'] <= 0.:
            self.reason = 'ground_proxy'
        elif m['tilt_deg'] >= 45.:
            self.reason = 'tilt45'
        terminal = self.reason != 'window_end'
        cost = ((m['xy_m'] / .6)**2 + .35 * (m['speed_mps'] / .6)**2 + 2. * (max(0., -m['height_error_m']) / .25)**2
                + .5 * (m['tilt_deg'] / 12.)**2 + .12 * (m['gimbal_limit'] + m['thrust_limit']))
        reward = -15. if terminal else DT * (1. - min(cost, 15.))
        return self._observation(), reward, terminal, self.tick >= self.duration and not terminal, {'reason': self.reason}


def fresh_scenarios(seed, split):
    rng = np.random.default_rng(seed)
    groups = ('moderate', 'long_delay', 'strong', 'quiet')
    for index, group in enumerate(groups * (5 if split == 'validation' else 10)):
        severe = group == 'strong'
        long = group == 'long_delay'
        quiet = group == 'quiet'
        uniform = lambda lo, hi: float(rng.uniform(lo, hi))
        yield dict(id=f'{split}_{index:02d}', group=group, template=int(rng.integers(2)), duration=4.5,
                   height=uniform(.68, 1.26), attitude_scale=0. if quiet else uniform(.30, 1.12),
                   model=int(rng.integers(3)), voltage=uniform(10.24, 10.68) if long else uniform(10.62, 11.47),
                   extra_delay_s=uniform(.026, .050) if long else uniform(0., .033),
                   lever_scale=uniform(.52, .85) if long else uniform(.70, 1.05),
                   servo_scale=uniform(.80, 1.16), thrust_scale=uniform(.945, 1.035),
                   direction=uniform(-math.pi, math.pi), push_n=0. if quiet else uniform(3.75, 5.65) if severe else uniform(.9, 3.45),
                   push_duration=uniform(.11, .25), push_start=uniform(.30, .96), push_arm_m=uniform(.145, .235),
                   noise=uniform(.25, .9), noise_seed=int(rng.integers(2**31)))


def config():
    cfg = copy.deepcopy(CONFIG)
    cfg.update(num_steps_per_env=ROLLOUT, save_interval=64)
    cfg['algorithm'].update(learning_rate=1.8e-4, schedule='adaptive', desired_kl=.008, gamma=.998,
                            lam=.985, entropy_coef=.0006, num_mini_batches=16, num_learning_epochs=4)
    return cfg


def protocol(out, num_envs, iterations):
    before = read(START / 'protocol.json')
    receipt = read(START / 'complete.json')['policies'][0]
    source = START / 'seed_70' / receipt['training_checkpoint']
    actor = START / 'seed_70/actor.pt'
    if engine.sha(actor) != receipt['actor_sha256']:
        raise RuntimeError('Source actor does not match the continuation receipt')
    sources = dict(before['source_sha256'])
    local = Path(__file__).resolve()
    sources[local.relative_to(engine.ROOT).as_posix()] = engine.sha(local)
    verify_sources(sources)
    data = dict(source_sha256=sources, production_sha256=engine.production_guard(),
                checkpoint=source.relative_to(engine.ROOT).as_posix(),
                checkpoint_sha256=engine.sha(source), actor_sha256=engine.sha(actor), runner=config(),
                envs=num_envs, updates=iterations, seed=SEED, period_s=DT,
                candidates=[i for i in CHECKPOINTS if i < iterations-1] + [iterations-1],
                validation=list(fresh_scenarios(1929101, 'validation')), test=list(fresh_scenarios(71232401, 'test')),
                previous=before['scenarios'], checkpoint_selection='Validation push completions, all completions, mean penalized drift, final iteration tie-break')
    path = out / 'protocol.json'
    if path.exists():
        if read(path) != data:
            raise RuntimeError('Saved 100 Hz protocol differs')
    else:
        engine.dump(path, data)
    return data


def verify_sources(sources):
    for name, digest in sources.items():
        if engine.sha(engine.ROOT / name) != digest:
            raise RuntimeError(f'Frozen input changed: {name}')


def train(out, spec):
    torch.manual_seed(SEED)
    env = Newton100(spec['envs'])
    path = out / 'training'
    runner = OnPolicyRunner(env, config(), log_dir=str(path), device=env.device)
    checkpoint = engine.ROOT / spec['checkpoint']
    if engine.sha(checkpoint) != spec['checkpoint_sha256']:
        raise RuntimeError('Source checkpoint changed')
    runner.load(str(checkpoint), load_cfg={'actor': True}, map_location=env.device)
    runner.alg.eval_mode()
    original = torch.jit.load(str(START / 'seed_70/actor.pt'), map_location='cpu').eval()
    with torch.inference_mode():
        obs = env.get_observations()[:12]
        torch.testing.assert_close(runner.alg.get_policy()(obs).cpu(), original(obs['policy'].cpu()), rtol=2e-5, atol=2e-5)
    torch.set_float32_matmul_precision('high')
    runner.learn(spec['updates'])
    engine.dump(out / 'training_complete.json', dict(decisions=env.total_decisions, updates=spec['updates']))


def replay(case, actor, backend):
    task = Direct100(case, backend)
    obs, _ = task.reset()
    reward = 0.
    with torch.inference_mode():
        while True:
            action = actor(torch.from_numpy(obs)[None])[0].numpy()
            obs, gained, terminal, timeout, info = task.step(action)
            reward += gained
            if terminal or timeout:
                return pd.DataFrame(task.trace), info['reason'], reward


def validation_score(frame):
    pushes = frame[frame.group.ne('quiet')]
    penalized = frame.peak_xy_m.where(frame.complete, 20.)
    return int(pushes.complete.sum()), int(frame.complete.sum()), -float(penalized.mean())


def evaluate(out, spec):
    path = out / 'training'
    # RSL-RL checkpoints are recorded after their zero-based logged update.
    torch.manual_seed(SEED)
    model = OnPolicyRunner(Newton100(32), config(), device='cuda:0')
    backend = NewtonAdvance(engine.archive.static_context()['p'])
    parts, ranking = [], []
    for iteration in spec['candidates']:
        checkpoint = path / f'model_{iteration}.pt'
        model.load(str(checkpoint), load_cfg={'actor': True}, map_location='cuda:0')
        actor_path = out / f'actor_{iteration}.pt'
        model.export_policy_to_jit(str(out), filename=actor_path.name)
        actor = torch.jit.load(str(actor_path), map_location='cpu').eval()
        rows = []
        for case in spec['validation']:
            trace, reason, reward = replay(case, actor, backend)
            rows.append(dict(scenario=case['id'], group=case['group'], iteration=iteration, **score(trace, reason, reward, case)))
        frame = pd.DataFrame(rows)
        parts.append(frame)
        rank = validation_score(frame)
        ranking.append((*rank, iteration))
        print(f'Checkpoint {iteration}: {rank}', flush=True)
    pd.concat(parts).to_csv(out / 'validation.csv', index=False, lineterminator='\n')
    selected = max(ranking)[-1]
    actor_path = out / f'actor_{selected}.pt'
    engine.dump(out / 'selection.json', dict(iteration=selected, file=actor_path.name, sha256=engine.sha(actor_path), rankings=ranking))
    actor = torch.jit.load(str(actor_path), map_location='cpu').eval()
    prior = torch.jit.load(str(START / 'seed_70/actor.pt'), map_location='cpu').eval()
    traces = out / 'traces'
    traces.mkdir(exist_ok=True)
    for split in ('previous', 'test'):
        rows = []
        for case in spec[split]:
            for name in ('pid', 'eso', 'ppo25', 'ppo100'):
                if name == 'ppo100':
                    trace, reason, reward = replay(case, actor, backend)
                elif name == 'ppo25':
                    from .run import direct_episode
                    trace, reason, reward = direct_episode(case, prior, backend)
                else:
                    trace, reason, reward = episode(case, name, advance=backend)
                trace.to_csv(traces / f'{case["id"]}__{name}.csv', index=False, lineterminator='\n')
                rows.append(dict(scenario=case['id'], group=case['group'], method=name, **score(trace, reason, reward, case)))
            print(f'{split}: {case["id"]}', flush=True)
        pd.DataFrame(rows).to_csv(out / f'{split}_metrics.csv', index=False, lineterminator='\n')
    old = pd.read_csv(START / 'metrics.csv').assign(method=lambda frame: frame.method.replace({'direct_ppo': 'ppo25'}))
    previous = pd.read_csv(out / 'previous_metrics.csv')
    matched = old.merge(previous, on=['scenario', 'method'], suffixes=('_old', ''), validate='one_to_one')
    if len(matched) != 3 * len(spec['previous']) or not matched.exit_reason.eq(matched.exit_reason_old).all():
        raise RuntimeError('Prior checkpoint or baseline exits changed')
    if not np.allclose(matched.peak_xy_m, matched.peak_xy_m_old, atol=1e-7, rtol=0.):
        raise RuntimeError('Prior checkpoint or baseline errors changed')
    verify_sources(spec['source_sha256'])
    engine.dump(out / 'complete.json', dict(selected=selected, evaluation_rows=(len(spec['previous'])+len(spec['test']))*4,
                matched_previous=len(matched), production_unchanged=engine.production_guard() == spec['production_sha256']))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', choices=('train', 'evaluate', 'all'))
    parser.add_argument('--envs', type=int, default=ENVIRONMENTS)
    parser.add_argument('--iterations', type=int, default=ITERATIONS)
    parser.add_argument('--out', type=Path, default=OUTPUT)
    args = parser.parse_args()
    torch.set_num_threads(1)
    root = global_path(args.out)
    data = protocol(root, args.envs, args.iterations)
    if args.stage in ('train', 'all') and not (root / 'training_complete.json').exists():
        train(root, data)
    if args.stage in ('evaluate', 'all'):
        evaluate(root, data)


if __name__ == '__main__':
    main()
