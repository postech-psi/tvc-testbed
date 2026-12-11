"""Train Soft Actor-Critic at 100 Hz with CUDA Newton and a GPU replay buffer."""

import argparse
import copy
import math
import time
from pathlib import Path

import numpy as np
import pandas as pd
import torch
from torch import nn
from torch.nn import functional as F

from .rate100 import OUTPUT as PPO, Newton100, fresh_scenarios, replay, verify_sources
from .run import engine, episode, global_path, read, score
from .task import DT, OBS_SIZE
from studies.attitude_learning.rl_recovery.newton_backend import NewtonAdvance


OUT = PPO.parent / 'newton_end_to_end_sac100_20261114'
DEVICE = 'cuda:0'
SEED = 603115
ENVS = 32_768
CYCLES = 1_536
INTERVAL = 256
COLLECT = 4
UPDATES = 16
BATCH = 8_192
CAPACITY = 8_388_608
GAMMA = .998
TAU = .005
TARGET_ENTROPY = -5.5
ALPHA_RANGE = (.0007, .025)
WARM_STEPS = 96


class PushTraining(Newton100):
    """Smooth half-sine force pulses with a stronger tail during SAC collection."""

    def reset(self, ids):
        super().reset(ids)
        if self.dense is None or not len(ids):
            return
        n = len(ids)
        uniform = lambda lo, hi: self._uniform(n, lo, hi)
        category = uniform(0., 1.)
        magnitude = torch.where(category < .14, 0., torch.where(category < .56, uniform(.55, 3.40), uniform(2.55, 5.85)))
        angle = uniform(-math.pi, math.pi)
        self.settings[ids, 6:9] = torch.stack((magnitude * angle.cos(), magnitude * angle.sin(), -.12 * magnitude), -1)
        self.settings[ids, 10] = uniform(.10, .25)
        self.settings[ids, 11] = uniform(.14, .24)


def mlp(dims):
    layers = []
    for i, (a, b) in enumerate(zip(dims[:-1], dims[1:], strict=True)):
        layers.append(nn.Linear(a, b))
        if i < len(dims)-2:
            layers.append(nn.ELU())
    return nn.Sequential(*layers)


def log_probability(raw, noise, log_std):
    gaussian = -.5 * noise.square() - log_std - .5 * math.log(2. * math.pi)
    jacobian = 2. * (math.log(2.) - raw - F.softplus(-2. * raw))
    return (gaussian - jacobian).sum(dim=-1)


class Actor(nn.Module):
    """Squashed Gaussian with the frozen observation scaling of the PPO teacher."""

    def __init__(self):
        super().__init__()
        self.mean = mlp([OBS_SIZE, 128, 128, 64, 4])
        self.log_std = nn.Parameter(torch.full((4,), -2.65))
        self.register_buffer('center', torch.zeros(OBS_SIZE))
        self.register_buffer('scale', torch.ones(OBS_SIZE))

    def forward(self, obs):
        return self.mean((obs - self.center) / self.scale).tanh()

    def sample(self, obs):
        loc = self.mean((obs - self.center) / self.scale)
        log_std = self.log_std.clamp(-4., -.5)
        noise = torch.randn_like(loc)
        raw = loc + noise * log_std.exp()
        return raw.tanh(), log_probability(raw, noise, log_std)


class TwinCritic(nn.Module):
    def __init__(self):
        super().__init__()
        self.first = mlp([OBS_SIZE+4, 256, 256, 128, 1])
        self.second = mlp([OBS_SIZE+4, 256, 256, 128, 1])

    def forward(self, normalized, action):
        x = torch.cat((normalized.clamp(-12., 12.), action), dim=-1)
        return self.first(x).squeeze(-1), self.second(x).squeeze(-1)


class Replay:
    """Ring of paired observations and actions. Updates sample it on-device."""

    def __init__(self, capacity, device=DEVICE):
        self.capacity = capacity
        self.rows = torch.empty((capacity, OBS_SIZE*2+6), dtype=torch.float32, device=device)
        self.available = torch.zeros((), device=device)
        self.cursor = 0
        self.count = 0

    def add(self, current, action, reward, successor, terminal):
        n = current.shape[0]
        if n > self.capacity:
            raise ValueError('The replay buffer must hold at least one batch')
        rows = torch.cat((current, action, successor, reward[:, None], terminal[:, None]), dim=-1)
        first = min(n, self.capacity-self.cursor)
        self.rows[self.cursor:self.cursor+first].copy_(rows[:first])
        self.rows[:n-first].copy_(rows[first:])
        self.cursor = (self.cursor+n) % self.capacity
        self.count = min(self.count+n, self.capacity)
        self.available.fill_(self.count)

    def sample(self, n):
        idx = (torch.rand(n, device=self.rows.device) * self.available).long().clamp_(max=self.capacity-1)
        x, a, y, r, done = self.rows[idx].split((OBS_SIZE, 4, OBS_SIZE, 1, 1), dim=-1)
        return x, a, y, r[:, 0], done[:, 0]


class SAC:
    def __init__(self, actor, replay_buffer):
        self.actor = actor
        self.critic = TwinCritic().to(DEVICE)
        self.target = copy.deepcopy(self.critic).requires_grad_(False)
        self.log_alpha = nn.Parameter(torch.tensor(math.log(.008), device=DEVICE))
        self.replay = replay_buffer
        self.actor_opt = torch.optim.Adam(actor.parameters(), lr=1.2e-4, fused=True, capturable=True)
        self.critic_opt = torch.optim.Adam(self.critic.parameters(), lr=2.5e-4, fused=True, capturable=True)
        self.alpha_opt = torch.optim.Adam([self.log_alpha], lr=1e-4, fused=True, capturable=True)
        self.graph = None

    def update(self):
        x, a, y, reward, done = self.replay.sample(BATCH)
        nx, ny = (x - self.actor.center) / self.actor.scale, (y - self.actor.center) / self.actor.scale
        with torch.no_grad():
            alpha = self.log_alpha.exp().clamp(*ALPHA_RANGE)
            next_action, next_logp = self.actor.sample(y)
            q1, q2 = self.target(ny, next_action)
            target = reward + GAMMA * (1. - done) * (torch.minimum(q1, q2) - alpha * next_logp)
        value1, value2 = self.critic(nx, a)
        critic_loss = F.mse_loss(value1, target) + F.mse_loss(value2, target)
        self.critic_opt.zero_grad(set_to_none=True)
        critic_loss.backward()
        nn.utils.clip_grad_norm_(self.critic.parameters(), 10.)
        self.critic_opt.step()
        self.critic.requires_grad_(False)
        action, logp = self.actor.sample(x)
        q1, q2 = self.critic(nx, action)
        actor_loss = (alpha * logp - torch.minimum(q1, q2)).mean()
        self.actor_opt.zero_grad(set_to_none=True)
        actor_loss.backward()
        nn.utils.clip_grad_norm_(self.actor.parameters(), 10.)
        self.actor_opt.step()
        self.critic.requires_grad_(True)
        alpha_loss = -(self.log_alpha * (logp.detach() + TARGET_ENTROPY)).mean()
        self.alpha_opt.zero_grad(set_to_none=True)
        alpha_loss.backward()
        self.alpha_opt.step()
        with torch.no_grad():
            self.log_alpha.clamp_(*(math.log(v) for v in ALPHA_RANGE))
            torch._foreach_lerp_(list(self.target.parameters()), list(self.critic.parameters()), TAU)
        return torch.stack((critic_loss.detach(), actor_loss.detach(), alpha, target.abs().mean()))

    def capture(self):
        self.graph = torch.cuda.CUDAGraph()
        stream = torch.cuda.Stream()
        stream.wait_stream(torch.cuda.current_stream())
        with torch.cuda.stream(stream):
            for _ in range(3):
                self.update()
        torch.cuda.current_stream().wait_stream(stream)
        with torch.cuda.graph(self.graph, stream=stream):
            self.metrics = self.update()


def init_actor(teacher):
    payload = torch.load(PPO / 'training/model_255.pt', map_location='cpu', weights_only=False)['actor_state_dict']
    actor = Actor().to(DEVICE)
    actor.mean.load_state_dict({key.removeprefix('mlp.'): val for key, val in payload.items() if key.startswith('mlp.')})
    actor.center.copy_(payload['obs_normalizer._mean'].flatten())
    actor.scale.copy_(payload['obs_normalizer._std'].flatten() + .01)
    test = torch.randn((8, OBS_SIZE), device=DEVICE) * .1
    with torch.no_grad():
        torch.testing.assert_close(actor.mean((test - actor.center) / actor.scale), teacher(test), rtol=2e-5, atol=2e-5)
    return actor


def collect(env, buffer, policy, current):
    with torch.no_grad():
        action = policy(current).clamp(-1., 1.)
        obs, reward, done, extras = env.step(action)
        successor = obs['policy']
        # Both timeout and a cutoff end this five-second training return.
        buffer.add(current, action, reward, successor, done)
    return successor, reward, done, extras


def warm_actor(env, buffer, actor, teacher, current):
    clone = torch.optim.Adam(actor.mean.parameters(), lr=3e-4, fused=True)
    for k in range(WARM_STEPS):
        with torch.no_grad():
            behavior = teacher if k < WARM_STEPS // 2 else actor
            current, _, _, _ = collect(env, buffer, behavior, current)
            inputs = buffer.sample(BATCH)[0]
            desired = teacher(inputs).clamp(-.995, .995)
        loss = F.mse_loss(actor(inputs), desired)
        clone.zero_grad(set_to_none=True)
        loss.backward()
        clone.step()
    print(f'PPO initialization: {env.total_decisions:,} training transitions, action MSE {loss.item():.5f}', flush=True)
    return current


def protocol(out, envs, cycles):
    ppo = read(PPO / 'protocol.json')
    selection = read(PPO / 'selection.json')
    assert selection['iteration'] == 255
    actor = PPO / selection['file']
    if engine.sha(actor) != selection['sha256']:
        raise RuntimeError('Saved PPO actor changed')
    sources = dict(ppo['source_sha256'])
    local = Path(__file__).resolve()
    files = [local, actor, PPO/'training/model_255.pt', PPO/'protocol.json', PPO/'selection.json',
             PPO/'previous_metrics.csv', PPO/'test_metrics.csv']
    sources.update({f.relative_to(engine.ROOT).as_posix(): engine.sha(f) for f in files})
    verify_sources(sources)
    candidates = [0, *range(INTERVAL, cycles, INTERVAL), cycles]
    validation = list(fresh_scenarios(40311023, 'validation'))
    test = list(fresh_scenarios(31620178, 'test'))
    for label, split in [('sac_validation', validation), ('sac_test', test)]:
        for idx, case in enumerate(split):
            case['id'] = f'{label}_{idx:02d}'
    data = dict(source_sha256=sources, production_sha256=engine.production_guard(), envs=envs, cycles=cycles,
                seed=SEED, period_s=DT, replay=CAPACITY, batch=BATCH, collect=COLLECT, updates=UPDATES,
                warm_steps=WARM_STEPS, candidates=candidates, gamma=GAMMA, tau=TAU, entropy=TARGET_ENTROPY,
                previous=ppo['previous'], ppo_test=ppo['test'], validation=validation, test=test,
                selection='Strong completions, all push completions, all completions, minimum peak error with 20 m for exits, latest cycle')
    path = out / 'protocol.json'
    if path.exists():
        if read(path) != data:
            raise RuntimeError('Saved SAC protocol differs')
    else:
        engine.dump(path, data)
    return data


def train(out, spec):
    torch.manual_seed(SEED)
    env = PushTraining(spec['envs'], SEED)
    teacher = torch.jit.load(str(PPO / read(PPO/'selection.json')['file']), map_location=DEVICE).eval()
    actor = init_actor(teacher)
    torch.set_float32_matmul_precision('high')
    buffer = Replay(CAPACITY)
    current = warm_actor(env, buffer, actor, teacher, env.get_observations()['policy'])
    learner = SAC(actor, buffer)
    learner.capture()
    path = out / 'training'
    path.mkdir(exist_ok=True)
    torch.save(actor.state_dict(), path / 'actor_0.pt')
    start = time.perf_counter()
    previous = env.total_decisions
    csv = path / 'progress.csv'
    rows = []
    for k in range(1, spec['cycles']+1):
        for _ in range(COLLECT):
            current, reward, done, extras = collect(env, buffer, lambda x: actor.sample(x)[0], current)
        for _ in range(UPDATES):
            learner.graph.replay()
        if k % 16 == 0 or k in spec['candidates']:
            metrics = learner.metrics.tolist()
            if not all(math.isfinite(v) for v in metrics):
                raise RuntimeError(f'Nonfinite SAC loss at cycle {k}')
            now = time.perf_counter()
            rate = (env.total_decisions-previous) / max(now-start, 1e-12)
            rows.append(dict(cycle=k, decisions=env.total_decisions, decisions_per_s=rate,
                             critic_loss=metrics[0], actor_loss=metrics[1], alpha=metrics[2], q_target_abs=metrics[3],
                             position_error=float(extras['log']['Metrics/position_error_m']),
                             episode_completion=float(extras['log']['Metrics/episode_completion'])))
            pd.DataFrame(rows).to_csv(csv, index=False, lineterminator='\n')
            print(f'Cycle {k}/{spec["cycles"]}: {env.total_decisions:,} decisions, {rate:,.0f}/s, '
                  f'critic {metrics[0]:.4f}, alpha {metrics[2]:.5f}, completion {rows[-1]["episode_completion"]:.3f}', flush=True)
            start, previous = now, env.total_decisions
        if k in spec['candidates']:
            torch.save(actor.state_dict(), path / f'actor_{k}.pt')
    engine.dump(out / 'training_complete.json', dict(decisions=env.total_decisions, gradient_updates=spec['cycles']*UPDATES+3,
                actor_hashes={str(k): engine.sha(path/f'actor_{k}.pt') for k in spec['candidates']}))


def rank(frame):
    return (int(frame.loc[frame.group.eq('strong'), 'complete'].sum()), int(frame.loc[frame.group.ne('quiet'), 'complete'].sum()),
            int(frame.complete.sum()), -float(frame.peak_xy_m.where(frame.complete, 20.).mean()))


def actor_for(path):
    actor = Actor()
    actor.load_state_dict(torch.load(path, map_location='cpu', weights_only=True))
    return actor.eval()


def summarize(out):
    rows = []
    for name in ('previous', 'ppo_test', 'test'):
        frame = pd.read_csv(out / f'{name}_metrics.csv')
        pushes = frame[~frame.group.isin(['quiet', 'primary', 'sensitivity', 'censored_stress'])]
        groups = [('all', frame), ('pushes', pushes), *list(frame.groupby('group', sort=False))]
        for group, data in groups:
            shared = data.groupby('scenario').complete.all()
            paired = data[data.scenario.isin(shared[shared].index)]
            for method, f in data.groupby('method'):
                m = paired[paired.method.eq(method)]
                rows.append(dict(split=name, group=group, method=method, cases=len(f), complete=int(f.complete.sum()),
                                 settled=int(f.settled.sum()), common=len(m), peak_drift_m=m.peak_xy_m.median(),
                                 final_drift_m=m.final_xy_m.median(), tilt_rms_deg=m.tilt_rms_deg.median()))
    pd.DataFrame(rows).to_csv(out / 'summary.csv', index=False, lineterminator='\n')


def evaluate(out, spec):
    receipt = read(out / 'training_complete.json')
    source = PPO / read(PPO/'selection.json')['file']
    ppo = torch.jit.load(str(source), map_location='cpu').eval()
    backend = NewtonAdvance(engine.archive.static_context()['p'])
    validation, rankings = [], []
    for cycle in spec['candidates']:
        path = out / 'training' / f'actor_{cycle}.pt'
        if engine.sha(path) != receipt['actor_hashes'][str(cycle)]:
            raise RuntimeError(f'Actor checkpoint changed at {cycle}')
        actor = actor_for(path)
        rows = []
        for case in spec['validation']:
            trace, reason, reward = replay(case, actor, backend)
            rows.append(dict(scenario=case['id'], group=case['group'], cycle=cycle, **score(trace, reason, reward, case)))
        frame = pd.DataFrame(rows)
        validation.append(frame)
        rankings.append((*rank(frame), cycle))
        print('SAC validation', rankings[-1], flush=True)
    pd.concat(validation).to_csv(out/'validation.csv', index=False, lineterminator='\n')
    selected = max(rankings)[-1]
    actor = actor_for(out/'training'/f'actor_{selected}.pt')
    export = out/'sac_actor.pt'
    torch.jit.script(actor).save(str(export))
    engine.dump(out/'selection.json', dict(cycle=selected, actor=export.name, actor_sha256=engine.sha(export), rankings=rankings))
    traces = out/'traces'
    traces.mkdir(exist_ok=True)
    for split in ('previous', 'ppo_test', 'test'):
        rows = []
        if split in ('previous', 'ppo_test'):
            # These are the exact same scenario runs. Their scores are frozen in the protocol.
            baseline = pd.read_csv(PPO / ('previous_metrics.csv' if split=='previous' else 'test_metrics.csv'))
            rows.extend(baseline[baseline.method.ne('ppo25')].to_dict('records'))
        for case in spec[split]:
            controllers = [('sac100', actor)] if split != 'test' else [('sac100', actor), ('ppo100', ppo), ('pid', None), ('eso', None)]
            for name, policy in controllers:
                trace, reason, reward = replay(case, policy, backend) if policy is not None else episode(case, name, advance=backend)
                trace.to_csv(traces/f'{case["id"]}__{name}.csv', index=False, lineterminator='\n')
                rows.append(dict(scenario=case['id'], group=case['group'], method=name, **score(trace, reason, reward, case)))
            print(f'{split}: {case["id"]}', flush=True)
        frame = pd.DataFrame(rows)
        assert len(frame) == len(spec[split])*4 and not frame.duplicated(['scenario', 'method']).any()
        frame.to_csv(out/f'{split}_metrics.csv', index=False, lineterminator='\n')
    summarize(out)
    verify_sources(spec['source_sha256'])
    engine.dump(out/'complete.json', dict(selected=selected, rows=sum(len(spec[name])*4 for name in ('previous','ppo_test','test')),
                  production_unchanged=engine.production_guard() == spec['production_sha256']))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', choices=('all', 'train', 'evaluate'))
    parser.add_argument('--envs', type=int, default=ENVS)
    parser.add_argument('--cycles', type=int, default=CYCLES)
    parser.add_argument('--out', type=Path, default=OUT)
    args = parser.parse_args()
    if args.envs < 1 or args.envs > CAPACITY or args.cycles < 1:
        parser.error('Invalid simulator batch or cycle count')
    torch.set_num_threads(1)
    torch.set_float32_matmul_precision('highest')
    root = global_path(args.out)
    data = protocol(root, args.envs, args.cycles)
    if args.stage in ('all', 'train') and not (root/'training_complete.json').exists():
        train(root, data)
    if args.stage in ('all', 'evaluate'):
        evaluate(root, data)


if __name__ == '__main__':
    main()
