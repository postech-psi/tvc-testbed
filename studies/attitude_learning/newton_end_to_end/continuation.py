"""Resume the best direct policy and measure incremental disturbance recovery."""

import argparse
import copy
import math
from pathlib import Path

import numpy as np
import pandas as pd
import torch
import warp as wp
from rsl_rl.runners import OnPolicyRunner

from .batch import CONTROL_PERIOD, QUEUE, SUBSTEP, NewtonTvc, rotate_inverse
from .run import CONFIG, OUT, engine, evaluate, global_path, read


OUTPUT = OUT.parent / 'newton_end_to_end_continuation_20261114'
START = OUT / 'seed_70'
SOURCE_SEED = 70
TRAIN_SEED = 890473
ITERATIONS = 224
ROLLOUT = 32


class RecoveryCurriculum(NewtonTvc):
    """Mix calm, moderate, and demanding states using U135 actuator prefixes."""

    def __init__(self, count, seed):
        self.continuation_ready = False
        super().__init__(count, seed)
        self.continuation_ready = True
        self.reset(torch.arange(count, device=self.device))

    def reset(self, ids):
        if not self.continuation_ready:
            return super().reset(ids)
        n = len(ids)
        if n == 0:
            return
        sample = lambda lo, hi: self._uniform(n, lo, hi)
        group = torch.multinomial(self.tensor([.16, .56, .28]), n, replacement=True, generator=self.generator)
        template = torch.randint(2, (n,), device=self.device, generator=self.generator)
        t = {key: value[template] for key, value in self.templates.items()}
        scale = self.tensor([.08, .45, 1.])[group]
        goal_height = sample(.62, 1.38)
        self.target[ids, 2] = goal_height
        position = self._gaussian(n, 3) * self.tensor([.25, .25, .10]) * scale[:, None]
        position[:, 2] += goal_height
        velocity = self._gaussian(n, 3) * self.tensor([.57, .57, .22]) * scale[:, None]
        quat = t['x'][:, [7, 8, 9, 6]].clone()
        quat[:, :2] += self._gaussian(n, 2) * (.09 * scale[:, None])
        quat[:, :2] *= .28 + .72 * scale[:, None]
        # Most starts are near the navigation heading, with rotated starts in every group.
        yaw = sample(-math.pi, math.pi) * torch.where(sample(0., 1.) < .25, 1., .16)
        s, c = torch.sin(.5 * yaw), torch.cos(.5 * yaw)
        a, b, z, w = quat.unbind(-1)
        quat = torch.nn.functional.normalize(torch.stack((c*a - s*b, c*b + s*a, c*z + s*w, c*w - s*z), -1), dim=-1)
        omega = t['x'][:, 10:13] + self._gaussian(n, 3) * (.48 * scale[:, None])
        self.pose[ids] = torch.cat((position, quat), dim=-1)
        inverse = torch.cat((-quat[:, :3], quat[:, 3:]), dim=-1)
        self.twist[ids] = torch.cat((velocity, rotate_inverse(inverse, omega)), dim=-1)
        self.episode_length_buf[ids] = 0
        self.terminated[ids] = 0
        self.voltage[ids] = torch.where(group == 2, sample(10.28, 11.18), sample(10.66, 11.75))
        self.thrust_scale[ids] = 1. + sample(-.045, .045) * scale
        self.noise[ids] = sample(0., .80)
        self.history[ids] = t['history']
        self.state[ids] = t['state']
        self.transport[ids] = t['transport']
        extra_delay = torch.where(group == 2, sample(.016, .042), sample(0., .018))
        delay = self.ring_delay + (extra_delay / SUBSTEP).round().long()
        gather = (self.slot[None, :] - QUEUE + delay[:, None]).clamp(0, self.ring_delay-1)
        self.rings[ids] = torch.gather(t['rings'], 1, gather[..., None].expand(-1, -1, 2))
        model = torch.randint(len(self.biases), (n,), device=self.device, generator=self.generator)
        angle = sample(-math.pi, math.pi)
        push = torch.where(group == 0, 0., torch.where(group == 1, sample(.45, 2.45), sample(1.75, 4.4)))
        lever = self.lever * torch.where(group == 2, sample(.53, .90), sample(.76, 1.08))
        self.settings[ids] = torch.cat((t['force'], self.biases[model],
            torch.stack((push * torch.cos(angle), push * torch.sin(angle), -.12 * push, sample(.20, 1.15),
                         sample(.13, .26), sample(.16, .26), lever, delay, sample(.85, 1.14)), -1)), dim=-1)

    def step(self, actions):
        """Reward sustained control, with extra weight on tilt and angular braking."""
        self.total_decisions += self.num_envs
        issued, physical, _, _ = self.maps.decode(actions, self.voltage)
        self.command[:, :2] = issued[:, 2:]
        self.command[:, 2] = physical[:, 0] * self.thrust_scale
        self.command[:, 3] = physical[:, 1]
        change = (issued - self.history[:, 0]) / self.tensor([.16, .16, .12, .12])
        self.history = torch.cat((issued[:, None], self.history[:, :-1]), dim=1)
        self.terminated.zero_()
        wp.capture_launch(self.graph)
        self.episode_length_buf += 1
        timeout = self.episode_length_buf >= self.max_episode_length
        x = self._state()
        error = x[:, :3] - self.target
        tilt = (1. - 2. * x[:, 7:9].square().sum(-1)).clamp(-1., 1.).acos()
        terminal = self.terminated.bool() | ~torch.isfinite(x).all(-1)
        cost = (.70 * (error[:, :2] / .65).square().sum(-1) + 1.5 * (error[:, 2] / .27).square()
                + .5 * (x[:, 3:5] / .85).square().sum(-1) + .25 * (x[:, 5] / .5).square()
                + 1.15 * (tilt / .27).square() + .13 * (x[:, 10:12] / 1.4).square().sum(-1)
                + .035 * x[:, 12].square() + .014 * change.square().sum(-1))
        reward = CONTROL_PERIOD * (.38 + .90 * torch.exp(-.40 * cost) - .065 * cost.clamp(max=16.)) - 3.5 * terminal
        dones = terminal | timeout
        monitor = {'Metrics/tilt_deg': torch.rad2deg(tilt).mean().detach(),
                   'Metrics/position_error_m': error.norm(dim=-1).mean().detach(),
                   'Metrics/window_completion': (timeout & ~terminal).sum() / dones.sum().clamp(min=1)}
        self.reset(dones.nonzero(as_tuple=True)[0])
        return self.get_observations(), torch.nan_to_num(reward, nan=-3.5), dones, {
            'time_outs': timeout & ~terminal, 'log': monitor}


def continuation_protocol(out, count, iterations):
    prior = read(OUT / 'protocol.json')
    sources = dict(prior['source_sha256'])
    source = Path(__file__).resolve()
    sources[source.relative_to(engine.ROOT).as_posix()] = engine.sha(source)
    for name, digest in sources.items():
        if engine.sha(engine.ROOT / name) != digest:
            raise RuntimeError(f'Prior or continuation source changed: {name}')
    checkpoint = START / read(START / 'complete.json')['training_checkpoint']
    origin = read(START / 'complete.json')
    if engine.sha(START / 'actor.pt') != origin['actor_sha256']:
        raise RuntimeError('Seed 70 export does not match the original receipt')
    config = copy.deepcopy(CONFIG)
    config.update(num_steps_per_env=ROLLOUT, save_interval=32)
    config['algorithm'] = dict(config['algorithm'], learning_rate=2.2e-4, schedule='adaptive', desired_kl=.009,
                               entropy_coef=.0006, num_mini_batches=16, num_learning_epochs=4)
    protocol = dict(prior, source_sha256=sources, production_sha256=engine.production_guard(),
                    seeds=[SOURCE_SEED], continuation_rng=TRAIN_SEED, iterations=iterations, num_envs=count,
                    runner=config, initial_actor_sha256=origin['actor_sha256'],
                    source_checkpoint=checkpoint.relative_to(engine.ROOT).as_posix(),
                    source_checkpoint_sha256=engine.sha(checkpoint),
                    selection='Final policy only. Original holdout already seen for starting-policy selection.',
                    optimizer='Fresh Adam; load actor and normalization, initialize critic for new reward.',
                    curriculum='16% quiet, 56% moderate, 28% longer-delay and stronger push. U135 templates only.')
    if (out / 'protocol.json').exists():
        if read(out / 'protocol.json') != protocol:
            raise RuntimeError('Continuation differs from the saved protocol')
    else:
        engine.dump(out / 'protocol.json', protocol)
    return protocol


def train(out, protocol):
    path = out / 'seed_70'
    if (path / 'complete.json').exists():
        if engine.sha(path / 'actor.pt') != read(path / 'complete.json')['actor_sha256']:
            raise RuntimeError('Completed actor hash mismatch')
        return
    torch.manual_seed(TRAIN_SEED)
    env = RecoveryCurriculum(protocol['num_envs'], TRAIN_SEED)
    runner = OnPolicyRunner(env, copy.deepcopy(protocol['runner']), log_dir=str(path), device=env.device)
    source = engine.ROOT / protocol['source_checkpoint']
    if engine.sha(source) != protocol['source_checkpoint_sha256']:
        raise RuntimeError('Starting checkpoint changed')
    runner.load(str(source), load_cfg={'actor': True}, map_location=env.device)
    runner.alg.eval_mode()
    original = torch.jit.load(str(START / 'actor.pt'), map_location='cpu').eval()
    with torch.no_grad():
        sample = env.get_observations()[:8]
        actual = runner.alg.get_policy()(sample).cpu()
        torch.testing.assert_close(actual, original(sample['policy'].cpu()), atol=2e-5, rtol=2e-5)
    torch.set_float32_matmul_precision('high')
    runner.learn(protocol['iterations'])
    runner.export_policy_to_jit(str(path), filename='actor.pt')
    engine.dump(path / 'complete.json', dict(seed=SOURCE_SEED, decisions=env.total_decisions,
                actor_sha256=engine.sha(path / 'actor.pt'), training_checkpoint=f'model_{runner.current_learning_iteration}.pt'))
    print(f'Continuation completed {env.total_decisions:,} additional Newton decisions.', flush=True)


def paired_comparison(out):
    initial = pd.read_csv(OUT / 'metrics.csv').query('method == "direct_ppo" and seed == 70')
    scores = pd.read_csv(out / 'metrics.csv')
    continuation = scores[scores.method.eq('direct_ppo')]
    paired = initial.merge(continuation, on=['scenario', 'group'], suffixes=('_initial', '_continued'), validate='one_to_one')
    paired.to_csv(out / 'initial_vs_continued.csv', index=False, lineterminator='\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', choices=('all', 'train', 'evaluate'))
    parser.add_argument('--envs', type=int, required=True)
    parser.add_argument('--iterations', type=int, default=ITERATIONS)
    parser.add_argument('--out', type=Path, default=OUTPUT)
    args = parser.parse_args()
    if args.envs < 1 or args.iterations < 1:
        parser.error('Environment count and iterations must be positive')
    torch.set_num_threads(1)
    out = global_path(args.out)
    protocol = continuation_protocol(out, args.envs, args.iterations)
    if args.stage in ('all', 'train'):
        train(out, protocol)
    if args.stage in ('all', 'evaluate'):
        evaluate(out, protocol)
        paired_comparison(out)


if __name__ == '__main__':
    main()
