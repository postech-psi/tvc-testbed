"""Train 100 Hz direct and braking-reference PPO with a distance-sensitive reward."""

import argparse
import copy
import math
from pathlib import Path

import numpy as np
import torch
import warp as wp
from rsl_rl.runners import OnPolicyRunner
from tensordict import TensorDict

from .braking_inner import BatchedInner, TARGET_RESIDUAL, TARGET_SLEW, TILT_CAP
from .rate100 import Newton100, OUTPUT as PREVIOUS, HISTORY_OFFSETS, fresh_scenarios, verify_sources
from .run import CONFIG, engine, global_path, read
from .task import DT, observation


OUT = PREVIOUS.parent / 'newton_brake_return_v2_20261114'
SEEDS = {'direct': 392745, 'braking': 894727}
ITERATIONS = 192
ENVS = 98_304
SAVE = 48


def pseudo_huber(squared):
    return 2. * ((1. + squared).sqrt() - 1.)


def recovery_potential(err, speed):
    return .48 * pseudo_huber(err.square().sum(-1) / .75**2) + .62 * pseudo_huber(speed.square().sum(-1) / .90**2)


def recovery_reward(error, velocity, tilt, rates, change, before, terminal, timeout, remaining):
    pos2 = error[:, :2].square().sum(-1)
    speed2 = velocity[:, :2].square().sum(-1)
    outward = (error[:, :2]*velocity[:, :2]).sum(-1).clamp_min(0.) / pos2.sqrt().clamp_min(.10)
    loss = (1.50*pseudo_huber(pos2/.65**2) + 1.20*pseudo_huber(speed2/.75**2)
            + .80*pseudo_huber((outward/.65).square()) + .70*pseudo_huber((error[:, 2]/.22).square())
            + .22*pseudo_huber((velocity[:, 2]/.50).square()) + .80*pseudo_huber((tilt/.25).square())
            + .11*pseudo_huber(rates[:, :2].square().sum(-1)/1.5**2) + .016*rates[:, 2].square()
            + .018*change.square().sum(-1))
    settled = ((pos2 <= .35**2) & (speed2 <= .25**2) & (error[:, 2].abs() <= .15)
               & (velocity[:, 2].abs() <= .18) & (tilt <= math.radians(8.)))
    potential = recovery_potential(error[:, :2], velocity[:, :2])
    # End-of-window cost makes the final position and speed matter after braking.
    reward = DT*(.20+1.10*settled-loss) + .12*(before-potential)
    reward -= timeout * (.85*potential + 1.0*~settled)
    # Charge the unused interval at a cost above ordinary sustained tracking error.
    reward -= terminal * (25. + remaining*(42. + .55*loss) + 1.5*potential)
    return torch.nan_to_num(reward, nan=-35., posinf=-35., neginf=-35.), settled


class ReturnTraining(Newton100):
    def __init__(self, count, mode, seed):
        self.braking = None
        super().__init__(count, seed)
        self.num_actions = 2 if mode == 'braking' else 4
        self.max_episode_length = 600
        self.prior_potential = self.zeros(count)
        self.measured = None
        self.braking = BatchedInner(self) if mode == 'braking' else None
        self.reset(torch.arange(count, device=self.device))

    def reset(self, ids):
        super().reset(ids)
        if self.dense is None or not len(ids):
            return
        n = len(ids)
        sample = lambda lo, hi: self._uniform(n, lo, hi)
        kind = sample(0., 1.)
        quiet = kind < .13
        strong = kind >= .60
        # Mix longer horizontal impulse, short high-force taps and no-push stabilization.
        strength = torch.where(quiet, 0., torch.where(strong, sample(2.9, 5.8), sample(.65, 3.25)))
        angle = sample(-math.pi, math.pi)
        self.settings[ids, 6:9] = torch.stack((strength*angle.cos(), strength*angle.sin(), -.12*strength), -1)
        self.settings[ids, 10] = torch.where(strong, sample(.13, .27), sample(.11, .25))
        self.settings[ids, 11] = sample(.135, .23)
        if hasattr(self, 'prior_potential'):
            pos = self.pose[ids, :2] - self.target[ids, :2]
            self.prior_potential[ids] = recovery_potential(pos, self.twist[ids, :2])
        if self.braking is not None:
            key = (self.history[ids, 0, None] - self.templates['history'][None, :, 0]).square().sum(-1).argmin(-1)
            self.braking.reset(ids, key)

    def get_observations(self):
        # The attitude loop uses the same noisy estimated state as the actor.
        state = self._state()
        state[:, :6] += self.noise[:, None]*self._gaussian(self.num_envs, 6)*self.noise_scale
        state[:, 10:13] += self.noise[:, None]*.006*self._gaussian(self.num_envs, 3)
        self.measured = state
        features = observation(state, self.target, self.voltage, self.history_dense[:, HISTORY_OFFSETS])
        return TensorDict({'policy': features}, batch_size=[self.num_envs])

    def step(self, actions):
        if self.braking is None:
            issued, wrench, _, _ = self.maps.decode(actions, self.voltage)
        else:
            issued, thrust, torque = self.braking.command(self.measured, self.target, actions, self.history_dense[:, 0, 2:])
            ref_voltage = self.maps.voltage_reference(issued[:, :2])
            thrust = (thrust + self.maps.voltage_slope*(self.voltage-ref_voltage)).clamp_min(0.)
            wrench = torch.stack((thrust, torque), -1)
        self.command[:, :2] = issued[:, 2:]
        self.command[:, 2] = wrench[:, 0]*self.thrust_scale
        self.command[:, 3] = wrench[:, 1]
        change = (issued-self.history_dense[:, 0]) / self.command_scale
        self.history_dense = torch.cat((issued[:, None], self.history_dense[:, :-1]), 1)
        self.terminated.zero_()
        self.clock.fill_(self.control_count//4)
        wp.capture_launch(self.graphs[self.control_count % 4])
        self.control_count += 1
        self.total_decisions += self.num_envs
        self.episode_length_buf += 1
        x = self._state()
        error = x[:, :3]-self.target
        tilt = (1.-2.*x[:, 7:9].square().sum(-1)).clamp(-1., 1.).acos()
        terminal = self.terminated.bool() | ~torch.isfinite(x).all(-1)
        timeout = (self.episode_length_buf >= self.max_episode_length) & ~terminal
        remaining = (self.max_episode_length-self.episode_length_buf).clamp_min(0)*DT
        reward, near = recovery_reward(error, x[:, 3:6], tilt, x[:, 10:13], change,
                                       self.prior_potential, terminal, timeout, remaining)
        self.prior_potential = recovery_potential(error[:, :2], x[:, 3:5])
        done = terminal | timeout
        logs = {'Metrics/position_error_m': error[:, :2].norm(dim=-1).mean(),
                'Metrics/return_at_horizon': (timeout & near).sum()/timeout.sum().clamp(min=1),
                'Metrics/survival': timeout.sum()/done.sum().clamp(min=1)}
        self.reset(done.nonzero(as_tuple=True)[0])
        # End-of-window position and speed are part of the training objective.
        return self.get_observations(), reward, done, {'log': logs}


def evaluation_cases(seed, split, copies):
    rng = np.random.default_rng(seed + 137)
    cases = list(fresh_scenarios(seed, 'test'))
    keep = [case for case in cases if case['group'] != 'quiet'][:copies*3]
    for k, case in enumerate(keep):
        case['id'] = f'{split}_{k:02d}'
        if case['group'] == 'strong':
            case['push_n'] = float(rng.uniform(3.6, 5.85))
    return keep


def config(mode):
    cfg = copy.deepcopy(CONFIG)
    cfg.update(num_steps_per_env=48, save_interval=SAVE)
    cfg['algorithm'].update(learning_rate=1.6e-4 if mode == 'direct' else 2.4e-4,
                            desired_kl=.007, gamma=.998, lam=.987, entropy_coef=.0005,
                            num_mini_batches=16, num_learning_epochs=4)
    cfg['actor']['distribution_cfg'].update(init_std=.14 if mode == 'braking' else .17)
    return cfg


def protocol(out, count, updates):
    old = read(PREVIOUS/'protocol.json')
    source = read(PREVIOUS/'selection.json')
    sources = dict(old['source_sha256'])
    paths = [Path(__file__).resolve(), Path(__file__).with_name('braking_inner.py'), PREVIOUS/'protocol.json',
             PREVIOUS/'previous_metrics.csv', PREVIOUS/'test_metrics.csv', PREVIOUS/source['file'],
             PREVIOUS/'training'/f'model_{source["iteration"]}.pt']
    sources.update({p.relative_to(engine.ROOT).as_posix(): engine.sha(p) for p in paths})
    if sources[(PREVIOUS/source['file']).relative_to(engine.ROOT).as_posix()] != source['sha256']:
        raise RuntimeError('Saved 100 Hz actor hash differs')
    verify_sources(sources)
    p = dict(source_sha256=sources, production_sha256=engine.production_guard(), seeds=SEEDS,
             envs=count, updates=updates, dt_s=DT, candidates=[*range(SAVE, updates-1, SAVE), updates-1],
             direct_checkpoint=source['iteration'], runner={kind:config(kind) for kind in SEEDS},
             original=old['previous'], previous_test=old['test'], validation=evaluation_cases(12113931,'return_val',6),
             fresh=evaluation_cases(45113977,'return_test',10),
             braking_target=dict(residual_mps2=TARGET_RESIDUAL, tilt_rad=TILT_CAP, slew_rad_s=TARGET_SLEW),
             selection='Settled strong cases, all settled, bounded recoveries, lower distance/speed/tilt score, surviving windows')
    p = read_or_write(out/'protocol.json', p)
    return p


def read_or_write(path, data):
    import json

    data = json.loads(json.dumps(data))
    if path.exists():
        if read(path) != data:
            raise RuntimeError(f'Inputs differ from {path}')
    else:
        engine.dump(path, data)
    return data


def train(out, spec, mode):
    seed = spec['seeds'][mode]
    torch.manual_seed(seed)
    env = ReturnTraining(spec['envs'], mode, seed)
    target = out/mode
    runner = OnPolicyRunner(env, config(mode), log_dir=str(target), device=env.device)
    if mode == 'direct':
        runner.load(str(PREVIOUS/'training'/f'model_{spec["direct_checkpoint"]}.pt'),
                    load_cfg={'actor':True}, map_location=env.device)
        with torch.no_grad():
            runner.alg.get_policy().distribution.log_std_param.clamp_(min=math.log(.08))
    else:
        with torch.no_grad():
            runner.alg.get_policy().mlp[-1].weight.zero_()
            runner.alg.get_policy().mlp[-1].bias.zero_()
    torch.set_float32_matmul_precision('high')
    runner.learn(spec['updates'])
    engine.dump(target/'training_complete.json', dict(decisions=env.total_decisions, updates=spec['updates'], seed=seed,
                checkpoint_sha256={str(k):engine.sha(target/f'model_{k}.pt') for k in spec['candidates']}))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('direct','braking','all'))
    parser.add_argument('--envs', type=int, default=ENVS)
    parser.add_argument('--updates', type=int, default=ITERATIONS)
    parser.add_argument('--out', type=Path, default=OUT)
    args = parser.parse_args()
    if args.envs < 1 or args.updates < 1:
        parser.error('Positive environment and update counts required')
    torch.set_num_threads(1)
    out = global_path(args.out)
    spec = protocol(out, args.envs, args.updates)
    modes = SEEDS if args.mode == 'all' else (args.mode,)
    for mode in modes:
        if not (out/mode/'training_complete.json').exists():
            train(out, spec, mode)


if __name__ == '__main__':
    main()
