"""Train the batched Newton controller and compare it on the frozen recovery tests."""

import argparse
import copy
import importlib.metadata
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import torch
from rsl_rl.runners import OnPolicyRunner

from .batch import CONTROL_PERIOD, NewtonTvc
from .task import DirectRecovery, engine
from studies.attitude_learning.rl_recovery.campaign import OUT as PRIOR, episode, global_path, score
from studies.attitude_learning.rl_recovery.newton_backend import NewtonAdvance


OUT = PRIOR.parent / 'newton_end_to_end_20261114'
SEEDS = (70, 173, 274)
ENVS = 1024
ITERATIONS = 128
ALGO = dict(class_name='PPO', learning_rate=5e-4, schedule='adaptive', desired_kl=.012, num_learning_epochs=5,
            num_mini_batches=8, clip_param=.2, entropy_coef=.001, gamma=.992, lam=.95, value_loss_coef=1.,
            use_clipped_value_loss=True, max_grad_norm=1.)
NET = dict(class_name='MLPModel', hidden_dims=[128, 128, 64], activation='elu', obs_normalization=True)
CONFIG = dict(num_steps_per_env=32, save_interval=16, obs_groups={'actor': ['policy'], 'critic': ['policy']},
              actor=dict(NET, distribution_cfg=dict(class_name='GaussianDistribution', init_std=.17,
                         std_range=(.045, .35), std_type='log')), critic=NET, algorithm=ALGO,
              logger='tensorboard', check_for_nan=True)
METHODS = dict(pid='fast_plus PID', eso='PID + ESO', direct_ppo='Four-actuator PPO')


def read(path):
    return json.loads(path.read_text(encoding='utf-8'))


def declare(out, iterations, envs):
    prior = PRIOR / 'protocol.json'
    prior_sources = read(prior)['source_sha256']
    here = Path(__file__).resolve().parent
    source_files = [here / name for name in ('__init__.py', 'task.py', 'batch.py', 'run.py')]
    source_files.append(here.parent / 'rl_recovery' / 'newton_backend.py')
    sources = dict(prior_sources)
    sources.update({path.relative_to(engine.ROOT).as_posix(): engine.sha(path) for path in source_files})
    for name, digest in sources.items():
        if engine.sha(engine.ROOT / name) != digest:
            raise RuntimeError(f'Input changed from its frozen version: {name}')
    protocol = dict(prior_protocol_sha256=engine.sha(prior), scenarios=read(prior)['scenarios'], source_sha256=sources,
                    production_sha256=engine.production_guard(), seeds=SEEDS, iterations=iterations, num_envs=envs,
                    policy_period_s=CONTROL_PERIOD, runner=CONFIG, selection='Every final policy, all frozen scenarios',
                    software={name: importlib.metadata.version(name) for name in ('newton', 'warp-lang', 'rsl-rl-lib', 'torch')})
    protocol = json.loads(json.dumps(protocol))
    if (out / 'protocol.json').exists():
        if read(out / 'protocol.json') != protocol:
            raise RuntimeError('Protocol differs from the existing run')
    else:
        engine.dump(out / 'protocol.json', protocol)
    return protocol


def train(out, seed, protocol):
    path = out / f'seed_{seed}'
    receipt = path / 'complete.json'
    if receipt.exists():
        result = read(receipt)
        if engine.sha(path / 'actor.pt') != result['actor_sha256']:
            raise RuntimeError(f'Invalid actor in {path}')
        return result
    torch.manual_seed(seed)
    env = NewtonTvc(protocol['num_envs'], seed)
    runner = OnPolicyRunner(env, copy.deepcopy(CONFIG), log_dir=str(path), device=env.device)
    with torch.no_grad():
        torch.nn.init.zeros_(runner.alg.get_policy().mlp[-1].weight)
        torch.nn.init.zeros_(runner.alg.get_policy().mlp[-1].bias)
    runner.learn(protocol['iterations'])
    runner.export_policy_to_jit(str(path), filename='actor.pt')
    result = dict(seed=seed, decisions=env.total_decisions, actor_sha256=engine.sha(path / 'actor.pt'),
                  training_checkpoint=f'model_{runner.current_learning_iteration}.pt')
    engine.dump(receipt, result)
    print(f'Seed {seed} completed {env.total_decisions:,} Newton policy decisions.', flush=True)
    return result


def direct_episode(case, actor, backend):
    env = DirectRecovery(case, backend)
    obs, _ = env.reset()
    reward = 0.
    with torch.inference_mode():
        while True:
            action = actor(torch.from_numpy(obs)[None])[0].numpy()
            obs, gained, terminated, done, info = env.step(action)
            reward += gained
            if terminated or done:
                return pd.DataFrame(env.trace), info['reason'], reward


def evaluate(out, protocol):
    traces = out / 'traces'
    traces.mkdir(parents=True, exist_ok=True)
    actors = {}
    for seed in protocol['seeds']:
        path = out / f'seed_{seed}'
        checkpoint = path / 'actor.pt'
        if engine.sha(checkpoint) != read(path / 'complete.json')['actor_sha256']:
            raise RuntimeError(f'Invalid actor in {path}')
        actors[seed] = torch.jit.load(str(checkpoint), map_location='cpu').eval()
    backend = NewtonAdvance(engine.archive.static_context()['p'])
    rows = []
    for case in protocol['scenarios']:
        for method, seed in [('pid', 0), ('eso', 0), *[('direct_ppo', seed) for seed in actors]]:
            if method == 'direct_ppo':
                trace, reason, reward = direct_episode(case, actors[seed], backend)
            else:
                trace, reason, reward = episode(case, method, advance=backend)
            trace.to_csv(traces / f'{case["id"]}__{method}_{seed}.csv', index=False, lineterminator='\n')
            rows.append(dict(scenario=case['id'], group=case['group'], method=method, seed=seed,
                             **score(trace, reason, reward, case)))
        print(f'Evaluated {case["id"]}', flush=True)
    frame = pd.DataFrame(rows)
    assert len(frame) == len(protocol['scenarios']) * (2 + len(actors))
    assert not frame.duplicated(['scenario', 'method', 'seed']).any()
    frame.to_csv(out / 'metrics.csv', index=False, lineterminator='\n')
    prior = pd.read_csv(PRIOR / 'newton/metrics.csv').query('method in ["pid", "eso"]')
    aligned = frame.merge(prior, on=['scenario', 'method', 'seed'], suffixes=('', '_prior'), validate='one_to_one')
    assert len(aligned) == 2 * len(protocol['scenarios'])
    assert aligned.exit_reason.eq(aligned.exit_reason_prior).all()
    assert np.allclose(aligned.peak_xy_m, aligned.peak_xy_m_prior, rtol=0., atol=1e-7)
    plot(frame, out)
    for name, digest in protocol['source_sha256'].items():
        if engine.sha(engine.ROOT / name) != digest:
            raise RuntimeError(f'Campaign source changed: {name}')
    engine.dump(out / 'complete.json', dict(branches=len(frame), matched_baseline_rows=len(aligned),
                production_unchanged=engine.production_guard() == protocol['production_sha256'],
                policies=[read(out / f'seed_{seed}' / 'complete.json') for seed in actors]))


def plot(frame, out):
    ordered = ('quiet', 'in_range', 'long_delay_low_voltage', 'strong', 'primary', 'sensitivity', 'censored_stress')
    groups = [('synthetic_all', ordered[:4]), ('u139_3s', ordered[4:6]), *[(key, (key,)) for key in ordered]]
    rows = []
    fig, (left, right) = plt.subplots(1, 2, figsize=(10, 4.2), layout='constrained')
    synthetic = frame[frame.group.isin(ordered[:4])]
    colors = ['#406278', '#337b75', '#976242']
    for group, kinds in groups:
        subset = frame[frame.group.isin(kinds)]
        common = subset.groupby('scenario').complete.all().loc[lambda flag: flag].index
        for (method, seed), data in subset.groupby(['method', 'seed'], sort=False):
            matched = data[data.scenario.isin(common)]
            rows.append(dict(group=group, method=method, seed=seed, runs=len(data), completed=data.complete.sum(),
                             settled=data.settled.sum(), common=len(matched), peak_xy_m=matched.peak_xy_m.median(),
                             height_loss_m=matched.lost_height_m.median(), tilt_rms_deg=matched.tilt_rms_deg.median(),
                             gimbal_limit_s=matched.gimbal_limit_s.median(), thrust_limit_s=matched.thrust_limit_s.median()))
    pd.DataFrame(rows).to_csv(out / 'summary.csv', index=False, lineterminator='\n')
    common = synthetic.groupby('scenario').complete.all().loc[lambda flag: flag].index
    for index, (method, label) in enumerate(METHODS.items()):
        sample = synthetic[synthetic.method.eq(method)]
        rates = sample.groupby('group').complete.mean().reindex(ordered[:4])
        left.bar(np.arange(4)+(index-1)*.25, rates, width=.24, color=colors[index], label=label)
        matched = sample[sample.scenario.isin(common)]
        right.scatter(index + np.linspace(-.12, .12, len(matched)), matched.peak_xy_m, color=colors[index], s=16, alpha=.5)
        if len(matched):
            right.scatter(index, matched.peak_xy_m.median(), color=colors[index], s=58, marker='D', edgecolor='white')
    left.set(xticks=np.arange(4), xticklabels=['Quiet', 'In range', 'Long delay /\nlow voltage', 'Strong'],
             ylim=(0., 1.05), ylabel='Fraction of runs completed', title='Four-second synthetic tests')
    left.legend(loc='upper center', bbox_to_anchor=(.5, -.19), ncols=3, fontsize=8, frameon=False)
    right.set(xticks=np.arange(3), xticklabels=list(METHODS.values()), ylabel='Peak horizontal error (m)',
              title=f'{len(common)} cases completed by every run')
    for ax in (left, right):
        ax.grid(axis='y', alpha=.22)
        ax.spines[['top', 'right']].set_visible(False)
    fig.savefig(out / 'comparison.png', dpi=170)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', choices=('all', 'train', 'evaluate'))
    parser.add_argument('--out', type=Path, default=OUT)
    parser.add_argument('--iterations', type=int, default=ITERATIONS)
    parser.add_argument('--envs', type=int, default=ENVS)
    parser.add_argument('--seed', type=int, choices=SEEDS)
    args = parser.parse_args()
    torch.set_num_threads(1)
    torch.set_num_interop_threads(1)
    out = global_path(args.out)
    if args.iterations < 1 or args.envs < 1:
        parser.error('iterations and environments must be positive')
    protocol = declare(out, args.iterations, args.envs)
    if args.stage in ('all', 'train'):
        for seed in ((args.seed,) if args.seed is not None else SEEDS):
            train(out, seed, protocol)
    if args.stage in ('all', 'evaluate'):
        evaluate(out, protocol)


if __name__ == '__main__':
    main()
