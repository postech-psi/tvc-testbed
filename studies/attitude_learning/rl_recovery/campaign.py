"""Train fixed-budget PPO policies and evaluate matched frozen scenarios."""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import importlib.metadata
import json
import math
from pathlib import Path

import numpy as np
import pandas as pd

from .env import DT, HoverRecovery, LIMITS, MOMENT_LIMIT, MOMENT_SLEW, engine


OUT = engine.ROOT / 'out/attitude_learning/rl_recovery_20261114'
SEEDS = (70, 173, 274)
VARIANTS = ('ppo_current', 'ppo_history')
STEPS = 98_304
N_ENVS = 8
PPO = dict(n_steps=256, batch_size=256, n_epochs=8, learning_rate=3e-4, gamma=.99,
           gae_lambda=.95, clip_range=.2, ent_coef=0., vf_coef=.5, max_grad_norm=.5)


def scenarios():
    """Fixed paired challenges in addition to the retrospective measured origins."""
    rng = np.random.default_rng(20261114)
    rows = []
    for group in ('in_range', 'long_delay_low_voltage', 'strong_and_quiet'):
        for index in range(12):
            name = f'{group}_{index:02d}'
            case = dict(id=name, group=group, duration=4., template=index % 2,
                        height=float(rng.uniform(.75, 1.25)), attitude_scale=float(rng.uniform(.35, .95)),
                        direction=float(rng.uniform(-math.pi, math.pi)), push_start=float(rng.uniform(.24, .54)),
                        push_duration=float(rng.uniform(.14, .25)), model=index % 3, noise=.5,
                        noise_seed=int(rng.integers(2**31)))
            if group == 'long_delay_low_voltage':
                case.update(extra_delay_s=float(rng.uniform(.027, .043)), voltage=float(rng.uniform(10.25, 10.44)),
                            lever_scale=float(rng.uniform(.51, .80)), servo_scale=.83, push_n=float(rng.uniform(.8, 3.8)))
            else:
                case.update(extra_delay_s=float(rng.uniform(.002, .022)), voltage=float(rng.uniform(10.55, 11.50)),
                            lever_scale=float(rng.uniform(.71, 1.04)), servo_scale=float(rng.uniform(.90, 1.10)))
                push = (0. if index < 4 else float(rng.uniform(4.6, 6.))) if group == 'strong_and_quiet' else float(rng.uniform(.7, 4.2))
                case['push_n'] = push
                if group == 'strong_and_quiet':
                    case['group'] = 'quiet' if index < 4 else 'strong'
                    if index < 4:
                        case['attitude_scale'] = 0.
            rows.append(case)
    for job in engine.TEST[:5]:
        for index in range(3):
            rows.append(dict(id=f'{job["id"]}_model{index}', group=job['role'], measured=job,
                             duration=job['duration'], model=index))
    return rows


def global_path(path):
    path = path.resolve()
    if not path.is_relative_to(engine.ROOT / 'out'):
        raise ValueError(f'Output must be inside out/: {path}')
    return path


def source_hashes():
    from studies.attitude_learning.sequential_campaign.orchestrate import lock
    sources = lock('B')
    here = Path(__file__).resolve().parent
    for name in ('__init__.py', 'env.py', 'campaign.py'):
        path = here / name
        sources[path.relative_to(engine.ROOT).as_posix()] = engine.sha(path)
    for name in ('out/disturbance_attitude_review/model/frozen_models.json',
                 'out/u135_review/navigation/aligned_navigation.csv',
                 'logs/pi/20261106_102406_station_fast_plus_20261106_192630/controller.csv'):
        sources[name] = engine.sha(engine.ROOT / name)
    # The measured-policy evaluation uses the separate frozen source manifest.
    from studies.attitude_learning.paper_reproduction.bootstrap import FROZEN
    path = FROZEN / 'out/attitude_learning/research_selection/full_loop/protocol.json'
    sources[path.relative_to(engine.ROOT).as_posix()] = engine.sha(path)
    return sources


def declare(out, steps):
    protocol = dict(steps_per_policy=steps, ppo=PPO, training_seeds=SEEDS, vector_envs=N_ENVS,
                    action_dt_s=4 * DT, control_dt_s=DT, moment_limit_nm=MOMENT_LIMIT,
                    moment_slew_nm_s=MOMENT_SLEW, variants=VARIANTS, limits=LIMITS,
                    scenarios=scenarios(), selection='Final checkpoint, every declared seed. No held-out tuning.',
                    software={name: importlib.metadata.version(name) for name in
                              ('stable-baselines3', 'torch', 'numpy', 'gymnasium', 'scipy', 'casadi')},
                    source_sha256=source_hashes(), production_sha256=engine.production_guard())
    path = out / 'protocol.json'
    if path.exists():
        existing = json.loads(path.read_text(encoding='utf-8'))
        if existing != json.loads(json.dumps(protocol)):
            raise RuntimeError('The requested configuration or source differs from this output root')
    else:
        engine.dump(path, protocol)
    return protocol


def train_one(job):
    out, variant, seed, steps = job
    import torch
    from stable_baselines3 import PPO as Algorithm
    from stable_baselines3.common.monitor import Monitor
    from stable_baselines3.common.vec_env import DummyVecEnv

    torch.set_num_threads(1)
    torch.set_num_interop_threads(1)
    run = out / 'training' / f'{variant}_{seed}'
    run.mkdir(parents=True, exist_ok=True)
    checkpoint = run / 'policy.zip'
    receipt = run / 'complete.json'
    if receipt.exists():
        completed = json.loads(receipt.read_text(encoding='utf-8'))
        if completed['sha256'] != engine.sha(checkpoint):
            raise RuntimeError(f'Checkpoint hash mismatch for {run.name}')
        return completed
    env = DummyVecEnv([lambda index=index: Monitor(HoverRecovery(variant == 'ppo_history'),
                         filename=str(run / f'episodes_{index}')) for index in range(N_ENVS)])
    model = Algorithm('MlpPolicy', env, seed=seed, device='cpu', policy_kwargs=dict(
        net_arch=dict(pi=[64, 64], vf=[64, 64]), activation_fn=torch.nn.Tanh, log_std_init=-1.2), **PPO)
    with torch.no_grad():
        # Start from the stabilizing controller in deterministic inference.
        model.policy.action_net.weight.zero_()
        model.policy.action_net.bias.zero_()
    model.learn(total_timesteps=steps)
    model.save(checkpoint)
    env.close()
    result = dict(variant=variant, seed=seed, steps=model.num_timesteps, sha256=engine.sha(checkpoint))
    engine.dump(receipt, result)
    print(f'Trained {variant} seed {seed}: {model.num_timesteps:,} steps', flush=True)
    return result


def episode(scenario, method, predict=None, advance=None, trace=True):
    mode = 'residual' if predict is not None else method
    env = HoverRecovery(method == 'ppo_history', mode, scenario, trace=trace, advance=advance)
    obs, _ = env.reset()
    result = {'reason': 'window_end'}
    reward = 0.
    while True:
        action = predict(obs) if predict is not None else np.zeros(2)
        obs, step_reward, terminated, truncated, result = env.step(action)
        reward += step_reward
        if terminated or truncated:
            break
    return pd.DataFrame(env.trace), result['reason'], reward


def score(trace, reason, reward, scenario):
    tail = trace[trace.time_s >= scenario.get('push_start', 0.) + scenario.get('push_duration', 0.)]
    within = ((tail.xy_m <= .25) & (tail.height_error_m.abs() <= .10) & (tail.tilt_deg <= 5.)
              & (tail.speed_mps <= .15) & (tail.vz_mps.abs() <= .10))
    holds = tail[within.rolling(51).sum().eq(51)]
    settled = (reason == 'window_end' and len(holds) > 0 and bool(within.iloc[-51:].all()))
    later = holds[holds.time_s > tail.loc[~within, 'time_s'].max()] if not within.all() else holds
    return dict(exit_reason=reason, complete=reason == 'window_end', reward=reward,
                observed_s=trace.time_s.iloc[-1], peak_xy_m=trace.xy_m.max(),
                final_xy_m=trace.xy_m.iloc[-1], lost_height_m=max(0., -trace.height_error_m.min()),
                min_clearance_m=trace.clearance_m.min(), max_tilt_deg=trace.tilt_deg.max(),
                tilt_rms_deg=np.sqrt(np.mean(trace.tilt_deg**2)), settled=settled,
                settling_s=float(later.time_s.iloc[0] - .5) if settled and len(later) else None,
                gimbal_limit_s=trace.gimbal_limit.sum() * DT, thrust_limit_s=trace.thrust_limit.sum() * DT)


def evaluate(out, jobs, policies, advance=None):
    import torch
    from stable_baselines3 import PPO as Algorithm

    torch.set_num_threads(1)
    traces = out / 'traces'
    traces.mkdir(parents=True, exist_ok=True)
    candidates = [('pid', 0, None), ('eso', 0, None)]
    for saved in policies:
        method, seed = saved['variant'], saved['seed']
        path = out / 'training' / f'{method}_{seed}' / 'policy.zip'
        if engine.sha(path) != saved['sha256']:
            raise RuntimeError(f'Checkpoint changed: {path}')
        candidates.append((method, seed, Algorithm.load(path, device='cpu')))
    rows = []
    for scenario in jobs:
        for method, seed, model in candidates:
            predictor = None if model is None else lambda obs: model.predict(obs, deterministic=True)[0]
            trace, reason, reward = episode(scenario, method, predictor, advance)
            trace_id = f'{scenario["id"]}__{method}_{seed}'
            trace.to_csv(traces / f'{trace_id}.csv', index=False, lineterminator='\n')
            rows.append(dict(scenario=scenario['id'], group=scenario['group'], method=method, seed=seed,
                             **score(trace, reason, reward, scenario)))
        print(f'Evaluated {scenario["id"]}', flush=True)
    frame = pd.DataFrame(rows)
    frame.to_csv(out / 'metrics.csv', index=False, lineterminator='\n')
    engine.dump(out / 'complete.json', dict(branches=len(frame), scenarios=len(jobs), policies=policies,
                production_unchanged=engine.production_guard() == json.loads((out / 'protocol.json').read_text())['production_sha256']))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', choices=('train', 'evaluate', 'all'))
    parser.add_argument('--out', type=Path, default=OUT)
    parser.add_argument('--steps', type=int, default=STEPS)
    parser.add_argument('--workers', type=int, default=6)
    args = parser.parse_args()
    out = global_path(args.out)
    if args.steps <= 0 or args.steps % (PPO['n_steps'] * N_ENVS):
        parser.error('--steps must be a positive multiple of 2048')
    protocol = declare(out, args.steps)
    jobs = [(out, variant, seed, args.steps) for variant in VARIANTS for seed in SEEDS]
    if args.stage in ('train', 'all'):
        with ProcessPoolExecutor(max_workers=args.workers) as pool:
            policies = list(pool.map(train_one, jobs))
        engine.dump(out / 'policies.json', policies)
    if args.stage in ('evaluate', 'all'):
        policies = json.loads((out / 'policies.json').read_text(encoding='utf-8'))
        if len(policies) != len(jobs):
            raise RuntimeError('Missing frozen policies')
        evaluate(out, protocol['scenarios'], policies)


if __name__ == '__main__':
    main()
