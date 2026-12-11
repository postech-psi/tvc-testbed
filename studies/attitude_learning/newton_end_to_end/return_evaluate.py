"""Select and compare braking policies using the archived scalar inner controller."""

import argparse
import copy
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import torch
from rsl_rl.models import MLPModel
from tensordict import TensorDict

from .braking_inner import lean_target
from .rate100 import Direct100, NewtonAdvance, replay, verify_sources
from .return_training import OUT, PREVIOUS, SEEDS, config
from .run import engine, episode, global_path, read, score
from .task import DT, MOTOR_MAX, OBS_SIZE, SUBSTEP


METHODS = ('pid', 'eso', 'brake_pd', 'ppo_old', 'ppo_direct', 'ppo_braking')
COLORS = ('#516272','#2b7976','#739148','#a87a42','#90619b','#486aaf')
LABELS = ('PID', 'PID + ESO', 'Braking PD', 'Prior direct PPO', 'Trained direct PPO', 'Trained braking PPO')
NEW = {'brake_pd', 'ppo_direct', 'ppo_braking'}


class Braking100(Direct100):
    """Replace only the position target. Use archived attitude, altitude and allocation."""

    def reset(self, *, seed=None, options=None):
        obs, info = super().reset(seed=seed, options=options)
        self.flight.position_hold.update = self._position_target
        return obs, info

    def _position_target(self, *args, **kwargs):
        return tuple(self.reference)

    def step(self, action):
        from types import SimpleNamespace

        state = self.observed.copy()
        error = state[:2] - self.target[:2]
        self.reference = lean_target(torch.as_tensor(error), torch.as_tensor(state[3:5]), torch.as_tensor(action),
                                     torch.as_tensor(self.flight._lean)).numpy()
        now = self.case['origin'] + self.tick*DT
        state[:3] += self.case['offset']
        row = SimpleNamespace(arm_s=now, dt_s=DT, throttle=self.case['throttle'],
                              stick_right=self.case['stick_right'], stick_forward=self.case['stick_forward'])
        cmd = engine.base.control_step(self.flight, state, row, None, observed=False)
        self.last_thrust = min(cmd.thrust_n, self.case['spec']['thrust_max'])
        from tvc_control.control.allocation import motor_setpoint

        motors = np.clip(motor_setpoint(self.last_thrust, cmd.tau_p_nm, self.case['p'])[:2], 0., MOTOR_MAX)
        rings = (cmd.gimbal_inner_rad, cmd.gimbal_outer_rad)
        self.previous_motors, self.previous_rings = tuple(motors), rings
        self.issued_history.append(np.r_[motors, rings])
        rings, thrust, torque = engine.mapped_command(self.case['p'], motors, rings, self.voltage, MOTOR_MAX)
        self.x = self.advance(self.x, self.chain, self.case['pending'], now, DT, (rings, thrust*self.thrust_scale, torque),
                              self.case['delay'], self.plant, self.disturbance, step=SUBSTEP)
        self.tick += 1
        self.observed = self._measure()
        saturated = self.last_thrust >= self.case['spec']['thrust_max']-1e-4 or np.max(motors) >= MOTOR_MAX-1e-5
        m = self._metrics(bool(cmd.sat_gimbal), bool(saturated))
        self.trace.append(dict(m, motor_a=motors[0], motor_b=motors[1],
                               target_pitch_deg=math.degrees(self.reference[0]), target_yaw_deg=math.degrees(self.reference[1])))
        if not np.isfinite(self.x).all():
            self.reason = 'nonfinite'
        elif m['clearance_m'] <= 0.:
            self.reason = 'ground_proxy'
        elif m['tilt_deg'] >= 45.:
            self.reason = 'tilt45'
        terminal = self.reason != 'window_end'
        cost = ((m['xy_m']/.6)**2 + .35*(m['speed_mps']/.6)**2 + 2.*(max(0., -m['height_error_m'])/.25)**2
                + .5*(m['tilt_deg']/12.)**2 + .12*(m['gimbal_limit'] + m['thrust_limit']))
        reward = -15. if terminal else DT*(1.-min(cost, 15.))
        return self._observation(), reward, terminal, self.tick >= self.duration and not terminal, {'reason': self.reason}


def braking_replay(case, actor, backend):
    task = Braking100(case, backend)
    obs, _ = task.reset()
    reward = 0.
    with torch.inference_mode():
        while True:
            action = np.zeros(2) if actor is None else actor(torch.from_numpy(obs)[None])[0].numpy()
            obs, gained, ended, timeout, info = task.step(action)
            reward += gained
            if ended or timeout:
                return pd.DataFrame(task.trace), info['reason'], reward


def actor_for(path, mode):
    args = copy.deepcopy(config(mode)['actor'])
    args.pop('class_name')
    dummy = TensorDict({'policy': torch.zeros((1,OBS_SIZE))}, batch_size=[1])
    model = MLPModel(dummy, {'actor':['policy']}, 'actor', 4 if mode == 'direct' else 2, **args)
    payload = torch.load(path, weights_only=True, map_location='cpu')
    model.load_state_dict(payload['actor_state_dict'], strict=True)
    return torch.jit.script(model.as_jit().eval())


def measure(trace, reason, reward, case):
    m = score(trace, reason, reward, case)
    last = trace.iloc[-1]
    tail = trace[trace.time_s >= case['duration']-.50-1e-8]
    # Bounded recovery is deliberately less strict than settled hover. Both require movement to stop.
    within = ((tail.xy_m <= 1.) & (tail.speed_mps <= .5) & (tail.height_error_m.abs() <= .25)
              & (tail.vz_mps.abs() <= .35) & (tail.tilt_deg <= 12.))
    returned = m['complete'] and len(tail) >= 50 and bool(within.all())
    recovery_cost = (float(m['peak_xy_m']) + 2.*float(m['final_xy_m']) + 1.5*float(last.speed_mps)
                     + .12*float(m['tilt_rms_deg']) + 2.*float(m['lost_height_m']))
    if not m['complete']:
        recovery_cost += 25. + 2.*max(0., case['duration']-float(m['observed_s']))
    return dict(m, bounded_return=returned, final_speed_mps=last.speed_mps, recovery_cost=recovery_cost)


def assess(cases, method, actor, backend, trace_dir=None):
    rows = []
    for case in cases:
        if method in ('brake_pd', 'ppo_braking'):
            trace, reason, reward = braking_replay(case, actor, backend)
        elif method in ('ppo_direct', 'ppo_old'):
            trace, reason, reward = replay(case, actor, backend)
        else:
            trace, reason, reward = episode(case, method, advance=backend)
        if trace_dir is not None:
            trace.to_csv(trace_dir/f'{case["id"]}__{method}.csv', index=False, lineterminator='\n')
        rows.append(dict(scenario=case['id'], group=case['group'], method=method, **measure(trace, reason, reward, case)))
    return pd.DataFrame(rows)


def rank(frame):
    strong = frame[frame.group.eq('strong')]
    return (int(strong.settled.sum()), int(frame.settled.sum()), int(frame.bounded_return.sum()),
            -float(frame.recovery_cost.mean()), int(frame.complete.sum()))


def select(out, spec, backend):
    candidates = []
    chosen = {}
    for mode, method in [('direct','ppo_direct'), ('braking','ppo_braking')]:
        path = out/mode
        receipt = read(path/'training_complete.json')
        results = []
        for iteration in spec['candidates']:
            checkpoint = path/f'model_{iteration}.pt'
            if engine.sha(checkpoint) != receipt['checkpoint_sha256'][str(iteration)]:
                raise RuntimeError(f'Checkpoint changed: {checkpoint}')
            actor = actor_for(checkpoint, mode)
            metrics = assess(spec['validation'], method, actor, backend)
            candidates.append(metrics.assign(iteration=iteration))
            results.append((*rank(metrics), iteration))
            print(f'Validation {mode} {iteration}: {results[-1]}', flush=True)
        iteration = max(results)[-1]
        export = path/'actor.pt'
        actor_for(path/f'model_{iteration}.pt', mode).save(str(export))
        chosen[mode] = dict(iteration=iteration, actor_sha256=engine.sha(export), rankings=results)
    engine.dump(out/'selection.json', chosen)
    pd.concat(candidates, ignore_index=True).to_csv(out/'validation.csv', index=False, lineterminator='\n')
    return chosen


def summary(frame, split):
    rows = []
    groups = [('all', frame), *frame.groupby('group', sort=False)]
    for group, subset in groups:
        share = subset.groupby('scenario').complete.all()
        for method, a in subset.groupby('method', sort=False):
            shared = a[a.scenario.isin(share[share].index)]
            rows.append(dict(split=split, group=group, method=method, cases=len(a), completed=int(a.complete.sum()),
                             bounded_returns=int(a.bounded_return.sum()), settled=int(a.settled.sum()),
                             recovery_cost_mean=a.recovery_cost.mean(), common=len(shared),
                             peak_drift_m=shared.peak_xy_m.median(), final_drift_m=shared.final_xy_m.median(),
                             final_speed_mps=shared.final_speed_mps.median()))
    return pd.DataFrame(rows)


def paired_summary(frame, split):
    rows = []
    for group, subset in [('all', frame), *frame.groupby('group', sort=False)]:
        for left, right in [('ppo_direct', 'ppo_old'), ('ppo_direct', 'pid'), ('ppo_braking', 'pid'),
                            ('ppo_braking', 'eso'), ('ppo_braking', 'brake_pd'), ('brake_pd', 'pid')]:
            a = subset[subset.method.eq(left)].set_index('scenario')
            b = subset[subset.method.eq(right)].set_index('scenario')
            a, b = a.align(b, join='inner', axis=0)
            both = a.complete & b.complete
            rows.append(dict(split=split, group=group, method=left, comparator=right, cases=len(a),
                             completed_both=int(both.sum()), only_method_completed=int((a.complete & ~b.complete).sum()),
                             only_comparator_completed=int((b.complete & ~a.complete).sum()),
                             only_method_returned=int((a.bounded_return & ~b.bounded_return).sum()),
                             only_comparator_returned=int((b.bounded_return & ~a.bounded_return).sum()),
                             median_peak_delta_m=(a.loc[both, 'peak_xy_m']-b.loc[both, 'peak_xy_m']).median(),
                             median_final_delta_m=(a.loc[both, 'final_xy_m']-b.loc[both, 'final_xy_m']).median(),
                             median_speed_delta_mps=(a.loc[both, 'final_speed_mps']-b.loc[both, 'final_speed_mps']).median()))
    return pd.DataFrame(rows)


def frozen_baseline(cases, split, method):
    name = 'ppo100' if method == 'ppo_old' else method
    filename = 'previous_metrics.csv' if split == 'original' else 'test_metrics.csv'
    frozen = pd.read_csv(PREVIOUS/filename).set_index(['scenario', 'method'])
    rows = []
    for case in cases:
        key = case['id'], name
        trace = pd.read_csv(PREVIOUS/'traces'/f'{key[0]}__{key[1]}.csv')
        expected = frozen.loc[key]
        measured = measure(trace, expected.exit_reason, expected.reward, case)
        for metric in ('observed_s', 'peak_xy_m', 'final_xy_m', 'tilt_rms_deg'):
            if not math.isclose(measured[metric], expected[metric], rel_tol=1e-9, abs_tol=1e-9):
                raise ValueError(f'Frozen trace disagrees with its archived score: {key} {metric}')
        rows.append(dict(scenario=case['id'], group=case['group'], method=method, **measured))
    return pd.DataFrame(rows)


def plot(out, previous, fresh):
    fig, axes = plt.subplots(2, 2, figsize=(13, 7), layout='constrained')
    for index, (frame, title) in enumerate(((previous,'Previously used strong pushes'), (fresh,'Fresh strong pushes'))):
        left, right = axes[index]
        for i, method in enumerate(METHODS):
            a = frame[frame.method.eq(method)]
            left.bar(i-.16, a.complete.mean(), width=.30, color=COLORS[i], alpha=.45)
            left.bar(i+.16, a.bounded_return.mean(), width=.30, color=COLORS[i])
            right.scatter(i + np.linspace(-.15,.15,len(a)), a.recovery_cost, s=13, color=COLORS[i], alpha=.42)
            right.scatter(i, a.recovery_cost.median(), s=48, color=COLORS[i], marker='D', edgecolor='white')
        left.set(title=f'{title}\nLight: full window   Dark: bounded return', ylabel='Fraction of cases', ylim=(0.,1.04))
        right.set(title='Per-case recovery cost', ylabel='Distance, speed, tilt, and exit cost')
        for ax in (left, right):
            ax.set_xticks(range(len(METHODS)), LABELS, rotation=24, ha='right')
            ax.grid(axis='y', alpha=.2)
            ax.spines[['top','right']].set_visible(False)
    fig.savefig(out/'comparison.png', dpi=160)
    plt.close(fig)


def strong_trajectories(out, cases, frame):
    strongest = sorted((case for case in cases if case['group'] == 'strong'),
                       key=lambda case: case['push_n']*case['push_duration'])
    fig, axes = plt.subplots(2, 2, figsize=(12, 7), sharex=True, layout='constrained')
    for row, case in enumerate((strongest[len(strongest)//2], strongest[-1])):
        label = 'Middle impulse' if row == 0 else 'Largest impulse'
        records = frame[frame.scenario.eq(case['id'])].set_index('method')
        for column, (field, ylabel, bound) in enumerate((('xy_m', 'Horizontal error (m)', 1.),
                                                        ('speed_mps', 'Horizontal speed (m/s)', .5))):
            ax = axes[row, column]
            ax.axvspan(case['push_start'], case['push_start']+case['push_duration'], color='#dce1e5')
            ax.axhline(bound, color='#8c959d', linestyle=':', linewidth=1.)
            for method, color, name in zip(METHODS, COLORS, LABELS, strict=True):
                trace = pd.read_csv(out/'traces'/'fresh'/f'{case["id"]}__{method}.csv')
                ax.plot(trace.time_s, trace[field], color=color, label=name)
                if not records.loc[method,'complete']:
                    ax.scatter(trace.time_s.iloc[-1], trace[field].iloc[-1], color=color, marker='x', s=28)
            ax.set(title=f'{label} · {case["id"]} · {case["push_n"]:.2f} N', ylabel=ylabel,
                   xlim=(0., case['duration']))
            ax.grid(axis='y', alpha=.2)
            ax.spines[['top','right']].set_visible(False)
            if row == 1:
                ax.set_xlabel('Time (s)')
    handles, names = axes[0,0].get_legend_handles_labels()
    fig.legend(handles, names, loc='outside lower center', ncols=3, frameon=False)
    fig.suptitle('Fresh strong pushes · shaded push interval · × early exit')
    fig.savefig(out/'strong_trajectories.png', dpi=160)
    plt.close(fig)


def evaluate(out):
    spec = read(out/'protocol.json')
    verify_sources(spec['source_sha256'])
    backend = NewtonAdvance(engine.archive.static_context()['p'])
    selected = select(out, spec, backend)
    actors = {f'ppo_{mode}': torch.jit.load(str(out/mode/'actor.pt'), map_location='cpu').eval() for mode in SEEDS}
    prior = read(PREVIOUS/'selection.json')
    actors['ppo_old'] = torch.jit.load(str(PREVIOUS/prior['file']), map_location='cpu').eval()
    results, summaries, paired = {}, [], []
    for split in ('original','previous_test','fresh'):
        trace_dir = out/'traces'/split
        trace_dir.mkdir(parents=True, exist_ok=True)
        frames = []
        for method in METHODS:
            if split != 'fresh' and method not in NEW:
                frame = frozen_baseline(spec[split], split, method)
            else:
                frame = assess(spec[split], method, actors.get(method), backend, trace_dir)
            frames.append(frame)
            print(f'{split} {method}: {int(frame.complete.sum())}/{len(frame)} finished, '
                  f'{int(frame.bounded_return.sum())} returned', flush=True)
        data = pd.concat(frames, ignore_index=True)
        assert len(data) == len(spec[split])*len(METHODS) and not data.duplicated(['scenario','method']).any()
        data.to_csv(out/f'{split}_metrics.csv', index=False, lineterminator='\n')
        results[split] = data
        summaries.append(summary(data, split))
        paired.append(paired_summary(data, split))
    previous_strong = pd.concat((results['original'], results['previous_test'])).query('group == "strong"')
    summaries.append(summary(previous_strong, 'combined_prior_strong').query('group == "strong"'))
    paired.append(paired_summary(previous_strong, 'combined_prior_strong').query('group == "strong"'))
    pd.concat(summaries, ignore_index=True).to_csv(out/'summary.csv', index=False, lineterminator='\n')
    pd.concat(paired, ignore_index=True).to_csv(out/'paired_summary.csv', index=False, lineterminator='\n')
    plot(out, previous_strong, results['fresh'].query('group == "strong"'))
    strong_trajectories(out, spec['fresh'], results['fresh'])
    verify_sources(spec['source_sha256'])
    engine.dump(out/'complete.json', dict(selected=selected, rows=sum(len(a) for a in results.values()),
                evaluation_sha256=engine.sha(Path(__file__).resolve()), protocol_sha256=engine.sha(out/'protocol.json'),
                production_unchanged=engine.production_guard() == spec['production_sha256']))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, default=OUT)
    args = parser.parse_args()
    torch.set_num_threads(1)
    evaluate(global_path(args.out))
