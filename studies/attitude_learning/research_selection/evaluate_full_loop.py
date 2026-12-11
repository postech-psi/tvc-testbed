"""Frozen retrospective full-loop assay and origin-onward delay sensitivity.

Run prepare once, inspect its protocol, then run. No fitting or gain selection
occurs here. All 168 declared branches have individual resumable artifacts.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import platform

import numpy as np
import pandas as pd

from studies.attitude_learning.benchmark import ROOT, checked, dump, sha
from . import full_loop as f
from .controllers import fixed_methods

OUT = f.OUT
HERE = Path(__file__).resolve().parent
PROTOCOL = OUT/'protocol.json'
MODEL_FILE = ROOT/'out/disturbance_attitude_review/model/frozen_models.json'


def source_files():
    """Explicit source roots, rejecting links; never edits any listed file."""
    roots = [ROOT/'src', ROOT/'ground_station', ROOT/'config', ROOT/'tools',
             ROOT/'studies/attitude_learning']
    paths = []
    for root in roots:
        for path in root.rglob('*'):
            if not path.is_file() or path.suffix not in ('.py', '.yaml', '.yml', '.params'):
                continue
            if HERE in path.parents:
                continue
            checked(path)
            paths.append(path)
    # Only code used by this assay is frozen: other independent research may
    # continue in adjacent files without invalidating these computations.
    paths += [HERE/name for name in ('full_loop.py', 'evaluate_full_loop.py',
                                    'controllers.py', 'predictive.py', 'test_full_loop.py',
                                    'SELECTION_PROTOCOL.md', 'VALIDATION_DESIGN.md')]
    paths += [MODEL_FILE, f.model_api.base.RUN/'controller.csv', f.model_api.base.NAV,
              ROOT/'out/u139_model_review/propulsion/voltage_model.py',
              ROOT/'out/u139_model_review/propulsion/voltage_grid.json',
              ROOT/'out/u139_model_review/simulation/prefix_replay.json']
    paths += [f.model_api.base.RUN/'settings'/name for name in ('vehicle.yaml', 'flight.yaml', 'gains.yaml')]
    return sorted(set(paths))


def snapshot():
    return {str(path.relative_to(ROOT)).replace('\\', '/'):sha(path) for path in source_files()}


def verify_hashes(expected):
    changed = [name for name, digest in expected.items()
               if not (ROOT/name).is_file() or sha(ROOT/name) != digest]
    if changed:
        raise RuntimeError('Frozen assay source/input changed: '+', '.join(changed))
    return True


def initial_states():
    ctx = f.context(); d = ctx['d']; rows = []
    for job in f.jobs():
        a = int(np.argmin(np.abs(d.arm_s.to_numpy()-job['origin'])))
        flight = ctx['snapshots'][a][0]; state = ctx['x'][a]
        rows.append(dict(job=job['id'], event=job['event'], stage=job['stage'],
            origin_arm_s=float(d.arm_s.iloc[a]), end_arm_s=job['end'],
            height_m=float(state[2]-flight.sequence.ground_z),
            height_target_m=float(flight._altitude_target),
            xy_error_m=float(np.linalg.norm(state[:2]-flight.position_hold.reference_xy)),
            tilt_deg=float(np.degrees(np.arccos(np.clip(1.-2.*sum(state[7:9]**2), -1., 1.)))),
            voltage_V=float(d.battery_V.iloc[a]), throttle=float(d.throttle.iloc[a])))
    return rows


def build_protocol():
    models = json.loads(MODEL_FILE.read_text(encoding='utf-8'))['models']
    methods = fixed_methods(); primary = f.jobs()
    branches = []
    for job in primary:
        for model in models:
            for method in methods:
                branches.append(dict(group='measured_origin', job=job, model=model, method=method))
    stress_job = dict(primary[2], id='U139_push_1_late_delay', assay='origin_delay_sensitivity')
    for delay in (.020, .035, .050, .065):
        model = dict(models[0], name=f'delay_{int(round(1000*delay)):02d}ms', servo_delay_s=delay)
        for method in methods:
            branches.append(dict(group='delay_sensitivity', job=stress_job, model=model, method=method))
    for branch in branches:
        branch['id'] = '__'.join((branch['job']['id'], branch['model']['name'], branch['method']['id']))
    assert len(branches) == 168 and len({b['id'] for b in branches}) == 168
    return dict(created_utc=datetime.now(timezone.utc).isoformat(),
        status='Retrospective protocol frozen before this assay outcomes; historical data already inspected',
        smoke='One 0.2-second baseline implementation smoke; optional timing-only MPC smoke; no tuning',
        sampling='Recorded native time cadence is known, but future state/target/thrust/RC/voltage response is not supplied',
        hypotheses='Three previously frozen competing model explanations, not independent validated plants',
        delay_interpretation='Past-command FIFO reconstructed at each delay, same nominal estimated physical origin state; origin-onward sensitivity, not constant-delay identification',
        independent_unit='Three physical push episodes from one flight; stages/models are correlated sensitivities, not extra trials',
        observer_boundary='Attitude, gyro, current thrust command, frozen measured origin voltage, past command history; no latent actuator truth',
        initial_states=initial_states(), branches=branches,
        scoring=dict(primary='Three-second penalized pointing RMS relative to current full-loop goal; evaluate jointly with height/XY and vertical tilt',
            domain='First geometry-ground-proxy crossing, 45-degree tilt, or nonfinite state; unobserved remainder receives 45-degree error penalty',
            strong='0.9486/0.5494 second censored windows; no three-second or successful-recovery claim',
            aggregation='Average stages within event, then equal event/model weights; report every branch and domain exit',
            runtime='Laptop concurrent timings are profiling only, not Pi deadline evidence',
            advancement='SELECTION_PROTOCOL.md governs: >=15% relative and >=0.2 degree event RMS improvement vs current PID, no material loss to stronger fixed PID; report ESO comparison; no extra domain exits. >10% worst-event attitude deterioration or >20% height/XY error deterioration remains conditional. Report saturation, slack, fallback, runtime. Research selection only, not flight stop logic'),
        source_hashes=snapshot(), python=platform.python_version())


def prepare():
    if PROTOCOL.exists():
        protocol = json.loads(PROTOCOL.read_text(encoding='utf-8'))
        verify_hashes(protocol['source_hashes'])
        print('Existing frozen protocol verified; no overwrite', flush=True)
        return protocol
    protocol = build_protocol()
    dump(PROTOCOL, protocol)
    pd.DataFrame(protocol['initial_states']).to_csv(OUT/'initial_states.csv', index=False, lineterminator='\n')
    print(f'Frozen {len(protocol["branches"])} branches at {PROTOCOL}', flush=True)
    return protocol


def branch_worker(item):
    trace, metric = f.run_measured(item['job'], item['method'], item['model'], save=item['save'])
    metric.update(id=item['id'], group=item['group'],
                  physical_servo_delay_s=item['model'].get('servo_delay_s', .03))
    return metric


def run(workers=2):
    if not PROTOCOL.exists():
        raise RuntimeError('Prepare and inspect the frozen protocol first')
    protocol = json.loads(PROTOCOL.read_text(encoding='utf-8'))
    verify_hashes(protocol['source_hashes'])
    protocol_sha = sha(PROTOCOL)
    pending, metrics = [], []
    for branch in protocol['branches']:
        metric_path = OUT/'metrics'/f'{branch["id"]}.json'
        if metric_path.exists():
            old = json.loads(metric_path.read_text(encoding='utf-8'))
            if old['protocol_sha256'] != protocol_sha:
                raise RuntimeError('Metric belongs to another protocol: '+branch['id'])
            metrics.append(old)
        else:
            pending.append(dict(branch, save=str(OUT/'traces'/f'{branch["id"]}.csv')))
    print(f'{len(metrics)} complete, {len(pending)} remaining; {min(max(workers, 1), 2)} workers', flush=True)
    with ProcessPoolExecutor(max_workers=min(max(workers, 1), 2)) as pool:
        futures = {pool.submit(branch_worker, branch):branch for branch in pending}
        for future in as_completed(futures):
            metric = future.result()
            metric['protocol_sha256'] = protocol_sha
            dump(OUT/'metrics'/f'{metric["id"]}.json', metric)
            metrics.append(metric)
            if len(metrics)%6 == 0 or len(metrics) == len(protocol['branches']):
                print(f'{len(metrics)}/{len(protocol["branches"])} complete: {metric["id"]}', flush=True)
    verify_hashes(protocol['source_hashes'])
    frame = pd.DataFrame(metrics).sort_values(['group', 'event', 'stage', 'model', 'method'])
    frame.to_csv(OUT/'metrics.csv', index=False, lineterminator='\n')
    dump(OUT/'source_guard.json', dict(protocol_sha256=protocol_sha, unchanged=True,
        checked_files=len(protocol['source_hashes']), completed_branches=len(metrics),
        utc=datetime.now(timezone.utc).isoformat()))
    summarize(frame)
    plot(frame)
    return frame


def summarize(frame):
    primary = frame[(frame.group == 'measured_origin') & (frame.event != 'push_3_strong')].copy()
    primary['domain_exit'] = primary.stop_reason.ne('window_end').astype(int)
    numbers = ['penalized_rms_error_deg', 'peak_tilt_deg', 'max_xy_error_m', 'min_height_m',
               'min_clearance_proxy_m', 'saturation_fraction', 'mpc_solver_failures', 'domain_exit']
    events = primary.groupby(['method', 'event', 'model'])[numbers].mean().reset_index()
    events.to_csv(OUT/'event_averages.csv', index=False, lineterminator='\n')
    summary = events.groupby('method')[numbers].mean()
    summary['primary_domain_exits_count'] = primary.groupby('method').domain_exit.sum()
    summary['strong_domain_exits_count'] = frame[frame.event.eq('push_3_strong')].groupby('method').stop_reason.apply(lambda s: s.ne('window_end').sum())
    for baseline in ('pid_current', 'pid_previous_tuned', 'eso_previous'):
        reference = float(summary.loc[baseline, 'penalized_rms_error_deg'])
        summary['rms_improvement_pct_vs_'+baseline] = 100.*(reference-summary.penalized_rms_error_deg)/reference
    summary.to_csv(OUT/'summary.csv', lineterminator='\n')
    print(summary.round(3).to_string(), flush=True)


def plot(frame=None):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    if frame is None:
        frame = pd.read_csv(OUT/'metrics.csv')
    methods = [m['id'] for m in fixed_methods()]
    colors = dict(zip(methods, ['#333333', '#777777', '#dc7f18', '#4386af', '#bf4a54', '#379260']))
    primary = frame[frame.group.eq('measured_origin')].copy()
    primary['case'] = primary.job+' / '+primary.model
    cases = [j['id']+' / '+m for j in f.jobs() for m in ['baseline', 'bias_xy', 'scale_bias_xy']]
    pivot = primary.pivot(index='case', columns='method', values='penalized_rms_error_deg').reindex(index=cases, columns=methods)
    delta = 100.*(pivot.sub(pivot.pid_current, axis=0)).div(pivot.pid_current, axis=0)
    fig, ax = plt.subplots(figsize=(11, 12))
    im = ax.imshow(delta, aspect='auto', cmap='RdBu_r', vmin=-50, vmax=50)
    for iy, case in enumerate(cases):
        for ix, method in enumerate(methods):
            selected = primary[primary.case.eq(case) & primary.method.eq(method)].iloc[0]
            mark = ' x' if selected.stop_reason != 'window_end' else ''
            ax.text(ix, iy, f'{delta.loc[case, method]:.0f}%'+mark, ha='center', va='center', fontsize=8)
    ax.set_yticks(range(len(cases)), [name.replace('U139_', '') for name in cases], fontsize=8)
    ax.set_xticks(range(len(methods)), methods, rotation=25, ha='right', fontsize=9)
    ax.set_title('Full-loop pointing RMS change vs current PID (negative better)\nx = offline domain exit, strong windows censored; retrospective model sensitivity')
    fig.colorbar(im, ax=ax, label='Change [%]', shrink=.6)
    fig.tight_layout(); fig.savefig(OUT/'all_cases.png', dpi=150); plt.close(fig)

    for event, stage, filename in [('push_1', 'release', 'small_recovery'), ('push_3_strong', 'late', 'strong_censored')]:
        fig, axs = plt.subplots(4, 1, figsize=(10, 10), sharex=True)
        for method in methods:
            record = primary[primary.event.eq(event) & primary.stage.eq(stage) & primary.model.eq('baseline') & primary.method.eq(method)].iloc[0]
            trace = pd.read_csv(OUT/'traces'/f'{record.id}.csv'); t = trace.arm_s-trace.arm_s.iloc[0]
            for ax, column in zip(axs, ['target_pointing_error_deg', 'tilt_deg', 'xy_error_m', 'clearance_proxy_m']):
                ax.plot(t, trace[column], label=method, color=colors[method])
        for ax, label in zip(axs, ['Goal error [deg]', 'Vertical tilt [deg]', 'XY target error [m]', 'Foot-clearance proxy [m]']):
            ax.set_ylabel(label); ax.grid(alpha=.25)
        axs[-1].axhline(0., color='k', linestyle=':', linewidth=.8)
        axs[-1].set_xlabel('Time after measured origin [s]'); axs[0].legend(ncol=3, fontsize=8)
        axs[0].set_title(f'U139 {event} {stage}; baseline plant hypothesis, full outer loops\nSame measured origin, frozen voltage/RC, no future measured target; geometry domain only')
        fig.tight_layout(); fig.savefig(OUT/f'{filename}.png', dpi=150); plt.close(fig)

    delay = frame[frame.group.eq('delay_sensitivity')]
    fig, axs = plt.subplots(2, 2, figsize=(11, 8))
    columns = ['penalized_rms_error_deg', 'max_xy_error_m', 'min_clearance_proxy_m', 'mpc_solver_failures']
    for method in methods:
        part = delay[delay.method.eq(method)].sort_values('physical_servo_delay_s')
        for ax, column in zip(axs.flat, columns):
            ax.plot(1000.*part.physical_servo_delay_s, part[column], '.-', color=colors[method], label=method)
    for ax, column in zip(axs.flat, columns):
        ax.set_xlabel('Actual post-origin gimbal delay [ms]'); ax.set_ylabel(column); ax.grid(alpha=.25)
    axs[0, 0].legend(fontsize=8)
    fig.suptitle('Fixed controllers; no oracle delay supplied\nU139 push 1 late origin, same physical initial state; hypothetical sensitivity, not new flight validation')
    fig.tight_layout(); fig.savefig(OUT/'delay_sensitivity.png', dpi=150); plt.close(fig)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('action', choices=('prepare', 'run', 'plot', 'status'))
    parser.add_argument('--workers', type=int, default=2)
    args = parser.parse_args()
    if args.action == 'prepare': prepare()
    elif args.action == 'run': run(args.workers)
    elif args.action == 'plot': plot()
    else:
        print('Completed metrics:', len(list((OUT/'metrics').glob('*.json'))))


if __name__ == '__main__':
    main()
