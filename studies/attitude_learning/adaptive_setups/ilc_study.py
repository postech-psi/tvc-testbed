"""Frozen-protocol repeated-maneuver ILC study, never a flight program."""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import copy
import json
import math
from pathlib import Path

import numpy as np
import pandas as pd

from studies.attitude_learning.benchmark import ROOT, dump, sha
from . import setups
from .ilc import NormOptimalILC, make_basis, project_coefficients, regularization_scale, stack_axes, unstack_axes

OUT = setups.OUT/'ilc'
CURRENT = dict(id='pid_current', kind='baseline')
ESO = dict(id='eso_w0.5', kind='dob', config=dict(dob_bandwidth_hz=.5))


def task_definitions():
    common = dict(duration_s=12., motion_start_s=2., motion_duration_s=8.,
                  score_start_s=2., thrust_ratio=1.18, thrust_amplitude=.025,
                  voltage_drop=.10, gyro_noise_dps=.5, attitude_noise_deg=.03)
    development = [
        dict(id='dev_nominal', seed=9100, voltage=10.35, phase=.1, amplitude_deg=2.5,
             payload_kg=0., payload_position_m=[0., 0., 0.], effectiveness=1., servo_delay_s=.03),
        dict(id='dev_load', seed=9200, voltage=10.15, phase=.4, amplitude_deg=3.,
             payload_kg=.020, payload_position_m=[.04, -.04, 0.], effectiveness=.95, servo_delay_s=.04),
    ]
    final = [
        dict(id='final_nominal', seed=10100, voltage=10.4, phase=.25, amplitude_deg=2.8,
             payload_kg=0., payload_position_m=[0., 0., 0.], effectiveness=1., servo_delay_s=.03),
        dict(id='final_load15', seed=10200, voltage=10.2, phase=.55, amplitude_deg=3.2,
             payload_kg=.015, payload_position_m=[.05, .04, 0.], effectiveness=.9, servo_delay_s=.035),
        dict(id='final_load25', seed=10300, voltage=10.1, phase=-.2, amplitude_deg=2.6,
             payload_kg=.025, payload_position_m=[-.06, .03, 0.], effectiveness=1.1, servo_delay_s=.04),
        dict(id='final_load10', seed=10400, voltage=10., phase=.7, amplitude_deg=3.1,
             payload_kg=.010, payload_position_m=[0., -.06, 0.], effectiveness=.85, servo_delay_s=.05),
    ]
    return [dict(common, **t) for t in development], [dict(common, **t) for t in final]


def basis_for(task):
    times = np.arange(round(task['duration_s']/setups.DT)+1)*setups.DT
    start, end = task['motion_start_s'], task['motion_start_s']+task['motion_duration_s']
    indices = np.flatnonzero((times >= start-1e-10) & (times <= end+1e-10))
    local = make_basis(times[indices]); n = len(times); m = len(indices)
    basis = np.zeros((2*n, 8))
    basis[indices, :4] = local[:m, :4]
    basis[n+indices, 4:] = local[m:, 4:]
    return times, basis


def read(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def assert_sources(protocol):
    for relative, digest in protocol['source_sha256'].items():
        if sha(ROOT/relative) != digest:
            raise AssertionError(f'Frozen source changed: {relative}')


def prepare():
    if (OUT/'protocol.json').exists():
        raise FileExistsError('Protocol exists; continue a named stage without overwriting it')
    dev, final = task_definitions()
    protected = read(ROOT/'out/attitude_learning/flight_domain/protocol.json')['protected_sha256']
    own = [Path(__file__), Path(__file__).with_name('ilc.py'), Path(__file__).with_name('setups.py'),
           ROOT/'studies/attitude_learning/flight_domain/effective_allocation.py',
           ROOT/'studies/attitude_learning/flight_domain/actuator_integration.py']
    sources = dict(protected)
    sources.update({str(p.relative_to(ROOT)).replace('\\', '/'): sha(p) for p in own})
    protocol = dict(scope='Offline attitude-only repeated-task study; no deployment or hardware commands.',
        interpretation='New final physical conditions, but each receives four complete support repetitions of its known motion. Not zero-shot or new-motion generalization.',
        development_tasks=dev, final_tasks=final,
        payload_status='Known mass/inertia shared; unknown CG shift/effectiveness/delay are declared hypotheses, not current hardware measurements.',
        baseline=CURRENT, eso=ESO,
        pid_grid=[dict(id=f'pid_a{a:g}_r{r:g}', kind='baseline', gains=dict(angle_p=a, rate_p=r))
                  for a in (2.25, 3., 4.) for r in (8., 9., 10.)],
        learning_grid=[dict(id=f'eta{eta:g}_beta{beta:g}', eta=eta, beta_ratio=beta, lambda_ratio=.01)
                       for eta in (.35, .7, 1.) for beta in (.03, .3)],
        support_trials=4, final_query_trials=3,
        nominal_sensitivity='Central finite difference +/-0.3 deg coefficient, fixed nominal full plant and each feedback method, zero noise; outputs measured angle channels only.',
        nominal_ff='argmin ||goal-y_nominal-Sw||²+.01*mean(diag(S.T@S))*||w||²; same radial 2 deg bound/basis as ILC.',
        ilc_error='Original desired minus measured x/y Euler angles; complete prior trial only, axis-major; true state used only for scores.',
        selection='Lowest mean stopped-penalized RMS on two development query trials; ties break candidate ID.',
        source_sha256=sources,
        negative_controls=dict(source_task='final_load15',
            wrong_motion='phase +.9 rad and amplitude * .8; reuse frozen learned weights without new support, compare freshly computed nominal FF',
            nonrepeatable_pulse='Query-only .08 N m pulse lasting .15s at 5.3/6.1/6.9 s; angles .3/1.4/2.5 rad; no support pulses'),
        all_scores='Original desired thrust-axis pointing error, stopped remainder penalized45deg; report command, saturation, full translation and no-contact-model caveat.')
    dump(OUT/'protocol.json', protocol)
    return protocol


def job(task, method, correction, seed, path, nominal=False):
    return dict(task=task, method=method, correction=correction, noise_seed=seed, nominal=nominal, save=path)


def batch(jobs, workers):
    if workers == 1:
        return [setups.worker(j) for j in jobs]
    with ProcessPoolExecutor(max_workers=workers) as pool:
        return list(pool.map(setups.worker, jobs))


def nominal_model(task, method, workers):
    folder = OUT/'nominal'/task['id']/method['id']
    cache = folder/'model.npz'
    if cache.exists():
        with np.load(cache) as values:
            return {key: values[key].copy() for key in values.files}
    _, basis = basis_for(task)
    epsilon = np.radians(.3)
    jobs = [job(task, method, None, 0, folder/'zero.csv', True)]
    for column in range(8):
        for sign, label in ((1., 'plus'), (-1., 'minus')):
            correction = unstack_axes(sign*epsilon*basis[:, column])
            jobs.append(job(task, method, correction, 0, folder/f'column{column}_{label}.csv', True))
    results = batch(jobs, workers)
    n = len(basis)//2
    if any(len(frame) != n or metric['stop_reason'] != 'window_end' for frame, metric in results):
        raise RuntimeError('Nominal sensitivity requires all complete trajectories')
    output = lambda frame: stack_axes(frame[['measured_x_rad', 'measured_y_rad']].to_numpy())
    zero = output(results[0][0])
    sensitivity = np.column_stack([(output(results[1+2*k][0])-output(results[2+2*k][0]))/(2*epsilon)
                                   for k in range(8)])
    goal = stack_axes(results[0][0][['goal_x_rad', 'goal_y_rad']].to_numpy())
    scale = regularization_scale(sensitivity)
    w = np.linalg.solve(sensitivity.T@sensitivity+.01*scale*np.eye(8), sensitivity.T@(goal-zero))
    w = project_coefficients(w, basis, 2.)
    data = dict(basis=basis, S=sensitivity, w0=w, goal=goal, nominal_output=zero)
    np.savez_compressed(cache, **data)
    dump(folder/'receipt.json', dict(task=task['id'], method=method['id'], branches=len(jobs),
        epsilon_rad=float(epsilon), sensitivity_singular_values=np.linalg.svd(sensitivity, compute_uv=False).tolist(),
        regularization_scale=scale, nominal_ff_coefficients=w.tolist(),
        maximum_offset_deg=float(np.degrees(np.max(np.abs(basis@w)))), model_sha256=sha(cache)))
    return data


def support(task, candidate, data, folder, workers=1):
    scale = regularization_scale(data['S'])
    learner = NormOptimalILC(data['S'], data['basis'], lambda_=candidate['lambda_ratio']*scale,
        beta=candidate['beta_ratio']*scale, eta=candidate['eta'], initial_coefficients=data['w0'])
    rows = []
    for trial in range(4):
        used = learner.coefficients
        frame, metric = setups.run_trial(task, ESO, learner.offsets(), noise_seed=task['seed']+trial,
                                        save=folder/f'support{trial}.csv')
        metric.update(phase='support', support_index=trial, candidate=candidate['id'])
        rows.append(metric)
        if metric['stop_reason'] == 'window_end' and len(frame)*2 == len(data['basis']):
            error = stack_axes(frame[['goal_x_rad', 'goal_y_rad']].to_numpy()-frame[['measured_x_rad', 'measured_y_rad']].to_numpy())
            learner.update(error, trial_id=trial, completed=True, coefficients_used=used)
        else:
            # Preserve stopped data, never pad unknown errors into a learning update.
            break
    frozen = learner.freeze()
    dump(folder/'learning.json', dict(candidate=candidate, task=task['id'], support_metrics=rows,
        history=learner.history, frozen_coefficients=frozen.tolist(), completed_updates=len(learner.history),
        learner_inputs='Only original goal, measured attitude from completed supports, known nominal S/basis, previous weights.'))
    return learner.offsets(), rows, frozen


def development(workers):
    protocol = read(OUT/'protocol.json'); assert_sources(protocol)
    if (OUT/'selection.json').exists():
        raise FileExistsError('Development already selected; refusing outcome retuning')
    dev = protocol['development_tasks']
    jobs = [job(task, method, None, task['seed']+50, OUT/'development/pid'/f"{task['id']}_{method['id']}.csv")
            for method in protocol['pid_grid'] for task in dev]
    metrics = [m for _, m in batch(jobs, workers)]
    pid_scores = pd.DataFrame(metrics).groupby('method').rms_error_deg.mean()
    best_id = min(pid_scores.index, key=lambda name: (pid_scores[name], name))
    tuned = next(m for m in protocol['pid_grid'] if m['id'] == best_id)
    pd.DataFrame(metrics).to_csv(OUT/'development/pid_metrics.csv', index=False, lineterminator='\n')
    scores, histories = [], []
    for task in dev:
        data = nominal_model(task, ESO, workers)
        for candidate in protocol['learning_grid']:
            folder = OUT/'development/learning'/task['id']/candidate['id']
            correction, supports, _ = support(task, candidate, data, folder)
            frame, metric = setups.run_trial(task, ESO, correction, noise_seed=task['seed']+50, save=folder/'query.csv')
            metric.update(candidate=candidate['id'], phase='query', support_index=4)
            scores.append(metric); histories.extend(supports+[metric])
            print('development', task['id'], candidate['id'], round(metric['rms_error_deg'], 4), flush=True)
    table = pd.DataFrame(scores)
    mean = table.groupby('candidate').rms_error_deg.mean()
    choice = min(mean.index, key=lambda name: (mean[name], name))
    selection = dict(protocol_sha256=sha(OUT/'protocol.json'), selected_pid=tuned,
        selected_ilc=next(c for c in protocol['learning_grid'] if c['id'] == choice),
        pid_scores=pid_scores.to_dict(), ilc_scores=mean.to_dict(),
        source='Two development tasks only; fifth trial has fresh noise, no query-to-weight update.')
    assert_sources(protocol)
    pd.DataFrame(histories).to_csv(OUT/'development/learning_curves.csv', index=False, lineterminator='\n')
    table.to_csv(OUT/'development/query_metrics.csv', index=False, lineterminator='\n')
    dump(OUT/'selection.json', selection)
    print('selection', choice, best_id, flush=True)


def enrich(frame, metric, method_id, phase):
    metric = dict(metric, comparison=method_id, phase=phase)
    displacement = np.sqrt((frame.pos_x_m-frame.pos_x_m.iloc[0])**2+(frame.pos_y_m-frame.pos_y_m.iloc[0])**2)
    metric.update(max_horizontal_displacement_m=float(displacement.max()),
        final_height_m=float(frame.pos_z_m.iloc[-1]), min_height_m=float(frame.pos_z_m.min()),
        lateral_rate_rms_dps=float(np.sqrt(np.mean(frame.wx_dps**2+frame.wy_dps**2))),
        ring_command_rms_deg=float(np.sqrt(np.mean(frame.inner_deg**2+frame.outer_deg**2))))
    return metric


def final(workers):
    protocol = read(OUT/'protocol.json'); assert_sources(protocol)
    selection_path = OUT/'selection.json'; selection = read(selection_path); selection_hash = sha(selection_path)
    if selection['protocol_sha256'] != sha(OUT/'protocol.json'):
        raise AssertionError('Selection protocol binding differs')
    if (OUT/'final_receipt.json').exists():
        raise FileExistsError('Final results frozen; refusing a second final sweep')
    dump(OUT/'final_lock.json', dict(selection_sha256=selection_hash, protocol_sha256=sha(OUT/'protocol.json'),
                                    source_sha256=protocol['source_sha256']))
    metrics, curves, learned = [], [], {}
    bases = [CURRENT, selection['selected_pid'], ESO]
    for task in protocol['final_tasks']:
        models = {m['id']: nominal_model(task, m, workers) for m in bases}
        data = models[ESO['id']]
        correction, supports, coefficients = support(task, selection['selected_ilc'], data,
                                                     OUT/'final'/task['id']/'learning')
        curves.extend(supports); learned[task['id']] = (correction, coefficients, data)
        configs = []
        for method in bases:
            data_m = models[method['id']]
            configs.extend([(method['id'], method, None),
                            (method['id']+'_nominal_ff', method, unstack_axes(data_m['basis']@data_m['w0']))])
        configs.append(('eso_ilc', ESO, correction))
        jobs, labels = [], []
        for query in range(3):
            for label, method, planned in configs:
                path = OUT/'final'/task['id']/f'query{query}_{label}.csv'
                jobs.append(job(task, method, planned, task['seed']+100+query, path)); labels.append(label)
        for (frame, metric), label in zip(batch(jobs, workers), labels):
            metrics.append(enrich(frame, metric, label, 'final'))
        print('final', task['id'], 'queries', len(jobs), flush=True)
    source = next(t for t in protocol['final_tasks'] if t['id'] == 'final_load15')
    reused, coefficients, data = learned[source['id']]
    wrong = dict(source, id='negative_wrong_motion', phase=source['phase']+.9,
                 amplitude_deg=source['amplitude_deg']*.8)
    wrong_model = nominal_model(wrong, ESO, workers)
    for group in ('wrong_motion', 'nonrepeatable_pulse'):
        for query in range(3):
            task = copy.deepcopy(wrong if group == 'wrong_motion' else source)
            task['id'] = 'negative_'+group
            if group == 'nonrepeatable_pulse':
                task.update(pulse_Nm=.08, pulse_start_s=5.3+.8*query, pulse_angle=.3+1.1*query)
            nominal = wrong_model if group == 'wrong_motion' else data
            configs = [('eso_nominal_ff', unstack_axes(nominal['basis']@nominal['w0'])), ('eso_ilc_reused', reused)]
            jobs = [job(task, ESO, corr, source['seed']+200+query,
                        OUT/'negative'/group/f'query{query}_{label}.csv') for label, corr in configs]
            for (frame, metric), (label, _) in zip(batch(jobs, workers), configs):
                metrics.append(enrich(frame, metric, label, 'negative'))
    assert_sources(protocol)
    if sha(selection_path) != selection_hash:
        raise AssertionError('Selection changed during final evaluation')
    pd.DataFrame(metrics).to_csv(OUT/'metrics.csv', index=False, lineterminator='\n')
    pd.DataFrame(curves).to_csv(OUT/'final_support_metrics.csv', index=False, lineterminator='\n')
    trace_paths = list(OUT.glob('nominal/*/*/*.csv'))+list(OUT.glob('development/**/*.csv'))+list(OUT.glob('final/**/*.csv'))+list(OUT.glob('negative/**/*.csv'))
    dump(OUT/'final_receipt.json', dict(selection_sha256=selection_hash, protocol_sha256=sha(OUT/'protocol.json'),
        final_query_branches=84, final_support_branches=len(curves), negative_query_branches=12,
        final_nominal_branches=221, development_pid_branches=18, development_ilc_branches=60,
        development_nominal_branches=34,
        note='Nominal count includes 4 final setups x3 feedback methods x17 plus wrong-motion ESO x17.',
        completed=True, source_unchanged=True, hardware_commands=False,
        trace_sha256={str(p.relative_to(OUT)).replace('\\', '/'): sha(p) for p in trace_paths},
        metrics_sha256=sha(OUT/'metrics.csv')))
    plots()


def plots():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    metrics = pd.read_csv(OUT/'metrics.csv'); main = metrics[metrics.phase == 'final']
    order = ['pid_current', 'pid_current_nominal_ff', read(OUT/'selection.json')['selected_pid']['id'],
             read(OUT/'selection.json')['selected_pid']['id']+'_nominal_ff', 'eso_w0.5', 'eso_w0.5_nominal_ff', 'eso_ilc']
    fig, axes = plt.subplots(1, 2, figsize=(15, 5), constrained_layout=True)
    pivot = main.pivot_table(index='task', columns='comparison', values='rms_error_deg')[order]
    pivot.plot.bar(ax=axes[0], width=.85); axes[0].set_ylabel('Original-reference pointing RMS (deg)')
    axes[0].set_xlabel('Final condition (four same-motion support trials only for ILC)')
    axes[0].tick_params(axis='x', rotation=20); axes[0].legend(fontsize=7)
    for task in pivot.index:
        rows = pd.read_csv(OUT/'final'/task/'learning'/'support0.csv')
        history = read(OUT/'final'/task/'learning'/'learning.json')['support_metrics']
        y = [r['rms_error_deg'] for r in history]+[float(pivot.loc[task, 'eso_ilc'])]
        axes[1].plot(range(len(y)), y, 'o-', label=task)
    axes[1].set_xticks(range(5), ['support1', 'support2', 'support3', 'support4', 'frozen query\n(mean of3)'])
    axes[1].set_ylabel('Pointing RMS (deg)'); axes[1].set_title('No query error updates the learner')
    axes[1].legend(fontsize=8); fig.savefig(OUT/'summary.png', dpi=160); plt.close(fig)
    fig, axes = plt.subplots(3, 2, figsize=(14, 10), constrained_layout=True)
    chosen = ['final_load15', 'final_load25']
    for column, task in enumerate(chosen):
        for label, color in [('pid_current_nominal_ff', '#2473ae'), ('eso_w0.5_nominal_ff', '#e28728'), ('eso_ilc', '#168e69')]:
            frame = pd.read_csv(OUT/'final'/task/f'query0_{label}.csv')
            axes[0, column].plot(frame.t_s, frame.pointing_error_deg, label=label, color=color)
            axes[1, column].plot(frame.t_s, frame.true_x_rad*180/np.pi, color=color)
            axes[2, column].plot(frame.t_s, frame.correction_x_rad*180/np.pi, color=color)
        axes[1, column].plot(frame.t_s, frame.goal_x_rad*180/np.pi, '--', color='black', label='original desired x')
        axes[0, column].set_title(task); axes[0, column].legend(fontsize=8)
        axes[1, column].legend(fontsize=8); axes[2, column].set_xlabel('Time (s)')
        for ax, text in zip(axes[:, column], ['Pointing error (deg)', 'True x angle for scoring (deg)', 'Planned x correction (deg)']):
            ax.set_ylabel(text); ax.grid(alpha=.2)
    fig.savefig(OUT/'responses.png', dpi=160); plt.close(fig)
    negative = metrics[metrics.phase == 'negative']
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.5), constrained_layout=True)
    negative.pivot_table(index='task', columns='comparison', values='rms_error_deg').plot.bar(ax=axes[0])
    axes[0].set_ylabel('Pointing RMS (deg)'); axes[0].set_title('Frozen weights reused, no new support')
    axes[0].tick_params(axis='x', rotation=10)
    main.pivot_table(index='task', columns='comparison', values='max_horizontal_displacement_m')[['eso_w0.5_nominal_ff', 'eso_ilc']].plot.bar(ax=axes[1])
    axes[1].set_ylabel('Maximum horizontal displacement (m)'); axes[1].set_title('Attitude-only assay; no altitude/contact control')
    axes[1].tick_params(axis='x', rotation=10)
    fig.savefig(OUT/'negative_and_translation.png', dpi=160); plt.close(fig)
    summary = dict(per_task=pivot.reset_index().to_dict(orient='records'),
        mean_scores=main.groupby('comparison').rms_error_deg.mean().to_dict(),
        negative_scores=negative.groupby(['task', 'comparison']).rms_error_deg.mean().unstack().reset_index().to_dict(orient='records'),
        all_stops=metrics.stop_reason.value_counts().to_dict(),
        selection=read(OUT/'selection.json'),
        caveat='Conditional repeatable-motion result after four support repetitions; no future-query learning, flight validation or new-motion generalization claim.')
    dump(OUT/'summary.json', summary)
    table = pivot.round(4).to_markdown()
    report = '# Repeated-maneuver ILC study\n\n'+summary['caveat']+'\n\n'+table+'\n\n'
    report += 'All RMS values refer to the original desired attitude. Nominal FF uses the same known model, basis and 2 degree bound. '
    report += 'The ILC starts from ESO nominal FF and only observes four completed support-trial measured attitude errors. '
    report += 'True state is used for scoring only. Negative controls reuse frozen weights without new support. '
    report += 'This full rigid-body simulation propagates translation but has no height/contact controller; displacement is an assay limitation, not a demonstrated flight trajectory.\n\n'
    report += '![Scores and training curves](summary.png)\n\n![Fixed selected examples](responses.png)\n\n![Negative controls and translation](negative_and_translation.png)\n'
    (OUT/'REPORT.md').write_text(report, encoding='utf-8', newline='\n')


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('--stage', choices=('prepare', 'development', 'final', 'plots', 'all'), default='all')
    parser.add_argument('--workers', type=int, default=2); args = parser.parse_args()
    if not 1 <= args.workers <= 4: raise ValueError('Use one to four workers')
    if args.stage in ('prepare', 'all'): prepare()
    if args.stage in ('development', 'all'): development(args.workers)
    if args.stage in ('final', 'all'): final(args.workers)
    if args.stage == 'plots': plots()


if __name__ == '__main__':
    main()
