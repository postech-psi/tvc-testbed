"""Post-primary exploratory repeated-pulse assay; fixed selected learner.

No retuning or new basis. Earlier plant cases are reused, so only fresh query
data is held out. A synthetic pulse repeats during support and primary queries;
its magnitude/timing never enters the nominal model or learner preview.
"""
from pathlib import Path
import math
import numpy as np
import pandas as pd
from . import ilc_study as study
from .ilc import unstack_axes
from .ilc_guarded_final import verify_sources, cache_hashes


OUT = study.OUT/'repeatable_pulse'


def definitions(protocol):
    source_tasks = {t['id']: t for t in protocol['development_tasks']+protocol['final_tasks']}
    names = ['dev_nominal', 'dev_load', 'final_load15', 'final_load10']
    tasks = []
    for index, name in enumerate(names):
        source = source_tasks[name]
        task = dict(source, id='repeat_'+name, source_case=name, seed=121000+1000*index,
            pulse_Nm=[.04, .06, .08, .10][index], pulse_start_s=[4.2, 5.1, 6., 6.7][index],
            pulse_angle=[0., .9, 1.8, -.6][index])
        tasks.append(task)
    return tasks


def main():
    import argparse
    parser = argparse.ArgumentParser(); parser.add_argument('--workers', type=int, default=2)
    args = parser.parse_args()
    if not 1 <= args.workers <= 4: raise ValueError('Use one to four workers')
    if (OUT/'protocol.json').exists(): raise FileExistsError('Preserve existing exploration')
    parent = study.read(study.OUT/'protocol.json')
    selection = study.read(study.OUT/'selection.json')['selected_ilc']
    sources = study.read(study.OUT/'transitive_final_lock.json')['source_sha256']
    verify_sources(sources)
    sources = dict(sources, **cache_hashes())
    for path in (Path(__file__), study.OUT/'final_receipt.json', study.OUT/'selection.json'):
        sources[str(path.relative_to(study.ROOT)).replace('\\', '/')] = study.sha(path)
    cases = definitions(parent)
    negatives = []
    rng = np.random.default_rng(2026110703)
    for task in cases:
        for query in range(3):
            negatives.append(dict(source_case=task['source_case'], query=query,
                opposite_angle=task['pulse_angle']+math.pi,
                random_start_s=float(rng.uniform(3.2, 8.3)), random_angle=float(rng.uniform(-math.pi, math.pi))))
    protocol = dict(status='Post-primary exploratory extension. No parameter or basis tuning after primary outcomes.',
        hypothesis='Past repeated measured errors might anticipate a repeated mechanical disturbance; a negative result is retained.',
        cases=cases, selected_learning_configuration=selection, support_trials=4, query_trials=3,
        negative_queries=negatives, pulse_duration_s=.15,
        disturbance_status='Synthetic external moment hypotheses from existing Pulse family, not measured hand-force traces or new actuator calibration.',
        data_boundary='Only four complete previous measured attitude-error vectors update coefficients. Pulse times/forces are plant inputs only; no pulse in nominal S or model FF.',
        split='Earlier physical cases reused. Three query noise realizations per case are fresh relative to its four supports; not independent new physical confirmation.',
        frozen_basis='Original eight low-frequency smooth zero-DC coefficients, same2deg bound; cannot be expanded if a short pulse is not representable.',
        comparisons='ESO+nominal FF versus same ESO+fixed selected ILC initialized from nominal FF.',
        source_sha256=sources)
    study.dump(OUT/'protocol.json', protocol)
    all_metrics, supports = [], []
    for task in cases:
        path = study.OUT/'nominal'/task['source_case']/study.ESO['id']/'model.npz'
        with np.load(path) as cache:
            data = {key: cache[key].copy() for key in cache.files}
        nominal = unstack_axes(data['basis']@data['w0'])
        learned, history, weights = study.support(task, selection, data, OUT/task['id']/'learning')
        supports.extend(history)
        jobs, labels = [], []
        for group in ('repeatable', 'opposite', 'random_phase'):
            for query in range(3):
                condition = dict(task)
                control = next(n for n in negatives if n['source_case'] == task['source_case'] and n['query'] == query)
                if group == 'opposite': condition['pulse_angle'] = control['opposite_angle']
                if group == 'random_phase':
                    condition.update(pulse_start_s=control['random_start_s'], pulse_angle=control['random_angle'])
                seed = task['seed']+200+query+{'repeatable': 0, 'opposite': 100, 'random_phase': 200}[group]
                for label, correction in [('eso_nominal_ff', nominal), ('eso_ilc', learned)]:
                    save = OUT/task['id']/f'{group}_query{query}_{label}.csv'
                    jobs.append(study.job(condition, study.ESO, correction, seed, save)); labels.append((label, group))
        for (frame, metric), (label, group) in zip(study.batch(jobs, args.workers), labels):
            all_metrics.append(study.enrich(frame, metric, label, group))
        print('repeatable exploration', task['id'], '18 frozen queries complete', flush=True)
    verify_sources(sources)
    metrics = pd.DataFrame(all_metrics)
    metrics.to_csv(OUT/'metrics.csv', index=False, lineterminator='\n')
    pd.DataFrame(supports).to_csv(OUT/'support_metrics.csv', index=False, lineterminator='\n')
    pivot = metrics.pivot_table(index=['task', 'phase'], columns='comparison', values='rms_error_deg')
    summary = dict(per_case=pivot.reset_index().to_dict(orient='records'),
        phase_means=metrics.groupby(['phase', 'comparison']).rms_error_deg.mean().unstack().reset_index().to_dict(orient='records'),
        stop_counts=metrics.stop_reason.value_counts().to_dict(),
        interpretation='Exploratory fixed-basis repeated-pulse result, not a neural or new-physical-domain validation.')
    study.dump(OUT/'summary.json', summary)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 2, figsize=(13, 4.8), constrained_layout=True)
    pivot.xs('repeatable', level='phase').plot.bar(ax=axes[0], color=['#168e69', '#e28728'])
    axes[0].set_title('Repeatable pulse: four prior support trials'); axes[0].set_ylabel('Pointing RMS (deg)')
    axes[0].tick_params(axis='x', rotation=15)
    metrics.groupby(['phase', 'comparison']).rms_error_deg.mean().unstack().plot.bar(ax=axes[1], color=['#168e69', '#e28728'])
    axes[1].set_title('Frozen weights; changed disturbance gets no new support')
    axes[1].set_ylabel('Mean across4 earlier physical cases (deg)'); axes[1].tick_params(axis='x', rotation=10)
    fig.savefig(OUT/'summary.png', dpi=160); plt.close(fig)
    report = '# Exploratory repeated-pulse extension\n\n'+protocol['status']+'\n\n'+protocol['split']+'\n\n'
    report += pivot.round(5).to_markdown()+'\n\n'
    report += 'All pulse profiles were frozen before this extension ran. The selected learner, eight coefficients, nominal models and bounds are unchanged. '
    report += 'Pulse timing is unavailable to the learner except through previous completed measured responses. '
    report += 'Short pulses may lie outside the expressiveness of this deliberately fixed low-frequency basis. '
    report += 'The assay remains attitude-only with unregulated translation/height, not a runnable hover-flight protocol.\n\n![Results](summary.png)\n'
    (OUT/'REPORT.md').write_text(report, encoding='utf-8', newline='\n')
    verify_sources(sources)
    study.dump(OUT/'receipt.json', dict(protocol_sha256=study.sha(OUT/'protocol.json'),
        sources_unchanged=True, support_branches=len(supports), query_branches=len(all_metrics),
        primary_result_unchanged=True, trace_sha256={str(p.relative_to(OUT)).replace('\\', '/'): study.sha(p)
                                                    for p in OUT.glob('**/*.csv')},
        metrics_sha256=study.sha(OUT/'metrics.csv')))
    print(summary['phase_means'])


if __name__ == '__main__': main()
