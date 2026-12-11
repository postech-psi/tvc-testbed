"""Last posthoc fixed tuned-PID comparator; no learning or gain selection."""
from pathlib import Path
import numpy as np
import pandas as pd
from . import ilc_study as study
from .ilc import unstack_axes, stack_axes, regularization_scale, project_coefficients
from .ilc_guarded_final import verify_sources


OUT = study.OUT/'repeatable_pulse/posthoc_pid_comparator'


def new_nominal(task, method, folder, workers):
    _, basis = study.basis_for(task); epsilon = np.radians(.3)
    jobs = [study.job(task, method, None, 0, folder/'zero.csv', True)]
    for k in range(8):
        for sign, name in ((1., 'plus'), (-1., 'minus')):
            jobs.append(study.job(task, method, unstack_axes(sign*epsilon*basis[:, k]),
                                  0, folder/f'column{k}_{name}.csv', True))
    results = study.batch(jobs, workers)
    if any(m['stop_reason'] != 'window_end' or len(f)*2 != len(basis) for f, m in results):
        raise AssertionError('All nominal differences must complete')
    output = lambda f: stack_axes(f[['measured_x_rad', 'measured_y_rad']].to_numpy())
    sensitivity = np.column_stack([(output(results[1+2*k][0])-output(results[2+2*k][0]))/(2*epsilon) for k in range(8)])
    goal = stack_axes(results[0][0][['goal_x_rad', 'goal_y_rad']].to_numpy())
    scale = regularization_scale(sensitivity)
    w = np.linalg.solve(sensitivity.T@sensitivity+.01*scale*np.eye(8), sensitivity.T@(goal-output(results[0][0])))
    w = project_coefficients(w, basis)
    path = folder/'model.npz'; np.savez_compressed(path, S=sensitivity, basis=basis, w0=w)
    study.dump(folder/'receipt.json', dict(model_sha256=study.sha(path), branches=17,
        procedure='Unchanged central difference .3deg, ridge .01*mean diag(S.T@S), same2deg projection.'))
    return unstack_axes(basis@w)


def main():
    import argparse
    parser = argparse.ArgumentParser(); parser.add_argument('--workers', type=int, default=4)
    args = parser.parse_args()
    if not 1 <= args.workers <= 4: raise ValueError('Use one to four workers')
    if (OUT/'protocol.json').exists(): raise FileExistsError('Preserve posthoc comparator')
    folder = study.OUT/'repeatable_pulse'
    repeated = study.read(folder/'protocol.json')
    selected = study.read(study.OUT/'selection.json')['selected_pid']
    sources = dict(repeated['source_sha256'])
    for path in (Path(__file__), folder/'protocol.json', folder/'metrics.csv', folder/'receipt.json'):
        sources[str(path.relative_to(study.ROOT)).replace('\\', '/')] = study.sha(path)
    verify_sources(sources)
    study.dump(OUT/'protocol.json', dict(status='Posthoc direct comparator declared after repeated-pulse results; no tuning or retraining.',
        fixed_pid=selected, cases=repeated['cases'], queries=3,
        seeds='Exactly source seed+200+[0,1,2], matching repeated-pulse queries.',
        nominal_method='Same nominal full-plant central8coefficient sensitivity, .3deg, ridge .01scale, same2deg bound; pulse absent from nominal plant.',
        nominal_branch_count=34, query_branch_count=12,
        cache_policy='Read two existing final-case caches; create two missing dev-case caches only in this new output namespace.',
        source_sha256=sources))
    jobs = []
    for task in repeated['cases']:
        cached = study.OUT/'nominal'/task['source_case']/selected['id']/'model.npz'
        if cached.exists():
            assert study.sha(cached) == study.read(cached.with_name('receipt.json'))['model_sha256']
            with np.load(cached) as data: correction = unstack_axes(data['basis']@data['w0'])
        else:
            correction = new_nominal(task, selected, OUT/'nominal'/task['source_case'], args.workers)
        for query in range(3):
            jobs.append(study.job(task, selected, correction, task['seed']+200+query,
                                  OUT/task['id']/f'query{query}_tuned_pid_ff.csv'))
    rows = [study.enrich(frame, metric, 'tuned_pid_nominal_ff', 'repeatable')
            for frame, metric in study.batch(jobs, args.workers)]
    new = pd.DataFrame(rows); new.to_csv(OUT/'metrics.csv', index=False, lineterminator='\n')
    old = pd.read_csv(folder/'metrics.csv'); old = old[old.phase == 'repeatable']
    combined = pd.concat((old, new), ignore_index=True)
    table = combined.pivot_table(index='task', columns='comparison', values='rms_error_deg')
    summary = dict(per_case=table.reset_index().to_dict(orient='records'),
        means=combined.groupby('comparison').rms_error_deg.mean().to_dict(),
        note='Direct matched-noise PID comparator; learning increment must still be attributed against ESO+nominalFF, not all PID-to-ILC difference.')
    study.dump(OUT/'summary.json', summary)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(11, 5), constrained_layout=True)
    table[['tuned_pid_nominal_ff', 'eso_nominal_ff', 'eso_ilc']].plot.bar(ax=ax, color=['#2473ae', '#e28728', '#168e69'])
    ax.set_ylabel('Original-reference pointing RMS (deg)'); ax.set_title('Repeatable pulse: matched query seeds, fixed tuned PID + equal model FF')
    ax.tick_params(axis='x', rotation=15); fig.savefig(OUT/'summary.png', dpi=160); plt.close(fig)
    verify_sources(sources)
    study.dump(OUT/'receipt.json', dict(protocol_sha256=study.sha(OUT/'protocol.json'), sources_unchanged=True,
        nominal_branches=34, query_branches=12, original_pulse_results_unchanged=True,
        traces={str(p.relative_to(OUT)).replace('\\', '/'): study.sha(p) for p in OUT.glob('**/*.csv')}))
    print(summary)


if __name__ == '__main__': main()
