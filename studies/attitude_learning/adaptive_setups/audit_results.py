"""Read-only verification of completed setup studies; never runs a controller.

The optional output is an audit record, not a performance-success assertion.
Both guarded final receipts must exist before outcomes are read.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[3]
OUT = ROOT / 'out/attitude_learning/adaptive_setups'


def read(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def verify(base, entries):
    for relative, digest in entries.items():
        path = (base / relative).resolve()
        assert path.is_relative_to(ROOT), relative
        assert sha(path) == digest, f'Hash changed: {path}'


def scalar(value):
    return value.item() if isinstance(value, np.generic) else value


def score(frame, start, end):
    segment = frame[frame.t_s >= start]
    area = float(np.trapezoid(segment.pointing_error_deg**2, segment.t_s)) if len(segment) > 1 else 0.
    elapsed = max(0., float(segment.t_s.iloc[-1]) - start) if len(segment) else 0.
    return np.sqrt((area + 45**2 * max(0., end-start-elapsed)) / (end-start))


def comparison(frame, index, method, reference, label='method'):
    pair = frame.pivot(index=index, columns=label, values='rms_error_deg')[[method, reference]]
    left, right = pair[method], pair[reference]
    relative = 100 * (left / right - 1)
    return dict(method=method, reference=reference, paired_rows=len(pair),
                method_mean_deg=float(left.mean()), reference_mean_deg=float(right.mean()),
                mean_reduction_percent=float(100 * (1-left.mean()/right.mean())),
                wins=int((left < right).sum()), worst_paired_deterioration_percent=float(relative.max()),
                per_pair=[dict(pair=str(key), method_deg=float(left.loc[key]), reference_deg=float(right.loc[key]),
                               deterioration_percent=float(relative.loc[key])) for key in pair.index])


def supplemental():
    result = {}
    folder = OUT/'ilc/posthoc_transfer_control'
    if (folder/'receipt.json').exists():
        protocol, receipt = read(folder/'protocol.json'), read(folder/'receipt.json')
        assert sha(folder/'protocol.json') == receipt['protocol_sha256']
        assert sha(folder/'metrics.csv') == receipt['metrics_sha256']
        verify(ROOT, protocol['binding_sha256']); verify(folder, receipt['traces'])
        metrics = pd.read_csv(folder/'metrics.csv')
        assert len(metrics) == receipt['branches'] == 3
        for query, row in enumerate(metrics.itertuples()):
            trace = pd.read_csv(folder/f'query{query}_stale_nominal_ff.csv')
            assert abs(score(trace, 2., 12.)-row.rms_error_deg) < 1e-10
        primary = pd.read_csv(OUT/'ilc/metrics.csv')
        old = primary[primary.task == 'negative_wrong_motion']
        means = old.groupby('comparison').rms_error_deg.mean().to_dict()
        means['stale_nominal_ff'] = float(metrics.rms_error_deg.mean())
        result['stale_feedforward'] = dict(branches=3, mean_scores_deg=means, integrity_verified=True,
            interpretation='Posthoc attribution diagnostic: old nominal feedforward accounts for almost all changed-motion deterioration.')
    folder = OUT/'ilc/repeatable_pulse'
    if (folder/'receipt.json').exists():
        protocol, receipt = read(folder/'protocol.json'), read(folder/'receipt.json')
        assert sha(folder/'protocol.json') == receipt['protocol_sha256']
        assert sha(folder/'metrics.csv') == receipt['metrics_sha256']
        verify(ROOT, protocol['source_sha256']); verify(folder, receipt['trace_sha256'])
        frame, support = pd.read_csv(folder/'metrics.csv'), pd.read_csv(folder/'support_metrics.csv')
        assert len(frame) == receipt['query_branches'] == 72
        assert len(support) == receipt['support_branches'] == 16
        cases = {task['id']:task for task in protocol['cases']}
        corrections = {}
        for row in frame.itertuples():
            source = cases[row.task]
            offset = {'repeatable':0,'opposite':100,'random_phase':200}[row.phase]
            query = int(row.noise_seed-source['seed']-200-offset)
            trace = pd.read_csv(folder/row.task/f'{row.phase}_query{query}_{row.comparison}.csv')
            assert abs(score(trace, 2., 12.)-row.rms_error_deg) < 1e-10
            values = trace[['correction_x_rad','correction_y_rad']].values
            key = (row.task,row.comparison)
            if key in corrections:
                assert np.array_equal(corrections[key],values)
            corrections[key] = values
        for task in cases:
            history = read(folder/task/'learning/learning.json')['support_metrics']
            assert len(history) == 4
            for j,row in enumerate(history):
                trace = pd.read_csv(folder/task/'learning'/f'support{j}.csv')
                assert abs(score(trace, 2., 12.)-row['rms_error_deg']) < 1e-10
        result['repeatable_pulse'] = dict(branches=88, integrity_verified=True,
            comparisons={phase:comparison(rows,['task','noise_seed'],'eso_ilc','eso_nominal_ff','comparison')
                         for phase,rows in frame.groupby('phase')},
            query_stops=frame.stop_reason.value_counts().to_dict(), support_stops=support.stop_reason.value_counts().to_dict(),
            interpretation='Post-primary exploratory fixed-basis test on four previously seen physical cases; fresh query noise, no new physical-domain validation.')
    folder = OUT/'parameter_mpc/posthoc_delay'
    if (folder/'receipt.json').exists():
        protocol, receipt = read(folder/'protocol.json'), read(folder/'receipt.json')
        assert sha(folder/'protocol.json') == receipt['protocol_sha256']
        verify(ROOT, protocol['source_sha256']); verify(ROOT, protocol['primary_input_sha256'])
        verify(folder, receipt['outputs'])
        original_protocol = read(OUT/'parameter_mpc/protocol.json')
        selection = read(OUT/'parameter_mpc/selection.json')
        for task in protocol['tasks']:
            original = next(item for item in original_protocol['final'] if item['id'] == task['id'])
            differences = {key for key in set(task)|set(original) if task.get(key) != original.get(key)}
            assert differences == {'servo_delay_s'}
            assert original['servo_delay_s'] == .05 and task['servo_delay_s'] == .03
        for method in protocol['methods']:
            assert method == next(item for item in selection['candidates'] if item['id'] == method['id'])
        frame = pd.read_csv(folder/'metrics.csv')
        primary = pd.read_csv(OUT/'parameter_mpc/final/metrics.csv')
        reported = read(folder/'summary.json')['paired']
        assert len(frame) == len(reported) == receipt['branches'] == protocol['branches'] == 8
        paired = []
        for row in frame.itertuples():
            trace = pd.read_csv(folder/'traces'/f'{row.task}_{row.method}.csv')
            assert abs(score(trace, 12., 20.)-row.rms_error_deg) < 1e-10
            before = primary[(primary.task == row.task)&(primary.method == row.method)].iloc[0]
            summary = next(item for item in reported if item['task'] == row.task and item['method'] == row.method)
            assert abs(summary['original_rms_deg']-before.rms_error_deg) < 1e-10
            assert abs(summary['modified_rms_deg']-row.rms_error_deg) < 1e-10
            assert abs(summary['reduction_percent']-100*(1-row.rms_error_deg/before.rms_error_deg)) < 1e-10
            if row.method.startswith('mpc_'):
                assert int(trace.mpc_solver_failures.max()) == int(row.mpc_solver_failures) == summary['modified_solver_failures']
                assert int(before.mpc_solver_failures) == summary['original_solver_failures']
            paired.append(summary)
        result['delay_only'] = dict(branches=8, integrity_verified=True, only_plant_delay_changed=True,
            controller_selection_unchanged=True, paired=paired, stops=frame.stop_reason.value_counts().to_dict(),
            interpretation='Post-primary paired model intervention: actual simulated servo delay 50 to 30 ms only. Causal sensitivity within the fixed model, not a diagnosis of measured hardware or fresh final validation.')
    folder = OUT/'ilc/repeatable_pulse/posthoc_pid_comparator'
    if (folder/'receipt.json').exists():
        protocol, receipt = read(folder/'protocol.json'), read(folder/'receipt.json')
        assert sha(folder/'protocol.json') == receipt['protocol_sha256']
        verify(ROOT, protocol['source_sha256']); verify(folder, receipt['traces'])
        repeated = read(OUT/'ilc/repeatable_pulse/protocol.json')
        selected = read(OUT/'ilc/selection.json')['selected_pid']
        assert protocol['fixed_pid'] == selected and protocol['cases'] == repeated['cases']
        caches = list(folder.glob('nominal/*/model.npz'))
        assert len(caches) == 2 and len(list(folder.glob('nominal/*/*.csv'))) == 34
        for path in caches:
            assert sha(path) == read(path.with_name('receipt.json'))['model_sha256']
            with np.load(path) as cache:
                basis, S, w0 = cache['basis'], cache['S'], cache['w0']
            frames = path.parent
            vector = lambda frame, columns:frame[columns].values.T.reshape(-1)
            measured = ['measured_x_rad','measured_y_rad']
            zero = pd.read_csv(frames/'zero.csv')
            S_from_trace = np.column_stack([
                (vector(pd.read_csv(frames/f'column{k}_plus.csv'), measured)
                 - vector(pd.read_csv(frames/f'column{k}_minus.csv'), measured))/(2*np.radians(.3))
                for k in range(8)])
            assert np.allclose(S, S_from_trace, rtol=1e-10, atol=1e-10)
            scale = float(np.mean(np.diag(S.T@S)))
            wanted = vector(zero,['goal_x_rad','goal_y_rad'])-vector(zero, measured)
            w = np.linalg.solve(S.T@S+.01*scale*np.eye(8), S.T@wanted)
            w *= min(1., np.radians(2.)/max(float(np.abs(basis@w).max()),1e-12))
            assert np.allclose(w0,w,rtol=1e-9,atol=1e-10)
        frame = pd.read_csv(folder/'metrics.csv')
        assert len(frame) == receipt['query_branches'] == protocol['query_branch_count'] == 12
        assert receipt['nominal_branches'] == protocol['nominal_branch_count'] == 34
        for row in frame.itertuples():
            task = next(item for item in protocol['cases'] if item['id'] == row.task)
            query = int(row.noise_seed-task['seed']-200)
            assert query in (0,1,2) and row.method == selected['id']
            trace = pd.read_csv(folder/row.task/f'query{query}_tuned_pid_ff.csv')
            assert abs(score(trace, 2., 12.)-row.rms_error_deg) < 1e-10
            old_cache = OUT/'ilc/nominal'/task['source_case']/selected['id']/'model.npz'
            cache_path = old_cache if old_cache.exists() else folder/'nominal'/task['source_case']/'model.npz'
            assert sha(cache_path) == read(cache_path.with_name('receipt.json'))['model_sha256']
            with np.load(cache_path) as cache:
                offset = (cache['basis']@cache['w0']).reshape(2,-1).T
            assert np.allclose(trace[['correction_x_rad','correction_y_rad']].values, offset, rtol=1e-10, atol=1e-12)
        old = pd.read_csv(OUT/'ilc/repeatable_pulse/metrics.csv')
        combined = pd.concat((old[old.phase == 'repeatable'],frame),ignore_index=True)
        means = combined.groupby('comparison').rms_error_deg.mean().to_dict()
        for method,value in read(folder/'summary.json')['means'].items():
            assert abs(value-means[method]) < 1e-10
        result['fixed_pid_pulse_comparator'] = dict(branches=46, nominal_model_branches=34, query_branches=12,
            integrity_verified=True, central_sensitivity_and_fixed_ridge_coefficients_verified=True,
            unchanged_pid_selection=True, query_stops=frame.stop_reason.value_counts().to_dict(),
            mean_scores_deg=means,
            learned_vs_pid=comparison(combined,['task','noise_seed'],'eso_ilc','tuned_pid_nominal_ff','comparison'),
            eso_vs_pid=comparison(combined,['task','noise_seed'],'eso_nominal_ff','tuned_pid_nominal_ff','comparison'),
            interpretation='Posthoc fixed tuned-PID comparator on exact same twelve repeated-pulse query seeds. PID-to-ILC difference also changes feedback; only matched ESO-to-ILC isolates learning.')
    return result


def audit():
    for name in ('ilc', 'parameter_mpc'):
        assert (OUT/name/'transitive_final_receipt.json').exists(), f'{name}: final guard still pending'
    records, guards = {}, {}
    for name in ('ilc', 'parameter_mpc'):
        folder = OUT/name
        lock = read(folder/'transitive_final_lock.json')
        receipt = read(folder/'transitive_final_receipt.json')
        assert receipt['transitive_sources_unchanged']
        assert sha(folder/'transitive_final_lock.json') == receipt['source_lock_sha256']
        verify(ROOT, lock['source_sha256'])
        guards[name] = dict(source_count=len(lock['source_sha256']), source_hashes_verified=True,
                            transitive_receipt_sha256=sha(folder/'transitive_final_receipt.json'))

    folder = OUT/'ilc'
    final, guard = read(folder/'final_receipt.json'), read(folder/'transitive_final_receipt.json')
    protocol, selection = read(folder/'protocol.json'), read(folder/'selection.json')
    assert sha(folder/'final_receipt.json') == guard['final_receipt_sha256']
    assert sha(folder/'metrics.csv') == final['metrics_sha256'] == guard['metrics_sha256']
    assert sha(folder/'selection.json') == final['selection_sha256']
    assert sha(folder/'protocol.json') == final['protocol_sha256'] == selection['protocol_sha256']
    verify(ROOT, protocol['source_sha256'])
    verify(ROOT, guard['nominal_caches_verified'])
    verify(folder, final['trace_sha256'])
    for path in folder.glob('nominal/*/*/model.npz'):
        assert sha(path) == read(path.with_name('receipt.json'))['model_sha256']
    development = pd.read_csv(folder/'development/query_metrics.csv')
    means = development.groupby('candidate').rms_error_deg.mean()
    assert min(means.index, key=lambda name:(means[name], name)) == selection['selected_ilc']['id']
    pid_development = pd.read_csv(folder/'development/pid_metrics.csv')
    pid_means = pid_development.groupby('method').rms_error_deg.mean()
    assert min(pid_means.index, key=lambda name:(pid_means[name], name)) == selection['selected_pid']['id']
    frame = pd.read_csv(folder/'metrics.csv')
    main, negative = frame[frame.phase == 'final'], frame[frame.phase == 'negative']
    assert len(main) == final['final_query_branches'] == 84
    assert len(negative) == final['negative_query_branches'] == 12
    tasks = {task['id']:task for task in protocol['final_tasks']}
    errors, fixed_corrections = [], True
    for row in frame.itertuples():
        source = tasks[row.task] if row.phase == 'final' else tasks['final_load15']
        query = int(row.noise_seed-source['seed']-(100 if row.phase == 'final' else 200))
        path = (folder/'final'/row.task if row.phase == 'final' else folder/'negative'/row.task.removeprefix('negative_'))/f'query{query}_{row.comparison}.csv'
        trace = pd.read_csv(path)
        errors.append(abs(score(trace, 2., 12.)-row.rms_error_deg))
    for task in tasks:
        traces = [pd.read_csv(folder/'final'/task/f'query{q}_eso_ilc.csv') for q in range(3)]
        fixed_corrections &= all(np.array_equal(traces[0][['correction_x_rad','correction_y_rad']].values,
                                               trace[['correction_x_rad','correction_y_rad']].values) for trace in traces[1:])
    assert max(errors) < 1e-10 and fixed_corrections
    support = pd.read_csv(folder/'final_support_metrics.csv')
    assert len(support) == final['final_support_branches'] == 16
    for task in tasks:
        history = read(folder/'final'/task/'learning/learning.json')['support_metrics']
        assert len(history) == 4
        for j, row in enumerate(history):
            trace = pd.read_csv(folder/'final'/task/'learning'/f'support{j}.csv')
            assert abs(score(trace, 2., 12.)-row['rms_error_deg']) < 1e-10
    per_task = main.groupby(['task','comparison'], as_index=False).rms_error_deg.mean()
    ilc = comparison(main, ['task','noise_seed'], 'eso_ilc', 'eso_w0.5_nominal_ff', 'comparison')
    ilc['per_condition'] = comparison(per_task, 'task', 'eso_ilc', 'eso_w0.5_nominal_ff', 'comparison')
    ilc['versus_tuned_pid_ff'] = comparison(main, ['task','noise_seed'], 'eso_ilc', selection['selected_pid']['id']+'_nominal_ff', 'comparison')
    ilc['negative_controls'] = {task:comparison(rows, 'noise_seed', 'eso_ilc_reused', 'eso_nominal_ff', 'comparison')
                               for task, rows in negative.groupby('task')}
    ilc.update(all_query_stops=frame.stop_reason.value_counts().to_dict(), final_support_stops=support.stop_reason.value_counts().to_dict(),
               fixed_query_corrections_verified=bool(fixed_corrections), maximum_score_recomputation_error_deg=max(errors),
               mean_scores_deg=main.groupby('comparison').rms_error_deg.mean().to_dict(),
               max_horizontal_displacement_m=float(main.max_horizontal_displacement_m.max()),
               maximum_final_height_m=float(main.final_height_m.max()))
    records['ilc'] = ilc
    assert len(list(folder.glob('nominal/*/*/zero.csv'))) == 15
    assert len(list(folder.glob('nominal/*/*/*.csv'))) == 255
    assert len(list(folder.glob('development/pid/*.csv'))) == 18
    assert len(list(folder.glob('development/learning/*/*/support*.csv'))) == 48
    assert len(list(folder.glob('development/learning/*/*/query.csv'))) == 12

    folder = OUT/'parameter_mpc'
    final, guard = read(folder/'receipt.json'), read(folder/'transitive_final_receipt.json')
    protocol, selection = read(folder/'protocol.json'), read(folder/'selection.json')
    assert sha(folder/'receipt.json') == guard['final_receipt_sha256']
    assert sha(folder/'final/metrics.csv') == guard['metrics_sha256']
    assert sha(folder/'selection.json') == final['selection_sha256']
    assert sha(folder/'protocol.json') == final['protocol_sha256'] == selection['protocol_sha256']
    assert sha(folder/'development/metrics.csv') == selection['metrics_sha256']
    development = pd.read_csv(folder/'development/metrics.csv')
    assert len(development) == 52
    baseline_failures = int((development[development.method == 'pid'].stop_reason != 'window_end').sum())
    for candidate in selection['candidates']:
        if not candidate['kind'].startswith('mpc_'):
            continue
        rows = development[development.kind == candidate['kind']].copy()
        rows['failure'] = rows.stop_reason != 'window_end'
        rank = rows.groupby('method', as_index=False).agg(score=('rms_error_deg','mean'), failures=('failure','sum'))
        eligible = rank[rank.failures <= baseline_failures]
        best = (eligible if len(eligible) else rank).sort_values(['failures','score','method']).iloc[0]
        assert best.method == candidate['id']
    verify(ROOT, protocol['protected_sha256']); verify(ROOT, protocol['source_sha256'])
    verify(folder, guard['output_sha256'])
    frame = pd.read_csv(folder/'final/metrics.csv')
    assert len(frame) == len(protocol['final'])*len(selection['candidates']) == final['final_branches'] == guard['final_branches'] == 72
    tasks = {task['id']:task for task in protocol['final']}
    errors, assay_failures = [], {}
    for row in frame.itertuples():
        trace = pd.read_csv(folder/'final/traces'/f'{row.task}_{row.method}.csv')
        task = tasks[row.task]
        errors.append(abs(score(trace, task['score_start_s'], task['duration_s'])-row.rms_error_deg))
        if row.method.startswith('mpc_'):
            assert int(trace.mpc_solver_failures.max()) == int(row.mpc_solver_failures)
            increments = trace.mpc_solver_failures.ffill().fillna(0).diff().fillna(0) > 0
            assay_failures[(row.method, row.task)] = int((increments & (trace.t_s >= task['score_start_s'])).sum())
    assert max(errors) < 1e-10
    results = {}
    for method in frame.method.unique():
        rows = frame[frame.method == method]
        results[method] = dict(mean_deg=float(rows.rms_error_deg.mean()),
                               domain_stops=int((rows.stop_reason != 'window_end').sum()))
        for reference in ('pid','eso'):
            if reference != method:
                results[method]['versus_'+reference] = comparison(frame, 'task', method, reference)
        if method.startswith('mpc_'):
            results[method]['qp_failures_by_task'] = dict(zip(rows.task, rows.mpc_solver_failures.astype(int)))
            results[method]['qp_failures_in_scoring_window'] = {task:assay_failures[(method,task)] for task in rows.task}
            results[method]['maximum_laptop_update_p99_ms'] = float(rows.update_p99_ms.max())
        results[method]['means_by_excitation_deg'] = {str(key):float(value) for key,value in rows.groupby('excitation').rms_error_deg.mean().items()}
        if all('versus_'+reference in results[method] for reference in ('pid','eso')):
            results[method]['declared_average_gate_passes'] = bool(
                all(results[method]['versus_'+reference]['mean_reduction_percent'] >= 10 for reference in ('pid','eso'))
                and results[method]['domain_stops'] <= int((frame[frame.method == 'pid'].stop_reason != 'window_end').sum()))
    records['parameter_mpc'] = dict(methods=results, all_stops=frame.stop_reason.value_counts().to_dict(),
                                   maximum_score_recomputation_error_deg=max(errors))
    extensions = supplemental()
    return dict(passed=True, meaning='Data integrity, frozen-source bindings and reported RMS arithmetic accepted; not a claim all methods improve.',
                audit_source_sha256=sha(Path(__file__)),
                final_query_branches=168, ilc_final_support_branches=16,
                primary_distinct_simulation_branches=569,
                total_distinct_simulation_branches=569+sum(entry['branches'] for entry in extensions.values()),
                branch_breakdown=dict(ilc_nominal_sensitivity=255, ilc_development_pid=18,
                                      ilc_development_support=48, ilc_development_query=12,
                                      ilc_final_support=16, ilc_final_query=84, ilc_negative_query=12,
                                      parameter_mpc_development=52, parameter_mpc_final=72),
                guards=guards, results=records, supplemental=extensions,
                limitations=[
                    'Declared simulation hypotheses informed by existing flights; no new hardware or independent real-flight validation.',
                    'Four physical conditions; repetitions/noise replicates are not independent physical experiments.',
                    'MPC is local linear attitude MPC with modeled hidden actuator states, not nonlinear/robust/GP MPC or guaranteed recursively feasible.',
                    'MPC hard-constraint failures hold the previous command; report counts separately from domain stops.',
                    'Parameter/MPC compares current PID and analytic preview FF, not a separately optimized PID in that assay.',
                    'Excited parameter tasks retain thrust modulation during scoring; level/excited contrast is not calibration-only.',
                    'ILC learns repeated-motion correction from four same-task support trials; no zero-shot/general-motion claim.',
                    'Wrong-motion control reuses old nominal feedforward as well as learned increment; it cannot isolate learning-induced harm.',
                    'Attitude-only simulation propagates translation without altitude/contact control; large displacement is not hovering validation.'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--write', action='store_true')
    args = parser.parse_args()
    result = audit()
    if args.write:
        path = OUT/'independent_audit.json'
        path.write_text(json.dumps(result, indent=2, ensure_ascii=False, default=scalar)+'\n', encoding='utf-8', newline='\n')
        print(path)
    else:
        print(json.dumps(result, indent=2, ensure_ascii=False, default=scalar))


if __name__ == '__main__':
    main()
