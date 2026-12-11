"""Publish verified isolated results without importing live flight software."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[3]
BASE = ROOT/'out/attitude_learning/research_selection'
ISOLATE = BASE/'isolated_full_loop'
SOURCE = ISOLATE/'out/attitude_learning/research_selection/full_loop'
ORIGINAL = BASE/'full_loop'
DEST = ORIGINAL/'verified'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write(path, data):
    if not path.resolve().is_relative_to(DEST.resolve()):
        raise ValueError(path)
    for part in (path, *path.parents):
        if part == ROOT:
            break
        if part.is_symlink() or (hasattr(part, 'is_junction') and part.is_junction()):
            raise ValueError('No links: '+str(part))
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(data)


def main():
    protocol = json.loads((SOURCE/'protocol.json').read_text(encoding='utf-8'))
    guard = json.loads((SOURCE/'source_guard.json').read_text(encoding='utf-8'))
    assert guard['unchanged'] and guard['completed_branches'] == 168
    for name, expected in protocol['source_hashes'].items():
        if digest(ISOLATE/name) != expected:
            raise ValueError('Isolated source/input changed: '+name)
    differences = []; max_differences = {}
    for branch in protocol['branches']:
        filename = branch['id']+'.csv'
        a = pd.read_csv(ORIGINAL/'traces'/filename)
        b = pd.read_csv(SOURCE/'traces'/filename)
        if list(a) != list(b) or len(a) != len(b):
            differences.append(branch['id']+':shape')
            continue
        for name in a:
            if name == 'update_ms':
                continue  # Wall time is intentionally not deterministic.
            if pd.api.types.is_numeric_dtype(a[name]):
                match = np.allclose(a[name], b[name], atol=1e-10, rtol=1e-10, equal_nan=True)
                finite = np.isfinite(a[name]) & np.isfinite(b[name])
                delta = float(np.max(np.abs(a.loc[finite, name]-b.loc[finite, name]))) if finite.any() else 0.
                max_differences[name] = max(delta, max_differences.get(name, 0.))
            else:
                match = a[name].fillna('nan').equals(b[name].fillna('nan'))
            if not match:
                differences.append(branch['id']+':'+name)
    receipt = dict(original_protocol_sha256=digest(ORIGINAL/'protocol.json'),
        isolated_protocol_sha256=digest(SOURCE/'protocol.json'),
        all_168_branches_recomputed=True, imported_source_guard_unchanged=True,
        original_end_guard_failed=True, original_working_tree_left_untouched=True,
        original_vs_isolated_nonruntime_outputs_equal=not differences,
        comparison_tolerance=dict(atol=1e-10, rtol=1e-10),
        differences=differences, maximum_absolute_difference_by_column=max_differences,
        authoritative_traces=str(SOURCE/'traces'),
        explanation='Original run used long-lived workers before concurrent edits but its end guard failed. These results come from a complete independent exact-source rerun, not a waiver of that failure.')
    original_protocol = json.loads((ORIGINAL/'protocol.json').read_text(encoding='utf-8'))
    shared = set(original_protocol['source_hashes']) & set(protocol['source_hashes'])
    receipt['source_inventory'] = dict(original_hashes=len(original_protocol['source_hashes']),
        shared_exact_dependencies=len(shared),
        shared_hashes_identical=all(original_protocol['source_hashes'][name] == protocol['source_hashes'][name] for name in shared),
        explicitly_excluded_unused=len(set(original_protocol['source_hashes'])-shared),
        added_package_and_postprocessing=sorted(set(protocol['source_hashes'])-shared))
    filenames = ['protocol.json', 'source_guard.json', 'metrics.csv', 'event_averages.csv',
        'summary.csv', 'metrics_with_errors.csv', 'paired_common_completion.csv',
        'physical_event_metrics.csv', 'selection_screen.csv', 'postprocess_provenance.json',
        'all_cases.png', 'small_recovery.png', 'strong_censored.png', 'delay_sensitivity.png']
    for name in filenames:
        write(DEST/name, (SOURCE/name).read_bytes())
    write(DEST/'initial_states.csv', (ORIGINAL/'initial_states.csv').read_bytes())
    write(DEST/'recovery_receipt.json', (ISOLATE/'recovery_receipt.json').read_bytes())
    write(DEST/'rerun_comparison.json', (json.dumps(receipt, indent=2, allow_nan=False)+'\n').encode())
    summary = pd.read_csv(SOURCE/'summary.csv').set_index('method')
    metrics = pd.read_csv(SOURCE/'metrics_with_errors.csv')
    screen = pd.read_csv(SOURCE/'selection_screen.csv').set_index('method')
    small = metrics[(metrics.group == 'measured_origin') & (metrics.event != 'push_3_strong')]
    means = small.groupby('method')[['height_error_rms_m', 'xy_error_rms_m']].mean()
    report = [
        '# Measured-origin full-loop comparison — verified isolated rerun', '',
        'All 168 declared branches were rerun from exact frozen sources in an independent tree. The original end guard detected unrelated concurrent working-tree edits; no live production file was reverted or edited by this research recovery.', '',
        f'Numerical trace comparison excluding wall time: **{"all outputs match" if not differences else str(len(differences))+" differences; see receipt"}** at absolute/relative tolerance 1e-10.', '',
        'Small-event scores use six origins of two physical U139 disturbances and three frozen model explanations. Stages/models are correlated sensitivities, not independent flights. Strong-push results are censored and reported separately. Exact simulated state feedback is optimistic about sensing.', '',
        '| Method | Event RMS (deg) | Improvement vs current PID | Height error RMS (m) | XY error RMS (m) | Worst event/model attitude regression |',
        '|---|---:|---:|---:|---:|---:|']
    for method, row in summary.iterrows():
        report.append(f'| {method} | {row.penalized_rms_error_deg:.3f} | {row.rms_improvement_pct_vs_pid_current:.1f}% | {means.loc[method,"height_error_rms_m"]:.3f} | {means.loc[method,"xy_error_rms_m"]:.3f} | {screen.loc[method,"worst_event_model_attitude_deterioration_pct"]:.1f}% |')
    report += ['', 'The previous fixed PID is a transferred earlier gain choice, not a claim of a globally optimized baseline. Compare ESO and both PIDs before attributing an advantage to MPC or learning. A negative improvement means higher error.', '',
        'The ground-clearance proxy uses rigid geometry and a frozen estimator datum, not independent range sensing or a validated contact model. Plant ring angle/rate limits are enforced by the existing actuator model. A soft QP can have predicted state violations even when its command bounds are feasible.', '',
        '| Method | Solver failures / attempts (all branches) | Median branch p99 inner update (ms) | Maximum branch p99 (ms) |',
        '|---|---:|---:|---:|']
    for method, group in metrics.groupby('method'):
        report.append(f'| {method} | {int(group.mpc_solver_failures.sum())} / {int(group.mpc_total_solves.sum())} | {group.update_p99_ms.median():.2f} | {group.update_p99_ms.max():.2f} |')
    report += ['', 'These concurrent laptop timings cover the candidate inner-controller update (observer/control/QP), excluding outer loops, integration, logging and ROS. They are not Pi deadline measurements. No controller or deployment change is implied.', '',
        '![All declared cases](all_cases.png)', '', '![Small recovery](small_recovery.png)', '',
        '![Delay sensitivity](delay_sensitivity.png)', '', '![Censored strong disturbance](strong_censored.png)', '',
        '## Reproduce the verified run', '',
        'Use the preserved isolated tree. The live workspace changed concurrently and may no longer accept the historical U139 configuration.', '',
        '```powershell',
        'Set-Location "C:\\Users\\tae06\\CODE\\tvc-testbed\\out\\attitude_learning\\research_selection\\isolated_full_loop"',
        'python -m studies.attitude_learning.research_selection.evaluate_full_loop run --workers 2',
        'python -m studies.attitude_learning.research_selection.compare_full_loop', '```', '',
        'The first command verifies frozen sources and resumes verified completed metrics. The original protocol and complete exclusion/recovery receipt are preserved in that tree. All traces remain there; this directory publishes explicit read-only copies of the aggregate artifacts.', '']
    write(DEST/'REPORT.md', '\n'.join(report).encode('utf-8'))
    files = {name:digest(DEST/name) for name in filenames}
    files.update({name:digest(DEST/name) for name in ['initial_states.csv', 'recovery_receipt.json', 'rerun_comparison.json', 'REPORT.md']})
    write(DEST/'publication_manifest.json', (json.dumps(files, indent=2)+'\n').encode())
    print('Published verified artifacts:', DEST)
    print('Nonruntime comparison differences:', len(differences))


if __name__ == '__main__':
    main()
