"""Independent read-only audit of completed, frozen refinement results.

Refuses to inspect outcome tables until the final receipt exists. Does not run
controllers, select candidates, tune parameters, or modify recorded results.
An optional audit receipt is written only inside this study's audit directory.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import pandas as pd


ROOT = Path(__file__).resolve().parents[3]
OUT = ROOT / 'out/attitude_learning/flight_domain/refinement'
AUDIT = OUT.parent / 'audit'


def read(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def matched_audit(synthetic, measured, chosen, protocol, models):
    folder = OUT.parent / 'matched_basis'
    if not (folder / 'receipt.json').exists():
        return dict(status='Matched-basis receipt absent; supplementary outcomes not inspected', branches=0)
    receipt = read(folder / 'receipt.json')
    declaration = read(folder / 'protocol.json')
    before = read(AUDIT / 'matched_pre_final_declaration_receipt.json')
    source = ROOT / 'studies/attitude_learning/flight_domain/matched_basis.py'
    assert sha(folder / 'protocol.json') == receipt['protocol_sha256'] == before['protocol_sha256']
    assert sha(source) == receipt['source_sha256'] == declaration['source_sha256'] == before['source_sha256']
    assert not before['primary_final_receipt_exists'] and not before['final_outcome_tables_read']
    assert sha(OUT / 'selection.json') == receipt['selection_sha256'] == declaration['selection_sha256']
    assert sha(OUT / 'protocol.json') == declaration['protocol_sha256']
    assert sha(OUT / 'source_lock.json') == declaration['source_lock_sha256']
    primary_before_path = folder / 'primary_before.json'
    primary_before = read(primary_before_path)['sha256']
    for relative, expected in primary_before.items():
        assert sha(ROOT / relative) == expected, relative
    retry = receipt.get('serial_retry')
    retry_audit = None
    if retry is not None:
        resume_source = ROOT / 'studies/attitude_learning/flight_domain/resume_matched.py'
        assert sha(resume_source) == retry['source_sha256']
        archived = sorted((folder / 'attempt_before_serial_retry').glob('*.csv'))
        assert len(archived) == retry['preserved_partial_traces']
        for path in archived:
            assert sha(path) == sha(folder / 'measured' / path.name), path.name
        assert retry['controller_and_selection_unchanged'] and retry['synthetic_metrics_unchanged']
        retry_audit = dict(reason=retry['reason'], archived_traces_reproduced_byte_identically=len(archived),
            resume_source_sha256=sha(resume_source), interpretation='Serial orchestration retry, not another parameter selection or additional independent evaluation.')
    reference, candidate = declaration['reference'], declaration['candidate']
    assert reference['id'] == chosen['composite_learned']['id']
    assert candidate['kind'] == 'composite_constant'
    assert candidate['config'] == reference['config'] == chosen['composite_learned']['config']
    s = pd.read_csv(folder / 'synthetic/metrics.csv')
    m = pd.read_csv(folder / 'measured/metrics.csv')
    assert len(s) == receipt['synthetic_branches'] == len(protocol['final'])
    assert len(m) == receipt['measured_branches'] == len(protocol['real_final_jobs']) * len(models)
    assert set(s.candidate) == set(m.candidate) == {candidate['id']}
    assert not s.duplicated('task_id').any()
    assert not m.duplicated(['group', 'run', 'event', 'origin', 'model']).any()
    assert m.first_command_difference_deg.max() < 1e-10
    pairs = []
    for group in ('ordinary', 'strong'):
        left = synthetic[(synthetic.method == 'composite_learned') &
                         (synthetic.group.eq('strong') if group == 'strong' else synthetic.group.ne('strong'))]
        right = s[s.group.eq('strong') if group == 'strong' else s.group.ne('strong')]
        joined = left.merge(right, on='task_id', suffixes=('_learned', '_constant'), validate='one_to_one')
        assert len(joined) == len(left) == len(right)
        diff = joined.penalized_error_deg_learned - joined.penalized_error_deg_constant
        pairs.append(dict(scope='synthetic', group=group, paired_tasks=len(joined),
            learned_error_deg=float(joined.penalized_error_deg_learned.mean()),
            matched_constant_error_deg=float(joined.penalized_error_deg_constant.mean()),
            learned_minus_constant_deg=float(diff.mean()), learned_wins=int((diff < 0).sum()),
            learned_stops=int(joined.stop_reason_learned.ne('window_end').sum()),
            matched_constant_stops=int(joined.stop_reason_constant.ne('window_end').sum())))
    left = measured[measured.method == 'composite_learned']
    keys = ['group', 'run', 'event', 'origin', 'model']
    joined = left.merge(m, on=keys, suffixes=('_learned', '_constant'), validate='one_to_one')
    assert len(joined) == len(left) == len(m)
    joined['stop_learned'] = joined.stop_reason_learned.ne('window_end')
    joined['stop_constant'] = joined.stop_reason_constant.ne('window_end')
    events = joined.groupby(['group', 'run', 'event', 'model'], as_index=False).agg(
        learned=('penalized_mean_error_deg_learned', 'mean'),
        constant=('penalized_mean_error_deg_constant', 'mean'),
        learned_stop=('stop_learned', 'max'), constant_stop=('stop_constant', 'max'))
    for (group, model), values in events.groupby(['group', 'model']):
        pairs.append(dict(scope='measured_conditional', group=group, model=model, events=len(values),
            learned_error_deg=float(values.learned.mean()), matched_constant_error_deg=float(values.constant.mean()),
            learned_minus_constant_deg=float((values.learned - values.constant).mean()),
            learned_events_with_stop=int(values.learned_stop.sum()), matched_constant_events_with_stop=int(values.constant_stop.sum())))
    return dict(status='Completed same-configuration basis comparison independently checked', branches=len(s) + len(m),
        synthetic_branches=len(s), measured_branches=len(m), configuration=candidate['config'], comparisons=pairs,
        primary_files_unchanged=len(primary_before),
        serial_retry=retry_audit,
        interpretation='Same selected Q/R and other non-basis settings. Basis dimension/scaling also change; this is not trained-versus-random same-architecture isolation. Copied development_score fields are ignored.',
        source_sha256={str(p.relative_to(ROOT)).replace('\\', '/'): sha(p) for p in
            [folder / 'protocol.json', folder / 'receipt.json', folder / 'synthetic/metrics.csv', folder / 'measured/metrics.csv', primary_before_path, source]})


def descriptive_audit(synthetic, events, chosen, protocol):
    """Expose case variation without modifying any declared pass/fail gate."""
    ordinary = synthetic[synthetic.group != 'strong']
    base = ordinary[ordinary.method == 'baseline']
    event_base = events[events.method == 'baseline']
    result = []
    for method in chosen:
        paired = ordinary[ordinary.method == method].merge(
            base, on=['task_id', 'group'], suffixes=('_method', '_baseline'), validate='one_to_one')
        completed = paired[paired.stop_reason_method.eq('window_end') & paired.stop_reason_baseline.eq('window_end')]
        group_rows = []
        for group, rows in paired.groupby('group'):
            cm, bm = float(rows.penalized_error_deg_method.mean()), float(rows.penalized_error_deg_baseline.mean())
            group_rows.append(dict(group=group, cases=len(rows), candidate_error_deg=cm, baseline_error_deg=bm,
                improvement_pct=100 * (1 - cm / bm),
                paired_wins=int((rows.penalized_error_deg_method < rows.penalized_error_deg_baseline).sum()),
                candidate_stops=int(rows.stop_reason_method.ne('window_end').sum()),
                baseline_stops=int(rows.stop_reason_baseline.ne('window_end').sum())))
        c, b = float(completed.penalized_error_deg_method.mean()), float(completed.penalized_error_deg_baseline.mean())
        real = events[events.method == method].merge(event_base,
            on=['group', 'run', 'event', 'model'], suffixes=('_method', '_baseline'), validate='one_to_one')
        real['improvement_pct'] = 100 * (1 - real.error_deg_method / real.error_deg_baseline)
        real['absolute_improvement_deg'] = real.error_deg_baseline - real.error_deg_method
        primary = real[real.group == 'primary']
        event_rows = [dict(group=r.group, run=r.run, event=r.event, model=r.model,
            candidate_error_deg=float(r.error_deg_method), baseline_error_deg=float(r.error_deg_baseline),
            improvement_pct=float(r.improvement_pct), absolute_improvement_deg=float(r.absolute_improvement_deg))
            for r in real.itertuples()]
        early_margins = []
        for model, rows in real[real.group == 'early_sensitivity'].groupby('model'):
            deterioration = 100 * (float(rows.error_deg_method.mean()) / float(rows.error_deg_baseline.mean()) - 1)
            early_margins.append(dict(model=model, deterioration_pct=deterioration,
                margin_to_limit_percentage_points=100 * protocol['success_gate']['max_early_group_deterioration'] - deterioration))
        result.append(dict(method=method, synthetic_group_comparisons=group_rows,
            ordinary_paired_wins=int((paired.penalized_error_deg_method < paired.penalized_error_deg_baseline).sum()),
            ordinary_cases=len(paired), both_completed_cases=len(completed),
            both_completed_paired_wins=int((completed.penalized_error_deg_method < completed.penalized_error_deg_baseline).sum()),
            both_completed_candidate_error_deg=c, both_completed_baseline_error_deg=b,
            both_completed_improvement_pct=100 * (1 - c / b),
            primary_model_event_cells=len(primary), primary_cells_worse=int((primary.improvement_pct < 0).sum()),
            worst_primary_relative_improvement_pct=float(primary.improvement_pct.min()),
            smallest_primary_absolute_improvement_deg=float(primary.absolute_improvement_deg.min()),
            early_gate_margins=early_margins, measured_event_comparisons=event_rows))
    return dict(methods=result, interpretation=[
        'Both-completed restriction is descriptive survivor conditioning, not a replacement success criterion.',
        'Penalty-inclusive improvements combine recovery quality with avoided domain stops; do not describe them as uniform trajectory improvement.',
        'Event/model cells are correlated hypotheses of a few physical pushes; cell counts are not independent sample sizes.',
        'A tiny positive early-gate margin is borderline, not robust evidence of meeting the tolerance under model or origin uncertainty.'
    ])


def run():
    # Outcome files are deliberately not opened before this check.
    receipt_path = OUT / 'receipt.json'
    if not receipt_path.exists():
        raise RuntimeError('Final completion receipt required; no outcomes inspected')
    receipt = read(receipt_path)
    protocol = read(OUT / 'protocol.json')
    selection = read(OUT / 'selection.json')
    lock = read(OUT / 'source_lock.json')
    for relative, expected in lock['sha256'].items():
        path = ROOT / relative
        assert path.resolve().is_relative_to(ROOT.resolve())
        assert sha(path) == expected, relative
    for relative, expected in protocol['protected_sha256'].items():
        assert sha(ROOT / relative) == expected, relative
    assert sha(OUT / 'protocol.json') == receipt['protocol_sha256'] == selection['protocol_sha256']
    assert sha(OUT / 'selection.json') == receipt['selection_sha256']
    assert sha(OUT / 'source_lock.json') == receipt['source_lock_sha256'] == selection['source_lock_sha256']
    representation = ROOT / protocol['representation_path']
    assert sha(representation) == receipt['representation_sha256'] == selection['representation_sha256']
    assert sha(OUT / 'development/metrics.csv') == selection['metrics_sha256']
    assert receipt['selection_unchanged_during_final'] and receipt['source_guards_at_start_and_end']

    synthetic = pd.read_csv(OUT / 'synthetic/metrics.csv')
    measured = pd.read_csv(OUT / 'measured/metrics.csv')
    published = pd.read_csv(OUT / 'measured/group_summary.csv')
    chosen = {c['kind']: c for c in selection['candidates']}
    models = [m['name'] for m in read(ROOT / 'out/disturbance_attitude_review/model/frozen_models.json')['models']]
    expected_synthetic = len(protocol['final']) * len(chosen)
    expected_measured = len(protocol['real_final_jobs']) * len(models) * len(chosen)
    assert len(synthetic) == expected_synthetic == receipt['synthetic_final_branches']
    assert len(measured) == expected_measured == receipt['measured_final_branches']
    assert set(synthetic.method) == set(measured.method) == set(chosen)
    assert set(measured.model) == set(models)
    assert not synthetic.duplicated(['task_id', 'method']).any()
    assert not measured.duplicated(['group', 'run', 'event', 'origin', 'model', 'method']).any()
    assert set(synthetic.task_id) == {t['id'] for t in protocol['final']}
    for name, c in chosen.items():
        s = synthetic[synthetic.method == name]
        m = measured[measured.method == name]
        assert len(s) == len(protocol['final']) and len(m) == len(protocol['real_final_jobs']) * len(models)
        assert set(s.candidate) == set(m.candidate) == {c['id']}
    assert np.isfinite(synthetic.penalized_error_deg).all()
    assert np.isfinite(measured.penalized_mean_error_deg).all()
    assert (synthetic.penalized_error_deg >= 0).all() and (measured.penalized_mean_error_deg >= 0).all()
    synthetic['domain_stop'] = synthetic.stop_reason.ne('window_end')
    measured['domain_stop'] = measured.stop_reason.ne('window_end')
    assert (synthetic.failure == synthetic.domain_stop).all()

    # Independent aggregation: origins are sensitivity branches of an event.
    event_keys = ['group', 'run', 'event', 'model', 'method']
    events = measured.groupby(event_keys, as_index=False).agg(
        error_deg=('penalized_mean_error_deg', 'mean'),
        any_stop=('domain_stop', 'max'), origins=('origin', 'size'))
    groups = events.groupby(['group', 'model', 'method'], as_index=False).agg(
        error_deg=('error_deg', 'mean'), events_with_stop=('any_stop', 'sum'), events=('event', 'size'))
    compare = groups.merge(published, on=['group', 'model', 'method'], validate='one_to_one')
    assert len(compare) == len(groups) == len(published)
    np.testing.assert_allclose(compare.error_deg, compare.penalized_error_deg, rtol=1e-12, atol=1e-12)
    assert (compare.events_with_stop_x == compare.events_with_stop_y).all()
    assert (compare.events_x == compare.events_y).all()

    ordinary = synthetic[synthetic.group != 'strong']
    baseline_synthetic = float(ordinary[ordinary.method == 'baseline'].penalized_error_deg.mean())
    baseline_stops = synthetic[synthetic.method == 'baseline'].groupby('group').domain_stop.sum()
    indexed = groups.set_index(['group', 'model', 'method'])
    gate = protocol['success_gate']
    rows = []
    for name, c in chosen.items():
        s = ordinary[ordinary.method == name]
        score = float(s.penalized_error_deg.mean())
        gain = 1. - score / baseline_synthetic
        primary = early = True
        no_extra = bool((synthetic[synthetic.method == name].groupby('group').domain_stop.sum() <= baseline_stops).all())
        comparisons = []
        for group in ('primary', 'early_sensitivity', 'stress'):
            for model in models:
                b = indexed.loc[(group, model, 'baseline')]
                v = indexed.loc[(group, model, name)]
                relative = 1. - float(v.error_deg) / float(b.error_deg)
                absolute = float(b.error_deg - v.error_deg)
                if group == 'primary':
                    primary &= relative >= gate['measured_relative_reduction'] and absolute >= gate['measured_absolute_reduction_deg']
                if group == 'early_sensitivity':
                    early &= relative >= -gate['max_early_group_deterioration']
                no_extra &= v.events_with_stop <= b.events_with_stop
                comparisons.append(dict(group=group, model=model, error_deg=float(v.error_deg),
                    baseline_error_deg=float(b.error_deg), relative_improvement_pct=100 * relative,
                    absolute_improvement_deg=absolute, events=int(v.events), events_with_stop=int(v.events_with_stop)))
        row = dict(method=name, selected_candidate=c['id'], selected_config=c['config'],
            development_eligible=bool(c['eligible']), synthetic_ordinary_error_deg=score,
            synthetic_improvement_pct=100 * gain, measured_by_model=comparisons,
            synthetic_threshold_pass=bool(gain >= gate['synthetic_relative_reduction']),
            primary_all_models_pass=bool(primary), early_all_models_pass=bool(early),
            no_extra_stops_in_any_group=bool(no_extra),
            all_conservative_thresholds_pass=bool(gain >= gate['synthetic_relative_reduction'] and primary and early and no_extra))
        rows.append(row)

    # Compare independently selected systems, not a matched-gain causal ablation.
    learned = 'composite_learned'
    incremental = []
    for comparator in ('baseline', 'composite_constant', 'composite_linear', 'composite_physical'):
        a = ordinary[ordinary.method == learned].set_index('task_id').penalized_error_deg
        b = ordinary[ordinary.method == comparator].set_index('task_id').penalized_error_deg
        delta = a - b
        incremental.append(dict(scope='synthetic_ordinary', comparator=comparator,
            learned_error_deg=float(a.mean()), comparator_error_deg=float(b.mean()),
            learned_minus_comparator_deg=float(delta.mean()), learned_wins=int((delta < 0).sum()), paired_tasks=len(delta)))
        for group in ('primary', 'early_sensitivity', 'stress'):
            for model in models:
                a = indexed.loc[(group, model, learned)]
                b = indexed.loc[(group, model, comparator)]
                incremental.append(dict(scope='measured_conditional', group=group, model=model, comparator=comparator,
                    learned_error_deg=float(a.error_deg), comparator_error_deg=float(b.error_deg),
                    learned_minus_comparator_deg=float(a.error_deg - b.error_deg),
                    learned_events_with_stop=int(a.events_with_stop), comparator_events_with_stop=int(b.events_with_stop)))

    baseline = measured[measured.method == 'baseline']
    assert baseline.baseline_trace_max_difference.max() < 1e-11
    assert measured.first_command_difference_deg.max() < 1e-10
    # Cross-check the report only if generated. Its absence is not simulation failure.
    summary_checked = False
    summary_path = OUT / 'summary.json'
    if summary_path.exists():
        report = {r['method']: r for r in read(summary_path)['methods']}
        for row in rows:
            r = report[row['method']]
            assert row['all_conservative_thresholds_pass'] == r['all_conservative_thresholds_pass']
            assert np.isclose(row['synthetic_ordinary_error_deg'], r['synthetic_ordinary_error_deg'], rtol=1e-12, atol=1e-12)
        summary_checked = True
    audited_files = [receipt_path, OUT / 'protocol.json', OUT / 'selection.json', OUT / 'source_lock.json',
                     OUT / 'synthetic/metrics.csv', OUT / 'measured/metrics.csv', OUT / 'measured/group_summary.csv', representation]
    matched = matched_audit(synthetic, measured, chosen, protocol, models)
    development_paths = [OUT.parent / 'development/metrics.csv', OUT.parent / 'development_mechanism/metrics.csv',
                         OUT.parent / 'development_mechanism/allocation/metrics.csv', OUT / 'development/metrics.csv']
    assert all(p.exists() for p in development_paths)
    development_counts = {str(p.relative_to(ROOT)).replace('\\', '/'): len(pd.read_csv(p, usecols=[0]))
                          for p in development_paths if p.exists()}
    # The allocation table contains four archived comparisons plus four new
    # executions. Verify the copied rows before excluding them from run counts.
    allocation_path = OUT.parent / 'development_mechanism/allocation/metrics.csv'
    allocation_receipt = read(allocation_path.with_name('receipt.json'))
    allocation_rows = pd.read_csv(allocation_path)
    archived = allocation_rows[allocation_rows.estimated_thrust_allocation.eq(False)]
    new_rows = allocation_rows[allocation_rows.estimated_thrust_allocation.eq(True)]
    parent_rows = pd.read_csv(OUT.parent / 'development_mechanism/metrics.csv')
    parent_rows = parent_rows[parent_rows.method.isin(['composite_physical', 'composite_learned']) &
                              parent_rows.variant.eq('no_reaction_ff') & parent_rows.warm_s.eq(.5)]
    columns = list(parent_rows.columns)
    keys = ['task_id', 'method', 'variant', 'warm_s']
    pd.testing.assert_frame_equal(archived[columns].sort_values(keys).reset_index(drop=True),
        parent_rows.sort_values(keys).reset_index(drop=True), check_dtype=False, check_exact=False, rtol=1e-12, atol=1e-12)
    assert len(archived) == allocation_receipt['archived_comparators'] == 4
    assert len(new_rows) == allocation_receipt['new_branches'] == 4
    development_counts[str(allocation_path.relative_to(ROOT)).replace('\\', '/')] = len(new_rows)
    assert sum(development_counts.values()) == 570
    return dict(status='Completed frozen-results independent audit; no tuning or simulation performed',
        branches=dict(synthetic=len(synthetic), measured=len(measured)),
        execution_counts=dict(primary_final=len(synthetic) + len(measured), matched_basis=matched['branches'],
            development=sum(development_counts.values()), synthetic_training_trajectories=len(protocol['training']),
            real_training_chunks=len(protocol['training_domain']['training_segments'])),
        development_branch_sources=development_counts, matched_basis=matched,
        counting_note='Unique development executions are256+54+4+256=570. The allocation table has8rows, of which4 are verified archived comparisons already counted among54.',
        allocation_archived_comparators_verified=len(archived),
        descriptive_sensitivity=descriptive_audit(synthetic, events, chosen, protocol),
        source_locks_verified=len(lock['sha256']), protected_hashes_verified=len(protocol['protected_sha256']),
        event_weighting_recomputed=True, summary_cross_checked=summary_checked,
        baseline_trace_max_difference=float(baseline.baseline_trace_max_difference.max()),
        first_command_max_difference_deg=float(measured.first_command_difference_deg.max()),
        methods=rows, learned_vs_selected_comparators=incremental,
        interpretation=[
            'The real runs were previously analyzed; these are retrospective conditional simulations, not new controller flights.',
            'M0/M1/M2 are model hypotheses, not independent experiments or confidence bounds; retain model-specific findings.',
            'Multiple origins and overlapping causal prefixes are correlated sensitivity branches; events are the aggregation unit.',
            'Learned-versus-constant compares individually development-tuned systems. It does not isolate representation learning at matched gains.',
            'Passing versus PID does not prove learned features add value over constant or physical features.',
            'Development eligibility and final threshold conjunction are reported separately; neither qualifies hardware flight.',
            'Actual future attitude/rate are excluded from feedback, but recorded reference/thrust/voltage remain prescribed conditional inputs.'
        ], source_sha256={str(p.relative_to(ROOT)).replace('\\', '/'): sha(p) for p in audited_files},
        audit_script_sha256=sha(Path(__file__)), production_changes=False, hardware_commands=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--write-receipt', action='store_true')
    args = parser.parse_args()
    result = run()
    if args.write_receipt:
        AUDIT.mkdir(parents=True, exist_ok=True)
        path = AUDIT / 'final_receipt.json'
        path.write_text(json.dumps(result, indent=2, allow_nan=False) + '\n', encoding='utf-8', newline='\n')
        print(path)
    print(json.dumps(dict(branches=result['branches'], execution_counts=result['execution_counts'],
        matched_basis_status=result['matched_basis']['status'], summary_cross_checked=result['summary_cross_checked'],
        methods=[{k: r[k] for k in ('method', 'development_eligible', 'synthetic_improvement_pct', 'all_conservative_thresholds_pass')}
                 for r in result['methods']]), indent=2))


if __name__ == '__main__':
    main()
