"""Read-only paired summaries of the frozen full-loop results.

Written while the frozen run was underway: descriptive postprocessing, not a
new preregistration or controller selection/tuning step. Retains all failures.
"""
from __future__ import annotations

from pathlib import Path
import json

import numpy as np
import pandas as pd

from .evaluate_full_loop import OUT, PROTOCOL, verify_hashes
from studies.attitude_learning.benchmark import dump, sha


def rms(values, t):
    values, t = np.asarray(values), np.asarray(t)
    if len(t) < 2 or t[-1] <= t[0]:
        return float(abs(values[-1]))
    return float(np.sqrt(np.trapezoid(values**2, t)/(t[-1]-t[0])))


def trace_metrics(trace):
    return dict(pointing_rms_deg=rms(trace.target_pointing_error_deg, trace.arm_s),
        vertical_tilt_rms_deg=rms(trace.tilt_deg, trace.arm_s),
        height_error_rms_m=rms(trace.height_m-trace.target_height_m, trace.arm_s),
        xy_error_rms_m=rms(trace.xy_error_m, trace.arm_s))


def main():
    protocol = json.loads(PROTOCOL.read_text(encoding='utf-8'))
    verify_hashes(protocol['source_hashes'])
    metrics = pd.read_csv(OUT/'metrics.csv')
    if len(metrics) != len(protocol['branches']):
        raise ValueError('Paired report requires every declared branch')
    traces = {row.id:pd.read_csv(OUT/'traces'/f'{row.id}.csv') for row in metrics.itertuples()}
    enriched = []
    pairs = []
    references = ('pid_current', 'pid_previous_tuned', 'eso_previous')
    for row in metrics.itertuples():
        trace = traces[row.id]
        enriched.append(dict(id=row.id, **trace_metrics(trace)))
        for reference in references:
            selected = metrics[(metrics.group == row.group) & (metrics.job == row.job)
                               & (metrics.model == row.model) & (metrics.method == reference)]
            if len(selected) != 1:
                raise ValueError('No unique paired comparison')
            base = selected.iloc[0]
            baseline = traces[base.id]
            end = min(float(trace.arm_s.iloc[-1]), float(baseline.arm_s.iloc[-1]))
            candidate = trace[trace.arm_s <= end+1e-10]
            baseline = baseline[baseline.arm_s <= end+1e-10]
            c, b = trace_metrics(candidate), trace_metrics(baseline)
            pair = dict(id=row.id, group=row.group, job=row.job, event=row.event,
                stage=row.stage, model=row.model, method=row.method, reference=reference,
                common_duration_s=end-float(candidate.arm_s.iloc[0]),
                candidate_domain_exit=row.stop_reason != 'window_end',
                reference_domain_exit=base.stop_reason != 'window_end')
            for key in c:
                pair[key] = c[key]
                pair['reference_'+key] = b[key]
                pair['improvement_pct_'+key] = 100.*(b[key]-c[key])/max(abs(b[key]), 1e-12)
            pairs.append(pair)
    all_metrics = metrics.merge(pd.DataFrame(enriched), on='id', validate='one_to_one')
    all_metrics.to_csv(OUT/'metrics_with_errors.csv', index=False, lineterminator='\n')
    paired = pd.DataFrame(pairs)
    paired.to_csv(OUT/'paired_common_completion.csv', index=False, lineterminator='\n')
    small = all_metrics[(all_metrics.group == 'measured_origin') & (all_metrics.event != 'push_3_strong')].copy()
    small['domain_exit'] = small.stop_reason.ne('window_end').astype(int)
    columns = ['penalized_rms_error_deg', 'pointing_rms_deg', 'vertical_tilt_rms_deg',
               'height_error_rms_m', 'xy_error_rms_m', 'domain_exit', 'update_p99_ms',
               'mpc_solver_failures', 'mpc_total_solves']
    events_by_model = small.groupby(['method', 'event', 'model'])[columns].mean()
    events = events_by_model.groupby(['method', 'event']).mean()
    events.to_csv(OUT/'physical_event_metrics.csv', lineterminator='\n')
    weighted = events.groupby('method').mean()
    screens = []
    for method, data in weighted.iterrows():
        base = weighted.loc['pid_current']
        improvement_deg = base.penalized_rms_error_deg-data.penalized_rms_error_deg
        improvement_pct = 100.*improvement_deg/base.penalized_rms_error_deg
        m, b = events.loc[method], events.loc['pid_current']
        worst_attitude = float((100.*(m.penalized_rms_error_deg/b.penalized_rms_error_deg-1.)).max())
        worst_height = float((100.*(m.height_error_rms_m/b.height_error_rms_m-1.)).max())
        worst_xy = float((100.*(m.xy_error_rms_m/b.xy_error_rms_m-1.)).max())
        mm, bm = events_by_model.loc[method], events_by_model.loc['pid_current']
        worst_model_attitude = float((100.*(mm.penalized_rms_error_deg/bm.penalized_rms_error_deg-1.)).max())
        worst_model_height = float((100.*(mm.height_error_rms_m/bm.height_error_rms_m-1.)).max())
        worst_model_xy = float((100.*(mm.xy_error_rms_m/bm.xy_error_rms_m-1.)).max())
        exits = all_metrics[(all_metrics.group == 'measured_origin') & (all_metrics.method == method)].stop_reason.ne('window_end').sum()
        base_exits = all_metrics[(all_metrics.group == 'measured_origin') & (all_metrics.method == 'pid_current')].stop_reason.ne('window_end').sum()
        compared = paired[(paired.group == 'measured_origin') & (paired.method == method)
                          & (paired.reference == 'pid_current')]
        added_cases = int((compared.candidate_domain_exit & ~compared.reference_domain_exit).sum())
        screens.append(dict(method=method, event_weighted_rms_deg=float(data.penalized_rms_error_deg),
            improvement_pct_vs_current_pid=float(improvement_pct), improvement_deg_vs_current_pid=float(improvement_deg),
            worst_event_attitude_deterioration_pct=worst_attitude,
            worst_event_height_error_deterioration_pct=worst_height,
            worst_event_xy_error_deterioration_pct=worst_xy,
            worst_event_model_attitude_deterioration_pct=worst_model_attitude,
            worst_event_model_height_error_deterioration_pct=worst_model_height,
            worst_event_model_xy_error_deterioration_pct=worst_model_xy,
            primary_domain_exits=int(exits), extra_domain_exits_vs_current_pid=int(exits-base_exits),
            new_domain_exit_cases_vs_current_pid=added_cases,
            numerical_improvement_threshold_met=bool(improvement_pct >= 15. and improvement_deg >= .2),
            no_material_event_regression=bool(worst_model_attitude <= 10. and worst_model_height <= 20. and worst_model_xy <= 20.),
            note='Descriptive screen only; stronger fixed PID/ESO paired tables and runtime/model limits remain required'))
    pd.DataFrame(screens).to_csv(OUT/'selection_screen.csv', index=False, lineterminator='\n')
    dump(OUT/'postprocess_provenance.json', dict(protocol_sha256=sha(PROTOCOL),
        postprocessor_sha256=sha(Path(__file__)), source_guard_unchanged=True,
        postprocessing_defined='During frozen run; no controller tuning or branch selection',
        common_completion='Joint comparison before first exit of either branch; original domain flags and penalized full windows retained',
        statistical_unit='Two small events in one U139 flight; models/stages are correlated sensitivities'))
    print(pd.DataFrame(screens).round(3).to_string(index=False))


if __name__ == '__main__':
    main()
