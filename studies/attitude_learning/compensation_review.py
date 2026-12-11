"""Matched, offline follow-up to the archived attitude compensation study.

The measured initial state, historical actuator/PID memory, prescribed future
reference/thrust/voltage and three frozen plant hypotheses are unchanged. Only
the research wrapper's bias ownership and engagement path change. Old traces
are read in place and hashed, never rewritten. This is a retrospective assay,
not a blind test or a free-flight demonstration of an alternate controller.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from studies.attitude_learning.benchmark import OUT, dump, sha, model_api
from studies.attitude_learning.controllers import KINDS
from studies.attitude_learning.measured import jobs, observed_allocation, penalized_error

FOLDER = OUT / 'compensation_review'
METHODS = tuple(KINDS)
LABELS = {'baseline':'PID', 'adaptive_tracking':'Tracking adaptation',
          'adaptive_physical':'Physical-basis RLS', 'adaptive_linear':'Linear RLS',
          'sensorless_indi':'Filtered residual', 'learned_residual':'Learned-basis RLS',
          'learned_indi':'Learned + innovation', 'linear_indi':'Linear + innovation'}
MODEL_LABELS = {'baseline':'M0: original plant', 'bias_xy':'M1: fixed bias',
                'scale_bias_xy':'M2: lower effectiveness'}
GROUPS = ('primary', 'early_sensitivity', 'stress')
MODEL_NAMES = tuple(MODEL_LABELS)
STATE_COLUMNS = ['x','y','z','vx','vy','vz','qw','qx','qy','qz','wx','wy','wz']
KEYS = ['run','event','group','origin','end','model','method']


def trace_name(job, model, method):
    return f"{job['run']}_{job['event']}_{job['origin']:.4f}_{model}_{method}.csv"


def old_path(job, model, method):
    folder = OUT / ('innovation_ablation' if method == 'linear_indi' else 'measured')
    return folder / trace_name(job, model, method)


def flatten_diagnostic(values):
    """Keep every scalar/vector diagnostic, without serializing object state."""
    row = {}
    for key, value in values.items():
        if isinstance(value, (bool, int, float, np.number)):
            row['diag_' + key] = value
        elif isinstance(value, (tuple, list, np.ndarray)):
            array = np.asarray(value)
            if array.ndim == 1 and array.dtype.kind in 'biuf':
                for i, item in enumerate(array):
                    row[f'diag_{key}_{i}'] = item
    return row


class RecordedContext:
    """Pass only prescribed exogenous inputs; capture observer diagnostics."""
    def __init__(self, controller, rows):
        self.controller = controller
        self.rows = iter(rows)
        self.diagnostics = []

    def __getattr__(self, name):
        return getattr(self.controller, name)

    def update(self, *args, **kwargs):
        row = next(self.rows)
        self.controller.set_context(thrust=float(row.thrust_N), voltage=float(row.battery_V),
            dt=float(row.dt_s), reference=tuple(np.radians(
                [row.reference_pitch_deg, row.reference_yaw_deg])))
        result = self.controller.update(*args, **kwargs)
        self.diagnostics.append(flatten_diagnostic(self.controller.diagnostics))
        return result


def corrected_branch(context, job, plant, method, representation):
    from studies.attitude_learning.compensation import make_controller
    index = int(np.argmin(np.abs(context['d'].arm_s.to_numpy() - job['origin'])))
    start = int(np.searchsorted(context['d'].arm_s, job['origin'] - 3.))
    captured = []

    def transform(attitude):
        attitude.integral_limit_rad_s2 = (3., 3.)
        for pid in (attitude.pid_pitch_rate, attitude.pid_yaw_rate):
            pid.i_limit = 3. / abs(pid.ki) if pid.ki else 0.
        wrapper = make_controller(attitude, method, model_path=representation if
            method.startswith('learned') or method in ('adaptive_linear','linear_indi') else None)
        previous = observed_allocation(context, context['d'].iloc[max(start-1, 0)])
        for i, row in enumerate(context['d'].iloc[start:index].itertuples()):
            state = context['x'][start+i]
            wrapper.set_context(thrust=float(row.thrust_N), voltage=float(row.battery_V),
                dt=float(row.dt_s), reference=tuple(np.radians(
                    [row.reconstructed_pitch_target_deg, row.reconstructed_yaw_target_deg])))
            wrapper.observe(tuple(state[6:10]), tuple(state[10:13]), float(row.dt_s),
                previous_allocation=previous, voltage=float(row.battery_V), allow_adaptation=True)
            previous = observed_allocation(context, row)
        wrapper.set_previous_allocation(previous)
        proxy = RecordedContext(wrapper, list(context['inputs'].iloc[index:].itertuples()))
        captured.append(proxy)
        return proxy

    trace = model_api.forecast(context, job['origin'], job['end'], plant,
        controller_transform=transform, mode='feedback', reference_mode='recorded')
    attrs = trace.attrs.copy()
    diagnostics = pd.DataFrame(captured[0].diagnostics)
    if len(diagnostics) != len(trace):
        raise AssertionError('Diagnostic/controller sample mismatch')
    trace = pd.concat([trace.reset_index(drop=True), diagnostics], axis=1)
    trace.attrs.update(attrs)
    return trace


def metrics(trace, job, model, method, version, stop_reason):
    planned = job['end'] - trace.arm_s.iloc[0]
    return dict(**job, model=model, method=method, version=version,
        stop_reason=stop_reason, duration_s=float(trace.arm_s.iloc[-1]-trace.arm_s.iloc[0]),
        penalized_mean_error_deg=penalized_error(trace, planned, stop_reason),
        mean_error_deg=float(trace.target_pointing_error_deg.mean()),
        peak_tilt_deg=float(trace.tilt_deg.max()), saturation_fraction=float(trace.sat_gimbal.mean()))


def first_command_delta(trace, baseline):
    """Same-state command difference, distinct from the preceding flight step."""
    return float(np.linalg.norm(trace[['gimbal_inner_deg','gimbal_outer_deg']].iloc[0].to_numpy() -
                                baseline[['gimbal_inner_deg','gimbal_outer_deg']].iloc[0].to_numpy()))


def event_summary(frame):
    """Multiple origins of one physical hand push do not become more events."""
    event_keys = ['version','group','run','event','model','method']
    data = frame.assign(failed=frame.stop_reason.ne('window_end'))
    events = data.groupby(event_keys, as_index=False).agg(
        penalized_error_deg=('penalized_mean_error_deg','mean'),
        saturation_fraction=('saturation_fraction','mean'),
        any_domain_stop=('failed','max'), origins=('origin','size'))
    return events.groupby(['version','group','model','method'], as_index=False).agg(
        penalized_error_deg=('penalized_error_deg','mean'),
        saturation_fraction=('saturation_fraction','mean'),
        events_with_stop=('any_domain_stop','sum'), events=('event','size'))


def records(frame):
    return json.loads(frame.to_json(orient='records'))


def run():
    source_paths = [ROOT/'studies/attitude_learning/compensation_review.py',
        ROOT/'studies/attitude_learning/compensation.py',
        ROOT/'studies/attitude_learning/controllers.py', ROOT/'studies/attitude_learning/learning.py',
        ROOT/'studies/attitude_learning/measured.py', ROOT/'tools/analysis/disturbance_attitude_model.py']
    old_receipt = json.loads((OUT/'gain_sweep/receipt.json').read_text(encoding='utf-8'))
    protected = dict(old_receipt['production_sha256'])
    protected.update(old_receipt['source_sha256'])
    protected['out/attitude_learning/learning/representation.json'] = sha(OUT/'learning/representation.json')
    mismatches = [path for path, digest in protected.items() if sha(ROOT/path) != digest]
    if mismatches:
        raise RuntimeError(f'Protected inputs changed: {mismatches}')
    archive_paths = [old_path(job, model, method) for job in jobs() for model in MODEL_NAMES for method in METHODS]
    archive_hashes = {str(p.relative_to(ROOT)).replace('\\','/'):sha(p) for p in archive_paths}
    protocol = dict(status='Retrospective follow-up; these measured events were already inspected in v1.',
        methods=list(METHODS), jobs=jobs(), models=list(MODEL_NAMES),
        corrected_branches=216, archived_comparator_branches=216,
        baseline='Unchanged current fast_plus: angleP2.25, rateP9, rateI4.8, Icap3, 5Hz.',
        prefix_s=3., residual_bias_limit_rad_s2=3.,
        tuning='No gain, encoder, model or method selection search on outcomes.',
        treatment='One lateral bias owner; anchored differential residual replaces PID I after exact first baseline update, before existing command filters. Captured trim anchor is retained, not decayed.',
        aggregation='Average origins within each physical event, then equal event weight; primary/early/stress separate.',
        interpretation='Conditional attitude response; same measured initial13state and historical actuator/PID state; no future measured state feedback.',
        inputs='Future reference, thrust and voltage are prescribed from real run, not predicted.',
        limitations='M0/M1/M2 are hypotheses, not confidence bounds; M2 previously failed model validation; no ground contact or position scoring.',
        protected_sha256=protected, archived_trace_sha256=archive_hashes,
        source_sha256={str(p.relative_to(ROOT)).replace('\\','/'):sha(p) for p in source_paths})
    if (FOLDER/'protocol.json').exists():
        old = json.loads((FOLDER/'protocol.json').read_text(encoding='utf-8'))
        if old != protocol:
            raise RuntimeError('Refuse to silently overwrite a different frozen follow-up protocol')
    dump(FOLDER/'protocol.json', protocol)
    (FOLDER/'traces').mkdir(parents=True, exist_ok=True)
    contexts = {name:model_api.load_run(name) for name in ('U135','U139')}
    for name, context in contexts.items():
        model_api.prepare_run(context, [job['origin'] for job in jobs() if job['run']==name])
    models = [model_api.AttitudeModel.from_dict(m) for m in json.loads(
        (ROOT/'out/disturbance_attitude_review/model/frozen_models.json').read_text(encoding='utf-8'))['models']]
    original_metrics = pd.concat([pd.read_csv(OUT/'measured/metrics.csv'),
        pd.read_csv(OUT/'innovation_ablation/measured_metrics.csv')], ignore_index=True)
    result, jumps, baseline_checks = [], [], []
    for job in jobs():
        context = contexts[job['run']]
        for plant in models:
            baseline = pd.read_csv(old_path(job, plant.name, 'baseline'))
            for method in METHODS:
                original = pd.read_csv(old_path(job, plant.name, method))
                tr = corrected_branch(context, job, plant, method, OUT/'learning/representation.json')
                if not np.allclose(tr[STATE_COLUMNS].iloc[0], baseline[STATE_COLUMNS].iloc[0], rtol=0, atol=1e-14):
                    raise AssertionError('Measured initial state changed')
                if method == 'baseline':
                    error = float(np.max(np.abs(tr[baseline.columns].to_numpy()-baseline.to_numpy())))
                    baseline_checks.append(dict(**job, model=plant.name, max_trace_difference=error))
                    if len(tr) != len(baseline) or error > 1e-11:
                        raise AssertionError(f'PID baseline changed: {error}')
                old_row = original_metrics[(original_metrics.run==job['run']) &
                    (original_metrics.event==job['event']) & np.isclose(original_metrics.origin,job['origin']) &
                    (original_metrics.model==plant.name) & (original_metrics.method==method)]
                if len(old_row) != 1: raise AssertionError('Ambiguous archived comparator')
                for version, trace, stop in [('v1',original,old_row.iloc[0].stop_reason),
                                            ('corrected',tr,tr.attrs['stop_reason'])]:
                    result.append(metrics(trace,job,plant.name,method,version,stop))
                    jumps.append(dict(**job,model=plant.name,method=method,version=version,
                        first_command_delta_deg=first_command_delta(trace,baseline)))
                tr.to_csv(FOLDER/'traces'/trace_name(job,plant.name,method),index=False,lineterminator='\n')
        print(f"Corrected assay: {job['run']} {job['event']} origin{job['origin']:.4f}",flush=True)
    frame = pd.DataFrame(result)
    frame.to_csv(FOLDER/'metrics.csv',index=False,lineterminator='\n')
    pd.DataFrame(jumps).to_csv(FOLDER/'command_jumps.csv',index=False,lineterminator='\n')
    grouped = event_summary(frame)
    grouped.to_csv(FOLDER/'group_summary.csv',index=False,lineterminator='\n')
    for path, digest in {**protected, **archive_hashes}.items():
        if sha(ROOT/path) != digest: raise AssertionError(f'Protected file changed during study: {path}')
    dump(FOLDER/'receipt.json',dict(protocol_sha256=sha(FOLDER/'protocol.json'),
        corrected_branches=216,archived_comparators=216,baseline_checks=baseline_checks,
        production_files_unchanged=len(old_receipt['production_sha256']),
        original_trace_files_unchanged=len(archive_hashes),representation_unchanged=True,
        generated_sha256={str(p.relative_to(FOLDER)).replace('\\','/'):sha(p) for p in
            [FOLDER/'metrics.csv',FOLDER/'command_jumps.csv',FOLDER/'group_summary.csv']},
        group_summary=records(grouped)))
    return frame


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plots-only',action='store_true')
    args=parser.parse_args()
    if not args.plots_only: run()
    from studies.attitude_learning.compensation_plots import generate
    generate()


if __name__=='__main__': main()
