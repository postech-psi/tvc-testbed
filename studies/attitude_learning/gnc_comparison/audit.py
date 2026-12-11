"""Verify a complete run and measure a fixed extra command delay for each NMPC."""

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path

import numpy as np
import pandas as pd

from . import benchmark as bench
from .guidance import CommonReference, PlannedReference


def verify(out):
    manifest = json.loads((out/'manifest.json').read_text(encoding='utf-8'))
    settings, spec, plans = (manifest[name] for name in ('settings', 'vehicle_spec', 'plans'))
    if manifest['source_hashes'] != bench.inputs():
        raise RuntimeError('Input source hashes differ from the recorded run')
    metrics = pd.read_csv(out/'metrics.csv')
    assert len(metrics) == manifest['expected_cases'] and not metrics.trace.duplicated().any()
    trace_folder = out/'traces'
    assert trace_folder.resolve().is_relative_to(out) and not trace_folder.is_symlink()
    assert len(list(trace_folder.glob('*.csv'))) == len(metrics)
    for plan in plans.values():
        assert not plan['success'] or plan['residual'] < 2e-4

    for row in metrics.itertuples():
        trace_file = trace_folder/row.trace
        assert Path(row.trace).name == row.trace and not trace_file.is_symlink()
        trace = pd.read_csv(trace_file)
        assert np.isfinite(trace.select_dtypes(include=np.number)).to_numpy().all()
        assert trace.t_s.iloc[0] == 0.
        assert np.all(np.diff(trace.t_s) > 0.)
        np.testing.assert_allclose(np.linalg.norm(trace[['qw', 'qx', 'qy', 'qz']], axis=1),
                                   1., atol=2e-13)
        for axis, name in enumerate(('inner', 'outer')):
            for prefix in ('ring', 'applied'):
                actual = trace[f'{prefix}_{name}_deg'].to_numpy()
                assert actual.min() >= np.degrees(spec['gimbal_min'][axis])-1e-9
                assert actual.max() <= np.degrees(spec['gimbal_max'][axis])+1e-9
        assert trace[['pwm_a_us', 'pwm_b_us']].to_numpy().min() >= 1000.-1e-9
        assert trace[['pwm_a_us', 'pwm_b_us']].to_numpy().max() <= 1000.*(1.+spec['motor_max'])+1e-9
        task = settings['tasks'][row.task]
        path = (CommonReference(task) if row.reference == 'common'
                else PlannedReference(task, plans[f"{row.reference.split('_')[0].title()}_{row.task}"]))
        expected = np.asarray([path(t)['position'] for t in trace.t_s])
        np.testing.assert_allclose(trace[['target_x', 'target_y', 'target_z']], expected, atol=1e-12)
        recalculated = bench.score(trace, task, path.duration, row.stop, settings)
        for field in ('xy_rms_m', 'z_rms_m', 'tilt_rms_deg', 'terminal_xy_m', 'terminal_z_m'):
            assert abs(getattr(row, field)-recalculated[field]) <= 1e-12
        assert row.terminal_pass == recalculated['terminal_pass']
        assert row.solves == recalculated['solves']
        assert row.solver_failures == recalculated['solver_failures']
    return metrics


def relay_delayed(case):
    method, task_id, condition_id, extra = case
    cfg = bench.settings()
    task = cfg['tasks'][task_id]
    delay = cfg['transport_delay_s']
    cfg['transport_delay_s'] = delay + extra
    try:
        _, m = bench.simulate(method, task, cfg['conditions'][condition_id], CommonReference(task))
    finally:
        cfg['transport_delay_s'] = delay
    return dict(m, method=method, task=task_id, condition=condition_id, extra_delay_s=extra)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', nargs='?', default=bench.DEFAULT_OUTPUT)
    parser.add_argument('--latency', action='store_true')
    parser.add_argument('--workers', type=int, default=3)
    args = parser.parse_args()
    if Path(args.output).name != args.output:
        parser.error('Use a folder name below out/')
    out = bench.ROOT/'out'/args.output
    if not out.resolve().is_relative_to(bench.ROOT/'out') or out.is_symlink():
        parser.error('Output must be under the repository out directory')
    metrics = verify(out)
    print(f"Verified {len(metrics)} traces, scores and source manifest.", flush=True)
    if not args.latency:
        return
    periods = {'Linsen': .02, 'Spannagl': .04}
    cases = [(row.method, row.task, row.condition, periods[row.method]) for row in metrics.itertuples()
             if row.reference == 'common' and row.method in periods]
    if not cases:
        return
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        output = list(pool.map(relay_delayed, cases))
    file = out/'latency_sensitivity.json'
    bench.dump(file, output)
    print(f"Applied one additional solve period to {len(output)} cases: {file}", flush=True)


if __name__ == '__main__':
    main()
