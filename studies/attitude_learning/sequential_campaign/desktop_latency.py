"""Replay the historical-limit MPCs with fixed desktop-derived solve delays."""
from concurrent.futures import ProcessPoolExecutor
import json
import math
from pathlib import Path

import pandas as pd

from . import engine as e
from .orchestrate import archive_lock, lock
from .rerun_limits import run_predictive
from .stages import branch, check_sources


def main():
    phase = 'C_desktop_latency'
    out = e.OUT/phase
    baseline = e.OUT/'C_timing_ff_rerun'
    if (out/'metrics.csv').exists():
        raise FileExistsError(out)
    inputs = pd.read_csv(baseline/'metrics.csv')
    selection = e.OUT/'C/selection.json'
    methods = json.loads(selection.read_text())['methods']
    hashes = lock('C')
    for path in [selection, baseline/'metrics.csv', Path(__file__),
                 Path(__file__).with_name('rerun_limits.py')]:
        hashes[path.relative_to(e.ROOT).as_posix()] = e.sha(path)
    before = e.production_guard()
    branches = []
    profiles = {}
    for method in methods:
        if method['kind'] == 'pid':
            continue
        primary = inputs[inputs.method.eq(method['id']) & inputs.role.eq('primary')]
        durations = []
        for name in primary.branch_id:
            trace = baseline/'traces'/f'{name}.csv'
            hashes[trace.relative_to(e.ROOT).as_posix()] = e.sha(trace)
            frame = pd.read_csv(trace)
            durations.extend(frame[frame.solve_attempted].update_ms)
        percentile = float(pd.Series(durations).quantile(.95))
        latency = math.ceil(percentile/10)*.01
        profiles[method['id']] = dict(solve_update_p95_ms=percentile, simulated_latency_s=latency)
        delayed = dict(method, compute_latency_s=latency)
        branches.extend(branch(job, delayed, e.LIMITS[0], model, phase)
                        for job in e.TEST if job['role'] in ('primary', 'censored_stress')
                        for model in (e.MODELS if job['role'] == 'primary' else e.MODELS[:1]))
    archive_lock(phase, hashes)
    e.dump(out/'declaration.json', dict(profiles=profiles, limits=e.LIMITS[0],
        timing='Fixed p95 full solve-update desktop durations rounded up to the 10 ms simulation grid. Sensitivity case, not a Pi or real-time scheduler measurement.'))
    e.dump(out/'branches.json', branches)
    with ProcessPoolExecutor(max_workers=2) as pool:
        records = []
        for result in pool.map(run_predictive, branches):
            records.append(result)
            print(phase, len(records), '/', len(branches), result['branch_id'], flush=True)
    frame = pd.DataFrame(records)
    frame.to_csv(out/'metrics.csv', index=False, lineterminator='\n')
    summary = frame[frame.role.eq('primary')].groupby('method')[['latency_s',
        'xy_rms_m', 'height_rms_m', 'tilt_rms_deg', 'domain_exit', 'solver_failures']].mean()
    summary.to_csv(out/'summary.csv', lineterminator='\n')
    check_sources(hashes)
    if before != e.production_guard():
        raise RuntimeError('Production source changed during timing sensitivity')
    e.dump(out/'stage_completed.json', dict(branches=len(frame), production_files_checked=len(before), source_guard=True))
    print(summary.round(5).to_string(), flush=True)


if __name__ == '__main__':
    main()
