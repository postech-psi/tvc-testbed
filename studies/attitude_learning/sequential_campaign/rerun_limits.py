"""Post-hoc timing and bounded-feedforward reruns using archived flight limits."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path

import pandas as pd

from . import engine as e
from . import learning_guidance as lg
from .orchestrate import archive_lock, corrected_direct_warm, lock
from .solver_check import SameQPReference
from .stages import branch, check_sources


def run_predictive(item):
    original = e.archive.warm
    e.archive.warm = corrected_direct_warm
    try:
        _, metrics = e.run(item['job'], item['method'], item['limits'], item['model'], e.OUT/item['trace'])
    finally:
        e.archive.warm = original
    return dict(metrics, branch_id=item['id'], latency_s=item['method'].get('compute_latency_s', 0.))


def predictive(phase, limits, workers):
    selection = json.loads((e.OUT/'C/selection.json').read_text())
    methods = selection['methods']
    branches = []
    for job in e.TEST:
        models = e.MODELS if job['role'] == 'primary' else e.MODELS[:1] if job['role'] == 'censored_stress' else []
        for model in models:
            for method in methods:
                branches.append(branch(job, method, limits, model, phase))
                if method['kind'] != 'pid':
                    delayed = dict(method, id=method['id']+'_delay', compute_latency_s=.02)
                    branches.append(branch(job, delayed, limits, model, phase))
    e.dump(e.OUT/phase/'branches.json', branches)
    with ProcessPoolExecutor(max_workers=workers) as pool:
        records = []
        for result in pool.map(run_predictive, branches):
            records.append(result)
            print(phase, len(records), '/', len(branches), result['branch_id'], flush=True)
    return pd.DataFrame(records)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('stage', choices=['C', 'D', 'E', 'E18', 'Dexpanded', 'E18expanded'])
    parser.add_argument('--workers', type=int, default=2)
    args = parser.parse_args()
    stage = args.stage[0]
    expanded = args.stage.endswith('expanded')
    phase = f'{args.stage}_timing_ff_rerun'
    out = e.OUT/phase
    if (out/'metrics.csv').exists():
        raise FileExistsError(out)
    limits = e.LIMITS[-1 if expanded else 0]
    hashes = lock(stage)
    for name in ['rerun_limits.py', 'timing.py', 'solver_check.py']:
        path = Path(__file__).with_name(name)
        hashes[path.relative_to(e.ROOT).as_posix()] = e.sha(path)
    for name in ['A/selection.json', 'C/selection.json']:
        path = e.OUT/name
        hashes[path.relative_to(e.ROOT).as_posix()] = e.sha(path)
    production_before = e.production_guard()
    archive_lock(phase, hashes)
    e.dump(out/'declaration.json', dict(limits=limits, frozen_selection=True,
        compute_timing='Profile the complete desktop update. Add a separate deterministic 20 ms MPC command latency, with previous output held and one solve in flight.',
        tracking='Known velocity before speed cap; nominal and learned acceleration before the combined lean/slew limit and anti-windup.',
        scope='Retrospective simulation using frozen plant hypotheses and ideal feedback.'))
    gains = json.loads((e.OUT/'A/selection.json').read_text())['method']['gains']
    if stage == 'C':
        frame = predictive(phase, limits, args.workers)
        frame.to_csv(out/'metrics.csv', index=False, lineterminator='\n')
        evaluation = frame[frame.role.eq('primary')]
        groups = ['method']
    elif stage == 'D':
        frame = lg.stage_d(e.run, limits, gains, e.MODELS, out, velocity_ff=True, learner_type=SameQPReference)
        evaluation = frame[frame.role.eq('D_query')]
        groups = ['method']
    else:
        case = e.prepare_case(dict(id='E_spec', synthetic=True, role='synthetic', duration=.1), limits)
        descent_only = args.stage.startswith('E18')
        frame = lg.stage_e(e.run, case['spec'], limits, gains, e.MODELS, out,
            methods=[dict(id='pid_nominal_ff', kind='pid', acceleration_ff=True, velocity_ff=True)],
            move_s=18. if descent_only else 8., scenario='descent' if descent_only else None)
        evaluation = frame
        groups = ['scenario', 'planner']
    if evaluation.empty:
        raise RuntimeError(f'{phase} produced no evaluation cases')
    summary = evaluation.groupby(groups)[['xy_rms_m', 'height_rms_m', 'tilt_rms_deg',
        'domain_exit', 'update_p99_ms', 'solve_update_p99_ms', 'solve_deadline_misses',
        'compute_deadline_misses', 'solver_failures']].mean()
    summary.to_csv(out/'summary.csv', lineterminator='\n')
    check_sources(hashes)
    production_after = e.production_guard()
    if production_before != production_after:
        raise RuntimeError('Production source changed during rerun')
    e.dump(out/'stage_completed.json', dict(branches=len(frame), evaluated=len(evaluation),
        production_files_checked=len(production_before), source_guard=True, hardware_commands=False))
    print(summary.round(5).to_string(), flush=True)


if __name__ == '__main__':
    main()
