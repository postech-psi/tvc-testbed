"""Post-hoc LQR comparison on the same historical-limit U139 cases as stage C."""
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path

import pandas as pd

from . import engine as e
from .lqr import HoverLQR
from .orchestrate import archive_lock, lock
from .stages import branch, check_sources
from studies.attitude_learning.adaptive_setups import mpc


def run_branch(item):
    original = mpc.make_controller
    mpc.make_controller = lambda attitude, *args, **kwargs: HoverLQR(
        attitude, use_eso=item['method']['id'] == 'lqr_eso')
    try:
        _, metrics = e.run(item['job'], item['method'], item['limits'], item['model'], e.OUT/item['trace'])
    finally:
        mpc.make_controller = original
    return dict(metrics, branch_id=item['id'])


def main():
    phase = 'C_hover_lqr'
    out = e.OUT/phase
    if (out/'metrics.csv').exists():
        raise FileExistsError(out)
    hashes = lock('C')
    for name in ['lqr.py', 'lqr_compare.py']:
        path = Path(__file__).with_name(name)
        hashes[path.relative_to(e.ROOT).as_posix()] = e.sha(path)
    selection = e.OUT/'A/selection.json'
    hashes[selection.relative_to(e.ROOT).as_posix()] = e.sha(selection)
    before = e.production_guard()
    archive_lock(phase, hashes)
    gains = json.loads(selection.read_text())['method']['gains']
    limits = e.LIMITS[0]
    methods = [dict(id=name, kind='mpc_inner', gains=gains) for name in ('lqr', 'lqr_eso')]
    branches = []
    for job in e.TEST:
        models = e.MODELS if job['role'] == 'primary' else e.MODELS[:1] if job['role'] == 'censored_stress' else []
        for model in models:
            for method in methods:
                branches.append(branch(job, method, limits, model, phase))
    e.dump(out/'branches.json', branches)
    e.dump(out/'declaration.json', dict(limits=limits, scope='Retrospective fixed hover LQR, same estimator and nominal linear model as linear MPC.',
        weights='Inherited stage C linear MPC state and effort scales. No U139 tuning.',
        model='10 ms ZOH, 43 ms nominal ring command delay, frozen hover effectiveness, nominal predicted closed-loop pole radius 0.933.',
        constraints='Ring command angle clipped, plant ring angle/rate and motor/thrust limits applied.'))
    with ProcessPoolExecutor(max_workers=2) as pool:
        frame = pd.DataFrame(pool.map(run_branch, branches))
    frame.to_csv(out/'metrics.csv', index=False, lineterminator='\n')
    summary = frame[frame.role.eq('primary')].groupby('method')[['xy_rms_m', 'height_rms_m',
        'tilt_rms_deg', 'domain_exit', 'update_p99_ms']].mean()
    summary.to_csv(out/'summary.csv', lineterminator='\n')
    check_sources(hashes)
    if before != e.production_guard():
        raise RuntimeError('Production source changed during LQR comparison')
    e.dump(out/'stage_completed.json', dict(branches=len(frame), production_files_checked=len(before), source_guard=True))
    print(summary.round(5).to_string(), flush=True)


if __name__ == '__main__':
    main()
