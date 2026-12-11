"""Run matched additional residual and fast-estimate/slow-control baselines."""
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import pandas as pd

from . import benchmark as bench, engine as e
from .continuous_campaign import OUT, PHASE, selected_jobs, trace_metrics
from .learned_disturbance import FilteredAdaptiveController, ResidualController, ResidualModel, train
from .orchestrate import archive_lock, lock
from .stages import check_sources


def run_trial(item):
    job, method = item
    if method == 'Filtered adaptive':
        augmentation = FilteredAdaptiveController
    else:
        model = ResidualModel.load(OUT/f'{method}_residual.json')
        augmentation = lambda inner: ResidualController(inner, model)
    trace, reason = bench.run(job, method, augmentation=augmentation)
    name = f'{job["id"]}__{method}__extension'
    trace.to_csv(OUT/'traces'/f'{name}.csv', index=False, lineterminator='\n')
    return dict(trace_metrics(trace, job['duration'], reason), job=job['id'], method=method, trace=name)


def main():
    stage = 'adaptive_extension'
    destination = OUT/f'{stage}_metrics.csv'
    if destination.exists():
        raise FileExistsError(destination)
    hashes = lock('C')
    for name in ['benchmark.py', 'continuous_campaign.py', 'learned_disturbance.py', 'adaptive_extension.py']:
        path = Path(__file__).with_name(name)
        hashes[path.relative_to(e.ROOT).as_posix()] = e.sha(path)
    folder = e.ROOT/'out/attitude_learning/flight_domain/training'
    for i in range(18):
        path = folder/f'train_{i:02d}.csv'
        hashes[path.relative_to(e.ROOT).as_posix()] = e.sha(path)
    before = e.production_guard()
    validation = {mode: train(mode, OUT/f'{mode}_residual.json') for mode in ('linear', 'kernel')}
    archive_lock(f'{PHASE}/{stage}_sources', hashes)
    e.dump(OUT/f'{stage}_training.json', validation)
    jobs = [job for job, _ in selected_jobs() if job['kind'] != 'braking']
    items = [(job, method) for job in jobs for method in ('Filtered adaptive', 'linear', 'kernel')]
    with ProcessPoolExecutor(max_workers=3) as executor:
        records = []
        for result in executor.map(run_trial, items):
            records.append(result)
            print(stage, len(records), '/', len(items), result['trace'], result['reason'], flush=True)
    pd.DataFrame(records).to_csv(destination, index=False, lineterminator='\n')
    check_sources(hashes)
    if e.production_guard() != before:
        raise RuntimeError('Production sources changed')
    e.dump(OUT/f'{stage}_completed.json', dict(branches=len(records), production_files_checked=len(before),
                                              hardware_commands=False))


if __name__ == '__main__':
    main()
