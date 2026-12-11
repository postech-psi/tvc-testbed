"""Transfer mass estimators when commanded thrust and delivered thrust differ."""
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path

import numpy as np
import pandas as pd

from . import benchmark as bench, engine as e
from .continuous_campaign import OUT, PHASE, mass_cases, run_trial, trajectory
from .orchestrate import archive_lock, lock
from .stages import check_sources


def main():
    stage = 'mass_thrust_transfer'
    destination = OUT/f'{stage}_metrics.csv'
    if destination.exists():
        raise FileExistsError(destination)
    hashes = lock('C')
    for name in ['benchmark.py', 'mass_loss.py', 'continuous_campaign.py', 'mass_sensitivity.py']:
        path = Path(__file__).with_name(name)
        hashes[path.relative_to(e.ROOT).as_posix()] = e.sha(path)
    weights = OUT/'mass_weights.json'
    hashes[weights.relative_to(e.ROOT).as_posix()] = e.sha(weights)
    archive_lock(f'{PHASE}/{stage}_sources', hashes)
    models = json.loads(weights.read_text())['varying_plant']
    path = trajectory('figure8', 36.)
    items = []
    for name in ('physical_axial', 'physical_off_axis'):
        for scale in (.94, 1.06):
            job = dict(id=f'{name}_thrust_{scale:g}', kind='tracking', duration=path['duration'],
                       path=path, mass=mass_cases()[name], voltage=10.55, plant_thrust_scale=scale)
            items.extend((job, 'PI', label, None, label) for label in ('fixed', 'schedule', 'rls'))
            items.extend((job, 'PI', label, np.asarray(coefficients), label)
                         for label, coefficients in models.items())
    e.dump(OUT/f'{stage}_protocol.json', dict(limits=bench.LIMITS, jobs=[i[0] for i in items],
        purpose='Injected ±6% thrust-map scale mismatch is hidden from mass estimators.'))
    before = e.production_guard()
    with ProcessPoolExecutor(max_workers=3) as executor:
        records = [result for result, _ in executor.map(run_trial, items)]
    pd.DataFrame(records).to_csv(destination, index=False, lineterminator='\n')
    check_sources(hashes)
    if before != e.production_guard():
        raise RuntimeError('Production sources changed')
    e.dump(OUT/f'{stage}_completed.json', dict(branches=len(records), production_files_checked=len(before),
                                              hardware_commands=False))


if __name__ == '__main__':
    main()
