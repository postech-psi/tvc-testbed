"""A continuous high-severity, variable-duration disturbance screen."""
from concurrent.futures import ProcessPoolExecutor
import argparse
from pathlib import Path

import pandas as pd

from . import benchmark as bench, engine as e
from .continuous_campaign import OUT, PHASE, run_trial
from .orchestrate import archive_lock, lock
from .stages import check_sources


def severe_jobs():
    strengths = [1.4, 2.8, 2.0, 4.5, 3.5, 5.5, 6.5, 8.]
    widths = [.08, .20, .65, .12, .48, .25, .55, .30]
    directions = [[1.,0.], [0.,1.], [-.707,.707], [-1.,0.],
                  [0.,-1.], [.707,-.707], [1.,0.], [-.707,-.707]]
    pulses = []
    for slot, (size, width, (dx, dy)) in enumerate(zip(strengths, widths, directions)):
        pulses.append(dict(start=4.+7.*slot, duration=width, size=size,
            force=[2.8*dy, -2.8*dx, -.85], moment=[.105*dx, .105*dy, 0.]))
    yield dict(id='severe', kind='hover', duration=60., pulses=pulses, initial_height=.85)
    yield dict(id='severe_uncertain', kind='hover', duration=60., pulses=pulses, initial_height=.85,
               extra_delay=.020, lever_scale=.82, model=2, voltage=10.25)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--chirp', action='store_true')
    args = parser.parse_args()
    stage = 'frequency_sweep' if args.chirp else 'severe'
    dest = OUT/f'{stage}_metrics.csv'
    if dest.exists():
        raise FileExistsError(dest)
    hashes = lock('C')
    for name in ['stress_sequence.py', 'benchmark.py', 'continuous_campaign.py', 'mass_loss.py', 'lqr.py']:
        p = Path(__file__).with_name(name)
        hashes[p.relative_to(e.ROOT).as_posix()] = e.sha(p)
    hashes[bench.REPRESENTATION.relative_to(e.ROOT).as_posix()] = e.sha(bench.REPRESENTATION)
    archive_lock(f'{PHASE}/{stage}_sources', hashes)
    before = e.production_guard()
    jobs = list(severe_jobs())
    if args.chirp:
        jobs = [dict(id='chirp', kind='hover', duration=36., chirp=[3., 28., .15, 3., .72]),
                dict(id='chirp_uncertain', kind='hover', duration=36., chirp=[3., 28., .15, 3., .72],
                     model=2, extra_delay=.020, lever_scale=.82, voltage=10.25)]
    e.dump(OUT/f'{stage}_protocol.json', dict(jobs=jobs, limits=bench.LIMITS,
        xy_containment_m=2., recovery='0.25 m XY, 0.10 m height, 0.15 m/s XY, 0.10 m/s Z, 5 deg tilt for 0.5 s',
        scope='Post-hoc continuous chirp' if args.chirp else 'Post-hoc severity extension after original disturbances did not produce domain exits.'))
    items = [(job, method, 'fixed', None, 'stress') for job in jobs for method in bench.METHODS]
    records, events = [], []
    with ProcessPoolExecutor(max_workers=3) as executor:
        for result, local in executor.map(run_trial, items):
            trace = pd.read_csv(OUT/'traces'/f'{result["trace"]}.csv')
            breach = trace[trace.xy_error_m > 2.]
            result['first_xy_breach_s'] = breach.t_s.iloc[0] if len(breach) else None
            result['pulses_recovered'] = sum(event.get('recovery_s') is not None for event in local)
            records.append(result)
            events.extend(local)
            print('severe', len(records), '/', len(items), result['trace'], result['reason'], flush=True)
    pd.DataFrame(records).to_csv(dest, index=False, lineterminator='\n')
    pd.DataFrame(events).to_csv(OUT/f'{stage}_events.csv', index=False, lineterminator='\n')
    check_sources(hashes)
    if e.production_guard() != before:
        raise RuntimeError('Production source changed during offline study')
    e.dump(OUT/f'{stage}_completed.json', dict(branches=len(records), production_files_checked=len(before), hardware_commands=False))


if __name__ == '__main__':
    main()
