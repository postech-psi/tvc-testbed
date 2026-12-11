"""Run common continuous disturbances, trajectories and variable-mass transfer."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import math
from pathlib import Path

import numpy as np
import pandas as pd

from . import benchmark as bench, engine as e
from .mass_loss import MassEstimate, fit
from .orchestrate import archive_lock, lock
from .stages import check_sources
from .tasks import minimum_jerk, reference, sampled_path


PHASE = 'continuous_recovery_20261114'
OUT = e.OUT/PHASE
CORE = list(bench.METHODS)[:4]


def trajectory(name, seconds=36., cycles=1.):
    times = np.linspace(0., seconds, round(seconds*20)+1)
    s = times/seconds
    progress, speed, accel = minimum_jerk(s)
    phi = 2*np.pi*cycles*progress
    dphi = 2*np.pi*cycles*speed/seconds
    ddphi = 2*np.pi*cycles*accel/seconds**2
    if name == 'figure8':
        p = np.column_stack((1.1*np.sin(phi), .60*np.sin(2*phi), 1.2+.23*(1-np.cos(phi))))
        dp = np.column_stack((1.1*np.cos(phi), 1.2*np.cos(2*phi), .23*np.sin(phi)))
        ddp = np.column_stack((-1.1*np.sin(phi), -2.4*np.sin(2*phi), .23*np.cos(phi)))
    elif name == 'helix':
        p = np.column_stack((.85*(np.cos(phi)-1.), .85*np.sin(phi), 1.2+.43*progress))
        dp = np.column_stack((-.85*np.sin(phi), .85*np.cos(phi), np.full(len(phi), .43/(2*np.pi*cycles))))
        ddp = np.column_stack((-.85*np.cos(phi), -.85*np.sin(phi), np.zeros(len(phi))))
    else:
        p = np.column_stack((.85*np.sin(phi), .48*np.sin(3*phi), 1.2+.19*np.sin(2*phi)))
        dp = np.column_stack((.85*np.cos(phi), 1.44*np.cos(3*phi), .38*np.cos(2*phi)))
        ddp = np.column_stack((-.85*np.sin(phi), -4.32*np.sin(3*phi), -.76*np.sin(2*phi)))
    v = dp*dphi[:, None]
    a = ddp*dphi[:, None]**2 + dp*ddphi[:, None]
    return sampled_path(times, p, v, a, dwell_s=2., label=name)


def pulses(order=None):
    magnitudes = [.2, .4, .65, 1., 1.4, 2.0, 2.8, 3.8]
    order = range(8) if order is None else order
    values = []
    for slot, index in enumerate(order):
        # Alternate axis/direction by slot, independently of amplitude order.
        angle = slot*math.pi/4.
        axis = np.array([math.cos(angle), math.sin(angle), 0.])
        horizontal = np.array([-math.sin(angle), math.cos(angle), 0.])
        values.append(dict(start=4.+6.*slot, duration=.24, size=magnitudes[index],
            force=(2.8*horizontal + np.array([0., 0., -.65])).tolist(),
            moment=(.085*axis).tolist()))
    return values


def mass_cases():
    return {
        'software_only': dict(extra_kg=.14, physical=False, drain=[4., 31.]),
        'physical_axial': dict(extra_kg=.16, physical=True, location=[0., 0., .19], drain=[6., 31.]),
        'physical_off_axis': dict(extra_kg=.18, physical=True, location=[.025, -.025, .23], drain=[8., 33.]),
    }


def trace_metrics(trace, duration, reason):
    time = trace.t_s.to_numpy()
    return dict(completed=reason == 'window_end', reason=reason, survived_s=time[-1],
        planned_s=duration, max_tilt_deg=trace.tilt_deg.max(), min_clearance_m=trace.clearance_m.min(),
        xy_rms_m=np.sqrt(np.mean(trace.xy_error_m**2)),
        height_rms_m=np.sqrt(np.mean(trace.height_error_m**2)),
        max_xy_m=trace.xy_error_m.max(), max_height_loss_m=max(0., -trace.height_error_m.min()),
        final_xy_m=trace.xy_error_m.iloc[-1], final_height_error_m=trace.height_error_m.iloc[-1],
        gimbal_sat_s=trace.sat_gimbal.sum()*bench.DT, thrust_sat_s=trace.sat_thrust.sum()*bench.DT,
        solver_failures=int(trace.solver_failures.max()))


def recovery_metrics(trace, job, reason):
    events = []
    for pulse in job.get('pulses', []):
        start = pulse['start']
        window = trace[(trace.t_s >= start) & (trace.t_s < start+6.)]
        if window.empty:
            events.append(dict(start=start, size=pulse['size'], status='not_reached'))
            continue
        tail = window[window.t_s >= start+pulse['duration']]
        recovered = ((tail.xy_error_m <= .25) & (tail.height_error_m.abs() <= .10) &
                     (np.hypot(tail.vx, tail.vy) <= .15) & (tail.vz.abs() <= .10) &
                     (tail.tilt_deg <= 5.))
        holds = recovered.rolling(51).sum()
        recovered_at = holds[holds >= 51].index
        failed_here = reason != 'window_end' and window.index[-1] == trace.index[-1]
        events.append(dict(start=start, size=pulse['size'], status='exit' if failed_here else 'survived',
            peak_xy_m=window.xy_error_m.max(), peak_height_loss_m=max(0., -window.height_error_m.min()),
            peak_tilt_deg=window.tilt_deg.max(), remaining_xy_m=window.xy_error_m.iloc[-1],
            remaining_z_m=window.height_error_m.iloc[-1],
            recovery_s=float(trace.loc[recovered_at[0], 't_s']-start-.5) if len(recovered_at) else None))
    return events


def run_trial(item):
    job, method, control, weights, label = item
    learner = None
    if control in ('rls', 'linear', 'neural'):
        p = e.archive.static_context()['p']
        learner = MassEstimate(p.g, p.m, control, weights)
    trace, reason = bench.run(job, method, mass_control=control, learner=learner)
    filename = f'{job["id"]}__{method}__{label}'.replace('/', '-')
    trace.to_csv(OUT/'traces'/f'{filename}.csv', index=False, lineterminator='\n')
    metric = trace_metrics(trace, job['duration'], reason)
    metric.update(job=job['id'], method=method, label=label, trace=filename)
    events = [dict(event, job=job['id'], method=method, label=label) for event in recovery_metrics(trace, job, reason)]
    if job.get('mass'):
        start, end = job['mass']['drain']
        drain = trace[trace.t_s.between(start, end)]
        metric['mass_rmse_kg'] = np.sqrt(np.mean((drain.assumed_mass_kg-drain.true_mass_kg)**2))
    return metric, events


def selected_jobs():
    yield dict(id='braking', kind='braking', duration=2.), CORE
    yield dict(id='disturbance_ramp', kind='hover', duration=52., pulses=pulses()), list(bench.METHODS)
    yield dict(id='disturbance_reordered', kind='hover', duration=52.,
               pulses=pulses([1, 4, 0, 6, 2, 7, 3, 5]), extra_delay=.020, lever_scale=.82, model=2), list(bench.METHODS)
    for name in ('figure8', 'helix', 'multisine'):
        path = trajectory(name)
        yield dict(id=name, kind='tracking', duration=path['duration'], path=path), list(bench.METHODS)
    path = trajectory('figure8', 26.)
    yield dict(id='figure8_stress', kind='tracking', duration=path['duration'], path=path,
               pulses=[dict(pulses()[2], start=10.), dict(pulses()[4], start=19.)],
               model=2, extra_delay=.020, lever_scale=.82, voltage=10.25), list(bench.METHODS)


def prepare_training():
    p = e.archive.static_context()['p']
    datasets = {'software_label': [], 'varying_plant': []}
    for index, (name, loss, loc) in enumerate([
        ('figure8', .08, [0., 0., .10]), ('helix', .12, [-.02, .015, .17]),
        ('multisine', .10, [.02, -.015, .14]), ('figure8', .15, [0., .018, .20]),
    ]):
        path = trajectory(name, 30.)
        for family in datasets:
            physical = family == 'varying_plant'
            job = dict(id=f'train_{family}_{index}', kind='tracking', duration=path['duration'], path=path,
                mass=dict(extra_kg=loss, location=loc, physical=physical, drain=[4.+index, 27.+index]),
                voltage=10.55+.14*index)
            trace, reason = bench.run(job, 'PI', mass_control='schedule')
            if reason != 'window_end':
                raise RuntimeError(f'Incomplete training episode {job["id"]}: {reason}')
            trace.to_csv(OUT/'training'/f'{job["id"]}.csv', index=False, lineterminator='\n')
            datasets[family].append(trace)
    models = {family: fit(traces, p.m, p.g, 'true_mass_kg' if family == 'varying_plant' else 'scheduled_mass_kg')
              for family, traces in datasets.items()}
    e.dump(OUT/'mass_weights.json', {k: {m: w.tolist() for m, w in v.items()} for k, v in models.items()})
    return models


def run_mass(models):
    path = trajectory('figure8', 36.)
    items = []
    for name, mass in mass_cases().items():
        job = dict(id=name, kind='tracking', duration=path['duration'], path=path,
                   mass=mass, voltage=10.4, pulses=[dict(pulses()[1], start=17.)])
        items += [(job, method, control, None, control) for method in CORE for control in ('fixed', 'schedule')]
        items.append((job, 'PI', 'rls', None, 'vertical_RLS'))
        for family, variants in models.items():
            items += [(job, 'PI', mode, weights, f'{family}_{mode}') for mode, weights in variants.items()]
    return items


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('phase', choices=['flight', 'mass'])
    parser.add_argument('--workers', type=int, default=3)
    args = parser.parse_args()
    destination = OUT/f'{args.phase}_metrics.csv'
    if destination.exists():
        raise FileExistsError(destination)
    (OUT/'traces').mkdir(parents=True, exist_ok=True)
    (OUT/'training').mkdir(exist_ok=True)
    hashes = lock('C')
    for path in [Path(__file__), *[Path(__file__).with_name(n) for n in ['benchmark.py','lqr.py','mass_loss.py']], bench.REPRESENTATION]:
        hashes[path.relative_to(e.ROOT).as_posix()] = e.sha(path)
    before = e.production_guard()
    archive_lock(f'{PHASE}/{args.phase}_sources', hashes)
    if args.phase == 'flight':
        items = [(job, method, 'fixed', None, 'flight') for job, methods in selected_jobs() for method in methods]
    else:
        items = run_mass(prepare_training())
    e.dump(OUT/f'{args.phase}_protocol.json', dict(historical_limits=bench.LIMITS,
        methods=bench.METHODS, fixed_clock_s=bench.DT,
        cases=[dict(job=job, method=method, control=control, label=label) for job, method, control, _, label in items]))
    records, events = [], []
    with ProcessPoolExecutor(max_workers=args.workers) as executor:
        for result, local in executor.map(run_trial, items):
            records.append(result)
            events.extend(local)
            print(args.phase, len(records), '/', len(items), result['trace'], result['reason'], flush=True)
    pd.DataFrame(records).to_csv(destination, index=False, lineterminator='\n')
    pd.DataFrame(events).to_csv(OUT/f'{args.phase}_events.csv', index=False, lineterminator='\n')
    check_sources(hashes)
    if e.production_guard() != before:
        raise RuntimeError('Production source changed during offline study')
    e.dump(OUT/f'{args.phase}_completed.json', dict(branches=len(records), production_files_checked=len(before), hardware_commands=False))


if __name__ == '__main__':
    main()
