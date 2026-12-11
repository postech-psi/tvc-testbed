"""Screen controller settings on common delayed-actuator disturbance cases.

The JSON plan supplies candidates and development/evaluation cases. Results go to
the named output directory. Candidate selection uses development cases only.
"""

import argparse
import copy
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import replace
from functools import partial
import hashlib
import json
import os
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'src/tvc_control'))

import numpy as np
import pandas as pd
import yaml

from tvc_control.config import load_flight, load_gains, load_vehicle_params
from studies.attitude_learning.adaptive_residual.experiment import SETTINGS, setup
from studies.attitude_learning.adaptive_residual.recovery import run_case
from studies.attitude_learning.full_state_residual.control import Augmentation
from studies.attitude_learning.full_state_residual.learning import restore
from studies.attitude_learning.full_state_residual.replay import OUT as FIT_OUTPUT


def run_trial(job):
    candidate, case, phase, options = job
    config, _, _, _ = setup()
    config['simulation'].update(options)
    config['simulation']['physics_step_s'] = options.get('physics_step_s', .002)
    gains = replace(load_gains('fast_plus'), **candidate.get('gains', {}))
    factory = None
    if candidate.get('residual') and not candidate.get('runtime_residual'):
        frozen = json.loads((FIT_OUTPUT / 'models.json').read_text(encoding='utf-8'))
        design_path = ROOT / 'studies/attitude_learning/full_state_residual/settings.yaml'
        design = yaml.safe_load(design_path.read_text(encoding='utf-8'))
        design.update(candidate.get('augmentation', {}))
        basis = candidate['residual']
        factory = partial(Augmentation, head=restore(frozen['fitted'][basis]),
                          scale=frozen['scale'], online=frozen['online'].get(basis),
                          config=design, voltage=case['voltage_v'],
                          motor_limit=config['motor_limit'], four=True, lateral=True)
    method = candidate['method']
    overrides = candidate.get('settings')
    if candidate.get('residual_control'):
        # Runtime residual budget: change the fitted model's control section only.
        residual = copy.deepcopy(load_flight(SETTINGS / 'flight.yaml')['attitude_candidates']['residual'])
        for variant in residual['control'].values():
            variant.update(candidate['residual_control'])
        overrides = dict(overrides or {}, residual=residual)
    start = time.perf_counter()
    try:
        metrics, trace = _run(case, candidate, config, method, overrides, gains, factory)
    except ValueError as error:
        # A setting the design refuses (for example an unstable LQR) is a failed candidate.
        return dict(case=case['id'], candidate=candidate['id'], phase=phase, family_name=candidate['family'],
                    completed=False, precondition=False, contained_and_recovered=False,
                    stop='design_error: %s' % error, elapsed_s=time.perf_counter() - start)
    onset = config['simulation']['onset_s']
    after = trace[trace.t_s >= onset]
    metrics.update(candidate=candidate['id'], phase=phase,
                   family_name=candidate['family'], elapsed_s=time.perf_counter() - start,
                   axial_peak_dps=float(after.axial_rate_dps.abs().max()) if len(after) else np.nan)
    return metrics


def _run(case, candidate, config, method, overrides, gains, factory):
    return run_case(
        (case, candidate['id'], config, None, None, None, SETTINGS),
        baseline_pi=method == 'pi', method_override=method,
        candidate_overrides=overrides, gains_override=gains,
        realistic_sensors=case.get('realistic_sensors', False),
        make_augmentation=factory, research_trace=True)


# Measured-resonance guard (the simulation plant lacks it). On 2026-10-06 a lateral set whose
# 12 Hz rate-to-ring response was about twice fast_plus's shook the rings at 12.7 Hz; fast_plus
# (2.25/9/5 Hz) has flown without it. The thrust-axis loop sees a 30-32 Hz frame vibration.
RING_12HZ_LIMIT = 0.05     # rad ring per rad/s body rate; fast_plus 0.043
RING_DELAY_OFFSETS_MS = range(-15, 16, 5)  # sensitivity to the November 29 delay fit
AXIAL_30HZ_FACTOR = 1.15   # times the flown roll PID's torque response at 30 Hz
# The open-loop test holds the body still, so an ESO reads the missing response as a
# disturbance and inflates the gain. The guard therefore tests the controller without its
# ESO, and angular ESO bandwidth is capped: its direct rate-to-estimate gain at f is about
# (2 pi bw)^2 / (2 pi f), 0.52 rad/s^2 per rad/s at 1 Hz and 12 Hz (6 % of kp_rate 9).
ANGULAR_ESO_MAX_HZ = 1.0


def open_loop_gain(candidate, frequency_hz, axis, *, params=None):
    """Steady command gain for the outer ring, inner ring, or thrust-axis torque."""
    import math
    from tvc_control.control.controller import TvcController
    from tvc_control.control.types import ControlMode, EstimatedState, Setpoint
    params = load_vehicle_params() if params is None else params
    gains = replace(load_gains('fast_plus'), **candidate.get('gains', {}))
    method = {'pi_eso': 'pi', 'lqr_eso': 'lqr', 'lqr_eso_fixed': 'lqr',
              'lqr_eso_adaptive': 'lqr'}.get(candidate['method'], candidate['method'])
    settings = dict(load_flight(SETTINGS / 'flight.yaml')['attitude_candidates'])
    settings.pop('method_overrides', None)
    settings.update(candidate.get('settings') or {})
    ctrl = TvcController(params, gains, ControlMode(altitude_hold=False), attitude_controller=method,
                         candidate_settings=settings, motor_limit=0.9)
    setpoint = Setpoint(thrust_n=params.m * params.g)
    amplitude, output = math.radians(2.0), []
    dt = 0.0025 if axis == 2 else 0.01
    for k in range(600):
        rate = amplitude * math.sin(2 * math.pi * frequency_hz * k * dt)
        omega = [0.0, 0.0, 0.0]
        omega[axis] = rate
        command = ctrl.update(EstimatedState(pos_i=(0, 0, 1), omega_b=tuple(omega)), setpoint, dt)
        output.append((command.gimbal_outer_rad, command.gimbal_inner_rad, command.tau_p_nm)[axis])
    tail = np.asarray(output[300:])
    return float((tail.max() - tail.min()) / 2 / amplitude)


def guard(candidate, reference=None):
    reference = reference or open_loop_gain(dict(method='pi'), 30.0, 2)
    nominal = load_vehicle_params()
    try:
        rings = {}
        for offset_ms in RING_DELAY_OFFSETS_MS:
            params = replace(nominal, gimbal_deadtime_s=nominal.gimbal_deadtime_s + offset_ms / 1000)
            rings[offset_ms] = tuple(open_loop_gain(candidate, 12.0, axis, params=params)
                                     for axis in (0, 1))
        ring, inner = rings[0]
        worst_ring = max(max(pair) for pair in rings.values())
        axial = open_loop_gain(candidate, 30.0, 2, params=nominal)
    except ValueError:
        return dict(candidate=candidate['id'], ring_12hz=np.nan, inner_ring_12hz=np.nan,
                    worst_ring_12hz=np.nan, axial_30hz=np.nan, axial_30hz_ratio=np.nan,
                    eso_ok=False, guard_ok=False)
    settings = dict(load_flight(SETTINGS / 'flight.yaml')['attitude_candidates'])
    overrides = settings.get('method_overrides') or {}
    override = candidate.get('settings') or overrides.get(candidate['method'], {})
    settings.update(override)
    eso_ok = (max(settings.get('eso_bandwidth_hz', 0.0), settings.get('eso_axial_hz', 0.0))
              <= ANGULAR_ESO_MAX_HZ or 'eso' not in candidate['method'])
    return dict(candidate=candidate['id'], ring_12hz=ring, inner_ring_12hz=inner,
                worst_ring_12hz=worst_ring, axial_30hz=axial,
                axial_30hz_ratio=axial / reference, eso_ok=bool(eso_ok),
                guard_ok=bool(worst_ring <= RING_12HZ_LIMIT
                              and axial <= AXIAL_30HZ_FACTOR * reference and eso_ok))


def guard_all(candidates, workers):
    """Resonance guard for every candidate, in parallel; one reference computation."""
    reference = open_loop_gain(dict(method='pi'), 30.0, 2)
    with ProcessPoolExecutor(max_workers=workers) as pool:
        return list(pool.map(partial(guard, reference=reference), candidates))


def rank_results(frame):
    rows = []
    for name, group in frame.groupby('candidate', sort=False):
        complete = group.completed.fillna(False).to_numpy()
        precondition = group.precondition.fillna(False).to_numpy()
        passes = group.contained_and_recovered.fillna(False).to_numpy()
        xy = group.xy_peak_m.fillna(5.).clip(upper=5.)
        height = group.height_loss_m.fillna(1.).clip(upper=1.)
        # Dominant penalties preserve failures and unsettled pre-load conditions.
        loss = (100 * (~complete).sum() + 20 * (~precondition).sum()
                + 5 * (~passes).sum() + float(xy.mean()) + .5 * float(xy.max())
                + 5 * float(height.mean()) + .003 * float(group.axial_peak_dps.fillna(500).mean()))
        rows.append(dict(candidate=name, family=group.family_name.iloc[0], loss=loss,
                         passes=int(passes.sum()), cases=len(group),
                         xy_peak_mean_m=float(xy.mean()), xy_peak_worst_m=float(xy.max()),
                         axial_peak_mean_dps=float(group.axial_peak_dps.mean()),
                         height_loss_mean_m=float(height.mean())))
    return pd.DataFrame(rows).sort_values('loss')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('plan', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--workers', type=int, default=os.cpu_count() or 2)
    parser.add_argument('--evaluate', action='store_true')
    parser.add_argument('--resume', action='store_true',
                        help='keep rows already in the output CSV and run only the missing pairs')
    args = parser.parse_args()
    plan = json.loads(args.plan.read_text(encoding='utf-8'))
    args.output.mkdir(parents=True, exist_ok=True)
    phase = 'evaluation' if args.evaluate else 'development'
    candidates = plan['candidates']
    if args.evaluate:
        selected = json.loads((args.output / 'selected.json').read_text(encoding='utf-8'))
        candidates = [item for item in candidates if item['id'] in selected.values()]
    jobs = [(candidate, case, phase, plan.get('simulation', {}))
            for candidate in candidates for case in plan[phase]]
    rows = []
    existing = args.output / (phase + '.csv')
    if args.resume and existing.exists():
        previous = pd.read_csv(existing)
        previous = previous[previous.candidate.isin([c['id'] for c in candidates])]
        rows = previous.to_dict('records')
        done = set(zip(previous.candidate, previous.case))
        jobs = [job for job in jobs if (job[0]['id'], job[1]['id']) not in done]
        print(f'resuming: {len(rows)} rows kept, {len(jobs)} to run', flush=True)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        futures = [pool.submit(run_trial, job) for job in jobs]
        for future in as_completed(futures):
            result = future.result()
            rows.append(result)
            pd.DataFrame(rows).to_csv(args.output / (phase + '.csv'), index=False)
            print(f"{len(rows)} {result['candidate']} {result['case']} "
                  f"pass={result['contained_and_recovered']} "
                  f"xy={result.get('xy_peak_m', np.nan):.3f} time={result['elapsed_s']:.1f}s", flush=True)
    rankings = rank_results(pd.DataFrame(rows))
    guards = pd.DataFrame(guard_all(candidates, args.workers))
    rankings = rankings.merge(guards, on='candidate', how='left')
    # Candidates over the resonance guard rank after every candidate inside it.
    rankings = rankings.sort_values(['guard_ok', 'loss'], ascending=[False, True])
    rankings.to_csv(args.output / (phase + '_ranking.csv'), index=False)
    if not args.evaluate:
        selected = rankings.groupby('family', sort=False).first()['candidate'].to_dict()
        (args.output / 'selected.json').write_text(json.dumps(selected, indent=2) + '\n', encoding='utf-8', newline='\n')
    receipts = {}
    flight_file = SETTINGS / 'flight.yaml'
    files = [args.plan, Path(__file__), flight_file, SETTINGS / 'gains.yaml',
             SETTINGS / 'vehicle.yaml']
    residual_file = load_flight(flight_file).get('residual_model_file')
    if residual_file:
        files.append(SETTINGS / residual_file)
    if any(c.get('residual') and not c.get('runtime_residual') for c in candidates):
        files += [FIT_OUTPUT / 'models.json', ROOT / 'studies/attitude_learning/full_state_residual/settings.yaml']
    files += list((SETTINGS.parent / 'control').glob('*.py'))
    for path in files:
        receipts[path.resolve().relative_to(ROOT).as_posix()] = hashlib.sha256(path.read_bytes()).hexdigest()
    (args.output / (phase + '_sources.json')).write_text(
        json.dumps(receipts, indent=2) + '\n', encoding='utf-8', newline='\n')
    print(rankings.to_string(index=False), flush=True)


if __name__ == '__main__':
    main()
