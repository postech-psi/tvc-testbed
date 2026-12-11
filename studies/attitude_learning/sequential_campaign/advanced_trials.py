"""Paired TVC controller trials, source locks, and scenario-level metrics."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import pandas as pd

from . import benchmark as bench, engine as e
from .advanced_models import GaussianResidual, GPMPC, L1TVC
from .advanced_policies import NonlinearPolicy, RapidPolicy, train_policy
from .continuous_campaign import OUT, PHASE, pulses, recovery_metrics, trace_metrics, trajectory
from .orchestrate import archive_lock, lock
from .outer_nmpc import OuterNMPC
from .stages import check_sources
from .stress_sequence import severe_jobs


STAGE = 'advanced_tvc'
DEST = OUT/STAGE
METHODS = ('PI','PI+ESO','LQR+ESO','MPC+ESO','INDI','L1 TVC','GP-MPC',
           'Fixed NMPC','Adaptive NMPC','Frozen learned policy','Rapid policy adaptation',
           'Fixed outer NMPC','Adaptive outer NMPC')
TRAINING = [e.ROOT/f'out/attitude_learning/flight_domain/training/train_{i:02d}.csv' for i in range(18)]


def scenarios():
    ramp = pulses()
    yield dict(id='pulses_nominal', kind='hover', duration=29., pulses=ramp[:4]+[dict(ramp[-1],start=25.)])
    reordered = pulses([2,4,0,5,1,7,3,6])
    yield dict(id='pulses_delay', kind='hover', duration=29., pulses=reordered[:4]+[dict(reordered[-1],start=25.)],
               extra_delay=.020, lever_scale=.82, model=2, voltage=10.35)
    path = trajectory('helix', 26.)
    yield dict(id='helix', kind='tracking', duration=path['duration'], path=path)
    path = trajectory('figure8', 24.)
    yield dict(id='figure8_push', kind='tracking', duration=path['duration'], path=path,
               pulses=[dict(ramp[2],start=8.),dict(ramp[4],start=17.)],extra_delay=.02,
               lever_scale=.82, model=2, voltage=10.3)
    yield dict(id='chirp',kind='hover',duration=26.,chirp=[3.,19.,.15,3.,.48], voltage=10.5)
    yield dict(id='chirp_delay',kind='hover',duration=26.,chirp=[3.,19.,.15,3.,.48], voltage=10.35,
               extra_delay=.02, lever_scale=.82, model=2)
    path = trajectory('multisine', 26.)
    for voltage, scale in [(10.65,1.), (10.65,.94)]:
        yield dict(id='wet' if scale==1. else 'wet_thrust_mismatch',kind='tracking',duration=path['duration'],
                   path=path,mass=dict(extra_kg=.12,physical=True,location=[.018,-.023,.20],drain=[6.,24.]),
                   pulses=[dict(ramp[1],start=14.)], voltage=voltage, plant_thrust_scale=scale)
    severe = next(severe_jobs())
    yield dict(severe, id='severe', duration=38.)


_GP = None


def run_case(item):
    global _GP
    job, method, weights = item
    base = method if method in bench.METHODS else 'PI'
    aug = None
    policy = None
    if method=='L1 TVC':
        policy=L1TVC
    elif method=='GP-MPC':
        if _GP is None:_GP=GaussianResidual.train(TRAINING[:14])
        aug=lambda inner:GPMPC(inner,_GP)
    elif method in ('Fixed NMPC','Adaptive NMPC'):
        policy=lambda case,state:NonlinearPolicy(case,state,method=='Adaptive NMPC')
    elif method in ('Fixed outer NMPC','Adaptive outer NMPC'):
        policy=lambda case,state:OuterNMPC(case,state,method=='Adaptive outer NMPC')
    elif method in ('Frozen learned policy','Rapid policy adaptation'):
        policy=lambda case,state:RapidPolicy(case,state,weights,method=='Rapid policy adaptation')
    trace, reason = bench.run(job, base, augmentation=aug, policy_factory=policy)
    name = f'{job["id"]}__{method}'
    trace.to_csv(DEST/'traces'/f'{name}.csv',index=False,lineterminator='\n')
    metrics = trace_metrics(trace, job['duration'], reason)
    breach = trace[trace.xy_error_m > 2.]
    attempted = trace.solver_attempts.diff().fillna(trace.solver_attempts).gt(0)
    budget = 100. if 'outer NMPC' in method else 40. if 'NMPC' in method else 20.
    # Score a fixed 2 m containment benchmark and hold failures as separate
    # outcomes. Raw RMS uses observed simulated time and is censored on exits.
    time = trace.t_s.to_numpy()
    metrics.update(job=job['id'],method=method,trace=name,
        first_breach_s=float(breach.t_s.iloc[0]) if len(breach) else None,
        contained=metrics['completed'] and not len(breach),
        update_p99_ms=float(trace.update_ms.quantile(.99)),
        solver_updates=int(attempted.sum()),
        solver_deadline_misses=int((attempted & trace.update_ms.gt(budget)).sum()),
        ordinary_deadline_misses=int((~attempted & trace.update_ms.gt(10.)).sum()),
        adaptive_updates=int(trace.adaptive_updates.max()))
    if job.get('mass'):
        interval = trace[trace.t_s.between(*job['mass']['drain'])].dropna(subset=['estimated_mass_kg'])
        metrics['mass_rmse_kg'] = np.sqrt(np.mean((interval.estimated_mass_kg-interval.true_mass_kg)**2))
    if len(time)>1:
        metrics['common_5s_xy_rms_m'] = np.sqrt(np.mean(trace.loc[trace.t_s<=5.,'xy_error_m']**2))
    events = [dict(event,job=job['id'],method=method) for event in recovery_metrics(trace,job,reason)]
    return metrics,events


def verify_gp():
    gp=GaussianResidual.train(TRAINING[:14])
    data=pd.concat([pd.read_csv(path).iloc[8::22] for path in TRAINING[14:]],ignore_index=True)
    from .advanced_models import FEATURES
    x=data[[f'diag_feature_vector_{i}' for i in FEATURES]].to_numpy()
    y=data[[f'diag_raw_residual_label_{i}' for i in range(2)]].to_numpy()
    mean=np.array([gp.predict(row)[0] for row in x])
    return dict(train_tasks=14, heldout_tasks=4, support_points=len(gp.x),
        heldout_rmse=float(np.sqrt(np.mean((mean-y)**2))), zero_rmse=float(np.sqrt(np.mean(y*y))))


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--workers',type=int,default=4)
    args=parser.parse_args()
    if (DEST/'metrics.csv').exists():raise FileExistsError(DEST)
    (DEST/'traces').mkdir(parents=True,exist_ok=True)
    hashes=lock('C')
    names=['advanced_models.py','advanced_policies.py','advanced_trials.py','benchmark.py','mass_loss.py','outer_nmpc.py',
           'continuous_campaign.py','stress_sequence.py','lqr.py']
    for path in [*[Path(__file__).with_name(name) for name in names],*TRAINING]:
        hashes[path.relative_to(e.ROOT).as_posix()]=e.sha(path)
    archive_lock(f'{PHASE}/{STAGE}/locked_sources',hashes)
    before=e.production_guard()
    weights, training=train_policy()
    e.dump(DEST/'training.json',dict(rapid_policy=training,weights=weights.tolist(),gp=verify_gp()))
    jobs=list(scenarios())
    e.dump(DEST/'protocol.json',dict(limits=bench.LIMITS,control_sample_s=bench.DT,methods=METHODS,
        scenarios=jobs, latency_s={'linear_and_gp':.01,'nonlinear':.06,'outer_nonlinear':.02},
        containment_m=2., scope='Fixed retrospective cases with ideal state feedback.'))
    work=[(job,method,weights) for job in jobs for method in METHODS]
    rows,events=[],[]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        for row, local in pool.map(run_case,work):
            rows.append(row);events.extend(local)
            print(len(rows),'/',len(work),row['trace'],row['reason'],flush=True)
    pd.DataFrame(rows).to_csv(DEST/'metrics.csv',index=False,lineterminator='\n')
    pd.DataFrame(events).to_csv(DEST/'pulse_events.csv',index=False,lineterminator='\n')
    check_sources(hashes)
    if before!=e.production_guard():raise RuntimeError('Production file hashes changed during the experiment')
    e.dump(DEST/'complete.json',dict(cases=len(rows),production_files_checked=len(before),hardware_commands=False))


if __name__=='__main__':
    main()
