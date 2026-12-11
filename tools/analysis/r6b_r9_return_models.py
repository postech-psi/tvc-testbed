"""Opposite-run transfer on predefined R6b/R9 returns, strictly at the crossing.

    python tools/analysis/r6b_r9_return_models.py

The primary target is maximum opposite projected tilt over a fixed 2 s.
The first confirmed negative lobe is secondary. Future pilot commands and
measurement timestamps do not enter the predictors.
"""
import copy
import csv
import hashlib
import json
from dataclasses import dataclass

import numpy as np
from scipy.optimize import nnls

from r6b_r9_prediction import dataset, physical_interval, plant_command, prepare, projection
from r6b_r9_returns import BROAD, PRIMARY, detect_returns, load_run, opposite_lobe
from tvc_control.control.types import EstimatedState
from verify_cleanup import local

OUT = 'out/r6b_r9_all_returns_20261103'
HORIZON = 2.0
ENDPOINTS = ('window_2s', 'first_lobe')
CASES = ((5.,PRIMARY),(5.,BROAD),(3.,PRIMARY),(7.,PRIMARY))
# Positive means moving back toward/crossing upright. Every feature is known
# at crossing. All linear predictors return an excursion in degrees.
FEATURES = {
    'mean': (), 'projected_speed': ('inward_dps',), 'lateral_speed': ('cross_speed_dps',),
    'projected_speed_offset': ('unit','inward_dps'),
    'squared_speed': ('inward_squared',),
    'prior_peak': ('peak_projected_deg',), 'peak_and_speed': ('peak_projected_deg', 'inward_dps'),
}
PHYSICAL = ('nominal_loaded', 'instant_ring')
PAIRS = [('mean','projected_speed'),('prior_peak','peak_and_speed'),
         ('projected_speed','nominal_loaded'),('peak_and_speed','nominal_loaded'),
         ('instant_ring','nominal_loaded')]


def table(name, rows):
    with local(OUT+'/'+name).open('w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def observed(event, endpoint):
    if event['cross_idx'] is None:
        return None, None
    if endpoint == 'window_2s':
        return event['max_opposite_deg'], event['opposite_lower_bound_deg']
    if event['opposite_peak_idx'] is None:
        # Before confirmation we cannot use a deeper *later* lobe as a bound
        # for the earlier one. Unknown first lobes carry no numerical bound.
        return None, None
    return event['peak_projected_deg'] * event['rebound_ratio'], None


def fit(events, endpoint, keys):
    """Fit on complete labels of ONE other run only. 'unit' adds a nonnegative intercept."""
    examples = [(event, observed(event, endpoint)[0]) for event in events if event['cross_idx'] is not None]
    examples = [(event, float(y)) for event,y in examples if y is not None]
    n = len(examples)
    info = dict(training_n=n, features=list(keys), coefficients=None, domain=None, rank=None, condition=None)
    if not n:
        return info
    y = np.array([y for _,y in examples])
    if not keys:
        info['coefficients'] = [float(np.mean(y))]
        return info
    x = np.array([[event[k] for k in keys] for event,_ in examples])
    rank = int(np.linalg.matrix_rank(x))
    info.update(domain=np.column_stack((x.min(axis=0),x.max(axis=0))).tolist(), rank=rank)
    if rank == len(keys):
        info.update(coefficients=nnls(x,y)[0].tolist(), condition=float(np.linalg.cond(x)))
    return info


def scalar_predict(model, event):
    if model['coefficients'] is None:
        return None, None, None, 'insufficient_training_rank_or_labels'
    if not model['features']:
        return model['coefficients'][0], model['coefficients'][0], None, 'ok'
    x = [event[k] for k in model['features']]
    in_range = all(lo<=v<=hi for (lo,hi),v in zip(model['domain'],x))
    clipped = [min(max(v,lo),hi) for (lo,hi),v in zip(model['domain'],x)]
    return float(np.dot(x,model['coefficients'])), float(np.dot(clipped,model['coefficients'])), in_range, 'ok'


class InstantRing:
    """Static massless command-to-ring ablation; preserves physical travel limits.

    Removing moving-stack acceleration is part of this joint ablation: impulsive
    reaction to an instantaneous jump has no finite loaded-servo interpretation.
    The actuator transport queue and motor chain remain in their original states.
    """
    def __init__(self, params, previous):
        self.params = params
        self.delta = previous.delta.copy()
        self.accel = np.zeros(2)

    def update(self, requested, dt):
        self.delta = np.clip(requested,self.params.delta_min,self.params.delta_max)
        return self.delta


@dataclass
class Origin:
    """No future log or log index is available to the physical propagator."""
    t: float
    dt: float
    q: np.ndarray
    omega: np.ndarray
    pilot: object
    params: object
    controller: object
    actuators: tuple
    limit: float
    delay: float
    direction: np.ndarray


def origin(run,event):
    i = event['cross_idx']
    t = run['log']['time']
    dt = float(np.median(np.diff(t[max(0,i-100):i+1])))
    return Origin(t[i],dt,run['q'][i].copy(),run['omega'][i].copy(),copy.copy(run['pilots'][i]),
                  run['params'],run['snapshots'][i],run['actuator_snapshots'][i],run['motor_limit'],
                  run['transport_s'],np.array([event['direction_x'],event['direction_y']]))


def propagate(initial, mode):
    """Start from a single measured crossing, with its reconstructed past memory."""
    p = initial.params
    ctrl = copy.deepcopy(initial.controller)
    chain, pending = copy.deepcopy(initial.actuators)
    if mode == 'instant_ring':
        chain.gimbal = InstantRing(p,chain.gimbal)
    state = np.r_[[0.,0.,1.],np.zeros(3),initial.q,initial.omega]
    # Approximate the last second's cadence. Endpoint is exactly 2.000 s.
    grid = np.linspace(0.,HORIZON,1+round(HORIZON/initial.dt))
    dt = grid[1]
    signed = np.empty(len(grid))
    for k, t in enumerate(grid):
        signed[k] = np.degrees(projection(state[6:10])@initial.direction)
        if k == len(grid)-1:
            break
        cmd, _ = ctrl.step(EstimatedState(quat=state[6:10],omega_b=state[10:]),dt,True,initial.pilot)
        command = plant_command(p,initial.limit,(cmd.motor_a,cmd.motor_b),
                                (cmd.gimbal_inner_rad,cmd.gimbal_outer_rad))
        state = physical_interval(state,chain,pending,initial.t+t,dt,command,initial.delay,p)
    if not np.all(np.isfinite(signed)):
        raise ValueError('Nonfinite physical forecast')
    lobe = opposite_lobe(grid,signed)
    return {'window_2s': max(0.,-float(min(signed))), 'first_lobe': lobe['peak_deg']}, grid, signed


def score(rows):
    complete = [r for r in rows if r['signed_error_deg'] is not None]
    errors = np.array([r['signed_error_deg'] for r in complete])
    shortfalls = [r['lower_bound_shortfall_deg'] for r in rows if r['lower_bound_shortfall_deg'] is not None]
    return dict(triggered=len(rows), noncrossing=sum(r['cross_idx'] is None for r in rows),
                complete_observed=sum(r['observation_complete'] for r in rows),
                incomplete_crossings=sum(r['cross_idx'] is not None and not r['observation_complete'] for r in rows),
                unconfirmed_first_lobe_positive_recross=sum(r['observed_status']=='positive_recross_before_first_trough_confirmation' for r in rows),
                forecast_unavailable=sum(r['cross_idx'] is not None and r['prediction_deg'] is None for r in rows),
                scored_n=len(complete), mae_deg=float(np.mean(abs(errors))) if len(errors) else None,
                median_abs_error_deg=float(np.median(abs(errors))) if len(errors) else None,
                bias_deg=float(np.mean(errors)) if len(errors) else None,
                censored_with_bound_and_prediction=len(shortfalls),
                below_censored_bound_n=sum(x>1e-9 for x in shortfalls),
                max_shortfall_deg=max(shortfalls) if shortfalls else None)


def paired_scores(rows):
    """Pair errors on identical outcome events; positive change favors model B."""
    pairs = []
    strata = sorted({(r['cohort'],r['run'],r['endpoint']) for r in rows})
    for cohort,run,endpoint in strata:
        group = [r for r in rows if (r['cohort'],r['run'],r['endpoint'])==(cohort,run,endpoint)]
        for a,b in PAIRS:
            by_model = {m: {r['trigger_idx']: r for r in group if r['model']==m} for m in (a,b)}
            for i,ra in by_model[a].items():
                rb = by_model[b][i]
                ea,eb = ra['signed_error_deg'],rb['signed_error_deg']
                pairs.append(dict(cohort=cohort,run=run,endpoint=endpoint,trigger_idx=i,
                                  cross_idx=ra['cross_idx'],model_a=a,model_b=b,near_vertical=ra['near_vertical'],
                                  complete_observed=ra['observation_complete'],
                                  available_both=ea is not None and eb is not None,
                                  abs_error_a_minus_b_deg=None if ea is None or eb is None else abs(ea)-abs(eb)))
    summaries = []
    for cohort,run,endpoint,a,b in sorted({(p['cohort'],p['run'],p['endpoint'],p['model_a'],p['model_b']) for p in pairs}):
        group = [r for r in pairs if (r['cohort'],r['run'],r['endpoint'],r['model_a'],r['model_b'])==(cohort,run,endpoint,a,b)]
        vals = [r['abs_error_a_minus_b_deg'] for r in group if r['available_both']]
        summaries.append(dict(cohort=cohort,run=run,endpoint=endpoint,model_a=a,model_b=b,
                              complete_observations=sum(r['complete_observed'] for r in group),
                              paired_n=len(vals),mean_abs_error_reduction_deg=float(np.mean(vals)) if vals else None,
                              median_abs_error_reduction_deg=float(np.median(vals)) if vals else None,
                              b_better=sum(v>1e-9 for v in vals),b_worse=sum(v< -1e-9 for v in vals)))
    table('model_paired_events.csv',pairs)
    table('model_paired_scores.csv',summaries)


def main():
    local(OUT).mkdir(parents=True,exist_ok=True)
    scripts = ('r6b_r9_return_models.py','r6b_r9_prediction.py','r6b_r9_returns.py')
    source_hashes = {f:hashlib.sha256(local('tools/analysis/'+f).read_bytes()).hexdigest() for f in scripts}
    events, data = {}, {}
    meta = dict(folds={},prefix_replay={},sources={},checks={},controller_settings={})
    for name in ('R6b','R9'):
        log = load_run(name)
        origins = set()
        for threshold,cohort in CASES:
            events[threshold,cohort,name] = detect_returns(log, threshold=threshold,cohort=cohort)
            for ev in events[threshold,cohort,name]:
                ev['unit'] = 1.
                ev['inward_dps'] = None if ev['cross_idx'] is None else -float(ev['cross_projected_rate_dps'])
                ev['inward_squared'] = max(0.,ev['inward_dps'])**2 if ev['inward_dps'] is not None else None
                if ev['cross_idx'] is not None:
                    origins.add(ev['cross_idx'])
        data[name] = dataset(name)
        # Arrays are aligned by raw row index (relative time fields may differ by CSV rounding).
        if not np.allclose(data[name]['log']['time'],log['time'],rtol=0,atol=.0003):
            raise ValueError(f'{name}: detector and model clocks do not align')
        meta['sources'][name] = data[name]['hashes']
        meta['prefix_replay'][name] = prepare(data[name], origins)
        meta['controller_settings'][name] = {'motor_limit':data[name]['motor_limit'],'transport_s':data[name]['transport_s']}
    rows, traces, cache = [], [], {}
    for threshold,cohort,target,train in [(h,c,a,b) for h,c in CASES for a,b in [('R6b','R9'),('R9','R6b')]]:
        fits = {endpoint:{m:fit(events[threshold,cohort,train],endpoint,keys) for m,keys in FEATURES.items()} for endpoint in ENDPOINTS}
        meta['folds'][f'{threshold:g}/{cohort}/{target}'] = dict(train=train, fits=fits)
        for ev in events[threshold,cohort,target]:
            cross = ev['cross_idx']
            physical = {}
            if cross is not None:
                state = origin(data[target],ev)
                for m in PHYSICAL:
                    key = (target,cross,ev['direction_x'],ev['direction_y'],m)
                    if key not in cache:
                        cache[key] = propagate(state,m)
                    values, times, signed = cache[key]
                    physical[m] = values
                    if threshold==5.:
                        traces.extend(dict(cohort=cohort,run=target,trigger_idx=ev['trigger_idx'],cross_idx=cross,model=m,
                                           seconds_after_crossing=t,projected_tilt_deg=y) for t,y in zip(times,signed))
                    qval = float(np.degrees(projection(state.q)@state.direction))
                    if abs(signed[0]-qval)>1e-9 or qval>1e-5 or not np.isclose(times[-1],HORIZON):
                        raise ValueError('Crossing origin or horizon mismatch')
            for endpoint in ENDPOINTS:
                actual, bound = observed(ev,endpoint)
                for model in (*FEATURES,*PHYSICAL):
                    in_range = None
                    capped = None
                    if cross is None:
                        pred, status = None, 'no_crossing'
                    elif model in FEATURES:
                        pred,capped,in_range,status = scalar_predict(fits[endpoint][model],ev)
                    else:
                        pred = physical[model][endpoint]
                        status = 'ok' if pred is not None else 'no_confirmed_opposite_lobe'
                    peak = ev.get('peak_projected_deg')
                    rows.append(dict(threshold_deg=threshold,cohort=cohort,run=target,train_run=train if model in FEATURES else '',
                        trigger_idx=ev['trigger_idx'],cross_idx=cross, cross_after_arm_s=None if cross is None else state.t,
                        endpoint=endpoint,model=model,near_vertical=ev.get('near_vertical'),peak_projected_deg=peak,
                        observed_status=ev['status'] if endpoint=='window_2s' else ev['opposite_status'],
                        censor_reason=ev['censor_reason'], left_censored_trigger=ev['left_censored_trigger'],
                        cross_projected_rate_dps=ev.get('cross_projected_rate_dps'),cross_speed_dps=ev.get('cross_speed_dps'),
                        observed_deg=actual,observed_lower_bound_deg=bound if actual is None else None,
                        observation_complete=actual is not None, prediction_deg=pred, predict_capped_domain_deg=capped,
                        predicted_ratio=pred/peak if pred is not None and peak else None,
                        observed_ratio=actual/peak if actual is not None and peak else None,
                        signed_error_deg=pred-actual if pred is not None and actual is not None else None,
                        lower_bound_shortfall_deg=max(0.,bound-pred) if pred is not None and actual is None and bound is not None else None,
                        fit_in_range=in_range,prediction_status=status))
    scores = []
    for threshold,cohort,run_name in [(h,c,r) for h,c in CASES for r in ('R6b','R9','pooled_descriptive')]:
        for endpoint in ENDPOINTS:
            for method in (*FEATURES,*PHYSICAL):
                selected = [r for r in rows if r['threshold_deg']==threshold and r['cohort']==cohort and (run_name=='pooled_descriptive' or r['run']==run_name)
                            and r['endpoint']==endpoint and r['model']==method]
                for scope, subset in [('all',selected),('near_vertical',[r for r in selected if r['near_vertical']]),
                                      ('in_domain',[r for r in selected if r['fit_in_range'] is True])]:
                    scores.append(dict(threshold_deg=threshold,cohort=cohort,run=run_name,endpoint=endpoint,model=method,scope=scope,**score(subset)))
    primary = [r for r in rows if r['threshold_deg']==5.]
    table('model_events.csv',primary)
    table('model_scores.csv',[r for r in scores if r['threshold_deg']==5.])
    table('model_sensitivity_events.csv',[r for r in rows if r['threshold_deg']!=5. and r['endpoint']=='window_2s'])
    table('model_sensitivity_scores.csv',[r for r in scores if r['threshold_deg']!=5. and r['endpoint']=='window_2s'])
    table('model_traces.csv',traces)
    paired_scores(primary)
    # Independent causality test. Rebuild the origin after discarding every
    # later CSV row. Neither the prefix memory nor either resulting curve can
    # depend on that removed suffix. Repeat in each target run.
    for name in ('R6b','R9'):
        eligible = [e for e in events[5.,PRIMARY,name] if e['cross_idx'] is not None]
        e = eligible[len(eligible)//2]
        i = e['cross_idx']
        short = dataset(name)
        short['log'] = {key:v[:i+1].copy() for key,v in short['log'].items()}
        prepare(short,{i})
        prefix = origin(short,e)
        for mode in PHYSICAL:
            _,grid,curve = propagate(prefix,mode)
            key = (name,i,e['direction_x'],e['direction_y'],mode)
            _,base_grid,base_curve = cache[key]
            if not (np.array_equal(grid,base_grid) and np.array_equal(curve,base_curve)):
                raise ValueError('Prefix-only physical forecast changed')
        meta['checks'][name] = dict(prefix_only_cross_idx=int(i),removed_all_future_rows=True,
                                    numerical_result='exact equality of both 2 s trajectories')
    for f,expected in source_hashes.items():
        if hashlib.sha256(local('tools/analysis/'+f).read_bytes()).hexdigest()!=expected:
            raise RuntimeError(f'Analysis source changed during execution: {f}')
    meta.update(horizon_s=HORIZON,conditions='Forecast snapshots include only origin quaternion/rates, unchanged pilot inputs, reconstructed controller and actuator memory, and past timing. Nominal ring vs instant massless ring changes the whole ring dynamic path including stack reaction; same delay, motor, force map, transient state of the body and closed controller. No force/angle measurements supplied. Positive scalar targets are magnitudes in degrees, divided by known previous lobe magnitude for ratio. Complete opposite-run labels only. Feature range is marginal support, not a claim about joint support. No individual events treated as independent flights.',
                sources_code=source_hashes)
    local(OUT+'/model_summary.json').write_text(json.dumps(meta,indent=2,allow_nan=False)+'\n',encoding='utf-8',newline='\n')
    print(local(OUT+'/model_summary.json'))


if __name__ == '__main__':
    main()

