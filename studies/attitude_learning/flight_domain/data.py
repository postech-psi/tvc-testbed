"""Explicit real-flight training windows; no heldout state enters domain fitting.

All runs have been inspected in earlier work. These partitions prevent new
fitting leakage but do not turn retrospective data into a blind flight trial.
"""
from __future__ import annotations

import hashlib
import numpy as np
from studies.attitude_learning.benchmark import model_api,sha
from studies.attitude_learning.measured import observed_allocation


TRAINING_WINDOWS=(
    dict(run='U135',prefix_start=58.3508,push_start=61.3508,end=65.19),
    dict(run='U139',prefix_start=78.2501,push_start=81.2501,end=83.25),
)
HELDOUT_PREFIX_START={'U135':79.8789,'U139':83.5097}


def _contexts(contexts):
    return contexts if contexts is not None else {r:model_api.load_run(r) for r in ('U135','U139')}


def training_segments():
    """Three chronological pre-push chunks + first-push chunk per run."""
    result=[]
    for window in TRAINING_WINDOWS:
        for i in range(3):
            result.append(dict(id=f"real_{window['run']}_prefix_{i}",run=window['run'],
                start=window['prefix_start']+i,end=window['prefix_start']+i+1,
                role='pre-first-push prefix; absence of hand contact not independently established'))
        result.append(dict(id=f"real_{window['run']}_push_1",run=window['run'],
            start=window['push_start'],end=window['end'],role='first-push training response; hand torque unknown'))
    return result


def build_domain_record(contexts=None):
    """Derive a declared command/state envelope from training windows only."""
    contexts=_contexts(contexts);observed={};arrays={key:[] for key in ('thrust_N','thrust_over_weight','battery_V',
        'inner_command_deg','outer_command_deg','lateral_rate_dps','tilt_deg')};sources={}
    for window in TRAINING_WINDOWS:
        c=contexts[window['run']];d=c['d']
        if window['end']>=HELDOUT_PREFIX_START[window['run']]:raise AssertionError('Training overlaps heldout warmup')
        mask=(d.arm_s>=window['prefix_start'])&(d.arm_s<=window['end'])
        rows=d.loc[mask];state=c['x'][mask.to_numpy()]
        if len(rows)<30:raise ValueError('Too few samples in declared training window')
        vals=dict(thrust_N=rows.thrust_N.to_numpy(),thrust_over_weight=rows.thrust_N.to_numpy()/(c['p'].m*c['p'].g),
            battery_V=rows.battery_V.to_numpy(),inner_command_deg=rows.gimbal_inner_deg.to_numpy(),
            outer_command_deg=rows.gimbal_outer_deg.to_numpy(),lateral_rate_dps=np.degrees(np.linalg.norm(state[:,10:12],axis=1)),
            tilt_deg=np.degrees(np.arccos(np.clip(1-2*(state[:,7]**2+state[:,8]**2),-1,1))))
        observed[window['run']]={}
        for key,value in vals.items():
            value=np.asarray(value,dtype=float);value=value[np.isfinite(value)]
            if len(value)==0:raise ValueError('Nonfinite training operating data')
            arrays[key].append(value)
            observed[window['run']][key]=dict(min=float(value.min()),median=float(np.median(value)),max=float(value.max()),samples=len(value))
        path=c['source'];path=path/'controller.csv' if path.is_dir() else path
        sources[str(path)]=sha(path)
    combined={key:np.concatenate(value) for key,value in arrays.items()}
    ranges={key:[float(value.min()),float(value.max())] for key,value in combined.items()}
    # Padding is a declared synthetic assumption, not an empirical confidence interval.
    envelope=dict(thrust_N=[max(0.,ranges['thrust_N'][0]-.5),ranges['thrust_N'][1]+.5],
        thrust_over_weight=[max(0.,ranges['thrust_over_weight'][0]-.05),ranges['thrust_over_weight'][1]+.05],
        battery_V=[ranges['battery_V'][0]-.2,ranges['battery_V'][1]+.2])
    return dict(status='Retrospective training-only operating domain; no heldout rows used.',
        training_windows=[dict(w) for w in TRAINING_WINDOWS],training_segments=training_segments(),
        heldout_prefix_start=HELDOUT_PREFIX_START,observed_by_run=observed,observed_ranges=ranges,
        envelope=envelope,thrust_over_weight_range=envelope['thrust_over_weight'],voltage_range=envelope['battery_V'],
        padding={'thrust_N':.5,'thrust_over_weight':.05,'battery_V':.2},
        measurement='Thrust and ring values are commands/model mapping, not actuator-state measurements.',source_sha256=sources)


def collect_real_training_tasks(observer_factory,contexts=None,cutoff_hz=5.):
    """Causal observer labels on fixed real training chunks, freshly filtered.

    Earlier3s only warms the nominal command/gyro observer. It is excluded from
    encoder fitting and domain statistics. Raw residual proxy is re-filtered
    from zero inside each task so H(phi) and H(residual) share initialization.
    No physical torque label, future state or heldout prefix is read for fitting.
    """
    from .learning import filter_series
    contexts=_contexts(contexts);by_run={};tasks=[]
    for window in TRAINING_WINDOWS:
        c=contexts[window['run']];d=c['d'];observer=observer_factory(c['p'])
        start=int(np.searchsorted(d.arm_s,window['prefix_start']-3.))
        end=int(np.searchsorted(d.arm_s,window['end'],side='right'))
        previous=observed_allocation(c,d.iloc[max(0,start-1)])
        samples=[]
        for index in range(start,end):
            row=d.iloc[index];state=c['x'][index]
            diag=observer.observe(tuple(state[6:10]),tuple(state[10:13]),float(row.dt_s),previous,
                thrust=float(row.thrust_N),voltage=float(row.battery_V))
            if diag['label_valid'] and float(row.arm_s)>=window['prefix_start']:
                raw=diag.get('raw_residual_label')
                if raw is None:raise ValueError('Observer must expose unfiltered residual proxy for matched task initialization')
                samples.append(dict(t=float(row.arm_s),dt=float(row.dt_s),X=np.asarray(diag['feature_vector']),
                    Yraw=np.asarray(raw)[:2]))
            previous=observed_allocation(c,row)
        by_run[window['run']]=samples
    for segment in training_segments():
        # Half-open prefix chunks avoid duplicated boundary samples. Final push includes its endpoint.
        include_end=segment['id'].endswith('push_1')
        rows=[r for r in by_run[segment['run']] if r['t']>=segment['start'] and
              (r['t']<=segment['end'] if include_end else r['t']<segment['end'])]
        if len(rows)<10:raise ValueError('Insufficient real training segment')
        x=np.array([r['X'] for r in rows]);raw=np.array([r['Yraw'] for r in rows]);dt=np.array([r['dt'] for r in rows])
        y=filter_series(raw,dt,cutoff_hz=cutoff_hz)
        tasks.append(dict(id=segment['id'],split='training',X=x.tolist(),Y=y.tolist(),dt=dt.tolist(),
            source='real_training_flight',metadata=dict(**segment,rows=len(rows),
                label='H(gyro derivative minus nominal command-model acceleration); not measured external torque',
                label_filter='production2nd-orderButterworth zero initialized per task',cutoff_hz=float(cutoff_hz),
                features='Raw causal previous-interval vector; fit uses H(phi(X))',
                first_sample_arm_s=rows[0]['t'],last_sample_arm_s=rows[-1]['t'],
                raw_proxy_sha256=hashlib.sha256(raw.astype('<f8').tobytes()).hexdigest())))
    return tasks
