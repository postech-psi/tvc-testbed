"""Transfer of frozen lateral plants to flights with recorded fast/retuned gains.

    python tools/analysis/r6b_r9_flown_forecast.py

Short conditional predictions, not a gain-effect comparison. The same eligible
origin supplies both horizons and every method. R10 is low-thrust context only.
"""
import csv
import hashlib
import json
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from r6b_r9_prediction import TRAIN, dataset, fit_model, forecast, prepare, training_part
from tvc_control.config import load_gains
from tvc_control.control.mathx import attitude_error
from verify_cleanup import local

OUT = 'out/r6b_r9_braking_20261103/flown'
TARGETS = ('R7','R8b','R10b','R10')
HORIZONS = (.25,1.)
MODES = ('persistence','constant_rate','closed_loop','physical_closed')


def sources():
    return {n:hashlib.sha256(local('tools/analysis/'+n).read_bytes()).hexdigest() for n in (
        'r6b_r9_flown_forecast.py','r6b_r9_prediction.py','lean_response.py','r6b_r9_review.py')}


def origins(run):
    d = run['log']
    t = d['time']
    mask = (d['armed']==1) & (d['offboard']==1) & (d['phase']==3) & (d['thrust_N']>0)
    weight = run['params'].m * run['params'].g
    near = ((d['thrust_N']>=.9*weight) & (d['thrust_N']<=1.15*weight) &
            (np.abs(d['stick_right'])<=.1) & (np.abs(d['stick_forward'])<=.1))
    out=[]
    if not np.any(mask):
        return out
    for sec in range(1,int(t[mask][-1])):
        a = int(np.searchsorted(t,sec))
        b = int(np.searchsorted(t,t[a]+max(HORIZONS)))
        if b<len(t) and np.all(mask[a:b+1]) and np.max(np.diff(t[a:b+1]))<.05:
            out.append((a,b,bool(near[a:b+1].all())))
    return out


def at_time(t,q,w,query):
    """Short-arc unit quaternion interpolation between logged samples (max gap <50 ms)."""
    hi = min(len(t)-1,int(np.searchsorted(t,query)))
    lo = max(0,hi-1)
    u = min(1.,max(0.,(query-t[lo])/(t[hi]-t[lo]))) if hi>lo else 0.
    qlo,qhi = q[lo],q[hi]
    if np.dot(qlo,qhi)<0:
        qhi = -qhi
    attitude = (1-u)*qlo + u*qhi
    return attitude/np.linalg.norm(attitude),(1-u)*w[lo]+u*w[hi]


def forecast_view(run,a,b,condition):
    """Keep only pre-origin states/commands. The two conditions differ in pilot and clock."""
    d = run['log']
    if condition=='known_pilot':
        t = d['time'][:b+1]
        dt = d['dt_s'][:b+1]
        pilots = run['pilots'][:b+1]
    else:
        recent = float(np.median(np.diff(d['time'][max(0,a-100):a+1])))
        steps = max(4,4*round(1/(4*recent)))
        t = np.r_[d['time'][:a+1], d['time'][a]+np.arange(1,steps+1)/steps]
        dt = np.r_[d['dt_s'][:a+1],np.full(steps,1/steps)]
        pilots = run['pilots'][:a+1]+[run['pilots'][a]]*steps
    view = {k:run[k] for k in ('params','snapshots','actuator_snapshots','motor_limit','transport_s')}
    view.update(log=dict(time=t,dt_s=dt),pilots=pilots,q=run['q'][:a+1],omega=run['omega'][:a+1],
                nominal=run['nominal'][:a])
    return view


def run_forecasts(task):
    name,model = task
    run = dataset(name)
    schedule = origins(run)
    replay = prepare(run,{a for a,_,_ in schedule})
    gains = load_gains(run['gains'],path=run['settings']/'gains.yaml')
    info = dict(profile=run['gains'],source=run['name'],source_sha256=run['hashes'],
                gains=dict(angle_P=gains.kp_angle,rate_P=gains.kp_rate,rate_I=gains.ki_rate,
                           rate_D=gains.kd_rate,command_LPF_Hz=gains.command_lowpass_hz),
                replay=replay,origins=len(schedule),near_weight_neutral_origins=sum(n for _,_,n in schedule))
    d = run['log']
    rows = []
    for a,b,near in schedule:
        start = d['time'][a]
        for condition in ('held_pilot','known_pilot'):
            view = forecast_view(run,a,b,condition)
            end = len(view['log']['time'])-1
            for mode in MODES:
                q,w = forecast(view,a,end,model,mode)
                for h in HORIZONS:
                    actual,omega = at_time(d['time'][a:b+1],run['q'][a:b+1],run['omega'][a:b+1],start+h)
                    pred,rate = at_time(view['log']['time'][a:end+1],q,w,start+h)
                    rows.append(dict(run=name,profile=run['gains'],origin_idx=a,after_arm_s=float(start),
                                     near_weight_neutral_1s=near,horizon_s=h,condition=condition,method=mode,
                                     tilt_error_deg=float(np.degrees(np.linalg.norm(attitude_error(pred,actual)[:2]))),
                                     rate_error_dps=float(np.degrees(np.linalg.norm(rate[:2]-omega[:2])))))
    return name,info,rows


def score(rows,scope):
    groups = sorted({(r['run'],r['condition'],r['method'],r['horizon_s']) for r in rows})
    results = []
    for name,condition,mode,horizon in groups:
        cases = [r for r in rows if (r['run'],r['condition'],r['method'],r['horizon_s'])==(name,condition,mode,horizon)
                 and (scope=='all_active' or r['near_weight_neutral_1s'])]
        err = np.array([[r['tilt_error_deg'],r['rate_error_dps']] for r in cases])
        rmse = np.sqrt(np.mean(err**2,axis=0)) if cases else (None,None)
        results.append(dict(run=name,scope=scope,condition=condition,method=mode,horizon_s=horizon,n=len(cases),
                            tilt_rmse_deg=rmse[0],lateral_rate_rmse_dps=rmse[1]))
    return results


def write(name,rows):
    with local(OUT+'/'+name).open('w',newline='',encoding='utf-8') as f:
        writer = csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def main():
    local(OUT).mkdir(parents=True,exist_ok=True)
    training = {label:dataset(label) for label in TRAIN}
    model = fit_model([training_part(run,TRAIN[label]) for label,run in training.items()])
    meta = dict(sources_sha256=sources(),train_windows=TRAIN,train_hashes={k:v['hashes'] for k,v in training.items()},
                empirical_model=model,runs={},
                method='Actual flown profiles from run.txt and archived YAML. Integer-second starts in powered, armed Offboard fly phase and continuous data through 1 s, both horizons identical origins. Near-weight neutral subset requires 0.90–1.15 requested weight and both sticks within 0.1 throughout that second. The held-pilot case knows only the current controls and past cadence; known-pilot case conditions on the recorded future controls and cadence. Both receive only initial orientation/rate and pre-origin controller/actuator history. Reference is estimated body thrust axis and lateral body rates, not physical ground truth. R10 low-thrust supplementary, R8b archived estimator offset.')
    rows=[]
    with ProcessPoolExecutor(max_workers=4) as pool:
        for name,info,run_rows in pool.map(run_forecasts,[(name,model) for name in TARGETS]):
            meta['runs'][name] = info
            rows.extend(run_rows)
    write('forecast_errors.csv',rows)
    write('scores.csv',score(rows,'all_active')+score(rows,'near_weight_neutral'))
    local(OUT+'/summary.json').write_text(json.dumps(meta,indent=2,allow_nan=False)+'\n',encoding='utf-8',newline='\n')
    print(local(OUT+'/scores.csv'))


if __name__=='__main__':
    main()

