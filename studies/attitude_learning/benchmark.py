"""Causal controller benchmark using the repository's 13-state TVC plant.

All parameter perturbations are declared hypotheses, not newly identified
hardware. Controller inputs contain attitude/rate, commanded thrust and voltage;
no true actuator angle, RPM, external moment or future state crosses that boundary.
"""
from __future__ import annotations

import argparse
import copy
from collections import deque
from dataclasses import replace
import hashlib
import json
import math
from pathlib import Path
import sys
import time

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'tools/analysis'))
sys.path.insert(0, str(ROOT/'src/tvc_control'))
sys.path.insert(0, str(ROOT))
import disturbance_attitude_model as model_api
from tvc_control.control.mathx import euler_to_quat
from studies.attitude_learning.controllers import make_controller

OUT = ROOT/'out/attitude_learning'
METHODS = ('baseline','adaptive_tracking','adaptive_physical','adaptive_linear','sensorless_indi','learned_residual','learned_indi')
DT = .01


def checked(path):
    path = Path(path)
    if not path.resolve().is_relative_to(ROOT):
        raise ValueError(path)
    for item in (path,*path.parents):
        if item == ROOT: break
        if item.is_symlink() or (hasattr(item,'is_junction') and item.is_junction()):
            raise ValueError(item)
    return path


def dump(path,value):
    path = checked(path)
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf-8',newline='\n')


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def tasks():
    """Fixed task-level split; no random row split or heldout tuning."""
    train=[]
    for i in range(18):
        train.append(dict(id=f'train_{i:02d}',split='training',group='train_domains',seed=100+i,
            voltage=[10.5,11.,11.5][i%3],lever_scale=[.85,1.,1.1][(i//3)%3],
            servo_delay_s=[.025,.035][i%2],extra_delay_s=.013,
            bias_xy_Nm=[.018*math.cos(i*2.4),.018*math.sin(i*2.4)],
            bias_step_Nm=[.008*math.cos(i),.008*math.sin(i)],
            noise_dps=.5,ring_ripple_dps=.5,push_Nm=.10+.02*(i%3),duration_s=10.,
            initial_tilt_deg=[0.,0.],initial_rate_dps=[0.,0.]))
    test=[]
    groups={
        'nominal':dict(lever_scale=1.,servo_delay_s=.03,extra_delay_s=.013,voltage=10.8,noise_dps=.5,ring_ripple_dps=.5),
        'bias_change':dict(lever_scale=1.,servo_delay_s=.03,extra_delay_s=.013,voltage=10.8,noise_dps=.5,ring_ripple_dps=.5),
        'slow_actuator':dict(lever_scale=.95,servo_delay_s=.05,extra_delay_s=.018,voltage=10.8,noise_dps=.5,ring_ripple_dps=.5),
        'low_effectiveness':dict(lever_scale=.65,servo_delay_s=.035,extra_delay_s=.013,voltage=10.,noise_dps=.5,ring_ripple_dps=.5),
        'gyro_noise':dict(lever_scale=1.,servo_delay_s=.03,extra_delay_s=.013,voltage=10.8,noise_dps=1.5,ring_ripple_dps=2.),
        'combined_shift':dict(lever_scale=.7,servo_delay_s=.05,extra_delay_s=.018,voltage=9.8,noise_dps=1.5,ring_ripple_dps=2.),
    }
    for group,params in groups.items():
        for j in range(4):
            angle=.7+j*1.4
            test.append(dict(id=f'{group}_{j}',split='heldout',group=group,seed=200+j,
                **params,bias_xy_Nm=[.022*math.cos(angle),.022*math.sin(angle)],
                bias_step_Nm=[.025*math.cos(angle+1),.025*math.sin(angle+1)] if group=='bias_change' else [0.,0.],
                push_Nm=.15,duration_s=10.,initial_tilt_deg=[0.,0.],initial_rate_dps=[0.,0.]))
    for j in range(2):
        test.append(dict(id=f'strong_{j}',split='stress',group='strong',seed=300+j,
            **groups['combined_shift' if j else 'nominal'],bias_xy_Nm=[0.,0.],bias_step_Nm=[0.,0.],
            push_Nm=.35,duration_s=10.,initial_tilt_deg=[0.,0.],initial_rate_dps=[0.,0.]))
    return train,test


def write_protocol():
    train,test=tasks()
    data=dict(scope='Offline attitude research; no production change, flight qualification or hardware access.',
        model_basis='Existing full 13-state quaternion plant, mapped motors, asymmetric rings, ring reaction and actuator chain.',
        controller_inputs=['estimated quaternion','gyro','attitude reference','requested thrust','voltage','own past commands'],
        prohibited_inputs=['true ring angle/rate','true motor thrust/RPM','true external torque','future measured states','test-domain identity'],
        learning_labels='Causal filtered gyro derivative minus matched-filter internal actuator-model prediction, not simulator true disturbance.',
        split='18 training tasks only; whole heldout domains/trajectories frozen before fitting. No row-random train/test split.',
        baseline='Current fast_plus 2.25/9/4.8, 5Hz, lateral I contribution cap3. Gain sweep is separate and does not silently alter this reference.',
        methods=list(METHODS),dt_s=DT,plant_step_s=.002,
        metrics='Attitude error/rate/settling and saturation; no position/height scoring. Domain stops treated as failures, not favorable short integrals.',
        uncertainty='Noise, bias and shifted actuator parameters are explicit stress assumptions; not measured confidence intervals.',
        training=train,heldout=test)
    path=OUT/'protocol.json'
    if path.exists() and json.loads(path.read_text(encoding='utf-8')) != data:
        raise RuntimeError('Refuse to change frozen benchmark protocol')
    dump(path,data)
    return data


def baseline_attitude(context):
    att=copy.deepcopy(context['controller'].controller.attitude)
    att.reset()
    att.integral_limit_rad_s2=(3.,3.)
    for pid in (att.pid_pitch_rate,att.pid_yaw_rate):
        pid.i_limit=3./abs(pid.ki) if pid.ki else 0.
    return att


class TaskWrench:
    def __init__(self,task):
        self.task=task
    def wrench(self,t,*args):
        a=self.task['seed']*.731
        pulse=self.task['push_Nm'] if 3.0<=t<3.18 else 0.
        bias=np.array(model_api.BASELINE_MOMENT if hasattr(model_api,'BASELINE_MOMENT') else model_api.BASE_BIAS['moment_body_Nm'],dtype=float)
        bias[:2]+=np.array(self.task['bias_xy_Nm'])
        if t>=6.: bias[:2]+=np.array(self.task['bias_step_Nm'])
        bias[:2]+=pulse*np.array([math.cos(a),math.sin(a)])
        return (0.,0.,0.),tuple(bias)


def reference(t,task):
    # Identical reference for all methods in a task; task IDs never enter the controller.
    a=.1*(task['seed']%9)
    return np.radians([1.4*math.sin(2*math.pi*.32*t+a),1.1*math.sin(2*math.pi*.23*t-a)])


def run_task(context,task,kind,model_path=None):
    att=make_controller(baseline_attitude(context),kind,model_path=model_path)
    nominal=context['p']
    plant=copy.deepcopy(nominal)
    plant.L *= task['lever_scale']
    plant.gimbal_deadtime_s=task['servo_delay_s']
    chain=model_api.base.make_chain(plant,context['vehicle'])
    pending=deque([(-math.inf,((0.,0.),plant.m*plant.g,0.))])
    x=np.zeros(13);x[2]=1.;x[6:10]=euler_to_quat(*np.radians(task['initial_tilt_deg']),0.)
    x[10:12]=np.radians(task['initial_rate_dps'])
    rng=np.random.default_rng(task['seed'])
    env=TaskWrench(task)
    rows=[];learn=[];stop='window_end';runtimes=[]
    for k in range(round(task['duration_s']/DT)+1):
        t=k*DT
        ref=reference(t,task)
        voltage=task['voltage']-.10*t/task['duration_s']
        thrust=nominal.m*nominal.g*(1.+.04*math.sin(.9*t))
        # Measured-state proxy: shared deterministic noise sequences, no true actuator state.
        omega=x[10:13]+np.radians(rng.normal(0,task['noise_dps'],3))
        omega[:2]+=np.radians(task['ring_ripple_dps'])*np.sin(2*np.pi*np.array([12.3,10.3])*t+.2)
        att.set_context(thrust=thrust,voltage=voltage,dt=DT,reference=tuple(ref))
        started=time.perf_counter()
        rings=att.update(tuple(x[6:10]),tuple(omega),float(ref[0]),float(ref[1]),thrust,DT,
                         roll_hold=False,hold_integrators=False,tilt_offset=(0.,0.))
        runtimes.append(time.perf_counter()-started)
        alloc=att.last_alloc
        tilt=math.degrees(math.acos(float(np.clip(1-2*(x[7]**2+x[8]**2),-1,1))))
        error=math.degrees(model_api.pointing_error(x[6:10][None,:],np.array(euler_to_quat(*ref,0.))[None,:])[0])
        diagnostics=att.diagnostics
        rows.append(dict(t_s=t,tilt_deg=tilt,error_deg=error,wx_dps=math.degrees(x[10]),wy_dps=math.degrees(x[11]),
            wz_dps=math.degrees(x[12]),gyro_x_dps=math.degrees(omega[0]),gyro_y_dps=math.degrees(omega[1]),
            inner_deg=math.degrees(rings[0]),outer_deg=math.degrees(rings[1]),thrust_N=alloc.T_cmd,
            sat_gimbal=int(alloc.gimbal_saturated),voltage_V=voltage,
            reference_pitch_deg=math.degrees(ref[0]),reference_yaw_deg=math.degrees(ref[1])))
        if diagnostics.get('label_valid',False):
            learn.append(dict(t_s=t,X=np.asarray(diagnostics['feature_vector'],dtype=float).tolist(),
                              Y=np.asarray(diagnostics['residual_label'],dtype=float).tolist()))
        if not np.isfinite(x).all() or tilt>=45.:
            stop='tilt45_domain';break
        if k==round(task['duration_s']/DT):break
        cmd=model_api.base.command(nominal,(alloc.u_a,alloc.u_b),rings,voltage,'voltage')
        x=model_api.base.advance(x,chain,pending,t,DT,cmd,task['extra_delay_s'],plant,env)
    df=pd.DataFrame(rows)
    df.attrs.update(stop_reason=stop,controller_update_p50_ms=1000*float(np.median(runtimes)),
                    controller_update_p99_ms=1000*float(np.quantile(runtimes,.99)),task=task,method=kind)
    return df,learn


def score(df,task):
    segment=df[df.t_s>=3.]
    valid=segment[np.isfinite(segment.error_deg)]
    duration=max(0.,float(valid.t_s.iloc[-1])-3.) if len(valid)>1 else 0.
    desired=task['duration_s']-3.
    incomplete=df.attrs['stop_reason']!='window_end'
    # Charge unobserved horizon at the domain boundary instead of rewarding early failures.
    iae=float(np.trapezoid(valid.error_deg,valid.t_s)) if len(valid)>1 else 0.
    penalized=(iae+45.*max(0.,desired-duration))/desired
    return dict(task_id=task['id'],group=task['group'],split=task['split'],method=df.attrs['method'],
        stop_reason=df.attrs['stop_reason'],duration_s=float(df.t_s.iloc[-1]),
        mean_error_deg=float(valid.error_deg.mean()) if len(valid) else None,penalized_mean_error_deg=penalized,
        peak_tilt_deg=float(df.tilt_deg.max()),peak_lateral_rate_dps=float(np.hypot(df.wx_dps,df.wy_dps).max()),
        late_error_deg=float(df[df.t_s>=8.].error_deg.mean()) if (df.t_s>=8.).any() else None,
        saturation_fraction=float(segment.sat_gimbal.mean()) if len(segment) else None,failure=incomplete,
        controller_update_p50_ms=df.attrs['controller_update_p50_ms'],
        controller_update_p99_ms=df.attrs['controller_update_p99_ms'])


def training(context):
    protocol=write_protocol();datasets=[];metrics=[]
    for task in protocol['training']:
        df,data=run_task(context,task,'baseline')
        if df.attrs['stop_reason']!='window_end':
            raise RuntimeError('Training baseline domain stop: preserve case and inspect implementation, not trim selectively')
        eligible=[r for r in data if r['t_s']>=.5]
        datasets.append(dict(id=task['id'],X=[r['X'] for r in eligible],Y=[r['Y'] for r in eligible],t_s=[r['t_s'] for r in eligible]))
        metrics.append(score(df,task))
        path=OUT/'training'/f"{task['id']}.csv";checked(path).parent.mkdir(parents=True,exist_ok=True)
        df.to_csv(path,index=False,lineterminator='\n')
        print('Training data',task['id'],len(eligible),flush=True)
    dump(OUT/'training'/'tasks.json',datasets)
    dump(OUT/'training'/'metrics.json',metrics)


def evaluation(context):
    protocol=write_protocol();rows=[]
    model_path=OUT/'learning'/'representation.json'
    for task in protocol['heldout']:
        for kind in METHODS:
            df,_=run_task(context,task,kind,model_path=model_path if kind.startswith('learned') or kind=='adaptive_linear' else None)
            rows.append(score(df,task))
            path=OUT/'synthetic'/f"{task['id']}_{kind}.csv";checked(path).parent.mkdir(parents=True,exist_ok=True)
            df.to_csv(path,index=False,lineterminator='\n')
        print('Evaluated',task['id'],flush=True)
    pd.DataFrame(rows).to_csv(OUT/'synthetic'/'metrics.csv',index=False,lineterminator='\n')
    dump(OUT/'synthetic'/'receipt.json',dict(protocol_sha256=sha(OUT/'protocol.json'),
        representation_sha256=sha(model_path),script_sha256=sha(__file__),branches=len(rows),
        production_changed=False,hardware_commands=False))


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--stage',choices=['protocol','training','evaluate'],required=True)
    args=ap.parse_args()
    if args.stage=='protocol':write_protocol()
    else:
        context=model_api.load_run('U139')
        if args.stage=='training':training(context)
        else:evaluation(context)
