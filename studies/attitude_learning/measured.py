"""New controller hypotheses on the frozen U135/U139 measured-state assay.

Networks are trained on synthetic training tasks only. Online observer/adaptation
can see only the chronological real prefix and then the simulated observations.
This is conditional model sensitivity, not an alternate-controller flight trial.
"""
import argparse
import copy
import json
import math
from pathlib import Path
import sys

import numpy as np
import pandas as pd

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from studies.attitude_learning.benchmark import OUT,METHODS,dump,sha,model_api
from studies.attitude_learning.controllers import make_controller
from tvc_control.control.allocation import Allocation


def jobs():
    p=json.loads(model_api.PROTOCOL.read_text(encoding='utf-8'))
    result=[]
    for group,events in p['heldout'].items():
        if group not in ('primary','early_sensitivity','stress'):continue
        for e in events:
            for origin in e.get('origins_arm_s',[e.get('origin_arm_s')]):
                result.append(dict(run=e['run'],event=e['event'],group=group,origin=origin,end=e['end_arm_s']))
    return result


def observed_allocation(context,row):
    p=context['p']
    T,tau=p.surface.forward_norm(2*float(row.motor_a)-1,2*float(row.motor_b)-1)
    delta=tuple(np.radians([row.gimbal_inner_deg,row.gimbal_outer_deg]))
    sat=bool(np.any(np.isclose(delta,p.delta_min,atol=math.radians(.05))) or
             np.any(np.isclose(delta,p.delta_max,atol=math.radians(.05))))
    return Allocation(delta_cmd=delta,T_cmd=float(T),tau_p=float(tau),u_a=float(row.motor_a),u_b=float(row.motor_b),gimbal_saturated=sat)


def penalized_error(trace,planned_duration,stop_reason):
    duration=float(trace.arm_s.iloc[-1]-trace.arm_s.iloc[0])
    area=float(np.trapezoid(trace.target_pointing_error_deg,trace.arm_s))
    if stop_reason=='window_end':
        # Native samples usually end a few milliseconds before the requested
        # endpoint. That sampling tail is not a model failure.
        return area/max(duration,1e-9)
    return (area+45.*max(0.,planned_duration-duration))/planned_duration


class PrescribedContext:
    def __init__(self,controller,rows):
        self.controller=controller
        self.rows=iter(rows)
    def __getattr__(self,name):
        return getattr(self.controller,name)
    def update(self,*args,**kwargs):
        row=next(self.rows)
        self.controller.set_context(thrust=float(row.thrust_N),voltage=float(row.battery_V),dt=float(row.dt_s),
            reference=tuple(np.radians([row.reference_pitch_deg,row.reference_yaw_deg])))
        return self.controller.update(*args,**kwargs)


def branch(context,job,plant,method,representation):
    a=int(np.argmin(np.abs(context['d'].arm_s.to_numpy()-job['origin'])))
    # Prefix length fixed before outcome inspection. No physical actuator state is copied to observer.
    start=int(np.searchsorted(context['d'].arm_s,job['origin']-3.))
    captured=[]
    def transform(att):
        att.integral_limit_rad_s2=(3.,3.)
        for pid in (att.pid_pitch_rate,att.pid_yaw_rate):pid.i_limit=3./abs(pid.ki) if pid.ki else 0.
        wrapper=make_controller(att,method,model_path=representation if method.startswith('learned') or method in ('adaptive_linear','linear_indi') else None)
        rows=list(context['d'].iloc[start:a].itertuples())
        previous=observed_allocation(context,context['d'].iloc[max(start-1,0)])
        for i,row in enumerate(rows):
            state=context['x'][start+i]
            wrapper.set_context(thrust=float(row.thrust_N),voltage=float(row.battery_V),dt=float(row.dt_s),
                reference=tuple(np.radians([row.reconstructed_pitch_target_deg,row.reconstructed_yaw_target_deg])))
            wrapper.observe(tuple(state[6:10]),tuple(state[10:13]),float(row.dt_s),
                previous_allocation=previous,voltage=float(row.battery_V),allow_adaptation=True)
            previous=observed_allocation(context,row)
        wrapper.set_previous_allocation(previous)
        # Preserve flown PID/filter memory; observer warming must not replay a different PID.
        captured.append(wrapper)
        return PrescribedContext(wrapper,list(context['inputs'].iloc[a:].itertuples()))
    trace=model_api.forecast(context,job['origin'],job['end'],plant,
                             controller_transform=transform,mode='feedback',reference_mode='recorded')
    return trace,captured[0]


def main():
    protocol=dict(jobs=jobs(),methods=list(METHODS),models_file='out/disturbance_attitude_review/model/frozen_models.json',
        observer_prefix_s=3.,network_training='Synthetic training tasks only; no fitting on these heldout measured events.',
        online_adaptation='Permitted causal chronological prefix and predicted future observations only.',
        reference='Prescribed recorded thrust, reconstructed attitude reference and voltage. Not a new observed flight.',
        baseline='Current I cap3 with historical PID/filter memory retained. U135 flown cap2 is a different historical reference.',
        no_true_actuator_feedback=True,no_future_measured_states=True)
    dump(OUT/'measured'/'protocol.json',protocol)
    contexts={r:model_api.load_run(r) for r in ('U135','U139')}
    for run,c in contexts.items():model_api.prepare_run(c,[j['origin'] for j in jobs() if j['run']==run])
    families=json.loads((ROOT/protocol['models_file']).read_text(encoding='utf-8'))['models']
    plants=[model_api.AttitudeModel.from_dict(m) for m in families]
    representation=OUT/'learning'/'representation.json'
    result=[];pairs=[]
    for job in jobs():
        context=contexts[job['run']]
        for plant in plants:
            traces={}
            for method in METHODS:
                trace,controller=branch(context,job,plant,method,representation)
                traces[method]=trace
                label=dict(**job,model=plant.name,method=method)
                duration=float(trace.arm_s.iloc[-1]-trace.arm_s.iloc[0]);planned=job['end']-trace.arm_s.iloc[0]
                penalized=penalized_error(trace,planned,trace.attrs['stop_reason'])
                result.append(dict(**label,stop_reason=trace.attrs['stop_reason'],duration_s=duration,
                    mean_error_deg=float(trace.target_pointing_error_deg.mean()),penalized_mean_error_deg=penalized,
                    peak_tilt_deg=float(trace.tilt_deg.max()),saturation_fraction=float(trace.sat_gimbal.mean()),
                    model_fit_pointing_rmse_deg=model_api.score(context,trace)['pointing_rmse_deg']))
                name=f"{job['run']}_{job['event']}_{job['origin']:.4f}_{plant.name}_{method}.csv"
                trace.to_csv(OUT/'measured'/name,index=False,lineterminator='\n')
            baseline=traces['baseline']
            for method,tr in traces.items():
                if method=='baseline':continue
                end=min(tr.arm_s.iloc[-1],baseline.arm_s.iloc[-1])
                c=tr[tr.arm_s<=end];b=baseline[baseline.arm_s<=end]
                cm=float(c.target_pointing_error_deg.mean());bm=float(b.target_pointing_error_deg.mean())
                pairs.append(dict(**job,model=plant.name,method=method,common_duration_s=float(end-b.arm_s.iloc[0]),
                    mean_error_change_deg=cm-bm,mean_error_ratio=cm/max(bm,1e-9),
                    earlier_failure=bool(tr.arm_s.iloc[-1]<baseline.arm_s.iloc[-1]-.005),
                    candidate_domain_stop=tr.attrs['stop_reason']!='window_end'))
        print('Measured assay',job['run'],job['event'],job['origin'],flush=True)
    pd.DataFrame(result).to_csv(OUT/'measured'/'metrics.csv',index=False,lineterminator='\n')
    pd.DataFrame(pairs).to_csv(OUT/'measured'/'pairs.csv',index=False,lineterminator='\n')
    dump(OUT/'measured'/'receipt.json',dict(branches=len(result),protocol_sha256=sha(OUT/'measured'/'protocol.json'),
        representation_sha256=sha(representation),models_sha256=sha(ROOT/protocol['models_file']),source_sha256=sha(__file__)))


if __name__=='__main__':main()
