"""Sequential stages D/E: full-body trial learning and guidance tracking.

The caller supplies the single campaign simulator. No physical device is used,
no true actuator state is accepted, and query results cannot update ILC weights.
The stage functions run only when explicitly called by the campaign orchestrator.
"""
from __future__ import annotations

import copy
import hashlib
import json
from pathlib import Path

import numpy as np
import pandas as pd
import osqp
from scipy import sparse

from .tasks import outback, reference, basis_matrix, sampled_path, smooth_transfer


def _json(path,value):
    path=Path(path)
    if path.is_symlink() or any(p.is_symlink() or (hasattr(p,'is_junction') and p.is_junction()) for p in path.parents):
        raise ValueError('Refusing linked output path')
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(value,indent=2,allow_nan=False)+'\n',encoding='utf-8',newline='\n')


def _sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def tracking_output(trace,times,path):
    """Desired minus observed XY at a common fixed sample grid, axis-major."""
    t=np.asarray(trace['t_s'],float)
    if t[0] > times[0]+1e-6 or t[-1] < times[-1]-.011:
        raise ValueError('Incomplete trial may not supply a full learning error')
    measured=np.column_stack([np.interp(times,t,np.asarray(trace[c],float)) for c in ('x','y')])
    goal=np.array([reference(path,tt)['position'][:2] for tt in times])
    return goal,measured,(goal-measured).T.reshape(-1)


class AccelerationILC:
    """Eight-parameter norm-optimal ILC, hard acceleration-FF bound.

    e_next≈e-S(w_next-w); J=||e-S delta||²+lambda||w_next||²+
    beta||delta||². This is a local model-based QP, not a guarantee of true
    actuator/position constraint satisfaction. Only completed past trials update.
    """
    def __init__(self,sensitivity,basis,*,bound=.15,relaxation=.35):
        self.S=np.asarray(sensitivity,float).copy();self.B=np.asarray(basis,float).copy()
        if self.S.shape != self.B.shape or self.S.ndim!=2 or self.S.shape[1]!=8:
            raise ValueError('Expected matching (2N,8) output sensitivity/basis')
        if not np.isfinite(self.S).all() or not np.isfinite(self.B).all() or bound<=0 or not 0<relaxation<=1:
            raise ValueError('Invalid finite learning matrix or bounds')
        self.bound=float(bound);self.relaxation=float(relaxation)
        scale=max(float(np.trace(self.S.T@self.S)/8),1e-10)
        self.lambda_=scale*.01;self.beta=scale*.3
        self.normal=self.S.T@self.S+(self.lambda_+self.beta)*np.eye(8)
        self.solver=osqp.OSQP()
        self.solver.setup(P=sparse.csc_matrix(np.triu(2*self.normal)),q=np.zeros(8),
            A=sparse.csc_matrix(self.B),l=np.full(len(self.B),-self.bound),
            u=np.full(len(self.B),self.bound),verbose=False,polishing=True,
            eps_abs=1e-8,eps_rel=1e-8,max_iter=10000)
        self._coefficients=np.zeros(8);self._last=-1;self._frozen=False;self.history=[]

    @property
    def coefficients(self):return self._coefficients.copy()

    def update(self,error,*,trial_id,completed,coefficients_used):
        if self._frozen:raise RuntimeError('Query weights are frozen')
        if completed is not True or isinstance(trial_id,bool) or not isinstance(trial_id,(int,np.integer)) or trial_id<=self._last:
            raise ValueError('Only strictly ordered, completed past trials may update')
        before=self.coefficients;e=np.asarray(error,float)
        if e.shape!=(len(self.S),) or not np.isfinite(e).all() or not np.array_equal(before,np.asarray(coefficients_used)):
            raise ValueError('Finite full error from this exact weight vector required')
        rhs=self.S.T@(e+self.S@before)+self.beta*before
        self.solver.update(q=-2*rhs);self.solver.warm_start(x=before)
        result=self.solver.solve(raise_error=False)
        candidate=result.x
        violation=np.inf if candidate is None else float(max(np.max(np.abs(self.B@candidate))-self.bound,0.))
        accepted=bool(result.info.status in ('solved','solved inaccurate') and candidate is not None
                      and np.isfinite(candidate).all() and violation<=2e-7)
        if accepted:self._coefficients=before+self.relaxation*(candidate-before)
        self._last=int(trial_id)
        record=dict(trial_id=int(trial_id),accepted=accepted,status=result.info.status,
            coefficients_before=before.tolist(),coefficients_after=self.coefficients.tolist(),
            constraint_violation=violation if np.isfinite(violation) else None,
            solve_ms=float(result.info.run_time*1000))
        self.history.append(record);return record

    def freeze(self):self._frozen=True;return self.coefficients


def stage_d(run,limits,gains,models,out,*,base_method=None,velocity_ff=False,learner_type=AccelerationILC):
    """17 nominal sensitivity + 12 support + 27 frozen query branches.

    run(job,method,limits,model,save=path)->trace,metric. All controllers share
    selected A gains and authority; learning is not tuned on the query branches.
    """
    out=Path(out)
    if (out/'metrics.csv').exists():raise FileExistsError('Preserve the completed D stage')
    path=outback();times=np.arange(0,path['duration']+.025,.05)
    base=dict(base_method or {'kind':'pid','id':'pid'})
    base['gains']=copy.deepcopy(gains)
    nominal_job=dict(id='D_nominal_sensitivity',synthetic=True,role='D_model',duration=path['duration'],
        path=path,voltage=10.3,servo_delay_s=.03,initial_height=1.2)
    ff=dict(base,id='pid_nominal_ff',acceleration_ff=True,velocity_ff=velocity_ff)
    protocol=dict(stage='D',status='Fixed whole-trial learning transfer; no query update or new flight evidence',
        path=path,sensitivity='Nominal model only, central finite differences ±0.02m/s² in8fixed acceleration bases',
        feedback='Same selectedA PID, same authority and nominal reference-acceleration feedforward',
        learning=dict(support_trials=4,bound_mps2_per_axis=.15,relaxation=.35,
            ridge_fraction=.01,increment_regularization_fraction=.3),
        queries=['same condition','battery lower by0.30V','servo delay longer by0.02s'],
        physical_models=models,planned_branches=56)
    _json(out/'protocol.json',protocol);records=[]
    def call(job,method,model,name):
        save=out/'traces'/f'{name}.csv';save.parent.mkdir(parents=True,exist_ok=True)
        trace,metric=run(job,method,limits,model,save=save)
        records.append(dict(metric,branch_id=name,stage='D',role=job['role'],method=method['id'],condition=job.get('condition','nominal')))
        print('D',len(records),name,metric.get('stop_reason'),flush=True)
        return trace,metric
    zero,zmetric=call(nominal_job,ff,models[0],'model_zero')
    if zmetric['stop_reason']!='window_end':
        _json(out/'incomplete.json',dict(reason='Nominal FF model does not finish; no fabricated ILC sensitivity/learning.',metric=zmetric))
        pd.DataFrame(records).to_csv(out/'metrics.csv',index=False,lineterminator='\n');return pd.DataFrame(records)
    columns=[];eps=.02
    for index in range(8):
        outputs=[]
        for sign in (1.,-1.):
            coefficients=np.zeros(8);coefficients[index]=sign*eps
            method=dict(ff,ilc_coefficients=coefficients.tolist())
            trace,metric=call(nominal_job,method,models[0],f'model_c{index}_{"plus" if sign>0 else "minus"}')
            if metric['stop_reason']!='window_end':raise RuntimeError('Incomplete sensitivity branch; cannot update learner')
            outputs.append(tracking_output(trace,times,path)[1].T.reshape(-1))
        columns.append((outputs[0]-outputs[1])/(2*eps))
    sensitivity=np.column_stack(columns);basis=basis_matrix(times,path)
    np.savez_compressed(out/'sensitivity.npz',S=sensitivity,B=basis,times=times)
    _json(out/'sensitivity_receipt.json',dict(sha256=_sha(out/'sensitivity.npz'),rank=int(np.linalg.matrix_rank(sensitivity)),
        singular_values=np.linalg.svd(sensitivity,compute_uv=False).tolist(),no_query_inputs=True))
    for mi,model in enumerate(models):
        condition=f"condition{mi}_{model['name']}";voltage=10.3-.1*mi;delay=.03+.005*mi
        job=dict(nominal_job,id=condition,role='D_support',voltage=voltage,servo_delay_s=delay,condition=condition)
        learner=learner_type(sensitivity,basis);complete=True
        for trial in range(4):
            used=learner.coefficients;method=dict(ff,id='pid_ff_ilc',ilc_coefficients=used.tolist())
            trace,metric=call(job,method,model,f'{condition}_support{trial}')
            if metric['stop_reason']!='window_end':complete=False;break
            error=tracking_output(trace,times,path)[2]
            learner.update(error,trial_id=trial,completed=True,coefficients_used=used)
        coefficients=learner.freeze()
        _json(out/'learning'/f'{condition}.json',dict(history=learner.history,coefficients=coefficients.tolist(),
            completed_support=complete,query_freeze=True,sensitivity_sha256=_sha(out/'sensitivity.npz')))
        # Even an incomplete support is reported, with the last feasible frozen
        # learner. It is never silently promoted to four completed learning trials.
        for label,voltage_delta,delay_delta in [('same',0.,0.),('voltage_shift',-.3,0.),('delay_shift',0.,.02)]:
            query=dict(job,id=condition+'_'+label,role='D_query',voltage=voltage+voltage_delta,servo_delay_s=delay+delay_delta,
                       condition=condition+'_'+label)
            for method in [dict(base,id='pid'),ff,dict(ff,id='pid_ff_ilc',ilc_coefficients=coefficients.tolist())]:
                call(query,method,model,f"{query['id']}_{method['id']}")
    frame=pd.DataFrame(records);frame.to_csv(out/'metrics.csv',index=False,lineterminator='\n')
    return frame


def guidance_plans(spec,*,move_s=8.):
    """Original NLP plans plus matched-duration references for body tracking.

    Guidance p/v/a nodes are quintic-Hermite interpolated and time-stretched
    to the same declared8s transfer budget. This is a tracking adaptation;
    continuous force/tilt feasibility after interpolation is not asserted.
    """
    from studies.attitude_learning.paper_reproduction.linsen import LinsenGuidance
    from studies.attitude_learning.paper_reproduction.spannagl import solve_guidance
    scenarios=[('transfer2m',[0.,0.,1.2],[2.,0.,1.2],'transfer'),
               ('descent',[0.,0.,2.],[.5,0.,.2],'descent')]
    results=[]
    for name,start,target,phase in scenarios:
        results.append(dict(id=name+'_smooth',scenario=name,planner='smooth',success=True,
            initial=start,target=target,path=smooth_transfer(start,target,move_s=move_s)))
        linsen=LinsenGuidance(spec,dict(speed=.5)).plan(np.r_[start,np.zeros(3)],target)
        spannagl=solve_guidance(spec,start,np.zeros(3),target,phase=phase,config={'speed_max':.5})
        for planner,plan in [('linsen',linsen),('spannagl',spannagl)]:
            saved={key:value.tolist() if isinstance(value,np.ndarray) else value for key,value in plan.items()}
            entry=dict(id=name+'_'+planner,scenario=name,planner=planner,initial=start,target=target,
                       success=bool(plan['success']),original_plan=saved)
            if plan['success']:
                if planner=='linsen':
                    original_t=np.asarray(plan['time_s']);states=np.asarray(plan['state']).T
                    position,velocity=states[:,:3],states[:,3:6]
                    thrust,phi,psi=np.asarray(plan['control'])
                    force=np.column_stack([np.sin(phi)*np.sin(psi),-np.cos(phi)*np.sin(psi),np.cos(psi)])*thrust[:,None]
                else:
                    position=np.asarray(plan['position']);velocity=np.asarray(plan['velocity'])
                    force=np.asarray(plan['thrust']);original_t=np.linspace(0,plan['duration'],len(position))
                acceleration=force/spec['mass']+np.array([0.,0.,-spec['gravity']])
                duration=max(move_s,float(original_t[-1]));scale=duration/float(original_t[-1])
                entry['path']=sampled_path(original_t*scale,position,velocity/scale,acceleration/scale**2,label=entry['id'])
                entry['tracking_time_scale']=scale
            results.append(entry)
    return results


def path_audit(path,spec):
    """Fine-grid kinematic/point-mass diagnostic, independent of tracking."""
    times=np.linspace(0,path['duration'],round(path['duration']/.01)+1)
    values=[reference(path,t) for t in times]
    p=np.array([v['position'] for v in values]);v=np.array([q['velocity'] for q in values])
    a=np.array([q['acceleration'] for q in values]);force=spec['mass']*(a+np.array([0.,0.,spec['gravity']]))
    norm=np.linalg.norm(force,axis=1)
    direction=np.degrees(np.arccos(np.clip(force[:,2]/np.maximum(norm,1e-12),-1,1)))
    return dict(grid_s=float(times[1]-times[0]),max_speed_mps=float(np.linalg.norm(v,axis=1).max()),
        max_acceleration_mps2=float(np.linalg.norm(a,axis=1).max()),min_height_m=float(p[:,2].min()),
        nominal_force_min_N=float(norm.min()),nominal_force_max_N=float(norm.max()),
        inertial_force_tilt_max_deg=float(direction.max()),
        thrust_norm_excess_N=float(max(0.,norm.max()-spec['thrust_max'])),
        qualification='Interpolated reference point-mass diagnostic; no actuator/body/uncertainty certificate')


def stage_e(run,spec,limits,gains,models,out,*,methods=None,move_s=8.,scenario=None):
    out=Path(out)
    if (out/'metrics.csv').exists():raise FileExistsError('Preserve the completed E stage')
    plans=[plan for plan in guidance_plans(spec,move_s=move_s) if scenario is None or plan['scenario']==scenario]
    for plan in plans:
        if plan['success']:plan['interpolated_path_audit']=path_audit(plan['path'],spec)
    _json(out/'plans.json',plans)
    methods=methods or [dict(id='pid_nominal_ff',kind='pid',acceleration_ff=True)]
    protocol=dict(stage='E',plans=[dict(id=p['id'],success=p['success']) for p in plans],
        models=models,methods=methods,reference=f'Same {move_s:g}s-or-longer movement budget plus 2s initial/final dwell; shared PID/authority',
        qualification='Coupled physical tracking, ending descent at0.2m; no touchdown/contact dynamics or flight claim')
    _json(out/'protocol.json',protocol);records=[]
    for plan in plans:
        if not plan['success']:continue
        for model in models:
            for method in methods:
                method=dict(method,gains=copy.deepcopy(gains))
                name='__'.join([plan['id'],model['name'],method['id']])
                job=dict(id=name,synthetic=True,role='E_tracking',duration=plan['path']['duration'],path=plan['path'],
                    voltage=10.3,servo_delay_s=.03,initial_height=plan['initial'][2],condition=plan['scenario'])
                save=out/'traces'/f'{name}.csv';save.parent.mkdir(parents=True,exist_ok=True)
                trace,metric=run(job,method,limits,model,save=save)
                final=np.asarray(trace[['x','y','z']].iloc[-1],float)
                metric=dict(metric,terminal_original_goal_error_m=float(np.linalg.norm(final-np.asarray(plan['target']))),
                    reached_full_horizon=bool(metric['stop_reason']=='window_end'))
                records.append(dict(metric,branch_id=name,stage='E',planner=plan['planner'],scenario=plan['scenario'],method=method['id']))
                print('E',len(records),name,metric.get('stop_reason'),flush=True)
    frame=pd.DataFrame(records);frame.to_csv(out/'metrics.csv',index=False,lineterminator='\n');return frame
