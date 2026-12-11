"""Measured-origin closed-loop comparison with a frozen development split.

U135 development uses measured attitude/rate and past actuator commands, but a
standardized zero translation/0.8m start. U139 validation retains full measured
state and archived PID/outer-loop memories. No future flight response is fed in.
"""
from __future__ import annotations
import argparse
from collections import deque
import copy
from concurrent.futures import ProcessPoolExecutor,as_completed
import json
import math
from pathlib import Path
import time
from types import SimpleNamespace

import numpy as np
import pandas as pd

from .bootstrap import api,base,static_context,production_guard,FROZEN
from .common import ROOT,OUT,make_spec,dump,sha
from tvc_control.control.attitude import AttitudeController
from tvc_control.control.allocation import motor_setpoint
from tvc_control.control.mathx import euler_to_quat,quat_to_euler,quat_to_rotmat

HERE=Path(__file__).resolve().parent
DEV=[dict(id='U135_push1_standardized',run='U135',event='push1',origin=61.3508,duration=3.,role='development'),
     dict(id='U135_trackrelease_standardized',run='U135',event='trackrelease',origin=84.0467,duration=3.,role='development')]
TEST=[dict(id='U139_push1_release',run='U139',event='push1',origin=80.2521,duration=3.,role='sensitivity'),
      dict(id='U139_push1_late',run='U139',event='push1',origin=81.2501,duration=3.,role='primary'),
      dict(id='U139_push2_release',run='U139',event='push2',origin=87.2483,duration=3.,role='sensitivity'),
      dict(id='U139_push2_late',run='U139',event='push2',origin=88.2463,duration=3.,role='primary'),
      dict(id='U139_strong_late',run='U139',event='strong',origin=96.2006,duration=.5494,role='censored_stress')]
MODELS=json.loads((ROOT/'out/disturbance_attitude_review/model/frozen_models.json').read_text())['models']
CONTEXT=None
TRAINING=None


def actuator_command(p,row):
    T,tau=p.surface.forward_norm(2*float(row.motor_a)-1,2*float(row.motor_b)-1)
    return np.array([math.radians(row.gimbal_inner_deg),math.radians(row.gimbal_outer_deg),T,tau])


def development_context():
    global TRAINING
    if TRAINING is not None:return TRAINING
    ctx=static_context();p=ctx['p']
    path=ROOT/'logs/pi/20261106_102406_station_fast_plus_20261106_192630/controller.csv'
    d=pd.read_csv(path,comment='#');d['arm_s']=d.t_s-d.loc[d.armed.eq(1),'t_s'].iloc[0]
    q=np.array([euler_to_quat(*a) for a in np.radians(d[['pitch_deg','yaw_deg','roll_deg']].to_numpy())])
    nav=pd.read_csv(ROOT/'out/u135_review/navigation/aligned_navigation.csv')
    if len(nav)!=len(d) or not np.allclose(nav['T'],d.arm_s,atol=1e-7):raise ValueError('U135 navigation alignment changed')
    velocity=np.column_stack([nav.nav_vx_mps,nav.nav_vy_mps,d.climb_mps])
    x=np.column_stack([d[['x_m','y_m','z_m']],velocity,q,np.radians(d[['rate_x_dps','rate_y_dps','rate_z_dps']])])
    targets=base.target_tilt(d)
    d['reconstructed_pitch_target_deg'],d['reconstructed_yaw_target_deg']=targets.T
    ctx.update(d=d,x=x,path=path)
    TRAINING=ctx;return ctx


def validation_context():
    global CONTEXT
    if CONTEXT is None:
        CONTEXT=api.load_run('U139');api.prepare_run(CONTEXT,[j['origin'] for j in TEST])
    return CONTEXT


def prepare_case(job):
    dev=job['role']=='development';ctx=development_context() if dev else validation_context()
    d=ctx['d'];p=ctx['p'];spec=make_spec(ctx)
    a=int(np.argmin(np.abs(d.arm_s.to_numpy()-job['origin'])))
    start=int(np.searchsorted(d.arm_s.to_numpy(),d.arm_s.iloc[a]-3.))
    row=d.iloc[a];x=ctx['x'][a].copy();previous=actuator_command(p,d.iloc[a-1])
    if dev:
        chain=base.make_chain(p,ctx['vehicle']);pending=deque([(-math.inf,((0.,0.),0.,0.))])
        inner=AttitudeController(p,base.load_gains('fast_plus',base.RUN/'settings/gains.yaml'))
        inner.integral_limit_rad_s2=(3.,3.)
        for pid in (inner.pid_pitch_rate,inner.pid_yaw_rate):pid.i_limit=3./abs(pid.ki) if pid.ki else 0.
        for i in range(start,a):
            rr=d.iloc[i];u=actuator_command(p,rr);state=ctx['x'][i]
            ref=np.radians([rr.reconstructed_pitch_target_deg,rr.reconstructed_yaw_target_deg])
            inner.update(tuple(state[6:10]),tuple(state[10:13]),*ref,float(rr.thrust_N),float(rr.dt_s),roll_hold=False)
            cmd=base.command(p,(rr.motor_a,rr.motor_b),u[:2],rr.battery_V,'voltage')
            base.advance(None,chain,pending,rr.arm_s,d.arm_s.iloc[i+1]-rr.arm_s,cmd,.013,p)
        # A standardized full nonlinear recovery task; no claim about U135 XY.
        offset=np.array([x[0],x[1],x[2]-.8]);x[:3]=[0.,0.,.8];x[3:6]=0.
        ref=np.array([0.,0.,.8,0.,0.,0.,1.,0.,0.,0.,0.,0.,0.]);flight=None
        force=np.zeros(3);delay=.013
    else:
        flight,chain,pending=copy.deepcopy(ctx['snapshots'][a]);inner=copy.deepcopy(flight.controller.attitude)
        flight.position_hold.prefix_target=None
        xy=np.asarray(flight.position_hold.reference_xy)
        offset=np.array([*xy,float(flight.sequence.ground_z)]);x[:3]-=offset
        ref=np.array([0.,0.,float(flight._altitude_target),0.,0.,0.,1.,0.,0.,0.,0.,0.,0.])
        force=np.asarray(ctx['force_world']);delay=ctx['delay']
    prefix_x=ctx['x'][start:a].copy();prefix_x[:,:3]-=offset
    prefix_u=np.array([actuator_command(p,r) for r in d.iloc[start:a].itertuples()])
    # Model/observer warm-up receives only rows strictly before origin.
    return dict(ctx=ctx,p=p,spec=spec,chain=chain,pending=pending,x=x,ref=ref,offset=offset,
        flight=flight,inner=inner,voltage=float(row.battery_V),throttle=float(row.throttle),
        stick_right=float(row.stick_right),stick_forward=float(row.stick_forward),previous=previous,
        origin=float(row.arm_s),force=force,delay=delay,prefix_x=prefix_x,prefix_u=prefix_u,
        prefix_t=d.arm_s.to_numpy()[start:a],origin_index=a,
        observed_origin=np.r_[ctx['x'][a,:3]-offset,ctx['x'][a,3:]])


def factory(method,spec):
    if method['kind']=='linsen':
        from .linsen import LinsenController
        return LinsenController(spec,method.get('config',{}))
    if method['kind']=='spannagl':
        from .spannagl import SpannaglMPC
        return SpannaglMPC(spec,method.get('config',{}))
    return None


def warm(controller,case):
    if controller is None:return
    xs,us,ts=case['prefix_x'],case['prefix_u'],case['prefix_t']
    controller.reset(xs[0],us[0])
    for k in range(1,len(xs)):
        controller.observe(xs[k-1],xs[k],us[k-1],float(ts[k]-ts[k-1]))
    controller.observe(xs[-1],case['observed_origin'],us[-1],case['origin']-ts[-1])
    if case['flight'] is None:
        # Known coordinate/initial-condition reset for the standardized task.
        # Keep learned offsets and inferred thrust, but do not present the
        # constructed p/v reset as a fictitious new physical disturbance.
        if hasattr(controller,'observer'):controller.observer.z[:13]=case['x']
        if hasattr(controller,'filter'):controller.filter.mean[:13]=case['x']
    # Synchronize command/time without erasing the estimator's prefix memory.
    if hasattr(controller,'set_previous'):controller.set_previous(case['previous'])
    if hasattr(controller,'synchronize'):controller.synchronize(case['x'],case['previous'])


def feet(vehicle):
    legs=vehicle.raw['gazebo_model']['legs'];cg=np.asarray(vehicle.raw['mass_properties']['cg_mm'])/1000.
    length=legs['length_mm']/1000.;splay=math.radians(legs['splay_deg'])
    radius=legs['hinge_radius_mm']/1000.+length*math.sin(splay)
    height=legs['hinge_z_mm']/1000.-length*math.cos(splay)
    return np.array([[radius*math.cos(math.radians(az)),radius*math.sin(math.radians(az)),height] for az in legs['azimuth_deg']])-cg


def score(trace,duration,reason):
    t=trace.t_s.to_numpy();remaining=max(0.,duration-t[-1]);failed=reason!='window_end'
    def rms(col,penalty):
        y=trace[col].to_numpy();tail=penalty if failed else y[-1]
        return math.sqrt((float(np.trapezoid(y*y,t))+remaining*tail*tail)/duration)
    # Common fixed position/height target, never a method's own chosen tilt.
    xy=rms('xy_error_m',3.);h=rms('height_error_m',1.);tilt=rms('tilt_deg',45.)
    return dict(xy_rms_m=xy,height_rms_m=h,tilt_rms_deg=tilt,
        objective=(xy/.5)**2+(h/.2)**2+(tilt/10.)**2+100.*failed,
        domain_exit=failed,stop_reason=reason,duration_s=float(t[-1]),planned_s=duration,
        final_xy_m=float(trace.xy_error_m.iloc[-1]),min_clearance_m=float(trace.clearance_m.min()),
        peak_tilt_deg=float(trace.tilt_deg.max()),peak_horizontal_speed_mps=float(trace.speed_mps.max()),
        saturation_fraction=float(trace.sat_gimbal.mean()),thrust_sat_fraction=float(trace.sat_thrust.mean()),
        solver_failures=int(trace.solver_failures.max()),solves=int(trace.solves.max()),
        update_p99_ms=float(np.percentile(trace.update_ms,99)),update_max_ms=float(trace.update_ms.max()),
        compute_deadline_misses=int(trace.deadline_miss.sum()),
        first_candidate_jump_deg=float(trace.command_step_deg.iloc[1]) if len(trace)>1 else 0.,
        first100ms_max_step_deg=float(trace[trace.t_s<=.1].command_step_deg.max()))


def run_case(job,method,model,save=None):
    case=prepare_case(job);p=case['p'];spec=case['spec'];x=case['x'].copy();ref=case['ref']
    ctrl=factory(method,spec);warm(ctrl,case);inner=case['inner'];flight=case['flight']
    plant=copy.deepcopy(p);plant.L*=model.get('lever_scale',1.)
    moment=np.asarray(model['moment_body_Nm']);env=base.ConstantWrench(case['force'],moment)
    foot=feet(case['ctx']['vehicle']);previous=case['previous'].copy();last_x=x.copy()
    rows=[];reason='window_end';dt=.01;n=math.ceil(job['duration']/dt);previous_t=0.
    for k in range(n+1):
        t=min(k*dt,job['duration']);h=min(dt,max(0.,job['duration']-t));now=case['origin']+t
        started=time.perf_counter();diagnostics={}
        if ctrl is not None and k:
            ctrl.observe(last_x,x,previous,t-previous_t)
        if method['kind']=='pid' or k==0:
            if flight is None:
                # Development has no PID selection; this common first move preserves prefix I.
                rings=inner.update(tuple(x[6:10]),tuple(x[10:13]),0.,0.,previous[2],dt,roll_hold=False)
                alloc=inner.last_alloc;u=np.array([*rings,alloc.T_cmd,alloc.tau_p])
                motors=(alloc.u_a,alloc.u_b)
            else:
                state=x.copy();state[:3]+=case['offset']
                rr=SimpleNamespace(arm_s=now,dt_s=dt,throttle=case['throttle'],stick_right=case['stick_right'],stick_forward=case['stick_forward'])
                cmd=base.control_step(flight,state,rr,None,observed=False)
                u=np.array([cmd.gimbal_inner_rad,cmd.gimbal_outer_rad,cmd.thrust_n,flight.controller.attitude.last_alloc.tau_p])
                motors=(cmd.motor_a,cmd.motor_b)
                if k==0:inner=copy.deepcopy(flight.controller.attitude)
        elif method['kind']=='linsen':
            u=np.asarray(ctrl.command(x,ref,dt),dtype=float)
            motors=motor_setpoint(u[2],u[3],p)[:2]
        else:
            desired=ctrl.command(x,ref,dt);q=desired['q'];angles=quat_to_euler(tuple(q))
            rings=inner.update(tuple(x[6:10]),tuple(x[10:13]),float(angles[0]),float(angles[1]),float(desired['thrust']),dt,roll_des=float(angles[2]),roll_hold=False)
            alloc=inner.last_alloc;u=np.array([*rings,alloc.T_cmd,alloc.tau_p]);motors=(alloc.u_a,alloc.u_b)
        runtime=1000*(time.perf_counter()-started)
        u[:2]=np.clip(u[:2],p.delta_min,p.delta_max);u[2]=np.clip(u[2],0.,spec['thrust_max']);u[3]=np.clip(u[3],-spec['torque_max'],spec['torque_max'])
        # Same calibrated motor inverse and 1900us bridge ceiling for all methods.
        motors=motor_setpoint(u[2],u[3],p)[:2]
        applied=np.clip(motors,0.,.9);T,tau=p.surface.forward_norm(2*applied[0]-1,2*applied[1]-1)
        applied_u=np.array([*u[:2],T,tau])
        if ctrl is not None:
            diagnostics=getattr(ctrl,'diagnostics',{})
            if hasattr(ctrl,'set_previous'):ctrl.set_previous(applied_u)
        rotation=np.asarray(quat_to_rotmat(tuple(x[6:10])))
        tilt=math.degrees(math.acos(np.clip(rotation[2,2],-1,1)))
        clearance=float(x[2]+np.min((rotation@foot.T)[2])-np.min(foot[:,2]))
        sat=bool(np.any(np.abs(u[:2]-p.delta_min)<math.radians(.05)) or np.any(np.abs(u[:2]-p.delta_max)<math.radians(.05)))
        rows.append(dict(t_s=t,arm_s=now,**dict(zip(api.STATE_COLUMNS,x)),xy_error_m=float(np.linalg.norm(x[:2]-ref[:2])),
            height_error_m=float(x[2]-ref[2]),height_m=float(x[2]),target_height_m=float(ref[2]),tilt_deg=tilt,clearance_m=clearance,
            speed_mps=float(np.linalg.norm(x[3:5])),inner_deg=math.degrees(u[0]),outer_deg=math.degrees(u[1]),
            thrust_N=float(T),tau_Nm=float(tau),motor_a=float(applied[0]),motor_b=float(applied[1]),
            sat_gimbal=sat,sat_thrust=bool(u[2]>=spec['thrust_max']-1e-4 or max(applied)>=.9-1e-5),
            command_step_deg=float(np.degrees(np.max(np.abs(u[:2]-previous[:2])))),
            update_ms=runtime,deadline_miss=bool(runtime>(20. if method['kind']=='linsen' else 40. if method['kind']=='spannagl' else 10.)),
            solves=int(diagnostics.get('solves',diagnostics.get('total_solves',diagnostics.get('mpc_total_solves',0)))),
            solver_failures=int(diagnostics.get('failures',diagnostics.get('solver_failures',diagnostics.get('mpc_solver_failures',0)))),
            solver_status=str(diagnostics.get('status','none'))))
        if not np.isfinite(x).all():reason='nonfinite_domain';break
        if tilt>=45.:reason='tilt45_domain';break
        if clearance<=0.:reason='ground_proxy_domain';break
        if h<=0.:break
        last_x=x.copy()
        command=base.command(p,applied,u[:2],case['voltage'],'voltage')
        x=base.advance(x,case['chain'],case['pending'],now,h,command,case['delay'],plant,env)
        previous=applied_u;previous_t=t
    trace=pd.DataFrame(rows);metric=score(trace,job['duration'],reason)
    metric.update(job=job['id'],event=job['event'],role=job['role'],method=method['id'],model=model['name'],origin=case['origin'])
    if save:
        path=Path(save);path.parent.mkdir(parents=True,exist_ok=True);trace.to_csv(path,index=False,lineterminator='\n')
    return trace,metric


def sources():
    names={str(p.relative_to(ROOT)).replace('\\','/'):sha(p) for p in HERE.glob('*.py')}
    for path in [ROOT/'logs/pi/20261106_102406_station_fast_plus_20261106_192630/controller.csv',ROOT/'out/u135_review/navigation/aligned_navigation.csv']:
        names[str(path.relative_to(ROOT)).replace('\\','/')]=sha(path)
    names['out/disturbance_attitude_review/model/frozen_models.json']=sha(ROOT/'out/disturbance_attitude_review/model/frozen_models.json')
    names['out/attitude_learning/research_selection/isolated_full_loop/out/attitude_learning/research_selection/full_loop/protocol.json']=sha(FROZEN/'out/attitude_learning/research_selection/full_loop/protocol.json')
    return names


def worker(item):
    _,m=run_case(item['job'],item['method'],item['model'],OUT/item['trace']);return dict(m,branch_id=item['id'])


def execute(branches,group,workers=2):
    records=[]
    with ProcessPoolExecutor(max_workers=workers) as pool:
        futures={pool.submit(worker,b):b for b in branches}
        for future in as_completed(futures):
            m=future.result();records.append(m);dump(OUT/group/'metrics'/f"{m['branch_id']}.json",m)
            print(f"{group} {len(records)}/{len(branches)} {m['branch_id']} objective={m['objective']:.3f} stop={m['stop_reason']}",flush=True)
    frame=pd.DataFrame(records).sort_values('branch_id');frame.to_csv(OUT/group/'metrics.csv',index=False,lineterminator='\n');return frame


def main():
    parser=argparse.ArgumentParser();parser.add_argument('stage',choices=['smoke','development','validation']);parser.add_argument('--workers',type=int,default=2)
    args=parser.parse_args()
    if args.stage=='smoke':
        for kind in ['linsen','spannagl']:
            job=dict(DEV[0],duration=.10);_,m=run_case(job,dict(id=kind,kind=kind,config={}),MODELS[0]);print(m,flush=True)
        return
    if args.stage=='development':
        if (OUT/'selection.json').exists():raise RuntimeError('Selection already frozen; no silent retuning')
        candidates=[dict(id=f'linsen_R{scale:g}',kind='linsen',config={'effort_scale':scale}) for scale in [.5,1.,2.]]
        candidates += [dict(id=f'spannagl_L{ahead:g}',kind='spannagl',config={'lookahead':ahead}) for ahead in [.04,.12,.24,.5,1.]]
        branches=[]
        for job in DEV:
            for method in candidates:
                for model in MODELS[:1]:
                    name='__'.join([job['id'],method['id'],model['name']]);branches.append(dict(id=name,job=job,method=method,model=model,trace=f'development/traces/{name}.csv'))
        protocol=dict(development=DEV,validation=TEST,candidates=candidates,models=MODELS,sources=sources(),
            selection='Minimum mean common fixed-goal squared normalized XY/height/vertical tilt plus100 per exit; no U139 controller tuning',
            data_status='Retrospective controller holdout; all historical data previously inspected; plant hypotheses previously fitted including U139push1',
            computation='Instant command application after solver return; measured laptop runtime separately reported, no real-time feasibility claim')
        dump(OUT/'protocol.json',protocol)
        frame=execute(branches,'development',args.workers);means=frame.groupby('method').objective.mean()
        for name,digest in protocol['sources'].items():
            if sha(ROOT/name)!=digest:raise RuntimeError('Source changed during development: '+name)
        selected=[]
        for kind in ['linsen','spannagl']:
            subset=[c for c in candidates if c['kind']==kind];best=min(subset,key=lambda c:(means[c['id']],c['id']));selected.append(best)
        dump(OUT/'selection.json',dict(selected=selected,objectives=means.to_dict(),source_hashes=sources(),protocol_sha256=sha(OUT/'protocol.json'),u139_evaluated_for_selection=False))
    else:
        selection=json.loads((OUT/'selection.json').read_text())
        for name,digest in selection['source_hashes'].items():
            if sha(ROOT/name)!=digest:raise RuntimeError('Source changed since selection: '+name)
        if (OUT/'validation/metrics.csv').exists():raise RuntimeError('Validation already exists; do not overwrite')
        branches=[];methods=[dict(id='pid_archived_U139',kind='pid')]+selection['selected']
        for job in TEST:
            for model in MODELS:
                for method in methods:
                    name='__'.join([job['id'],method['id'],model['name']]);branches.append(dict(id=name,job=job,method=method,model=model,trace=f'validation/traces/{name}.csv'))
        dump(OUT/'validation/manifest.json',dict(branches=branches,selection_sha256=sha(OUT/'selection.json')))
        execute(branches,'validation',args.workers)
        before=json.loads((OUT/'production_before.json').read_text());after=production_guard()
        dump(OUT/'production_after.json',after)
        changes=[name for name in set(before)|set(after) if before.get(name)!=after.get(name)]
        dump(OUT/'verification.json',dict(production_unchanged=not changes,changed=changes,checked=len(before),branches=len(branches),hardware_commands=False,selection_sha256=sha(OUT/'selection.json')))


if __name__=='__main__':main()
