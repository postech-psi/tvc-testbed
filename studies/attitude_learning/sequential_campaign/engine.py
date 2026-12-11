"""Common calibrated full-loop plant and causal interface for all five tracks.

The November6 flight snapshot supplies measured states and past memories.
Expanded authority and all post-origin continuations are explicit hypotheses.
Nothing in this module connects to hardware or edits production sources.
"""
from __future__ import annotations
from collections import deque
import copy
from dataclasses import replace
import math
import json
from pathlib import Path
import time
from types import SimpleNamespace
import numpy as np
import pandas as pd

from studies.attitude_learning.paper_reproduction.bootstrap import api,base,production_guard,FROZEN
from studies.attitude_learning.paper_reproduction import runner as archive
from studies.attitude_learning.paper_reproduction.common import ROOT,make_spec,dump,sha
from tvc_control.control.controller import TvcController
from tvc_control.control.allocation import motor_setpoint,Allocation
from tvc_control.control.mathx import quat_to_rotmat,quat_to_euler
from .horizontal_ff import HorizontalFeedforward
from .vertical_ff import AltitudeFeedforward
from .tasks import reference,learning_acceleration
from .timing import PredictiveTiming

OUT=ROOT/'out/attitude_learning/sequential_campaign_20261114'
DEFAULT_GAINS=dict(angle_p=2.25,rate_p=9.,rate_i=4.8)
LIMITS=[
 dict(id='historical',cap_fraction=1.25,motor_max=.9,inner_min_deg=-6.98),
 dict(id='pwm_full',cap_fraction=1.25,motor_max=1.,inner_min_deg=-6.98),
 dict(id='thrust_150',cap_fraction=1.50,motor_max=.9,inner_min_deg=-6.98),
 dict(id='thrust_pwm',cap_fraction=1.50,motor_max=1.,inner_min_deg=-6.98),
 dict(id='inner_15',cap_fraction=1.25,motor_max=.9,inner_min_deg=-15.),
 dict(id='expanded',cap_fraction=1.50,motor_max=1.,inner_min_deg=-15.)]
DEV=copy.deepcopy(archive.DEV)
TEST=copy.deepcopy(archive.TEST)
TEST+=[dict(TEST[-1],id='U139_strong_unobserved6s',duration=6.,role='unobserved_continuation')]
MODELS=copy.deepcopy(archive.MODELS)
_CASES={}


def allocation(p,u):
    motors=motor_setpoint(u[2],u[3],p)[:2]
    return Allocation(delta_cmd=tuple(u[:2]),T_cmd=float(u[2]),tau_p=float(u[3]),u_a=motors[0],u_b=motors[1])


def configure_gains(inner,gains):
    values=dict(DEFAULT_GAINS,**(gains or {}))
    inner.gains=replace(inner.gains,kp_angle=values['angle_p'],kp_rate=values['rate_p'],ki_rate=values['rate_i'])
    for name in ['pid_pitch_angle','pid_yaw_angle']:getattr(inner,name).kp=values['angle_p']
    for name in ['pid_pitch_rate','pid_yaw_rate']:
        pid=getattr(inner,name);old=pid.ki*pid.integral
        pid.kp=values['rate_p'];pid.ki=values['rate_i'];pid.integral=old/pid.ki if pid.ki else 0.
        pid.i_limit=3./abs(pid.ki) if pid.ki else 0.
    inner.integral_limit_rad_s2=(3.,3.)
    return inner


def quiet_case(job):
    ctx=archive.validation_context()
    a=int(np.argmin(np.abs(ctx['d'].arm_s.to_numpy()-77.)))
    if a not in ctx['snapshots']:
        api.prepare_run(ctx,[j['origin'] for j in TEST]+[77.])
    flight,chain,pending=copy.deepcopy(ctx['snapshots'][a]);d=ctx['d'];row=d.iloc[a];start=int(np.searchsorted(d.arm_s,row.arm_s-3.))
    offset=np.array([*flight.position_hold.reference_xy,float(flight.sequence.ground_z)])
    x=ctx['x'][a].copy();x[:3]=[0.,0.,float(job.get('initial_height',job.get('height',1.2)))];x[3:6]=0.
    if 'path' in job:
        from .tasks import reference
        initial=reference(job['path'],0.);x[:3]=initial['position'];x[3:6]=initial['velocity']
    prefix=ctx['x'][start:a].copy();prefix[:,:3]-=offset
    reference=np.r_[x[:3],np.zeros(3),1.,np.zeros(6)]
    return dict(ctx=ctx,p=ctx['p'],spec=make_spec(ctx),chain=chain,pending=pending,x=x,ref=reference,
        offset=offset,flight=flight,inner=copy.deepcopy(flight.controller.attitude),voltage=float(job.get('voltage',row.battery_V)),
        throttle=float(row.throttle),stick_right=0.,stick_forward=0.,previous=archive.actuator_command(ctx['p'],d.iloc[a-1]),
        origin=float(row.arm_s),force=np.asarray(ctx['force_world']),delay=ctx['delay'],prefix_x=prefix,
        prefix_u=np.array([archive.actuator_command(ctx['p'],r) for r in d.iloc[start:a].itertuples()]),
        prefix_t=d.arm_s.to_numpy()[start:a],origin_index=a,
        observed_origin=np.r_[ctx['x'][a,:3]-offset,ctx['x'][a,3:]],synthetic=True)


def prepare_case(job,limits):
    key=(job['id'],job.get('voltage'),job.get('height'),job.get('initial_height'),
         json.dumps(job.get('path'),sort_keys=True))
    if key not in _CASES:
        case=quiet_case(job) if job.get('synthetic') else archive.prepare_case(job)
        if job['role']=='development':
            # Use the real experimental PI/antiwindup class, unlike the old
            # paper study's plain developmental AttitudeController.
            p=case['p'];inner=TvcController(p,base.load_gains('fast_plus',base.RUN/'settings/gains.yaml')).attitude
            configure_gains(inner,DEFAULT_GAINS)
            d=case['ctx']['d'];a=case['origin_index'];start=a-len(case['prefix_t'])
            for i in range(start,a):
                rr=d.iloc[i];xx=case['ctx']['x'][i];target=np.radians([rr.reconstructed_pitch_target_deg,rr.reconstructed_yaw_target_deg])
                inner.update(tuple(xx[6:10]),tuple(xx[10:13]),*target,float(rr.thrust_N),float(rr.dt_s),roll_hold=False)
            inner.last_alloc=allocation(p,case['previous']);case['inner']=inner
            # Standardized development is now a closed XY/height recovery,
            # not constant-thrust attitude flight that can simply fall out of
            # its ground domain before a gain comparison becomes informative.
            cfg=base.load_flight(base.RUN/'settings/flight.yaml')
            flight=base.FlightController(p,base.load_gains('fast_plus',base.RUN/'settings/gains.yaml'),
                base.load_flight_profile(cfg,vertical='stick'),
                position_hold_settings=base.PositionHoldSettings(**cfg['navigation']),
                altitude_hold_settings=base.AltitudeHoldSettings(**cfg['altitude_hold']),
                **dict(cfg['control'],pilot_lean_supported=True))
            flight.controller.attitude=inner;flight.sequence.phase='fly'
            flight.sequence.ground_z=float(case['offset'][2]);flight.sequence.ground_reference_valid=True
            flight.sequence._ground_reset_counter=0;flight.sequence._has_flown=True
            flight._altitude_enabled=True;flight._altitude_target=.8
            flight._altitude_throttle=case['throttle'];flight._controlling=True
            flight._commanded_n=float(case['previous'][2]);flight._commanded_motor=float(np.mean(motor_setpoint(case['previous'][2],case['previous'][3],p)[:2]))
            flight.position_hold.reference_xy=tuple(case['offset'][:2]);flight.position_hold.enabled=True
            flight.position_hold.valid=True;flight.position_hold._armed=True
            flight.controller._delta_cmd=tuple(case['previous'][:2])
            altitude=flight.controller.altitude;projection=float(np.asarray(quat_to_rotmat(tuple(case['x'][6:10])))[2]@np.array(base.dynamics.__globals__['thrust_axis'](case['previous'][:2])))
            altitude.pid_vz.integral=((case['previous'][2]*projection)/p.m-p.g)/altitude.pid_vz.ki if altitude.pid_vz.ki else 0.
            case['flight']=flight
            force=np.asarray(api.BASE_BIAS['force_world_N'],dtype=float)
            frame=json.loads((ROOT/'out/u135_review/navigation/evidence.json').read_text())['transfer_from_U139']['row_matrix']
            force[:2]=force[:2]@np.asarray(frame);case['force']=force
        _CASES[key]=copy.deepcopy(case)
    case=copy.deepcopy(_CASES[key]);p=copy.deepcopy(case['p'])
    p.gimbal_axes['inner'].min_deg=float(limits['inner_min_deg'])
    case['p']=p;case['chain'].gimbal.p=p;case['inner'].p=p
    if case['flight'] is not None:
        flight=case['flight'];flight.p=p;flight.controller.p=p
        flight.controller.altitude.p=p;flight.controller.attitude=case['inner']
        flight.sequence.p=replace(flight.sequence.p,cap_fraction=limits['cap_fraction'])
        flight.sequence.cap_n=min(p.T_max,p.m*p.g*limits['cap_fraction'])
    spec=make_spec(dict(p=p,vehicle=case['ctx']['vehicle']))
    spec.update(thrust_max=min(p.T_max,p.m*p.g*limits['cap_fraction']),motor_max=limits['motor_max'],
        voltage=case['voltage'],voltage_V=case['voltage'],servo_natural_hz=list(p.delta_natural_hz),
        servo_damping=list(p.delta_damping),reaction_inertia=list(p.delta_reaction_inertia),transport_delay=case['delay'])
    case['spec']=spec
    return case


def mapped_command(p,motors,rings,voltage,motor_max):
    a,b=np.clip(motors,0.,motor_max)
    thrust,torque=p.surface.forward_norm(2*a-1,2*b-1)
    if thrust>0 and np.isfinite(voltage):thrust=base.VOLTAGE.thrust(thrust,1000+1000*a,1000+1000*b,voltage,anchor='grid')
    return tuple(rings),max(0.,float(thrust)),float(torque)


def make_inner(inner,method,case):
    kind=method['kind'];p=case['p'];limit=case['spec']['motor_max']
    if kind=='pid':return inner
    if kind=='reactive':
        from studies.attitude_learning.flight_domain.effective_allocation import make_controller
        config=dict(method.get('config',{}),motor_limit=limit)
        result=make_controller(inner,method['controller'],config=config,warmup_s=0.,model_path=method.get('model_path'))
    elif kind=='mpc_inner':
        from studies.attitude_learning.adaptive_setups.mpc import make_controller
        result=make_controller(inner,method.get('controller','mpc_offset'),config=method.get('config',{}),warmup_s=0.)
    else:raise ValueError(kind)
    current=result
    while 'controller' in current.__dict__:current=current.__dict__['controller']
    previous=allocation(p,case['prefix_u'][0])
    for k in range(1,len(case['prefix_t'])):
        dt=float(case['prefix_t'][k]-case['prefix_t'][k-1]);x=case['prefix_x'][k]
        u=case['prefix_u'][k-1]
        if hasattr(current,'set_context'):current.set_context(thrust=u[2],voltage=case['voltage'],dt=dt,reference=(0.,0.))
        if hasattr(current,'observe'):current.observe(x[6:10],x[10:13],dt,previous_allocation=previous,voltage=case['voltage'])
        elif hasattr(current,'observer'):
            diagnostic=current.observer.observe(x[6:10],x[10:13],dt,previous,thrust=u[2],voltage=case['voltage'])
            current.eso.update(x[10:13],diagnostic['interval_nominal_acceleration'],dt)
        previous=allocation(p,case['prefix_u'][k])
    previous=allocation(p,case['previous'])
    # These inner controllers observe inside update(). The first k0 update
    # consumes the final prefix-to-origin interval once; an explicit origin
    # observation here would count that same sample twice.
    if hasattr(current,'set_previous_allocation'):current.set_previous_allocation(previous)
    if '_previous' in current.__dict__:current._previous=previous
    if '_history' in current.__dict__:
        current._history=deque((float(t-case['prefix_t'][0]),u[:2].copy()) for t,u in zip(case['prefix_t'],case['prefix_u']))
        current.time=case['origin']-case['prefix_t'][0]
    current.inner.last_alloc=previous
    if hasattr(current,'observer'):current.observer.motor_limit=limit
    return result


class InnerAdapter:
    def __init__(self,inner,baseline,case,method):
        self.inner=inner;self.baseline=baseline;self.case=case;self.method=method;self.first=True
        self.reference=np.zeros(2)
    def __getattr__(self,name):return getattr(self.inner,name)
    def update(self,q,w,pitch,yaw,T,dt,*args,**kwargs):
        self.reference=np.array([pitch,yaw])
        if hasattr(self.inner,'set_context'):self.inner.set_context(thrust=T,voltage=self.case['voltage'],dt=dt,reference=(pitch,yaw))
        if self.first:
            # Advance the candidate's actual PID/filter state once too. Merely
            # copying its last allocation would skip the common first step.
            candidate_output=self.inner.update(q,w,pitch,yaw,T,dt,*args,**kwargs)
            output=self.baseline.update(q,w,pitch,yaw,T,dt,*args,**kwargs)
            copied=copy.deepcopy(self.baseline.last_alloc)
            root=self.inner
            while 'controller' in getattr(root,'__dict__',{}):root=root.__dict__['controller']
            target=root.inner if 'inner' in root.__dict__ else root
            target.last_alloc=copied
            if hasattr(root,'set_previous_allocation'):root.set_previous_allocation(copied)
            if '_previous' in root.__dict__:root._previous=copied
            self.first=False;return output
        return self.inner.update(q,w,pitch,yaw,T,dt,*args,**kwargs)


def run(job,method,limits,model,save=None):
    case=prepare_case(job,limits);p=case['p'];spec=case['spec'];x=case['x'].copy();ref=case['ref'].copy()
    inner=configure_gains(case['inner'],method.get('gains'));baseline=copy.deepcopy(inner);flight=case['flight']
    direct=None;kind=method['kind']
    if kind in ['linsen','spannagl']:
        direct=archive.factory(method,spec);archive.warm(direct,case)
    elif kind=='actuator_nmpc':
        from .predictive import ActuatorAwareNMPC
        direct=ActuatorAwareNMPC(spec,method.get('config',{}));archive.warm(direct,case)
    else:inner=make_inner(inner,method,case)
    latency=float(method.get('compute_latency_s',0.))
    if kind=='mpc_inner':
        inner.compute_latency_s=latency
    timing=None
    if direct is not None:
        period=direct.dt if kind=='spannagl' else direct.period
        initial=direct.last if kind=='spannagl' else case['previous']
        timing=PredictiveTiming(direct,period,latency,initial)
    if direct is not None and job.get('synthetic'):
        if hasattr(direct,'observer') and hasattr(direct.observer,'z'):direct.observer.z[:13]=x
        if hasattr(direct,'filter') and hasattr(direct.filter,'mean'):direct.filter.mean[:13]=x
        if hasattr(direct,'synchronize'):direct.synchronize(x,case['previous'])
    adapter=InnerAdapter(inner,baseline,case,method)
    if flight is not None:flight.controller.attitude=adapter
    horizontal=altitude=None
    if 'path' in job and (method.get('acceleration_ff') or 'ilc_coefficients' in method):
        horizontal=HorizontalFeedforward(flight.position_hold,p.g)
        flight.position_hold=horizontal
        altitude=AltitudeFeedforward(flight.controller.altitude)
        flight.controller.altitude=altitude
    plant=copy.deepcopy(p);plant.L*=float(model.get('lever_scale',1.))
    if 'servo_delay_s' in job:
        from studies.attitude_learning.research_selection.full_loop import change_plant_delay
        change_plant_delay(case['ctx'],case['chain'],plant,case['origin_index'],float(job['servo_delay_s']))
    env=base.ConstantWrench(case['force'],model['moment_body_Nm']);foot=archive.feet(case['ctx']['vehicle'])
    previous=case['previous'].copy();last_x=x.copy();prev_t=0.;rows=[];reason='window_end'
    dt=.01;n=math.ceil(job['duration']/dt)
    for k in range(n+1):
        t=min(k*dt,job['duration']);h=min(dt,max(0.,job['duration']-t));now=case['origin']+t
        if 'path' in job:
            desired=reference(job['path'],t);ref[:3]=desired['position'];ref[3:6]=desired['velocity']
            if horizontal is not None:
                acceleration=np.zeros(3)
                if method.get('acceleration_ff'):
                    acceleration[:]=desired['acceleration']
                if 'ilc_coefficients' in method:
                    acceleration+=learning_acceleration(t,job['path'],method['ilc_coefficients'])
                horizontal.velocity=desired['velocity'][:2] if method.get('velocity_ff') else (0.,0.)
                horizontal.acceleration=acceleration[:2]
                altitude.reference_velocity=float(desired['velocity'][2]) if method.get('velocity_ff') else 0.
                altitude.reference_acceleration=float(acceleration[2])
        started=time.perf_counter()
        if direct is not None and k:direct.observe(last_x,x,previous,t-prev_t)
        if direct is None or k==0:
            if flight is None:
                rings=adapter.update(tuple(x[6:10]),tuple(x[10:13]),0.,0.,previous[2],dt,roll_hold=False)
                alloc=inner.last_alloc;u=np.r_[rings,alloc.T_cmd,alloc.tau_p]
            else:
                state=x.copy();state[:3]+=case['offset']
                flight.position_hold.reference_xy=tuple(ref[:2]+case['offset'][:2]);flight.position_hold.motion.target_xy=None
                flight._altitude_target=float(ref[2])
                rr=SimpleNamespace(arm_s=now,dt_s=dt,throttle=case['throttle'],stick_right=case['stick_right'],stick_forward=case['stick_forward'])
                cmd=base.control_step(flight,state,rr,None,observed=False)
                u=np.array([cmd.gimbal_inner_rad,cmd.gimbal_outer_rad,cmd.thrust_n,cmd.tau_p_nm])
                if k==0 and direct is not None:inner=copy.deepcopy(baseline)
        else:
            output=timing.command(x,ref,t)
            if isinstance(output,dict):
                angles=quat_to_euler(tuple(output['q']))
                rings=inner.update(tuple(x[6:10]),tuple(x[10:13]),angles[0],angles[1],float(output['thrust']),dt,roll_des=angles[2],roll_hold=False)
                alloc=inner.last_alloc;u=np.r_[rings,alloc.T_cmd,alloc.tau_p]
            else:u=np.array(output,dtype=float)
        u[:2]=np.clip(u[:2],p.delta_min,p.delta_max);u[2]=np.clip(u[2],0.,spec['thrust_max']);u[3]=np.clip(u[3],-spec['torque_max'],spec['torque_max'])
        motors=np.clip(motor_setpoint(u[2],u[3],p)[:2],0.,limits['motor_max'])
        T,tau=p.surface.forward_norm(2*motors[0]-1,2*motors[1]-1);applied=np.r_[u[:2],T,tau]
        if direct is not None and hasattr(direct,'set_previous'):direct.set_previous(applied)
        runtime=1000*(time.perf_counter()-started)
        R=np.asarray(quat_to_rotmat(tuple(x[6:10])));tilt=math.degrees(math.acos(np.clip(R[2,2],-1.,1.)))
        clearance=float(x[2]+np.min((R@foot.T)[2])-np.min(foot[:,2]))
        diagnostics=getattr(direct if direct is not None else inner,'diagnostics',{})
        solve_attempted=timing.attempted if timing is not None else diagnostics.get('mpc_solve_attempted',False)
        deadline_ms=10.
        if solve_attempted:
            deadline_ms=timing.period_ms if timing is not None else 1000.*inner.config['solve_period_s']
        sat=bool(np.any(np.abs(u[:2]-p.delta_min)<math.radians(.05)) or np.any(np.abs(u[:2]-p.delta_max)<math.radians(.05)))
        rows.append(dict(t_s=t,arm_s=now,**dict(zip(api.STATE_COLUMNS,x)),target_x=float(ref[0]),target_y=float(ref[1]),target_z=float(ref[2]),
            xy_error_m=float(np.linalg.norm(x[:2]-ref[:2])),height_error_m=float(x[2]-ref[2]),height_m=float(x[2]),tilt_deg=tilt,
            clearance_m=clearance,speed_mps=float(np.linalg.norm(x[3:5])),lateral_rate_dps=float(np.degrees(np.linalg.norm(x[10:12]))),
            inner_deg=math.degrees(u[0]),outer_deg=math.degrees(u[1]),thrust_N=float(T),tau_Nm=float(tau),
            motor_a=float(motors[0]),motor_b=float(motors[1]),sat_gimbal=sat,sat_thrust=bool(u[2]>=spec['thrust_max']-1e-4 or max(motors)>=limits['motor_max']-1e-5),
            command_step_deg=float(np.degrees(np.max(np.abs(u[:2]-previous[:2])))),update_ms=runtime,
            lean_pitch_deg=math.degrees(adapter.reference[0]),lean_yaw_deg=math.degrees(adapter.reference[1]),
            solve_attempted=solve_attempted,deadline_ms=deadline_ms,deadline_miss=runtime>deadline_ms,
            solver_failures=int(diagnostics.get('failures',diagnostics.get('solver_failures',diagnostics.get('mpc_solver_failures',0)))),
            solves=int(diagnostics.get('solves',diagnostics.get('total_solves',diagnostics.get('mpc_solve_count',0)))),
            solver_status=str(diagnostics.get('status',diagnostics.get('mpc_solve_status','none')))))
        if not np.isfinite(x).all():reason='nonfinite_domain';break
        if tilt>=45.:reason='tilt45_domain';break
        if clearance<=0.:reason='ground_proxy_domain';break
        if h<=0.:break
        last_x=x.copy();command=mapped_command(p,motors,u[:2],case['voltage'],limits['motor_max'])
        x=base.advance(x,case['chain'],case['pending'],now,h,command,case['delay'],plant,env)
        previous=applied;prev_t=t
    trace=pd.DataFrame(rows);metric=archive.score(trace,job['duration'],reason)
    solves=trace[trace.solve_attempted]
    metric.update(solve_updates=len(solves),solve_deadline_misses=int(solves.deadline_miss.sum()),
                  solve_update_p99_ms=float(solves.update_ms.quantile(.99)) if len(solves) else 0.)
    metric.update(job=job['id'],role=job['role'],event=job.get('event','synthetic'),method=method['id'],model=model['name'],limits=limits['id'],
                  origin=case['origin'],voltage=case['voltage'],max_motor=float(trace[['motor_a','motor_b']].to_numpy().max()),
                  min_inner_deg=float(trace.inner_deg.min()),max_thrust_N=float(trace.thrust_N.max()),peak_lateral_rate_dps=float(trace.lateral_rate_dps.max()))
    if save:
        path=Path(save);path.parent.mkdir(parents=True,exist_ok=True);trace.to_csv(path,index=False,lineterminator='\n')
    return trace,metric
