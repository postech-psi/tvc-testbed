"""Research-only physical setups and a shared closed-loop attitude assay.

No flight entry point. Payload bookkeeping is consistent; actuator changes are
declared uncertainty hypotheses, not newly measured hardware properties.
"""
from __future__ import annotations

from collections import deque
import copy
import math
from pathlib import Path
import time

import numpy as np
import pandas as pd

from studies.attitude_learning.flight_domain import experiment as prior
from studies.attitude_learning.flight_domain.effective_allocation import make_controller as prior_controller
from studies.attitude_learning.controllers import inertia_tensor
from tvc_control.control.mathx import euler_to_quat,quat_to_euler,attitude_error

ROOT=prior.ROOT
OUT=ROOT/'out/attitude_learning/adaptive_setups'
DT=.01
_CONTEXT=None


def context():
    global _CONTEXT
    if _CONTEXT is None:_CONTEXT=prior.model_api.load_run('U139')
    return _CONTEXT


def payload_params(params,mass_kg,location_m):
    """Point mass located relative to original CG; shift inertia and pivot.

    Gravity acts through the new CG. No duplicate m*g*r body torque is added.
    """
    p=copy.deepcopy(params);m=float(mass_kg);r=np.asarray(location_m,dtype=float)
    if m<0 or r.shape!=(3,) or not np.isfinite(r).all():raise ValueError('Invalid payload')
    total=p.m+m;shift=m*r/total
    inertia=inertia_tensor(p)+m*(np.dot(r,r)*np.eye(3)-np.outer(r,r))
    inertia-=total*(np.dot(shift,shift)*np.eye(3)-np.outer(shift,shift))
    p.m=total;p.dx-=shift[0];p.dy-=shift[1];p.L+=shift[2]
    p.Ix,p.Iy,p.Iz=np.diag(inertia);p.Ixy=inertia[0,1];p.Ixz=inertia[0,2];p.Iyz=inertia[1,2]
    return p


def parameters(task,nominal=False):
    original=context()['p']
    plant=payload_params(original,task.get('payload_kg',0.),task.get('payload_position_m',[0.,0.,0.]))
    belief=copy.deepcopy(plant)
    # We give mass/inertia to every method. Unknown location's lateral trim and
    # effective moment gain are what the adaptive setup must infer from motion.
    belief.dx=original.dx;belief.dy=original.dy
    plant.L*=task.get('effectiveness',1.)
    plant.gimbal_deadtime_s=task.get('servo_delay_s',original.gimbal_deadtime_s)
    if nominal:plant=copy.deepcopy(belief)
    return belief,plant


def motion(t,task):
    start=task.get('motion_start_s',2.);duration=task.get('motion_duration_s',8.)
    s=(t-start)/duration
    if not 0.<s<1.:return np.zeros(2)
    envelope=math.sin(math.pi*s)**2
    phase=task.get('phase',0.);amp=math.radians(task.get('amplitude_deg',3.))
    return amp*envelope*np.array([math.sin(2*math.pi*s+phase)+.2*math.sin(4*math.pi*s),
                                  .8*math.sin(4*math.pi*s-phase)])


class Pulse:
    def __init__(self,task):self.task=task
    def wrench(self,t,*args):
        amplitude=self.task.get('pulse_Nm',0.)
        start=self.task.get('pulse_start_s',8.)
        phase=self.task.get('pulse_angle',.4)
        active=start<=t<start+.15
        return (0.,0.,0.),(amplitude*math.cos(phase)*active,amplitude*math.sin(phase)*active,0.)


def controller(task,method,params):
    att=prior.baseline_attitude(context());att.p=copy.deepcopy(params)
    gains=method.get('gains',{})
    for pid in (att.pid_pitch_angle,att.pid_yaw_angle):pid.kp=gains.get('angle_p',pid.kp)
    for pid in (att.pid_pitch_rate,att.pid_yaw_rate):pid.kp=gains.get('rate_p',pid.kp)
    config=dict(method.get('config',{}));kind=method['kind']
    if kind.startswith('mpc_'):
        from .mpc import make_controller
        return make_controller(att,kind,config=config,warmup_s=.5)
    if kind.startswith('param_'):
        from .controllers import make_controller
        if kind=='param_oracle':
            _,plant=parameters(task)
            config['oracle_parameters']=[plant.L/params.L,plant.dx,plant.dy]
        return make_controller(att,kind,config=config,warmup_s=.5)
    return prior_controller(att,kind,config=config,warmup_s=.5)


def run_trial(task,method,correction=None,*,noise_seed=None,nominal=False,save=None):
    """Only measured q/rates plus own commands enter controllers or ILC data.

    Truth angles/ring motion are scored/logged separately. The reference-offset
    learner never receives those hidden values. Translation is propagated but
    no altitude/contact controller is claimed by this attitude-only experiment.
    """
    belief,plant=parameters(task,nominal)
    att=controller(task,method,belief)
    chain=prior.model_api.base.make_chain(plant,context()['vehicle'])
    chain.motor.tau_s*=1. if nominal else task.get('motor_tau_scale',1.)
    times=np.arange(round(task.get('duration_s',12.)/DT)+1)*DT
    if correction is None:correction=np.zeros((len(times),2))
    correction=np.asarray(correction)
    if correction.shape!=(len(times),2) or not np.isfinite(correction).all():raise ValueError('Invalid planned correction')
    if np.max(np.abs(correction))>math.radians(2.)+1e-10:raise ValueError('Reference correction exceeds declared bound')
    if hasattr(att,'set_reference_provider'):
        att.set_reference_provider(lambda future_t:motion(future_t,task)+np.array([
            np.interp(future_t,times,correction[:,axis]) for axis in range(2)]))
    x=np.zeros(13);x[2]=1.;x[6]=1.
    if not nominal:
        x[6:10]=euler_to_quat(*np.radians(task.get('initial_tilt_deg',[0.,0.])),0.)
    pending=deque([(-math.inf,((0.,0.),plant.m*plant.g,0.))])
    rng=np.random.default_rng(task['seed'] if noise_seed is None else noise_seed)
    rows=[];runtimes=[];stop='window_end';env=Pulse({} if nominal else task)
    for k,t in enumerate(times):
        reference=motion(t,task);command_reference=reference+correction[k]
        voltage=task.get('voltage',10.3)-task.get('voltage_drop',.10)*t/times[-1]
        thrust=belief.m*belief.g*(task.get('thrust_ratio',1.18)+task.get('thrust_amplitude',.025)*math.sin(.8*t))
        thrust=float(min(thrust,belief.T_max))
        gyro_sigma=0. if nominal else task.get('gyro_noise_dps',.5)
        omega=x[10:13]+np.radians(rng.normal(0.,gyro_sigma,3))
        # Attitude noise is an explicit hypothesis, not a newly identified EKF model.
        true_angles=np.array(quat_to_euler(x[6:10]))
        angle_sigma=0. if nominal else task.get('attitude_noise_deg',.03)
        measured_angles=true_angles+np.radians(rng.normal(0.,angle_sigma,3))
        q=euler_to_quat(*measured_angles)
        att.set_context(thrust=thrust,voltage=voltage,dt=DT,reference=tuple(command_reference))
        if hasattr(att,'set_adaptation_enabled'):
            att.set_adaptation_enabled(t<task.get('adapt_until_s',math.inf))
        started=time.perf_counter()
        rings=att.update(q,tuple(omega),*map(float,command_reference),thrust,DT,roll_hold=False)
        runtimes.append(time.perf_counter()-started)
        alloc=att.last_alloc
        tilt=math.degrees(math.acos(float(np.clip(1-2*(x[7]**2+x[8]**2),-1,1))))
        point=math.degrees(prior.model_api.pointing_error(x[6:10][None,:],np.array(euler_to_quat(*reference,0.))[None,:])[0])
        row=dict(t_s=t,goal_x_rad=reference[0],goal_y_rad=reference[1],
            measured_x_rad=measured_angles[0],measured_y_rad=measured_angles[1],
            true_x_rad=true_angles[0],true_y_rad=true_angles[1],
            pos_x_m=x[0],pos_y_m=x[1],pos_z_m=x[2],vx_m_s=x[3],vy_m_s=x[4],vz_m_s=x[5],
            correction_x_rad=correction[k,0],correction_y_rad=correction[k,1],
            pointing_error_deg=point,tilt_deg=tilt,inner_deg=math.degrees(rings[0]),outer_deg=math.degrees(rings[1]),
            thrust_N=alloc.T_cmd,voltage_V=voltage,saturation=int(alloc.gimbal_saturated),
            wx_dps=math.degrees(x[10]),wy_dps=math.degrees(x[11]),motor_a=alloc.u_a,motor_b=alloc.u_b)
        d=att.diagnostics
        for key in ('parameter_estimate','parameter_information_eigenvalues','parameter_updates'):
            if key in d:row[key]=np.asarray(d[key]).tolist()
        for key in ('mpc_solve_status','mpc_solver_failures','mpc_solve_ms'):
            if key in d:row[key]=d[key]
        rows.append(row)
        if tilt>=45. or not np.isfinite(x).all():stop='tilt45_domain';break
        if k==len(times)-1:break
        cmd=prior.model_api.base.command(belief,(alloc.u_a,alloc.u_b),rings,voltage,'voltage')
        x=prior.model_api.base.advance(x,chain,pending,t,DT,cmd,.013,plant,env)
    frame=pd.DataFrame(rows);frame.attrs['stop_reason']=stop
    start=task.get('score_start_s',task.get('motion_start_s',2.));end=times[-1]
    segment=frame[frame.t_s>=start]
    area=float(np.trapezoid(segment.pointing_error_deg**2,segment.t_s)) if len(segment)>1 else 0.
    elapsed=max(0.,float(segment.t_s.iloc[-1])-start) if len(segment) else 0.
    score=math.sqrt((area+45**2*max(0.,end-start-elapsed))/(end-start))
    metric=dict(task=task['id'],method=method['id'],kind=method['kind'],noise_seed=task['seed'] if noise_seed is None else noise_seed,
        stop_reason=stop,rms_error_deg=score,mean_error_deg=float(segment.pointing_error_deg.mean()),
        max_error_deg=float(segment.pointing_error_deg.max()),peak_tilt_deg=float(frame.tilt_deg.max()),
        saturation_fraction=float(segment.saturation.mean()),max_reference_correction_deg=float(np.degrees(np.max(np.abs(correction)))))
    metric['update_p99_ms']=1000*float(np.quantile(runtimes,.99))
    if save:
        path=Path(save);path.parent.mkdir(parents=True,exist_ok=True);frame.to_csv(path,index=False,lineterminator='\n')
    return frame,metric


def worker(item):
    return run_trial(**item)
