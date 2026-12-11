"""Offline coupled-rigid-body regression of the horizontal ESO force interface.

Perfect sampled pose/rates, optional synthetic velocity noise, calibrated actuator/rigid-body models, no contact,
no GNSS noise or battery sag. Hidden plant changes are synthetic stress inputs,
not new vehicle measurements. Every method sees the same initial state and input.
"""

import argparse
from collections import deque
from dataclasses import replace
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/tvc_control'))
from tvc_control.config import load_flight,load_gains,load_vehicle_params
from tvc_control.control.controller import TvcController
from tvc_control.control.mathx import quat_normalize,tilt_angle
from tvc_control.control.position import NavigationSample,PositionHold,PositionHoldSettings
from tvc_control.control.types import ControlMode,EstimatedState,Setpoint
from tvc_control.physics.actuators import ActuatorChain
from tvc_control.physics.rigidbody import dynamics,rk4_step


SCENARIOS={
    'nominal':{},
    'mass_cg_inertia':dict(mass_scale=1.08,cg_x_m=.002,inertia_scale=1.15),
    'ring_offset':dict(inner_offset_deg=1.5,outer_offset_deg=-1.),
    'wind_and_delay':dict(wind_n=.35,extra_delay_s=.02),
    'height_step':dict(height_step_m=.4),
    'axial_torque':dict(axial_torque_nm=.002),
    'forward_path':dict(path='forward_2m'),
    'descent':dict(descent_rate_mps=.1),
}


class Wind:
    def __init__(self,force,axial_torque=0.):self.force=force;self.axial_torque=axial_torque
    def wrench(self,t,*args):
        force=self.force if 8.<=t<18. else 0.
        torque=self.axial_torque if 8.<=t<10. else 0.
        return ((force,-.5*force,0.),(0.,0.,torque))


def run(scenario,method,duration,bandwidth=None,velocity_noise=0.,seed=20261209,eso_bandwidths=None):
    values=SCENARIOS[scenario];nominal=load_vehicle_params();gains=load_gains('fast_plus')
    flight=load_flight();settings=dict(flight['attitude_candidates'])
    settings['method_overrides']={k:dict(v) for k,v in settings.get('method_overrides',{}).items()}
    settings['eso_horizontal_enabled']=not method.endswith('_off')
    # Match the learned-state policy across both ESO arms; no adaptation confound.
    settings['eso_horizontal_trim_tau_s']=0.
    if bandwidth is not None:
        settings['eso_horizontal_hz']=bandwidth
        settings['method_overrides'].setdefault('pi_eso',{})['eso_horizontal_hz']=bandwidth
    if eso_bandwidths is not None:
        keys=('eso_bandwidth_hz','eso_axial_hz','eso_horizontal_hz','eso_vertical_hz')
        if len(eso_bandwidths)!=4 or not all(math.isfinite(v)and v>0 for v in eso_bandwidths):
            raise ValueError('four positive ESO bandwidths required')
        for key,value in zip(keys,eso_bandwidths):
            settings[key]=value
            for override in settings['method_overrides'].values():override[key]=value
    ctrl=TvcController(nominal,gains,ControlMode(altitude_hold=True,roll_hold=False),
        attitude_controller=('pi' if method=='pi' else 'lqr_eso' if method.startswith('lqr') else 'pi_eso'),
        candidate_settings=settings)
    scale=values.get('inertia_scale',1.)
    plant=replace(nominal,m=nominal.m*values.get('mass_scale',1.),
        dx=nominal.dx+values.get('cg_x_m',0.),Ix=nominal.Ix*scale,Iy=nominal.Iy*scale,
        Iz=nominal.Iz*scale,Ixy=nominal.Ixy*scale,Ixz=nominal.Ixz*scale,Iyz=nominal.Iyz*scale)
    chain=ActuatorChain(plant,motor_tau_s=settings['motor_tau_s'])
    chain.motor.T=nominal.m*nominal.g
    if method!='pi':
        ctrl.attitude.model.chain.motor.T=nominal.m*nominal.g
        ctrl.attitude.model.active=((0.,0.),nominal.m*nominal.g,0.)
    hold=PositionHold(PositionHoldSettings(**flight['navigation']),gravity_mps2=nominal.g)
    sample=NavigationSample(0.,0.,0.,0.,0.,0.,True,True,True,.3)
    hold.update(sample,0.,False,False);assert hold.request(True)[0]
    state=np.array((0.,0.,1.,0.,0.,0.,1.,0.,0.,0.,0.,0.,0.))
    active=((0.,0.),nominal.m*nominal.g,0.);pending=deque()
    rows=[];auxiliary=[];dt=.001;control_dt=.01;surface=nominal.surface;path_started=False
    delay=settings['transport_delay_s']+values.get('extra_delay_s',0.)
    wind=Wind(values.get('wind_n',0.),values.get('axial_torque_nm',0.));reason='duration_complete'
    rng=np.random.default_rng(seed)
    for k in range(round(duration/dt)):
        t=k*dt
        if k%10==0:
            measured_velocity=state[3:6].copy()
            measured_velocity[:2]+=rng.normal(0.,velocity_noise,2)
            estimate=EstimatedState(tuple(state[:3]),tuple(measured_velocity),tuple(state[6:10]),tuple(state[10:]),t)
            if k%100==0:
                sample=NavigationSample(t,t,*state[:2],*measured_velocity[:2],True,True,True,.3)
            if values.get('path')and t>=8. and not path_started:
                accepted,detail=hold.request_motion(values['path']);assert accepted,detail
                path_started=True
            target=hold.update(sample,t,True,True,dt=control_dt,previous_target=ctrl.applied_pitch_yaw)
            assert target is not None
            height_target=1.+(values.get('height_step_m',0.) if 8.<=t<18. else 0.)
            if 'descent_rate_mps'in values:height_target=1.-min(.6,max(0.,t-8.)*values['descent_rate_mps'])
            command=ctrl.update(estimate,Setpoint(pitch_des=target[0],yaw_des=target[1],z_des=height_target),control_dt,
                horizontal_limit=math.radians(hold.settings.max_tilt_deg),
                horizontal_slew=None if hold.settings.tilt_slew_deg_s is None else math.radians(hold.settings.tilt_slew_deg_s),
                previous_target=ctrl.applied_pitch_yaw)
            hold.reconcile_target(target,ctrl.horizontal_supported_target)
            a,b=((surface.pwm_min+(surface.pwm_max-surface.pwm_min)*u-surface.offset)/surface.scale
                 for u in (command.motor_a,command.motor_b))
            thrust,torque=surface.forward_norm(a,b)
            rings=(command.gimbal_inner_rad+math.radians(values.get('inner_offset_deg',0.)),
                   command.gimbal_outer_rad+math.radians(values.get('outer_offset_deg',0.)))
            pending.append((t+delay,(rings,thrust,torque)))
            rows.append((t,*state[:6],math.degrees(tilt_angle(state[6:10])),
                *np.degrees(ctrl.applied_pitch_yaw),*ctrl.translation_compensation,
                float(command.sat_gimbal),float(command.sat_thrust)))
            auxiliary.append((*hold.commanded_xy,height_target,math.degrees(state[12]),
                math.degrees(command.gimbal_inner_rad),math.degrees(command.gimbal_outer_rad)))
            assert math.hypot(*ctrl.applied_pitch_yaw)<=math.radians(hold.settings.max_tilt_deg)+1e-10
            if not np.isfinite(state).all() or tilt_angle(state[6:10])>math.radians(45.):
                reason='nonfinite_or_tilt_stop';break
        while pending and pending[0][0]<=t+1e-10:_,active=pending.popleft()
        rings,thrust,torque=chain.update(*active,dt)
        state=rk4_step(dynamics,t,state,dt,thrust,rings,plant,torque,wind,chain.gimbal.accel)
        state[6:10]=quat_normalize(state[6:10])
    data=np.asarray(rows);tail=data[data[:,0]>=duration-5.]
    aux=np.asarray(auxiliary);evaluated=data[:,0]>=5.;event=(data[:,0]>=8.)&(data[:,0]<11.)
    tracking=np.linalg.norm(data[:,1:3]-aux[:,:2],axis=1)
    vertical=data[:,3]-aux[:,2]
    angular=settings['eso_bandwidth_hz'];axial=settings['eso_axial_hz'];horizontal=settings['eso_horizontal_hz'];height=settings['eso_vertical_hz']
    if method.startswith('eso'):
        override=settings.get('method_overrides',{}).get('pi_eso',{})
        angular=override.get('eso_bandwidth_hz',angular);axial=override.get('eso_axial_hz',axial)
        horizontal=override.get('eso_horizontal_hz',horizontal);height=override.get('eso_vertical_hz',height)
    result=dict(scenario=scenario,method=method,plant_changes=values,
        bandwidth_hz=None if ctrl.translation_eso is None else float(ctrl.translation_eso.bandwidth_hz[0]),
        velocity_noise_mps=velocity_noise,seed=seed,
        eso_bandwidths_hz=[angular,axial,horizontal,height]if method!='pi'else None,
        end_reason=reason,observed_s=float(data[-1,0]),peak_xy_m=float(np.max(np.linalg.norm(data[:,1:3],axis=1))),
        tail_xy_rms_m=float(np.sqrt(np.mean(np.sum(tail[:,1:3]**2,axis=1)))) if len(tail) else None,
        max_tilt_deg=float(np.max(data[:,7])),height_range_m=[float(np.min(data[:,3])),float(np.max(data[:,3]))],
        max_target_norm_deg=float(np.max(np.linalg.norm(data[:,8:10],axis=1))),
        gimbal_saturation_fraction=float(np.mean(data[:,13])),thrust_saturation_fraction=float(np.mean(data[:,14])),
        xy_tracking_rms_m=float(np.sqrt(np.mean(tracking[evaluated]**2)))if evaluated.any()else None,
        height_tracking_rms_m=float(np.sqrt(np.mean(vertical[evaluated]**2)))if evaluated.any()else None,
        event_height_rms_3s_m=float(np.sqrt(np.mean(vertical[event]**2)))if event.any()else None,
        axial_rate_rms_dps=float(np.sqrt(np.mean(aux[evaluated,3]**2)))if evaluated.any()else None,
        ring_command_rate_rms_dps=float(np.sqrt(np.mean(np.sum(np.diff(aux[:,4:6],axis=0)**2,axis=1))))/control_dt)
    # Existing columns stay in their original positions; append reference/axial/ring data.
    data=np.column_stack((data,aux))
    return result,data


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,default=ROOT/'out/eso_fix_20261209/coupled')
    parser.add_argument('--duration',type=float,default=30.)
    parser.add_argument('--bandwidth',type=float)
    parser.add_argument('--eso-bandwidths',nargs=4,type=float,metavar=('LATERAL','AXIAL','XY','Z'))
    parser.add_argument('--velocity-noise',type=float,default=0.)
    parser.add_argument('--seed',type=int,default=20261209)
    parser.add_argument('--methods',nargs='+',choices=('pi','eso_xy_off','eso_xy_on','lqr_xy_off','lqr_xy_on'),
                        default=('pi','eso_xy_off','eso_xy_on','lqr_xy_off','lqr_xy_on'))
    parser.add_argument('--scenarios',nargs='+',choices=tuple(SCENARIOS),default=tuple(SCENARIOS))
    args=parser.parse_args();out=args.out
    if out.is_symlink() or not out.resolve().is_relative_to(ROOT):raise ValueError(out)
    out.mkdir(parents=True,exist_ok=True)
    sources=[Path(__file__),ROOT/'src/tvc_control/tvc_control/settings/flight.yaml',
             ROOT/'src/tvc_control/tvc_control/settings/vehicle.yaml',ROOT/'src/tvc_control/tvc_control/settings/gains.yaml']
    sources+=sorted((ROOT/'src/tvc_control/tvc_control/control').glob('*.py'))
    sources+=sorted((ROOT/'src/tvc_control/tvc_control/physics').glob('*.py'))
    provenance=[dict(path=str(p.relative_to(ROOT)),sha256=hashlib.sha256(p.read_bytes()).hexdigest())
                for p in sources if p.is_file() and not p.is_symlink()]
    (out/'provenance.json').write_bytes((json.dumps(provenance,indent=2)+'\n').encode())
    rows=[];arrays={}
    for scenario in args.scenarios:
        for method in args.methods:
            row,data=run(scenario,method,args.duration,args.bandwidth,args.velocity_noise,args.seed,args.eso_bandwidths);rows.append(row)
            arrays[scenario+'__'+method]=data
            print(json.dumps(row),flush=True)
            (out/'metrics.json').write_bytes((json.dumps(dict(scope=__doc__,columns='time x y z vx vy vz tilt pitch_target yaw_target comp_x comp_y comp_z sat_gimbal sat_thrust ref_x ref_y ref_z axial_rate_dps ring_inner_deg ring_outer_deg'.split(),results=rows),indent=2)+'\n').encode())
    np.savez_compressed(out/'traces.npz',**arrays)


if __name__=='__main__':main()
