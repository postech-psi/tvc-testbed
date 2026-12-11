"""Bandwidth replay on fixed recorded flight trajectories; no counterfactual flight.

Reconstruct the causal actuator model from each run's archived settings/commands.
Compare production RateESO bandwidths using conditional future rate increments,
high-frequency activity and instantaneous force-target limits on identical samples.
Future recorded nominal forcing is used only to form scoring labels, never estimates.
"""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
from scipy.signal import welch
import yaml

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src/tvc_control'),str(ROOT/'tools/analysis')]
from tvc_control.config import load_vehicle_params
from tvc_control.control.actuator_observer import ActuatorObserver,RateESO
from tvc_control.control.attitude_candidates import CandidateSettings
from tvc_control.control.mathx import euler_to_quat,quat_to_rotmat,thrust_axis
from tvc_control.control.translation import horizontal_target,limit_target,force_lean
import labmeeting_flights_20261209 as old
from flight_reanalysis_20261209 import RECENT_SUFFIXES

ARCHIVE=ROOT/'out/flight_reanalysis_20261209'
OUT=ROOT/'out/eso_bandwidth_real_20261209'
FREQUENCIES=np.array((.25,.3,.5,.75,1.,1.5,2.,3.,4.,5.))
GROUPS={'angular_xy':(0,1),'angular_z':(2,),'horizontal':(3,4),'vertical':(5,)}
HORIZONS=(.1,.25,.5)
WARMUP=5.
PREP_REVISION=3
NUMERIC='stamp_s dt_s state_age_s thrust_N tau_p_Nm gimbal_inner_deg gimbal_outer_deg motor_a motor_b rate_x_dps rate_y_dps rate_z_dps pitch_deg yaw_deg roll_deg model_ring_inner_deg model_ring_outer_deg model_thrust_N armed offboard phase height_m height_target_m climb_mps altitude_hold_active landing_active position_hold_state position_test_active pitch_target_deg yaw_target_deg eso_accel_x_rad_s2 eso_accel_y_rad_s2 eso_accel_z_rad_s2 eso_trans_ax_mps2 eso_trans_ay_mps2 eso_trans_az_mps2'.split()
NUMERIC+='err_x_deg err_y_deg eso_tilt_ff_x_deg eso_tilt_ff_y_deg'.split()
INPUTS={}


def write_json(path,value):
    if path.is_symlink()or not path.resolve().is_relative_to(ROOT):raise ValueError(path)
    path.parent.mkdir(parents=True,exist_ok=True)
    def clean(item):
        if isinstance(item,np.ndarray):return clean(item.tolist())
        if isinstance(item,np.generic):return clean(item.item())
        if isinstance(item,dict):return {k:clean(v)for k,v in item.items()}
        if isinstance(item,(list,tuple)):return [clean(v)for v in item]
        if isinstance(item,float)and not math.isfinite(item):return None
        return item
    path.write_bytes((json.dumps(clean(value),ensure_ascii=False,indent=2,allow_nan=False)+'\n').encode())


def source(path):
    path=Path(path)
    if path.is_symlink()or not path.resolve().is_relative_to(ROOT):raise ValueError(path)
    digest=hashlib.sha256(path.read_bytes()).hexdigest()
    cached=next((r for r in old.SOURCE_INDEX.values()if r['path']==str(path)),None)
    if cached and digest!=cached['sha256']:raise ValueError('Changed raw input '+str(path))
    INPUTS[str(path.relative_to(ROOT))]=dict(path=str(path.relative_to(ROOT)),sha256=digest,bytes=path.stat().st_size)
    return path


def nearest(reference,query):
    right=np.clip(np.searchsorted(reference,query),0,len(reference)-1)
    left=np.maximum(right-1,0)
    use_left=np.abs(reference[left]-query)<np.abs(reference[right]-query)
    index=np.where(use_left,left,right)
    return index,np.abs(reference[index]-query)


def read_csv(path):
    columns={key:[]for key in NUMERIC};bad=0
    with path.open()as stream:
        reader=csv.DictReader(line for line in stream if not line.startswith('#'))
        for row in reader:
            if None in row or any(v is None for v in row.values()):bad+=1;continue
            for key in NUMERIC:
                try:value=float(row.get(key,'nan'))
                except ValueError:value=math.nan
                columns[key].append(value)
    return {k:np.asarray(v)for k,v in columns.items()},bad


def reference_from_error(rotation,error_xy,old_ff_xy):
    """Invert the logged tilt error to its applied axis, then remove the old FF.

    Applies only to the archived zero static-lean convention. The inverse is checked
    against explicit setpoint columns in later logs before filling earlier gaps.
    """
    angle=np.linalg.norm(error_xy,axis=1)
    scale=np.sinc(angle/np.pi)
    axis_body=np.column_stack((error_xy[:,1]*scale,-error_xy[:,0]*scale,np.cos(angle)))
    axis=np.einsum('nij,nj->ni',rotation,axis_body)
    effective=np.array([force_lean(v)for v in axis])
    return effective+np.column_stack((old_ff_xy[:,1],-old_ff_xy[:,0]))


def conditional_pairs(t,mask,breaks,ids,horizon):
    invalid=np.r_[0,np.cumsum(~mask|breaks)]
    end=np.searchsorted(t,t+horizon);start=np.flatnonzero(end<len(t));end=end[start]
    clean=(invalid[end+1]-invalid[start+1]==0)&mask[start]&(ids[end]==ids[start])
    return start[clean],end[clean]


def conditional_errors(y,integral,estimate,t,start,end,axes):
    elapsed=t[end]-t[start]
    label=y[end[:,None],axes]-y[start[:,None],axes]-(integral[end[:,None],axes]-integral[start[:,None],axes])
    return label,label[:,None,:]-elapsed[:,None,None]*estimate[start][:,:,axes]


def trace_targets(reference,specific_z,correction):
    """Vector form of production horizontal_target/limit_target at recorded heading target 0."""
    pitch,yaw=reference.T
    fx=specific_z*np.tan(yaw)-correction[:,0]
    fy=-specific_z*np.tan(pitch)/np.cos(yaw)-correction[:,1]
    raw=np.column_stack((np.arctan2(-fy,np.hypot(fx,specific_z)),np.arctan2(fx,specific_z)))
    zero=np.all(correction==0.,axis=1);raw[zero]=reference[zero]
    length=np.linalg.norm(raw,axis=1)
    scale=np.minimum(1.,math.radians(8.)/np.maximum(length,1e-30))
    return raw,raw*scale[:,None]


def prepare(suffix,cache,coverage,eligible):
    name=next(k.split('/')[0]for k in cache if k.endswith('/controller.csv')and k.split('/')[0].endswith('_'+suffix))
    csv_path=source(old.data_file(name,'controller.csv'));manifest=source(old.data_file(name,'run.txt'))
    vehicle=source(old.data_file(name,'settings/vehicle.yaml'));flight=source(old.data_file(name,'settings/flight.yaml'))
    info=dict(line.split(': ',1)for line in manifest.read_text().splitlines()if ': 'in line)
    p=load_vehicle_params(vehicle);config=yaml.safe_load(flight.read_bytes());options=dict(config['attitude_candidates'])
    options.update(options.get('method_overrides',{}).get(info['attitude_controller'],{}))
    tuning=CandidateSettings(**options)
    bag_path=ARCHIVE/'bags'/name/'bag_0.mcap/topics.npz'
    if bag_path.is_symlink()or not bag_path.resolve().is_relative_to(ROOT):raise ValueError(bag_path)
    bag_meta=json.loads((bag_path.parent/'summary.json').read_bytes())
    INPUTS[bag_meta['path']]=dict(path=bag_meta['path'],sha256=bag_meta['source_sha256'],bytes=bag_meta['bytes'])
    model_files=[ROOT/'src/tvc_control/tvc_control'/v for v in ('config.py','control/actuator_observer.py','control/effectiveness.py','control/params.py','control/mathx.py','physics/actuators.py')]
    signature=dict(revision=PREP_REVISION,inputs=[INPUTS[str(v.relative_to(ROOT))]['sha256']for v in (csv_path,manifest,vehicle,flight)],
        bag_sha256=bag_meta['source_sha256'],model_hashes={str(v.relative_to(ROOT)):hashlib.sha256(v.read_bytes()).hexdigest()for v in model_files})
    folder=OUT/'prepared'/suffix;folder.mkdir(parents=True,exist_ok=True)
    if (folder/'metadata.json').is_file():
        prior=json.loads((folder/'metadata.json').read_bytes())
        if prior.get('signature')==signature and(folder/'signals.npz').is_file():return folder
    c,bad=read_csv(csv_path);t=c['stamp_s'];assert np.all(np.diff(t)>0)
    n=len(t);rotation=np.asarray([quat_to_rotmat(euler_to_quat(*np.radians(v)))for v in
        np.column_stack((c['pitch_deg'],c['yaw_deg'],c['roll_deg']))])
    omega=np.radians(np.column_stack([c['rate_'+k+'_dps']for k in 'xyz']))
    with np.load(bag_path)as bag:
        state_time=bag['/tvc/state:header_s'];ix,error=nearest(state_time,t);matched=error<=2e-6
        quats=np.column_stack([bag['/tvc/state:orientation_'+k][ix]for k in 'wxyz'])
        rotation[matched]=np.asarray([quat_to_rotmat(q)for q in quats[matched]])
        velocity_body=np.column_stack([bag['/tvc/state:velocity_'+k][ix]for k in 'xyz'])
        velocity=np.einsum('nij,nj->ni',rotation,velocity_body)
        gyro=np.column_stack([bag['/tvc/state:rate_'+k][ix]for k in 'xyz'])
        expected=t+c['state_age_s'];debug_time=bag['/tvc/debug:header_s']
        di,de=nearest(debug_time,expected);debug_match=de<.003
        ground_hold=bag['/tvc/debug:hold_integrators'][di].astype(bool)
        ap_time=bag['/tvc/autopilot:header_s'];ai=np.clip(np.searchsorted(ap_time,expected,side='right')-1,0,len(ap_time)-1)
        ap_fresh=(expected-ap_time[ai]>=-.005)&(expected-ap_time[ai]<.5)
        nav_valid=ap_fresh.copy()
        for key in ('position_valid','heading_valid','gps_valid'):nav_valid&=bag['/tvc/autopilot:'+key][ai].astype(bool)
        height_valid=ap_fresh&bag['/tvc/autopilot:height_valid'][ai].astype(bool)
    velocity[~matched]=np.nan
    assert np.nanmax(np.abs(gyro[matched]-omega[matched]))<1e-5
    vertical_agreement=np.abs(velocity[matched,2]-c['climb_mps'][matched])
    assert np.nanmax(vertical_agreement)<1e-4,'ROS child-frame velocity must be rotated to world'
    y=np.column_stack((omega,velocity));nominal=np.zeros((n,6));virtual=np.zeros((n,3));model_thrust=np.zeros(n)
    model_error=np.full((n,3),np.nan);model=ActuatorObserver(p,tuning,float(info['motor_limit']),True)
    raw_dt=np.r_[.01,np.diff(t)];dt=np.clip(raw_dt,.002,.05)
    for k in range(n):
        if c['thrust_N'][k]<=0:model.reset();continue
        model.advance(omega[k],dt[k]);nominal[k,:3]=model.nominal_angular
        force=rotation[k]@model.nominal_force_body/p.m
        nominal[k,3:]=force-(0.,0.,p.g)
        axis=rotation[k,:,2];virtual[k]=force[2]*axis/max(axis[2],.7)-(0.,0.,p.g)
        model_thrust[k]=model.chain.motor.T
        model_error[k]=(*np.degrees(model.chain.gimbal.delta)-np.array((c['model_ring_inner_deg'][k],c['model_ring_outer_deg'][k])),model.chain.motor.T-c['model_thrust_N'][k])
        model.record(SimpleNamespace(delta_cmd=tuple(np.radians((c['gimbal_inner_deg'][k],c['gimbal_outer_deg'][k]))),
            u_a=c['motor_a'][k],u_b=c['motor_b'][k],T_cmd=c['thrust_N'][k],tau_p=c['tau_p_Nm'][k]))
    ids=np.full(n,'',dtype='U15');included=np.zeros(n,dtype=bool)
    for block in old.blocks(c['armed']==1):
        matches=sorted((abs(row['ground_arm_source_s']-t[block[0]]),row['ground_record'])for row in coverage if row.get('csv_run')==name)
        if matches and matches[0][0]<.2:
            identifier=matches[0][1];ids[block]=identifier;included[block]=identifier in eligible
    base=included&(c['armed']==1)&(c['offboard']==1)&(c['thrust_N']>=tuning.min_thrust_fraction*p.m*p.g)&(model_thrust>=tuning.min_thrust_fraction*p.m*p.g)
    base&=matched&debug_match&~ground_hold&(c['state_age_s']<.05)&np.isfinite(y).all(axis=1)
    valid=np.tile(base[:,None],(1,6));valid[:,3:5]&=(nav_valid&(rotation[:,2,2]>=.7))[:,None];valid[:,5]&=height_valid
    scoring=valid.copy();scoring[:,3:5]&=(c['position_hold_state']==3)[:,None]
    scoring[:,5]&=((c['altitude_hold_active']==1)|(c['landing_active']==1))
    quiet=base&(c['position_hold_state']==3)&(c['altitude_hold_active']==1)&(c['landing_active']!=1)&(c['position_test_active']!=1)
    quiet&=(np.linalg.norm(velocity[:,:2],axis=1)<.3)&(np.abs(velocity[:,2])<.1)
    reference=np.radians(np.column_stack((c['pitch_target_deg'],c['yaw_target_deg'])))
    logged_reference=np.isfinite(reference).all(axis=1)
    ff=np.radians(np.column_stack((c['eso_tilt_ff_x_deg'],c['eso_tilt_ff_y_deg'])))
    if info['attitude_controller']=='pi':ff[:]=0.
    else:
        previous=np.vstack((np.zeros(2),np.column_stack((c['eso_trans_ax_mps2'],c['eso_trans_ay_mps2']))[:-1]))
        inferred=-previous/p.g
        inferred[c['position_hold_state']!=3]=0.
        missing=~np.isfinite(ff).all(axis=1);ff[missing]=inferred[missing]
    inferred_reference=reference_from_error(rotation,np.radians(np.column_stack((c['err_x_deg'],c['err_y_deg']))),ff)
    static_lean=bool(config.get('control',{}).get('level_thrust',False)and(p.cg_trim_x or p.cg_trim_y))
    check=logged_reference&base&np.isfinite(inferred_reference).all(axis=1)
    reference_check=float(np.max(np.abs(inferred_reference[check]-reference[check])))if check.any()else None
    if reference_check is not None and not static_lean:assert reference_check<5e-4,(suffix,reference_check)
    recover=~logged_reference&base&np.isfinite(inferred_reference).all(axis=1)
    if static_lean:recover[:]=False
    reference[recover]=inferred_reference[recover]
    previous_delta=np.radians(np.column_stack((np.r_[0.,c['gimbal_inner_deg'][:-1]],np.r_[0.,c['gimbal_outer_deg'][:-1]])))
    projection=np.maximum(np.array([rotation[k,2]@thrust_axis(v)for k,v in enumerate(previous_delta)]),.7)
    specific_z=np.maximum(c['thrust_N']*projection/p.m,1e-6)
    limits=np.array((tuning.eso_limit_rad_s2,tuning.eso_limit_rad_s2,tuning.eso_axial_limit_rad_s2,
                     tuning.eso_horizontal_limit_mps2,tuning.eso_horizontal_limit_mps2,tuning.eso_vertical_limit_mps2))
    logged=np.column_stack([c[k]for k in ('eso_accel_x_rad_s2','eso_accel_y_rad_s2','eso_accel_z_rad_s2','eso_trans_ax_mps2','eso_trans_ay_mps2','eso_trans_az_mps2')])
    metadata=dict(suffix=suffix,run=name,controller=info['attitude_controller'],gains=info['gains'],signature=signature,
        malformed_csv_rows=bad,csv_samples=n,state_matched=int(matched.sum()),debug_matched=int(debug_match.sum()),
        velocity_frame_check_max_mps=float(np.nanmax(vertical_agreement)),
        logged_model_absolute_error_p95=np.nanpercentile(np.abs(model_error),95,axis=0)if np.isfinite(model_error).any()else[None]*3,
        logged_model_absolute_error_max=np.nanmax(np.abs(model_error),axis=0)if np.isfinite(model_error).any()else[None]*3,
        baseline_bandwidths=[tuning.eso_bandwidth_hz,tuning.eso_axial_hz,tuning.eso_horizontal_hz,tuning.eso_vertical_hz],
        limits=limits,arm_ids=sorted(set(ids[included])),mass_kg=p.m,motor_limit=float(info['motor_limit']),
        explicit_reference_samples=int(logged_reference.sum()),recovered_reference_samples=int(recover.sum()),reference_recovery_max_error_rad=reference_check,
        note='Archived nominal model/settings and limits; bias learning disabled for frequency isolation. PI runs have no logged ESO/model state. State twist rotated from ROS child frame to world.')
    np.savez_compressed(folder/'signals.npz',t=t,dt=dt,raw_dt=raw_dt,y=y,nominal=nominal,virtual=virtual,
        valid=valid,scoring=scoring,quiet=quiet,reference=reference,heading=np.radians(c['roll_deg']*0.),
        specific_z=specific_z,ids=ids,logged=logged,height_target=c['height_target_m'])
    write_json(folder/'metadata.json',metadata)
    print('PREP',suffix,n,'rows; model p95',metadata['logged_model_absolute_error_p95'],flush=True)
    return folder


def age_mask(t,valid,breaks):
    age=np.zeros(valid.shape[1]);result=np.zeros_like(valid)
    for k in range(len(t)):
        age=np.where(valid[k]&~breaks[k],age+(t[k]-t[k-1]if k else 0.),0.)
        result[k]=valid[k]&(age>=WARMUP)
    return result


def replay(folder):
    meta=json.loads((folder/'metadata.json').read_bytes())
    with np.load(folder/'signals.npz')as packed:
        signals={key:packed[key]for key in packed.files}
    t,dt,raw_dt,y,nominal,virtual=(signals[k]for k in ('t','dt','raw_dt','y','nominal','virtual'))
    valid=signals['valid'];count=len(FREQUENCIES);n=len(t);limit=np.asarray(meta['limits'])
    observer=RateESO(np.repeat(FREQUENCIES,6),np.tile(limit,count),channels=6*count)
    mapping=RateESO(np.repeat(FREQUENCIES,3),math.inf,channels=3*count)
    physical=np.zeros((n,count,6));total=np.zeros_like(physical)
    ids=signals['ids'];breaks=np.r_[True,(raw_dt[1:]>.05)|(ids[1:]!=ids[:-1])]
    for k in range(n):
        flags=np.tile(valid[k],count);mflags=np.tile(valid[k,3:],count)
        measured=np.tile(np.nan_to_num(y[k]),count)
        if observer.rate is not None:
            reset=~flags|breaks[k];observer.rate[reset]=measured[reset];observer.disturbance[reset]=0.
            reset_map=~mflags|breaks[k];mapping.rate[reset_map]=0.;mapping.disturbance[reset_map]=0.
        observer.update(measured,np.tile(nominal[k],count),dt[k],valid=flags)
        mapping.update(np.zeros(3*count),np.tile(virtual[k]-nominal[k,3:],count),dt[k],valid=mflags)
        physical[k]=observer.disturbance.reshape(count,6)
        total[k]=physical[k];total[k,:,3:]+=mapping.disturbance.reshape(count,3)
    warm=age_mask(t,valid,breaks);score=signals['scoring']&warm
    cumulative=np.vstack((np.zeros(6),np.cumsum(nominal[1:]*raw_dt[1:,None],axis=0)))
    canonical=nominal.copy();canonical[:,3:]=virtual
    cumulative_virtual=np.vstack((np.zeros(6),np.cumsum(canonical[1:]*raw_dt[1:,None],axis=0)))
    horizon_rows=[];activity=[];checks=[]
    for group,axes_tuple in GROUPS.items():
        axes=np.array(axes_tuple);mask=score[:,axes].all(axis=1)
        for horizon in HORIZONS:
            start,end=conditional_pairs(t,mask,breaks,ids,horizon)
            # Labels condition on future RECORDED nominal forcing/orientation. Causal
            # estimates see only observations at or before the starting sample.
            integral=cumulative_virtual if group in ('horizontal','vertical')else cumulative
            label,errors=conditional_errors(y,integral,total,t,start,end,axes)
            for identifier in sorted(set(ids[start])):
                selection=ids[start]==identifier
                if np.sum(raw_dt[start[selection]])<5.:continue
                zero=float(np.sqrt(np.mean(np.sum(label[selection]**2,axis=1))))
                for f,band in enumerate(FREQUENCIES):
                    horizon_rows.append(dict(run=meta['suffix'],arm=identifier,controller=meta['controller'],group=group,
                        hz=float(band),horizon_s=horizon,samples=int(selection.sum()),observed_s=float(np.sum(raw_dt[start[selection]])),
                        conditional_increment_rms=float(np.sqrt(np.mean(np.sum(errors[selection,f]**2,axis=1)))),
                        no_residual_increment_rms=zero,
                        physical_clip_fraction=float(np.mean(np.any(np.abs(physical[start[selection],f][:,axes])>=limit[axes]*.999,axis=1)))))
        baseline=meta['baseline_bandwidths'][list(GROUPS).index(group)]
        f=int(np.argmin(np.abs(FREQUENCIES-baseline)))
        logged=signals['logged'][:,axes];usable=mask&np.isfinite(logged).all(axis=1)
        if usable.any()and meta['controller']!='pi':
            delta=physical[:,f][:,axes][usable]-logged[usable]
            checks.append(dict(group=group,baseline_hz=baseline,samples=int(usable.sum()),physical_replay_rms=float(np.sqrt(np.mean(delta**2)))))
    # Nonoverlapping, >=4 s quiet windows, no target changes or missing observations.
    quiet=signals['quiet']&score[:,3:5].all(axis=1)
    windows=[]
    for block in old.blocks(quiet):
        for left in np.arange(t[block[0]],t[block[-1]]-4.+1e-8,4.):
            ix=block[(t[block]>=left)&(t[block]<left+4.)]
            if len(ix)<350 or np.max(raw_dt[ix])>.05 or len(set(ids[ix]))!=1:continue
            target=signals['height_target'][ix]
            if not np.isfinite(target).all()or np.ptp(target)>.005:continue
            windows.append((str(ids[ix[0]]),ix))
            grid=np.arange(t[ix[0]],t[ix[-1]],.01)
            for f,band in enumerate(FREQUENCIES):
                target_available=np.isfinite(signals['reference'][ix]).all()
                if target_available:
                    corrected,applied=trace_targets(signals['reference'][ix],signals['specific_z'][ix],total[ix,f,3:5])
                for group,axes_tuple in GROUPS.items():
                    axes=np.array(axes_tuple);values=total[ix,f][:,axes]
                    if not score[ix][:,axes].all():continue
                    regular=np.column_stack([np.interp(grid,t[ix],values[:,j])for j in range(len(axes))])
                    frequency,psd=welch(regular,fs=100.,nperseg=min(256,len(grid)),axis=0)
                    use=(frequency>=5.)&(frequency<=20.)
                    hf=float(np.sqrt(np.trapezoid(np.sum(psd[use],axis=1),frequency[use])))
                    faster=(frequency>=20.)&(frequency<=40.)
                    hf_fast=float(np.sqrt(np.trapezoid(np.sum(psd[faster],axis=1),frequency[faster])))
                    row=dict(run=meta['suffix'],arm=str(ids[ix[0]]),controller=meta['controller'],group=group,hz=float(band),
                        start_source_s=float(t[ix[0]]),observed_s=float(t[ix[-1]]-t[ix[0]]),hf_5_20_rms=hf,hf_20_40_rms=hf_fast)
                    if group=='horizontal'and target_available:
                        regular_tilt=np.column_stack([np.interp(grid,t[ix],applied[:,j])for j in range(2)])
                        ft,pt=welch(regular_tilt,fs=100.,nperseg=min(256,len(grid)),axis=0);use_t=(ft>=5)&(ft<=20)
                        row.update(target_hf_5_20_rms_deg=float(np.degrees(np.sqrt(np.trapezoid(np.sum(pt[use_t],axis=1),ft[use_t])))),
                            raw_target_limit_fraction=float(np.mean(np.linalg.norm(corrected,axis=1)>math.radians(8.))))
                    activity.append(row)
    dest=OUT/'replay'/meta['suffix'];dest.mkdir(parents=True,exist_ok=True)
    np.savez_compressed(dest/'estimates.npz',physical=physical,total=total,score=score,frequencies=FREQUENCIES)
    report=dict(metadata=meta,prediction=horizon_rows,quiet_activity=activity,baseline_reproduction=checks,
        quiet_windows=len(windows),scorable_arms=sorted({r['arm']for r in horizon_rows}))
    write_json(dest/'metrics.json',report)
    print('REPLAY',meta['suffix'],len(report['scorable_arms']),'scored arms;',len(windows),'quiet windows',flush=True)
    return report


def aggregate(reports):
    prediction=[row for report in reports for row in report['prediction']]
    activity=[row for report in reports for row in report['quiet_activity']]
    # One descriptive point per ARM record; long flights/windows do not get extra weight.
    summary=[]
    for group in GROUPS:
        for horizon in HORIZONS:
            for band in FREQUENCIES:
                rows=[r for r in prediction if r['group']==group and r['horizon_s']==horizon and r['hz']==band]
                values=np.array([r['conditional_increment_rms']for r in rows])
                if not len(values):continue
                summary.append(dict(group=group,horizon_s=horizon,hz=float(band),arms=len(rows),
                    median=float(np.median(values)),q25=float(np.quantile(values,.25)),q75=float(np.quantile(values,.75)),
                    no_residual_median=float(np.median([r['no_residual_increment_rms']for r in rows])),
                    physical_clip_fraction_median=float(np.median([r['physical_clip_fraction']for r in rows]))))
    quiet_summary=[]
    for group in GROUPS:
        for band in FREQUENCIES:
            rows=[r for r in activity if r['group']==group and r['hz']==band]
            arms=sorted({r['arm']for r in rows})
            if not arms:continue
            values=[np.sqrt(np.mean([r['hf_5_20_rms']**2 for r in rows if r['arm']==arm]))for arm in arms]
            row=dict(group=group,hz=float(band),arms=len(arms),windows=len(rows),median=float(np.median(values)))
            row['hf_20_40_median']=float(np.median([np.sqrt(np.mean([r['hf_20_40_rms']**2 for r in rows if r['arm']==arm]))for arm in arms]))
            if group=='horizontal':
                target_rows=[r for r in rows if 'target_hf_5_20_rms_deg'in r]
                target_arms=sorted({r['arm']for r in target_rows})
                if target_arms:
                    row['target_hf_deg_median']=float(np.median([np.sqrt(np.mean([r['target_hf_5_20_rms_deg']**2 for r in target_rows if r['arm']==arm]))for arm in target_arms]))
                    row['target_limit_fraction_median']=float(np.median([np.mean([r['raw_target_limit_fraction']for r in target_rows if r['arm']==arm])for arm in target_arms]))
                    row['target_arms']=len(target_arms)
            quiet_summary.append(row)
    result=dict(scope=__doc__,frequencies_hz=FREQUENCIES,warmup_s=WARMUP,horizons_s=HORIZONS,
        processed_runs=len(reports),scored_arms=sorted({r['arm']for r in prediction}),
        quiet_arms=sorted({r['arm']for r in activity}),quiet_windows=sum(r['quiet_windows']for r in reports),
        prediction=summary,quiet_activity=quiet_summary,per_arm=prediction,per_window=activity,
        source_checks=[dict(run=r['metadata']['suffix'],model_p95=r['metadata']['logged_model_absolute_error_p95'],
            velocity_frame_max_mps=r['metadata']['velocity_frame_check_max_mps'],baseline_reproduction=r['baseline_reproduction'])for r in reports])
    write_json(OUT/'summary.json',result)
    for name,rows in [('prediction_by_arm.csv',prediction),('quiet_activity.csv',activity)]:
        if rows:
            keys=sorted(set().union(*(r.keys()for r in rows)))
            with(OUT/name).open('w',newline='')as stream:
                writer=csv.DictWriter(stream,fieldnames=keys,lineterminator='\n');writer.writeheader();writer.writerows(rows)
    return result


def paired_comparisons(summary):
    rows=summary['per_arm'];lookup={(r['arm'],r['group'],r['horizon_s'],r['hz']):r for r in rows}
    result=[]
    changes={'angular_xy':((.5,.75),(.5,1.),(1.,2.)),
             'angular_z':((.5,1.),(1.,1.5),(1.,2.)),
             'horizontal':((1.,2.),(2.,3.),(2.,4.)),
             'vertical':((.3,.5),(.3,.75),(.3,1.),(.3,2.))}
    for cohort in ('all','Dec3_to_5','pi','pi_eso','lqr_eso'):
        for group,pairs in changes.items():
            for before,after in pairs:
                for horizon in HORIZONS:
                    matching=[r for r in rows if r['group']==group and r['horizon_s']==horizon and r['hz']==before
                        and(cohort=='all'or(cohort=='Dec3_to_5'and r['arm']>='20261203')or r['controller']==cohort)]
                    pair=[(r,lookup[(r['arm'],group,horizon,after)])for r in matching]
                    if not pair:continue
                    ratios=np.array([b['conditional_increment_rms']/a['conditional_increment_rms']for a,b in pair])
                    result.append(dict(cohort=cohort,group=group,before_hz=before,after_hz=after,horizon_s=horizon,
                        arms=len(pair),improved=int(np.sum(ratios<1.)),median_improvement_percent=float(100*(1.-np.median(ratios))),
                        before_rms_median=float(np.median([a['conditional_increment_rms']for a,b in pair])),
                        after_rms_median=float(np.median([b['conditional_increment_rms']for a,b in pair]))))
    summary['paired_comparisons']=result
    write_json(OUT/'summary.json',summary)
    if result:
        with(OUT/'paired_comparisons.csv').open('w',newline='')as stream:
            writer=csv.DictWriter(stream,fieldnames=list(result[0]),lineterminator='\n');writer.writeheader();writer.writerows(result)
    return summary


def episode_record_errors(rows,arms,bands):
    """Equal test weight within an ARM; return RMS, not a pooled sample score."""
    return {(arm,float(band)):math.sqrt(np.mean([r['conditional_increment_rms']**2 for r in rows
        if r['arm']==arm and r['hz']==band]))for arm in arms for band in bands}


def episode_replay(summary):
    """Score input-defined tests; preserve rejected tests and pair within each ARM.

    Height/LAND use their first 3 s and require the full source interval without a
    >50 ms gap. Paths use the observed path interval, retaining only clean scoring
    segments. At least 1 s of valid prediction starts is required per group/horizon.
    Multiple tests in one ARM are combined before computing descriptive record ratios.
    """
    inventory=json.loads((ARCHIVE/'figures/analysis.json').read_bytes())['metrics']['test_episode_inventory']
    rows=[];disposition=[]
    for suffix in RECENT_SUFFIXES:
        folder=OUT/'prepared'/suffix;meta=json.loads((folder/'metadata.json').read_bytes())
        with np.load(folder/'signals.npz')as packed:
            signal={key:packed[key]for key in ('t','raw_dt','ids','y','nominal','virtual')}
        with np.load(OUT/'replay'/suffix/'estimates.npz')as packed:
            total=packed['total'];score=packed['score']
        with old.data_file(meta['run'],'controller.csv').open()as stream:
            first=next(csv.DictReader(line for line in stream if not line.startswith('#')))
        origin=float(first['stamp_s'])-float(first['t_s'])
        t=signal['t'];dt=signal['raw_dt'];ids=signal['ids']
        breaks=np.r_[True,(dt[1:]>.05)|(ids[1:]!=ids[:-1])]
        nominal=signal['nominal'].copy();nominal[:,3:]=signal['virtual']
        integral=np.vstack((np.zeros(6),np.cumsum(nominal[1:]*dt[1:,None],axis=0)))
        for number,event in enumerate(inventory):
            if event['run']!=suffix:continue
            entry=origin+event['entry_t_s'];kind=event['kind']
            duration=min(3.,event['observed_s'])if kind!='horizontal_path'else event['observed_s']
            end_time=entry+duration
            item=dict(episode=number,run=suffix,controller=meta['controller'],kind=kind,
                entry_relative_s=event['entry_t_s'],window_s=duration,accepted_groups=[])
            rejection=None
            if kind!='horizontal_path'and event['observed_s']<3.:rejection='less than 3 s recorded'
            ix=np.flatnonzero((t>=entry-1e-4)&(t<=end_time+1e-4))
            if not len(ix):rejection='no source samples in input-defined window'
            elif kind!='horizontal_path'and np.max(dt[ix[1:]],initial=0.)>.05:rejection='source gap over 50 ms in first 3 s'
            if rejection:
                item['rejected_reason']=rejection;disposition.append(item);continue
            for group,axes_tuple in GROUPS.items():
                axes=np.array(axes_tuple);mask=score[:,axes].all(axis=1)&(t>=entry-1e-4)&(t<=end_time+1e-4)
                for horizon in HORIZONS:
                    start,end=conditional_pairs(t,mask,breaks,ids,horizon)
                    if np.sum(dt[start])<1.:continue
                    label,error=conditional_errors(signal['y'],integral,total,t,start,end,axes)
                    arm_set=set(ids[start]);assert len(arm_set)==1
                    for f,band in enumerate(FREQUENCIES):
                        rows.append(dict(episode=number,run=suffix,arm=next(iter(arm_set)),controller=meta['controller'],
                            kind=kind,group=group,hz=float(band),horizon_s=horizon,samples=len(start),
                            conditional_increment_rms=float(np.sqrt(np.mean(np.sum(error[:,f]**2,axis=1))))))
                    if group not in item['accepted_groups']:item['accepted_groups'].append(group)
            if not item['accepted_groups']:item['rejected_reason']='less than 1 s valid prediction starts after source/authority/warmup gates'
            disposition.append(item)
    aggregate=[];paired=[];references={'angular_xy':.5,'angular_z':.5,'horizontal':1.,'vertical':.3}
    for kind in ('height_step','horizontal_path','land'):
        for group,anchor in references.items():
            for horizon in HORIZONS:
                selected=[r for r in rows if r['kind']==kind and r['group']==group and r['horizon_s']==horizon]
                arms=sorted({r['arm']for r in selected})
                if not arms:continue
                values=episode_record_errors(selected,arms,FREQUENCIES)
                for band in FREQUENCIES:
                    ratios=np.array([values[arm,float(band)]/values[arm,anchor]for arm in arms])
                    aggregate.append(dict(kind=kind,group=group,horizon_s=horizon,hz=float(band),reference_hz=anchor,
                        arms=len(arms),episodes=len({r['episode']for r in selected}),improved=int(np.sum(ratios<1.)),
                        median_ratio=float(np.median(ratios)),q25=float(np.quantile(ratios,.25)),q75=float(np.quantile(ratios,.75))))
                changes=((.3,.5),(.3,.75),(.3,1.))if group=='vertical'else((1.,2.),(2.,4.))if group=='horizontal'else((.5,.75),(.5,1.),(1.,2.))
                for before,after in changes:
                    for cohort in ('all','pi','pi_eso','lqr_eso'):
                        members=arms if cohort=='all'else sorted({r['arm']for r in selected if r['controller']==cohort})
                        if not members:continue
                        ratios=np.array([values[arm,after]/values[arm,before]for arm in members])
                        paired.append(dict(kind=kind,group=group,horizon_s=horizon,cohort=cohort,before_hz=before,after_hz=after,
                            arms=len(members),episodes=len({r['episode']for r in selected if r['arm']in members}),improved=int(np.sum(ratios<1.)),
                            median_improvement_percent=float(100*(1.-np.median(ratios)))))
    summary['test_episodes']=dict(inventory=len(inventory),disposition=disposition,per_episode=rows,aggregate=aggregate,paired_comparisons=paired,
        method='First 3 s height/LAND without >50 ms gaps; full observed paths with clean segments. >=1 s valid prediction starts per group/horizon. Equal episode RMS weighting within ARM, then equal ARM weighting. Same trajectory, no flight-effect estimate.')
    write_json(OUT/'summary.json',summary)
    write_json(OUT/'test_episode_disposition.json',disposition)
    for filename,data in (('prediction_by_test.csv',rows),('paired_by_test.csv',paired)):
        if data:
            with(OUT/filename).open('w',newline='')as stream:
                writer=csv.DictWriter(stream,fieldnames=list(data[0]),lineterminator='\n');writer.writeheader();writer.writerows(data)
    return summary


def plots(summary):
    import matplotlib;matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.ticker import NullFormatter
    old.style();old.OUT=OUT/'figures';old.OUT.mkdir(parents=True,exist_ok=True)
    titles={'angular_xy':'Lateral angular','angular_z':'Axial angular','horizontal':'Horizontal','vertical':'Vertical'}
    fig,axes=plt.subplots(2,4,figsize=(10.,4.8))
    for col,(group,title)in enumerate(titles.items()):
        factor=180/math.pi if group.startswith('angular')else 1.
        for horizon,color in zip(HORIZONS,('black','#B0124A','#2F7DC4')):
            rows=[r for r in summary['prediction']if r['group']==group and r['horizon_s']==horizon]
            axes[0,col].plot([r['hz']for r in rows],[r['median']*factor for r in rows],'-o',ms=2,lw=.75,color=color,label=f'{horizon:.2f} s')
        quiet=[r for r in summary['quiet_activity']if r['group']==group]
        axes[1,col].plot([r['hz']for r in quiet],[r['median']*factor for r in quiet],'-o',ms=2,color='black')
        axes[0,col].set_ylabel('Conditional rate error ('+('deg/s)'if factor!=1 else'm/s)'))
        axes[1,col].set_ylabel('5–20 Hz activity ('+('deg/s²)'if factor!=1 else'm/s²)'))
        for ax in axes[:,col]:
            ax.set_xlabel('Observer bandwidth (Hz)');ax.set_xscale('log')
            ax.set_xticks((.3,.5,1,2,3,5),labels=('.3','.5','1','2','3','5'));ax.xaxis.set_minor_formatter(NullFormatter())
        old.panel(axes[0,col],'ABCD'[col],title);old.panel(axes[1,col],'EFGH'[col],'Quiet recorded windows')
    axes[0,0].legend(fontsize=7)
    old.save(fig,'fig01_bandwidth_prediction_activity',
        f'Team, 2026. Actual Nov 28–Dec 5 Pi states/issued commands and archived models; {len(summary["scored_arms"])} ARM records, {summary["quiet_windows"]} quiet windows. Same samples per bandwidth, 5 s warm-up. Top: median conditional future rate-increment error, given recorded future nominal forcing/orientation. Bottom: measured-trace observer high-frequency activity, not independently identified sensor noise. Fixed-trajectory observer replay; no counterfactual closed-loop flight or stability claim.',bottom=.25)
    fig,axes=plt.subplots(1,2,figsize=(7.2,3.1))
    rows=[r for r in summary['quiet_activity']if r['group']=='horizontal'and'target_hf_deg_median'in r]
    axes[0].plot([r['hz']for r in rows],[r['target_hf_deg_median']for r in rows],'-o',ms=3,color='#B0124A')
    axes[1].plot([r['hz']for r in rows],[100*r['target_limit_fraction_median']for r in rows],'-o',ms=3,color='black')
    axes[0].set_ylabel('Target 5–20 Hz activity (deg)');axes[1].set_ylabel('Raw target above 8° (%)')
    for ax in axes:ax.set_xlabel('Horizontal ESO bandwidth (Hz)')
    old.panel(axes[0],'A','Computed corrected target');old.panel(axes[1],'B','Same recorded state/reference')
    old.save(fig,'fig02_horizontal_target_tradeoff','Team, 2026. Same quiet recorded windows as Fig. 01. Modified force conversion at full authority and recorded operating point/reference; final norm 8°, no artificial slew limit. Computed requests were not flown. Fractions/PSD do not predict future flight saturation or actual ring movement.',bottom=.27)
    fig,axes=plt.subplots(2,2,figsize=(7.2,4.8))
    references={'angular_xy':.5,'angular_z':.5,'horizontal':1.,'vertical':.3}
    lookup={(r['arm'],r['group'],r['hz']):r for r in summary['per_arm']if r['horizon_s']==.25}
    for ax,(group,title),letter in zip(axes.flat,titles.items(),'ABCD'):
        anchor=references[group]
        for period,color,label in (('early','black','Nov 28–29'),('late','#B0124A','Dec 3–5')):
            arms=sorted({r['arm']for r in summary['per_arm']if r['group']==group and r['horizon_s']==.25
                and((r['arm']<'20261203')if period=='early'else(r['arm']>='20261203'))})
            med,lo,hi=[],[],[]
            for band in FREQUENCIES:
                ratios=[100*lookup[(arm,group,float(band))]['conditional_increment_rms']/lookup[(arm,group,anchor)]['conditional_increment_rms']for arm in arms]
                med.append(np.median(ratios));lo.append(np.quantile(ratios,.25));hi.append(np.quantile(ratios,.75))
            ax.plot(FREQUENCIES,med,'-o',ms=2,color=color,label=label+f', n={len(arms)}')
            ax.fill_between(FREQUENCIES,lo,hi,color=color,alpha=.08,lw=0)
        ax.axhline(100,color=old.CONTEXT,ls='--',lw=.6);ax.set_xscale('log');ax.set_xticks((.3,.5,1,2,3,5),labels=('.3','.5','1','2','3','5'));ax.xaxis.set_minor_formatter(NullFormatter())
        ax.set(xlabel='Observer bandwidth (Hz)',ylabel='Paired error / reference (%)');ax.legend(fontsize=7)
        old.panel(ax,letter,title)
    old.save(fig,'fig03_paired_record_periods','Team, 2026. Same ARM records paired at 0.25 s horizon; median and interquartile spread, no confidence intervals. Reference bandwidth: 0.5 Hz angular, 1 Hz horizontal, 0.3 Hz vertical. Periods retain different flown controllers/settings; within-record replay ratios are not randomized flight effects. PI records also supply observer-only replays.',bottom=.25)
    # Actual height step selected by input rather than replay outcome.
    suffix='20261129_164814';prepared=OUT/'prepared'/suffix
    with np.load(prepared/'signals.npz')as packed:signal={key:packed[key]for key in packed.files}
    with np.load(OUT/'replay'/suffix/'estimates.npz')as packed:estimate={key:packed[key]for key in packed.files}
    meta=json.loads((prepared/'metadata.json').read_bytes());c,_=read_csv(old.data_file(meta['run'],'controller.csv'))
    target=signal['height_target'];j=np.flatnonzero((target[:-1]>.55)&(target[:-1]<.65)&(target[1:]>.99)&(target[1:]<1.01))[0]+1
    relative=signal['t']-signal['t'][j];selected=(relative>=-1)&(relative<=3.2)
    fig,axes=plt.subplots(2,2,figsize=(7.2,4.7))
    axes[0,0].plot(relative[selected],c['height_m'][selected],color='black',label='Recorded estimate')
    axes[0,0].plot(relative[selected],target[selected],color=old.CONTEXT,ls='--',label='Applied reference')
    axes[0,1].plot(relative[selected],signal['y'][selected,5],color='black')
    for band,color in ((.3,'black'),(.75,'#2F7DC4'),(1.,'#B0124A'),(2.,'#E58A2B')):
        f=int(np.flatnonzero(FREQUENCIES==band)[0]);vertical=estimate['total'][:,f,5].copy();angular=estimate['physical'][:,f,1].copy()
        vertical[~estimate['score'][:,5]]=np.nan;angular[~estimate['score'][:,:2].all(axis=1)]=np.nan
        axes[1,0].plot(relative[selected],vertical[selected],color=color,label=f'{band:g} Hz')
        axes[1,1].plot(relative[selected],angular[selected],color=color,label=f'{band:g} Hz')
    axes[0,0].set_ylabel('Estimated height (m)');axes[0,1].set_ylabel('Recorded climb (m/s)')
    axes[1,0].set_ylabel('Vertical residual (m/s²)');axes[1,1].set_ylabel('Angular residual y (rad/s²)')
    for ax,letter,title in zip(axes.flat,'ABCD',('Same recorded height input','Same recorded velocity','Different observer response','Different angular activity')):
        ax.set(xlabel='Time from 0.6 to 1.0 m input (s)',xlim=(-1,3.2));old.panel(ax,letter,title)
    axes[0,0].legend(fontsize=7);axes[1,0].legend(fontsize=7,ncol=2)
    old.save(fig,'fig04_actual_height_step_replay','Team, 2026. Actual PI+ESO flight, ground record Nov 29 16:48:31, Pi run 16:48:14. First recorded 0.6 to 1.0 m step; same states and issued commands for every bandwidth. Height/velocity are PX4-derived estimates. Observer curves are offline replays, not additional flights or reconstructed true physical disturbance. The later 618 ms gap is outside this window.',bottom=.25)
    if 'test_episodes'in summary:
        fig,axes=plt.subplots(2,2,figsize=(7.2,4.8))
        panels=(('height_step','vertical','Height input: vertical'),('horizontal_path','horizontal','Path test: horizontal'),
                ('land','horizontal','LAND input: horizontal'),('land','vertical','LAND input: vertical'))
        for ax,(kind,group,title),letter in zip(axes.flat,panels,'ABCD'):
            rows=[r for r in summary['test_episodes']['aggregate']if r['kind']==kind and r['group']==group and r['horizon_s']==.25]
            if rows:
                ax.plot([r['hz']for r in rows],[100*r['median_ratio']for r in rows],'-o',ms=2,color='#B0124A')
                ax.fill_between([r['hz']for r in rows],[100*r['q25']for r in rows],[100*r['q75']for r in rows],color='#B0124A',alpha=.08,lw=0)
                ax.text(.04,.94,f"{rows[0]['episodes']} tests, {rows[0]['arms']} ARM records",transform=ax.transAxes,va='top',fontsize=7)
            ax.axhline(100,color=old.CONTEXT,ls='--',lw=.6);ax.set_xscale('log')
            ax.set_xticks((.3,.5,1,2,3,5),labels=('.3','.5','1','2','3','5'));ax.xaxis.set_minor_formatter(NullFormatter())
            ax.set(xlabel='Observer bandwidth (Hz)',ylabel='Paired error / reference (%)');old.panel(ax,letter,title)
        old.save(fig,'fig05_input_defined_test_windows','Team, 2026. Input-defined tests from the 72-event actual-flight inventory; 0.25 s conditional error. Height/LAND: first 3 s, complete source interval without >50 ms gaps. Path: observed path interval, clean segments only. At least 1 s valid prediction starts; 5 s observer warm-up before scoring. Equal test RMS weighting within ARM, then median/IQR across ARMs; no confidence intervals. References: 0.3 Hz vertical, 1 Hz horizontal. Multiple tests in one ARM are not independent flights; replay does not establish improved closed-loop flight.',bottom=.25)
    write_json(OUT/'figure_captions.json',old.CAPTIONS)


def postprocessing_provenance():
    import platform
    import scipy
    path=OUT/'provenance.json'
    prior=json.loads(path.read_bytes())if path.is_file()else{}
    code=[Path(__file__),ROOT/'tools/analysis/labmeeting_flights_20261209.py',
          ROOT/'tools/analysis/flight_reanalysis_20261209.py',ROOT/'tests/test_eso_log_bandwidth.py']
    prior['postprocessing_code']=[dict(path=str(p.relative_to(ROOT)),sha256=hashlib.sha256(p.read_bytes()).hexdigest())for p in code]
    inventory=ARCHIVE/'figures/analysis.json'
    prior['test_inventory_source']=dict(path=str(inventory.relative_to(ROOT)),sha256=hashlib.sha256(inventory.read_bytes()).hexdigest())
    snapshot=OUT/'replay_source_snapshot.py'
    if snapshot.is_file():prior['preserved_observer_replay_source']=dict(path=str(snapshot.relative_to(ROOT)),sha256=hashlib.sha256(snapshot.read_bytes()).hexdigest())
    prior['environment']=dict(python=platform.python_version(),numpy=np.__version__,scipy=scipy.__version__)
    prior['note']='code records the observer replay execution source; postprocessing_code records subsequent test-window scoring and figures. Raw MCAP digests come from the acquisition/decode receipt; prepared caches also pin model hashes.'
    write_json(path,prior)


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--plots-only',action='store_true');args=parser.parse_args()
    if OUT.is_symlink()or not OUT.resolve().is_relative_to(ROOT):raise ValueError(OUT)
    OUT.mkdir(parents=True,exist_ok=True)
    old.SOURCE_INDEX=json.loads((ARCHIVE/'source_index_snapshot.json').read_bytes())['local']
    if args.plots_only:
        summary=episode_replay(paired_comparisons(json.loads((OUT/'summary.json').read_bytes())));plots(summary);postprocessing_provenance();return
    coverage=json.loads((ARCHIVE/'source_coverage_by_ground_record.json').read_bytes())['records']
    census=json.loads((ARCHIVE/'figures/analysis.json').read_bytes())['metrics']['controller_record_census']
    eligible={r['record']for r in census if not r.get('excluded')}
    reports=[]
    for suffix in RECENT_SUFFIXES:
        folder=prepare(suffix,old.SOURCE_INDEX,coverage,eligible);reports.append(replay(folder));aggregate(reports)
    summary=episode_replay(paired_comparisons(aggregate(reports)));plots(summary)
    code=[Path(__file__),ROOT/'src/tvc_control/tvc_control/control/actuator_observer.py',ROOT/'src/tvc_control/tvc_control/control/translation.py']
    write_json(OUT/'provenance.json',dict(inputs=list(INPUTS.values()),code=[dict(path=str(p.relative_to(ROOT)),sha256=hashlib.sha256(p.read_bytes()).hexdigest())for p in code]))
    postprocessing_provenance()


if __name__=='__main__':main()
