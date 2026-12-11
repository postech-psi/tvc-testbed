"""Updated physical forecasts, flight holdouts and gain search for November tests.

No hardware access. Native/ground reconstruction is derived data, never a raw
Pi log. All original physics and calibration remain unchanged. Only an unknown
load's pre-origin state/time evolution is compared on held-out whole flights.
"""
import argparse
import copy
import hashlib
import json
import math
import pickle
from collections import deque
from dataclasses import replace
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from pyulog import ULog
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/"src/tvc_control"))
from lean_response import read
from flight_evidence import intervals
from r6b_r9_prediction import (advance, physical_interval, plant_command, prepare,
                               projection, states)
from replacement_model_validation import residual_moment
from r6b_r9_braking import disturbed_interval
from session_onboard_20261104 import native_topic, stamp, zoh
from tvc_control.config import load, load_flight, load_vehicle_params, load_gains
from tvc_control.control.mathx import attitude_error, euler_to_quat, quat_to_euler
from tvc_control.control.types import EstimatedState
from tvc_control.control.attitude import AttitudeController
from tvc_control.control.experimental import ExperimentalAttitudeController
from tvc_control.control.flight import Pilot
from tvc_control.physics.actuators import ActuatorChain
from r6b_r9_flown_forecast import at_time
from r6b_r9_returns import detect_returns, BROAD

OUT = ROOT/"out/session_model_20261104"
SOURCE = ROOT/"out/todays_tests_20261104/summary.json"
TRAIN = (109, 110, 111, 113, 114)
VALID = (115, 116, 117, 118, 119)
PROFILES = {**dict.fromkeys((109,110,111), "candidate"),
            **dict.fromkeys(range(113,119), "fast"),119:"fast_plus"}
GS = {115:"20261104_003618_flight",119:"20261104_005813_flight"}


def sha(path):
    with Path(path).open("rb") as stream:
        return hashlib.file_digest(stream,"sha256").hexdigest()


def write_json(name, data):
    (OUT/name).write_text(json.dumps(data, indent=2, allow_nan=False, ensure_ascii=False)+"\n",
                          encoding="utf-8", newline="\n")


def safe_output(path):
    """All generated files stay in this named repo directory, without links."""
    path=Path(path)
    if not path.resolve().is_relative_to(ROOT):raise ValueError(f"Outside workspace: {path}")
    for part in (path,*path.parents):
        if part==ROOT:break
        if part.is_symlink() or (hasattr(part,"is_junction") and part.is_junction()):
            raise ValueError(f"Linked output: {part}")
    return path


def model_settings():
    """Explicit analysis snapshot. Does not alter deployed or archived raw settings."""
    target=OUT/"settings"
    target.mkdir(parents=True,exist_ok=True)
    original=ROOT/"logs/pi/20261103_154402_station_fast_20261104_004351/settings"
    for name in ("vehicle.yaml","flight.yaml","px4.yaml"):
        (target/name).write_bytes((original/name).read_bytes())
    gain_snapshot=target/"gains.yaml"
    deployed_hash="504d2b8747790db52211cebdd54d730eef28fd8f04b10fafd3024ae461d326ea"
    if not gain_snapshot.exists():
        source=ROOT/"src/tvc_control/tvc_control/settings/gains.yaml"
        if sha(source)!=deployed_hash:raise ValueError("Restore the November 4 gain snapshot for this dated study")
        gain_snapshot.write_bytes(source.read_bytes())
    if sha(gain_snapshot)!=deployed_hash:raise ValueError("Analysis gain snapshot changed")
    return target


def derived_native(record, settings):
    """Dense native attitude/rate + RC, with early-idle GS clock alignment.

    Uses only the first two idle/spool seconds to align clocks/heading. Forecasts start
    >=7 seconds after arm. Future measured outputs are never forecast inputs.
    """
    path=ROOT/"logs/ground"/GS[record["id"]]/"telemetry.jsonl"
    frames=[]
    for line in path.open(encoding="utf-8"):
        f=json.loads(line)
        if "ctl" in f and "ap" in f:
            frames.append(f)
    # Several source frames can share the same vehicle timestamp.
    frames=list({f["t_vehicle"]:f for f in frames}.values())
    frames.sort(key=lambda f:f["t_vehicle"])
    first=next(f["t_vehicle"] for f in frames if f["ap"]["armed"])
    gt=np.array([f["t_vehicle"]-first for f in frames])
    u=ULog(record["path"],["vehicle_attitude","vehicle_angular_velocity","actuator_motors",
        "actuator_servos","manual_control_setpoint","battery_status","vehicle_local_position"])
    att,gyro,mot,serv,rc,batt,pos=[native_topic(u,k) for k in ("vehicle_attitude","vehicle_angular_velocity",
        "actuator_motors","actuator_servos","manual_control_setpoint","battery_status","vehicle_local_position")]
    a=record["intervals"][0]["start_boot_s"]
    b=record["intervals"][0]["end_boot_s"]
    at=stamp(att,True)-a
    qraw=np.column_stack([att[f"q[{i}]"] for i in range(4)]).astype(float)*(1.,1.,-1.,-1.)
    qraw/=np.linalg.norm(qraw,axis=1)[:,None]
    tilt=np.degrees(np.arccos(np.clip(1-2*(qraw[:,1]**2+qraw[:,2]**2),-1,1)))
    # U119 begins logging too late for a useful pre-arm native comparison.
    # The first two armed spool seconds precede every >=7 s forecast origin.
    before=(gt>=.15)&(gt<=2.)
    assert before.sum()>=10
    observed=np.array([f["ctl"]["tilt"] for f in frames])
    options=[]
    for offset in np.arange(-.15,.1501,.001):
        y=np.interp(gt[before]+offset,at,tilt)
        options.append((float(np.mean((y-observed[before])**2)),float(offset)))
    loss,offset=min(options)
    gsq=np.array([euler_to_quat(*np.radians(f["ctl"]["att"])) for f in frames])
    qs=qraw[np.clip(np.searchsorted(at,gt[before]+offset,side="right")-1,0,len(at)-1)]
    difference=Rotation.from_quat(gsq[before][:,[1,2,3,0]])*Rotation.from_quat(qs[:,[1,2,3,0]]).inv()
    matrices=difference.as_matrix()
    heading=float(np.arctan2(np.mean(matrices[:,1,0]),np.mean(matrices[:,0,0])))
    qraw=(Rotation.from_rotvec((0,0,heading))*Rotation.from_quat(qraw[:,[1,2,3,0]])).as_quat()[:,[3,0,1,2]]
    # Native time relative to arm is preserved; GS timestamps shift by offset.
    grid=np.arange(max(at[0],-2.),b-a,.01)
    q=qraw[np.clip(np.searchsorted(at,grid,side="right")-1,0,len(at)-1)]
    euler=np.degrees(np.array([quat_to_euler(x) for x in q]))
    rate=np.degrees(np.column_stack([zoh(stamp(gyro,True)-a,gyro[f"xyz[{i}]"],grid) for i in range(3)]))*(1.,-1.,-1.)
    m=np.column_stack([zoh(stamp(mot)-a,mot[f"control[{i}]"],grid) for i in range(2)])
    p=load_vehicle_params(str(settings/"vehicle.yaml"))
    T,Q=p.surface.forward_norm(2*np.nan_to_num(m[:,1])-1,2*np.nan_to_num(m[:,0])-1)
    angles=[]
    for i,(axis,ch) in enumerate((("inner",5),("outer",6))):
        v=zoh(stamp(serv)-a,serv[f"control[{i}]"],grid)
        low,cent,high=[u.initial_parameters[f"PWM_AUX_{part}{ch}"] for part in ("MIN","CENT","MAX")]
        angles.append(p.gimbal_axes[axis].pwm_to_deg(cent+v*np.where(v>=0,high-cent,cent-low)))
    log=dict(time=grid,stamp_s=grid.copy(),t_s=grid.copy(),dt_s=np.full(len(grid),.01),
        pitch_deg=euler[:,0],yaw_deg=euler[:,1],roll_deg=euler[:,2],rate_x_dps=rate[:,0],rate_y_dps=rate[:,1],rate_z_dps=rate[:,2],
        armed=((grid>=0)&(grid<b-a)).astype(float),offboard=np.ones(len(grid)),
        phase=np.where(np.max(np.nan_to_num(m),axis=1)>.2,3.,1.),thrust_N=np.maximum(0,T),tau_p_Nm=Q,
        gimbal_inner_deg=angles[0],gimbal_outer_deg=angles[1],motor_a=np.nan_to_num(m[:,1]),motor_b=np.nan_to_num(m[:,0]),
        throttle=(1+zoh(stamp(rc)-a,rc["throttle"],grid))/2,
        stick_right=zoh(stamp(rc)-a,rc["roll"],grid),stick_forward=zoh(stamp(rc)-a,rc["pitch"],grid),
        battery_V=np.interp(grid,stamp(batt)-a,batt["voltage_v"]),
        tilt_deg=np.degrees(np.arccos(np.clip(1-2*(q[:,1]**2+q[:,2]**2),-1,1))))
    run=dict(name=f"U{record['id']}_native_GS",log=log,params=p,settings=settings,
        args=dict(vertical="stick",pilot_lean_supported="true",motor_limit="0.9"),
        gains=PROFILES[record["id"]],control=load_flight(settings/"flight.yaml")["control"],
        hashes=dict(ulog=record["sha256"],ground=sha(path)),derived=True,
        alignment=dict(offset_s=offset,heading_deg=math.degrees(heading),early_idle_tilt_rmse_deg=math.sqrt(loss),
                       calibration_gs_s=[float(gt[before].min()),float(gt[before].max())]))
    return run


def load_run(record, inventory, settings):
    run_id=record["id"]
    if run_id in GS:
        return derived_native(record,settings)
    assoc=next(x for x in inventory["associations"] if x["ulog_id"]==run_id)["candidates"][0]
    folder=ROOT/"logs/pi"/assoc["run"]
    run=read(folder)
    d=run["log"]
    # Select this armed interval, retaining two seconds pre-arm history. Repeated
    # arms in one persistent launch are separate held-out flights.
    armed=list(intervals(d["armed"]==1))
    candidates=[(abs((d["t_s"][b-1]-d["t_s"][a])-record["intervals"][0]["armed_s"]),a,b) for a,b in armed]
    _,a,b=min(candidates)
    start=d["t_s"][a]
    left=max(0,int(np.searchsorted(d["t_s"],start-2.)))
    run["log"]={k:v[left:b+1].copy() for k,v in d.items()}
    run["log"]["time"]=run["log"]["t_s"]-start
    run["hashes"]={x:sha(folder/x) for x in ("controller.csv","run.txt","settings/vehicle.yaml","settings/gains.yaml","settings/flight.yaml")}
    run["derived"]=False
    return run


def origins(run):
    """Predeclared 3 s spaced origins; all contacts retained, whole valid horizon."""
    d=run["log"]; t=d["time"]
    live=(d["armed"]==1)&(d["phase"]==3)&(d["thrust_N"]>0)
    out=[]
    for sec in np.arange(7.,t[-1]-3.,3.):
        a=int(np.searchsorted(t,sec)); b=int(np.searchsorted(t,t[a]+3.))
        if b<len(t) and live[a:b+1].all() and np.diff(t[a:b+1]).max()<.05:
            out.append((a,b))
    return out


def prepare_runs():
    OUT.mkdir(parents=True,exist_ok=True)
    settings=model_settings()
    inventory=json.loads(SOURCE.read_text())
    runs={}
    for record in inventory["sources"]:
        if record["id"] not in PROFILES:
            continue
        run=load_run(record,inventory,settings)
        schedule=origins(run)
        indices={a for a,b in schedule}
        for a,b in schedule:
            for age in (.2,.5,1.):
                indices.add(max(0,int(np.searchsorted(run["log"]["time"],run["log"]["time"][a]-age))))
        replay=prepare(run,indices)
        run.update(id=record["id"],schedule=schedule,replay=replay)
        runs[record["id"]]=run
        print("Prepared",record["id"],"origins",len(schedule),"replay",replay,run.get("alignment"),flush=True)
    with (OUT/"prepared.pkl").open("wb") as f:
        pickle.dump(runs,f,pickle.HIGHEST_PROTOCOL)
    write_json("preparation.json",dict(source_sha256=sha(__file__),
        input_catalogue_sha256=sha(SOURCE), runs={str(k):dict(name=r["name"],gains=r["gains"],
        origins=len(r["schedule"]),derived=r["derived"],alignment=r.get("alignment"),
        replay=r["replay"],hashes=r["hashes"]) for k,r in runs.items()}))
    return runs


# One fixed model family, calibrated only on U109–114. No physical constants fit.
MODELS={"physical":("none",0.),"past_constant":("constant",0.)}
MODELS.update({f"decay_{tau:g}":("decay",tau) for tau in (.15,.3,.6,1.2)})
MODELS.update({f"two_state_{tau:g}":("two_state",tau) for tau in (.15,.3,.6)})
MODELS.update({f"bounded_{cap:g}":("bounded",cap) for cap in (.005,.01,.02,.04)})


class LoadState:
    """Frozen pre-origin bias plus an exponentially disappearing transient."""
    def __init__(self,start,bias,transient,tau):
        self.start=start
        self.bias=np.asarray(bias)
        self.transient=np.asarray(transient)
        self.tau=tau

    def wrench(self,time,pos,vel,rotation,omega):
        factor=math.exp(-max(0.,time-self.start)/self.tau) if self.tau else 1.
        return (0.,0.,0.),self.bias+factor*self.transient


def load_state(run,a,model):
    kind,tau=MODELS[model]
    d=run["log"]; t=d["time"]
    zero=np.zeros(3)
    values={}
    ages=(.5,) if kind in ("constant","decay","bounded") else (.2,1.) if kind=="two_state" else ()
    for age in ages:
        before=max(0,int(np.searchsorted(t,t[a]-age)))
        # Existing estimator's validity threshold was specific to its .5 s
        # window. For .2 s use the same physical increment over that window.
        if age==.5 or age==1.:
            moment,valid=residual_moment(run,a,before)
        else:
            use=(d["armed"][before:a+1]==1)&(d["phase"][before:a+1]==3)&(d["thrust_N"][before:a+1]>0)
            elapsed=t[a]-t[before]
            valid=elapsed>=age-.03 and use.all()
            moment=zero.copy()
            if valid:
                chain,pending=copy.deepcopy(run["actuator_snapshots"][before])
                increment=zero.copy()
                for k in range(before,a):
                    x=np.r_[[0.,0.,1.],np.zeros(3),run["q"][k],run["omega"][k]]
                    y=physical_interval(x,chain,pending,t[k],t[k+1]-t[k],run["plant_commands"][k],run["transport_s"],run["params"])
                    increment+=y[10:]-run["omega"][k]
                p=run["params"]
                inertia=np.array(((p.Ix,p.Ixy,p.Ixz),(p.Ixy,p.Iy,p.Iyz),(p.Ixz,p.Iyz,p.Iz)))
                moment=inertia@((run["omega"][a]-run["omega"][before]-increment)/elapsed)
                moment[2]=0.
        values[age]=(moment,bool(valid))
    if kind=="none":
        bias,transient=zero,zero
    elif kind=="constant":
        bias,transient=values[.5][0],zero
    elif kind=="decay":
        bias,transient=zero,values[.5][0]
    elif kind=="bounded":
        # Regularized state estimate, not an assertion that contact torque is
        # physically bounded. Prevent an impact's mean becoming a persistent
        # inferred trim. The cap is chosen on calibration flights only.
        bias,transient=np.clip(values[.5][0],-tau,tau),zero
        tau=0.
    else:
        bias=values[1.][0]
        transient=values[.2][0]-bias
    return LoadState(float(t[a]),bias,transient,tau),{str(k):v[1] for k,v in values.items()}


def rollout(run,a,b,env,condition="known_pilot",variant=None,physical_params=None,transport=None):
    """At/after origin reads only pilot/cadence, never observed state or outputs."""
    d=run["log"]; t=d["time"]
    p=run["params"] if physical_params is None else physical_params
    ctrl=copy.deepcopy(run["snapshots"][a])
    if variant is not None:
        configure(ctrl,variant)
    chain,pending=copy.deepcopy(run["actuator_snapshots"][a])
    x=np.r_[[0.,0.,1.],np.zeros(3),run["q"][a],run["omega"][a]]
    trace=[x.copy()]
    tipping=False
    for k in range(a,b):
        pilot=run["pilots"][k] if condition=="known_pilot" else run["pilots"][a]
        cmd,_=ctrl.step(EstimatedState(quat=x[6:10],omega_b=x[10:]),d["dt_s"][k],True,pilot)
        command=plant_command(p,run["motor_limit"],(cmd.motor_a,cmd.motor_b),(cmd.gimbal_inner_rad,cmd.gimbal_outer_rad))
        x=disturbed_interval(x,chain,pending,t[k],t[k+1]-t[k],command,
                             run["transport_s"] if transport is None else transport,p,env)
        tipping=tipping or np.linalg.norm(np.degrees(projection(x[6:10])))>=45.
        assert np.isfinite(x).all()
        trace.append(x.copy())
    return np.asarray(trace),bool(tipping)


def forecasts_job(run):
    rows=[]
    for a,b in run["schedule"]:
        t=run["log"]["time"]; start=t[a]
        envelopes={}
        methods=run.get("methods_to_run",list(MODELS))
        for name in methods:
            env,valid=load_state(run,a,name)
            envelopes[name]=(env,valid)
        for name,(env,valid) in envelopes.items():
            history,tip=rollout(run,a,b,env)
            for horizon in (.25,1.,3.):
                q,w=at_time(t[a:b+1],history[:,6:10],history[:,10:],start+horizon)
                actual,aw=at_time(t[a:b+1],run["q"][a:b+1],run["omega"][a:b+1],start+horizon)
                rows.append(dict(ulog_id=run["id"],profile=run["gains"],origin_idx=a,start_s=float(start),
                    split="calibration" if run["id"] in TRAIN else "held_out",method=name,horizon_s=horizon,
                    tilt_error_deg=float(np.degrees(np.linalg.norm(attitude_error(q,actual)[:2]))),
                    rate_error_dps=float(np.degrees(np.linalg.norm(w[:2]-aw[:2]))),
                    predicted_tip_in_3s=tip,prehistory_valid=all(valid.values()),derived=run["derived"]))
        # Baselines know exactly the same single origin state.
        for horizon in ((.25,1.,3.) if "physical" in methods else ()):
            actual,aw=at_time(t[a:b+1],run["q"][a:b+1],run["omega"][a:b+1],start+horizon)
            for name,q,w in (("persistence",run["q"][a],run["omega"][a]),
                             ("constant_rate",advance(run["q"][a],run["omega"][a],horizon),run["omega"][a])):
                rows.append(dict(ulog_id=run["id"],profile=run["gains"],origin_idx=a,start_s=float(start),
                    split="calibration" if run["id"] in TRAIN else "held_out",method=name,horizon_s=horizon,
                    tilt_error_deg=float(np.degrees(np.linalg.norm(attitude_error(q,actual)[:2]))),
                    rate_error_dps=float(np.degrees(np.linalg.norm(w[:2]-aw[:2]))),
                    predicted_tip_in_3s=False,prehistory_valid=True,derived=run["derived"]))
    print("Forecasted",run["id"],"origins",len(run["schedule"]),flush=True)
    return rows


def score_forecasts(frame):
    rows=[]
    for (run,split,method,horizon),g in frame.groupby(["ulog_id","split","method","horizon_s"]):
        rows.append(dict(ulog_id=int(run),split=split,method=method,horizon_s=float(horizon),n=len(g),
            tilt_rmse_deg=float(np.sqrt(np.mean(g.tilt_error_deg**2))),tilt_mae_deg=float(np.mean(g.tilt_error_deg)),
            rate_rmse_dps=float(np.sqrt(np.mean(g.rate_error_dps**2))),predicted_tip_windows=int(g.predicted_tip_in_3s.sum())))
    return pd.DataFrame(rows)


def future_audit(run,model):
    a,b=run["schedule"][len(run["schedule"])//2]
    original,valid=load_state(run,a,model)
    clean,_=rollout(run,a,b,original)
    changed=dict(run)
    for key in ("q","omega","nominal"):
        changed[key]=run[key].copy(); changed[key][a+1:]=np.nan
    changed["log"]={key:value.copy() for key,value in run["log"].items()}
    for key,value in changed["log"].items():
        if key not in ("time","dt_s"):
            value[a+1:]=np.nan
    changed["plant_commands"]=run["plant_commands"][:a+1]+[(np.full(2,np.nan),np.nan,np.nan)]*(len(run["q"])-a-1)
    poisoned,pvalid=load_state(changed,a,model)
    damaged,_=rollout(changed,a,b,poisoned)
    np.testing.assert_array_equal(original.bias,poisoned.bias)
    np.testing.assert_array_equal(original.transient,poisoned.transient)
    np.testing.assert_allclose(clean,damaged,atol=1e-12,rtol=0)
    return dict(ulog_id=run["id"],origin_s=float(run["log"]["time"][a]),
                maximum_absolute_difference=float(np.max(abs(clean-damaged))),future_states_outputs_poisoned=True)


def validate(runs,append=False):
    rows=[]
    existing=None
    if append:
        existing=pd.read_csv(OUT/"forecast_errors.csv")
        missing=set(MODELS)-set(existing.method)
        for run in runs.values():
            run["methods_to_run"]=sorted(missing)
        for name in ("validation.json","forecast_scores.csv"):
            (OUT/("initial_"+name)).write_bytes((OUT/name).read_bytes())
    with ProcessPoolExecutor(max_workers=2) as pool:
        for group in pool.map(forecasts_job,runs.values()):
            rows.extend(group)
    frame=pd.DataFrame(rows)
    if existing is not None:
        frame=pd.concat([existing,frame],ignore_index=True)
    frame.to_csv(OUT/"forecast_errors.csv",index=False,lineterminator="\n")
    scores=score_forecasts(frame)
    scores.to_csv(OUT/"forecast_scores.csv",index=False,lineterminator="\n")
    # Equal weight per calibration flight. Both 1 and 3 s horizons fixed before
    # choosing a model; untouched U115–119 are not used for model selection.
    cal=scores[(scores.split=="calibration")&scores.horizon_s.isin((1.,3.))&scores.method.isin(MODELS)]
    losses=cal.groupby("method").tilt_rmse_deg.mean().sort_values()
    selected=str(losses.index[0])
    audits=[future_audit(runs[r],selected) for r in (114,119)]
    write_json("validation.json",dict(training_ids=TRAIN,held_out_ids=VALID,models=MODELS,
        calibration_objective="Equal flight/horizon mean RMSE at 1 s and 3 s, original origins every 3 s; contacts retained",
        calibration_loss=losses.to_dict(),selected_model=selected,future_audits=audits,
        all_origins_by_run={str(k):len(r["schedule"]) for k,r in runs.items()},
        source_sha256=sha(__file__),
        method="Closed-loop repository FlightController + ActuatorChain + 6DOF RK4. Known future TX inputs only. "
        "No future observed states/outputs/hand forces. Pre-origin unknown load estimate is frozen or decays. "
        "All original physical parameters retained. Entire U115–119 excluded from model choice."))
    print("Selected",selected,"calibration",losses.to_dict(),flush=True)
    print(scores[(scores.split=="held_out")&scores.method.isin(("physical","past_constant",selected,"persistence"))].to_string(index=False),flush=True)
    return selected


GAINS={"old_1.6_4_3.5":(1.6,4.,3.5,None),"candidate_3_6_3.5":(3.,6.,3.5,2.),
       "retuned_2_6_3.5":(2.,6.,3.5,2.),"fast_2_8_5":(2.,8.,5.,2.),"current_2.25_9_5":(2.25,9.,5.,2.)}
GAINS.update({f"a{a:g}_r{r:g}":(a,r,5.,2.) for a in (2.,2.25,2.5,2.75,3.) for r in (8.,9.,10.,12.)
              if (a,r) not in ((2.,8.),(2.25,9.))})
GAINS.update({f"a{a:g}_r{r:g}":(a,r,5.,2.) for a,r in
              ((2.25,9.5),(2.35,9.5),(2.35,10.),(2.35,10.5),
               (2.4,9.5),(2.4,10.),(2.4,10.5),(2.5,9.5))})
CURRENT="current_2.25_9_5"


def configure(ctrl,name):
    """Change lateral law only, carrying its normalized memory at the branch."""
    angle,rate,hz,bound=GAINS[name]
    old=ctrl.controller.attitude
    gain=replace(old.gains,kp_angle=angle,kp_rate=rate,command_lowpass_hz=hz,i_accel_limit=bound)
    if (bound is None) != (not isinstance(old,ExperimentalAttitudeController)):
        new=(AttitudeController(old.p,gain) if bound is None else
             ExperimentalAttitudeController(old.p,gain,integral_limit_rad_s2=bound))
        for axis in ("pitch_angle","yaw_angle","roll_angle","pitch_rate","yaw_rate","roll_rate"):
            before,after=getattr(old,"pid_"+axis),getattr(new,"pid_"+axis)
            after.integral,after.prev_err=before.integral,before.prev_err
        for key in ("lowpass_x","lowpass_y","lowpass_z","last_alloc","last_error","last_rate_des"):
            setattr(new,key,copy.deepcopy(getattr(old,key)))
        ctrl.controller.attitude=new
        old=new
    for pid in (old.pid_pitch_angle,old.pid_yaw_angle):pid.kp=angle
    for pid in (old.pid_pitch_rate,old.pid_yaw_rate):pid.kp=rate
    for filt in (old.lowpass_x,old.lowpass_y):filt.cutoff_hz=hz
    old.gains=gain


def base_origin(run):
    d=run["log"]
    for a,b in run["schedule"]:
        if (d["time"][a]>=10 and np.linalg.norm(np.degrees(run["omega"][a,:2]))<10 and
            d["tilt_deg"][a]<3 and abs(d["stick_right"][a])<=.1 and abs(d["stick_forward"][a])<=.1 and
            .9<=d["thrust_N"][a]/(run["params"].m*run["params"].g)<=1.15):
            return a
    raise ValueError(f"No declared quiet base in {run['id']}")


def delayed_chain(run,a,delay):
    """Reconstruct two seconds of the altered transport, not a stale old queue."""
    p=run["params"]; motor=load(run["settings"]/"vehicle.yaml").motor_dynamics
    chain=ActuatorChain(p,motor_model=motor["model"],motor_tau_s=motor["tau_s"],motor_deadtime_s=motor["deadtime_s"])
    t=run["log"]["time"]
    before=max(0,int(np.searchsorted(t,t[a]-2.)))
    pending=deque([(-math.inf,run["plant_commands"][before])])
    for k in range(before,a):
        physical_interval(None,chain,pending,t[k],t[k+1]-t[k],run["plant_commands"][k],delay,p)
    return chain,pending


def gain_trial(run,a,name,model,case,stress="nominal",actual_initial=None,event_direction=None):
    axis,sign,angle,inward=case
    d=run["log"]; start=float(d["time"][a]); dt=.01
    ctrl=copy.deepcopy(run["snapshots"][a]); configure(ctrl,name)
    p=run["params"]
    if stress=="lever_0.8":p=replace(p,L=.8*p.L)
    delay=run["transport_s"]+(.02 if stress=="delay_20ms" else 0.)
    chain,pending=(delayed_chain(run,a,delay) if stress=="delay_20ms" else copy.deepcopy(run["actuator_snapshots"][a]))
    env,_=load_state(run,a,model)
    yaw=float(quat_to_euler(run["q"][a])[2])
    euler=[0.,0.,yaw];euler[axis]=math.radians(sign*angle)
    w=np.array((0.,0.,run["omega"][a,2]));w[axis]=-sign*math.radians(inward)
    x=np.r_[[0.,0.,1.],np.zeros(3),euler_to_quat(*euler),w]
    if actual_initial is not None:x=actual_initial.copy()
    direction=projection(x[6:10]); direction/=np.linalg.norm(direction)
    if event_direction is not None:direction=np.asarray(event_direction)
    pilot=Pilot(throttle=run["pilots"][a].throttle,right=0.,forward=0.)
    if actual_initial is not None:pilot=run["pilots"][a]
    values=[]
    for k in range(601):
        err=float(np.degrees(np.linalg.norm(attitude_error(x[6:10],(1.,0.,0.,0.))[:2])))
        speed=float(np.degrees(np.linalg.norm(x[10:12])))
        tilt=float(np.degrees(np.linalg.norm(projection(x[6:10]))))
        cmd,_=ctrl.step(EstimatedState(quat=x[6:10],omega_b=x[10:]),dt,True,pilot)
        values.append((k*dt,float(np.degrees(projection(x[6:10])@direction)),err,speed,
                       int(cmd.sat_gimbal),math.degrees(cmd.gimbal_inner_rad),math.degrees(cmd.gimbal_outer_rad)))
        if tilt>=45 or k==600:break
        command=plant_command(p,run["motor_limit"],(cmd.motor_a,cmd.motor_b),(cmd.gimbal_inner_rad,cmd.gimbal_outer_rad))
        x=disturbed_interval(x,chain,pending,start+k*dt,dt,command,delay,p,env)
    trace=np.asarray(values)
    good=(trace[:,2]<=.5)&(trace[:,3]<=10.)
    bad=np.flatnonzero(~good)
    settle_index=bad[-1]+1 if len(bad) else 0
    settled=settle_index<len(good) and trace[-1,0]-trace[settle_index,0]>=1.-1e-8
    crossed=np.flatnonzero(trace[:,1]<=0)
    first=np.flatnonzero(good)
    row=dict(variant=name,ulog_base=run["id"],base_s=start,model=model,stress=stress,axis=axis,sign=sign,
        initial_tilt_deg=angle,initial_inward_dps=inward,
        first_in_band_s=float(trace[first[0],0]) if len(first) else None,
        settling_s=float(trace[settle_index,0]) if settled else None,
        settling_censored=not bool(settled),reached_tilt_stop=bool(trace[-1,2]>=45),
        rebound_deg=max(0.,-float(trace[:,1].min())),
        first_cross_s=float(trace[crossed[0],0]) if len(crossed) else None,
        sat_s=float(dt*trace[:-1,4].sum()),
        max_other_axis_tilt_deg=None)
    return row,trace


def ensure_snapshot(run,index):
    if index in run["snapshots"]:return
    start=max(i for i in run["snapshots"] if i<index)
    ctrl=copy.deepcopy(run["snapshots"][start])
    chain,pending=copy.deepcopy(run["actuator_snapshots"][start])
    d=run["log"];t=d["time"]
    for k in range(start,index):
        ctrl.step(EstimatedState(quat=run["q"][k],omega_b=run["omega"][k]),d["dt_s"][k],
                  run["engaged"][k],run["pilots"][k])
        physical_interval(None,chain,pending,t[k],t[k+1]-t[k],run["plant_commands"][k],run["transport_s"],run["params"])
    run["snapshots"][index]=ctrl
    run["actuator_snapshots"][index]=(chain,pending)


def recovery_job(run):
    selected=json.loads((OUT/"validation.json").read_text())["selected_model"]
    names=list(dict.fromkeys(("physical","past_constant",selected)))
    d=run["log"];vector=np.degrees(np.array([projection(q) for q in run["q"]]))
    neutral=(abs(d["stick_right"])<=.1)&(abs(d["stick_forward"])<=.1)
    view=dict(time=d["time"],vector=vector,fraction=d["thrust_N"]/(run["params"].m*run["params"].g),
        armed=d["armed"],offboard=d["offboard"],phase=np.where(neutral,d["phase"],0),
        stick_right=d["stick_right"],stick_forward=d["stick_forward"],rate_x_dps=d["rate_x_dps"],
        rate_y_dps=d["rate_y_dps"],err_x_deg=vector[:,0],err_y_deg=vector[:,1])
    events=detect_returns(view,5.,BROAD)
    rows=[]
    actual_profile={"candidate":"candidate_3_6_3.5","fast":"fast_2_8_5","fast_plus":CURRENT}[run["gains"]]
    traces={}
    for n,event in enumerate(events):
        if event["max_opposite_deg"] is None or not event["near_vertical"] or event["left_censored_trigger"]:continue
        a=event["peak_confirm_idx"]
        if d["time"][a]<7.:continue
        for index in (a,*[max(0,int(np.searchsorted(d["time"],d["time"][a]-age))) for age in (.2,.5,1.)]):
            ensure_snapshot(run,index)
        initial=np.r_[[0.,0.,1.],np.zeros(3),run["q"][a],run["omega"][a]]
        direction=(event["direction_x"],event["direction_y"])
        for model in names:
            metrics,trace=gain_trial(run,a,actual_profile,model,(0,1,0.,0.),actual_initial=initial,event_direction=direction)
            cross=metrics["first_cross_s"]
            if cross is None:
                prediction=0. if metrics["settling_s"] is not None else None
            elif cross+2.<=trace[-1,0]:
                prediction=max(0.,-float(trace[(trace[:,0]>=cross)&(trace[:,0]<=cross+2.),1].min()))
            else:prediction=None
            if metrics["reached_tilt_stop"]:prediction=None
            error=abs(prediction-event["max_opposite_deg"]) if prediction is not None else None
            rows.append(dict(ulog_id=run["id"],event_id=f"U{run['id']}-return-{n}",profile=run["gains"],
                model=model,origin_s=float(d["time"][a]),observed_cross_s=event["cross_s"],
                observed_rebound_deg=event["max_opposite_deg"],predicted_rebound_deg=prediction,
                cross_time_error_s=None if cross is None else float(d["time"][a]+cross-event["cross_s"]),
                absolute_rebound_error_deg=error,predicted_tip=metrics["reached_tilt_stop"],
                failed_or_censored=prediction is None,
                # Explicit failure penalty is separated from valid numeric MAE.
                error_with_failure_penalty_deg=error if error is not None else max(0.,45-event["max_opposite_deg"])))
            if run["id"]==119 and abs(d["time"][a]-79.8)<1.:
                traces[f"U119_{n}_{model}"]=trace.tolist()
    print("Return predictions",run["id"],len(rows),flush=True)
    return rows,traces


def recovery_validation(runs):
    rows=[];traces={}
    with ProcessPoolExecutor(max_workers=2) as pool:
        for group,curves in pool.map(recovery_job,runs.values()):
            rows.extend(group);traces.update(curves)
    data=pd.DataFrame(rows)
    data.to_csv(OUT/"recovery_predictions.csv",index=False,lineterminator="\n")
    score=[]
    for (run,model),g in data.groupby(["ulog_id","model"]):
        score.append(dict(ulog_id=int(run),model=model,n=len(g),valid_predictions=int(g.absolute_rebound_error_deg.notna().sum()),
            failed_or_censored=int(g.failed_or_censored.sum()),rebound_mae_deg=float(g.absolute_rebound_error_deg.mean()),
            failure_penalized_mae_deg=float(g.error_with_failure_penalty_deg.mean()),
            median_cross_timing_absolute_error_s=float(g.cross_time_error_s.abs().median())))
    pd.DataFrame(score).to_csv(OUT/"recovery_scores.csv",index=False,lineterminator="\n")
    write_json("recovery_traces.json",traces)
    write_json("recovery_method.json",dict(source_sha256=sha(__file__),
        origins="All complete neutral-stick 5 deg return events after 7 s, begin at online 1 deg crest reversal confirmation",
        inputs="Origin q/rate, past-only load state and controller/actuator history; held neutral-range pilot thereafter",
        target="Opposite-side maximum over 2 s from forecast's own crossing, compared to same actual event target; also crossing timing error",
        failures="No crossing and no settlement, tilt stop or incomplete 2 s forecast is a failed/censored forecast; retain counts and separate explicit 45deg penalty"))


def gain_job(job):
    run,a,name,model,cases,stress=job
    rows=[]
    for case in cases:
        row,_=gain_trial(run,a,name,model,case,stress)
        rows.append(row)
    print("Gain",name,"base",run["id"],model,stress,flush=True)
    return rows


def gain_summary(frame):
    rows=[]
    for name,g in frame.groupby("variant"):
        rows.append(dict(variant=name,n=len(g),median_first_band_s=float(g.first_in_band_s.fillna(7.).median()),
            median_settling_s=float(g.settling_s.fillna(7.).median()),max_rebound_deg=float(g.rebound_deg.max()),
            median_rebound_deg=float(g.rebound_deg.median()),censored=int(g.settling_censored.sum()),
            tip_count=int(g.reached_tilt_stop.sum()),mean_sat_s=float(g.sat_s.mean())))
    return pd.DataFrame(rows)


def gain_search(runs,robust=False,reuse=True):
    validation=json.loads((OUT/"validation.json").read_text())
    model=validation["selected_model"]
    cases=[(axis,sign,angle,speed) for axis in (0,1) for sign in (-1,1)
           for angle,speed in ((5.,0.),(12.,40.),(12.,80.))]
    if not robust:
        base=runs[113];a=base_origin(base)
        previous=(pd.read_csv(OUT/"gain_coarse.csv") if reuse and (OUT/"gain_coarse.csv").exists() else None)
        done=set(previous.variant) if previous is not None else set()
        jobs=[(base,a,name,model,cases,"nominal") for name in GAINS if name not in done]
        filename="gain_coarse"
    else:
        coarse=pd.read_csv(OUT/"gain_coarse.csv")
        summary=gain_summary(coarse)
        base=summary[summary.variant==CURRENT].iloc[0]
        # All strict/weak aggregate improvements plus four best compromises.
        possible=summary[(summary.median_settling_s<=base.median_settling_s)&
                         (summary.max_rebound_deg<=base.max_rebound_deg)&(summary.censored<=base.censored)]
        best=summary.sort_values(["tip_count","censored","median_settling_s","max_rebound_deg"]).head(4)
        names=list(dict.fromkeys([CURRENT,"fast_2_8_5","candidate_3_6_3.5","retuned_2_6_3.5","old_1.6_4_3.5",*possible.variant,*best.variant]))
        # Restrict the expensive stress study to the concrete candidates; preserve
        # every coarse result regardless of whether it entered this second stage.
        jobs=[]
        for run_id in (113,117,119):
            run=runs[run_id];a=base_origin(run)
            for name in names:
                for assumed_model,stress in (("physical","nominal"),(model,"nominal"),
                                             (model,"delay_20ms"),(model,"lever_0.8")):
                    jobs.append((run,a,name,assumed_model,cases,stress))
        filename="gain_robust"
        previous=(pd.read_csv(OUT/"gain_robust.csv") if reuse and (OUT/"gain_robust.csv").exists() else None)
        if previous is not None:
            done=set(map(tuple,previous[["ulog_base","variant","model","stress"]].drop_duplicates().values))
            jobs=[job for job in jobs if (job[0]["id"],job[2],job[3],job[5]) not in done]
    rows=[]
    with ProcessPoolExecutor(max_workers=2) as pool:
        for group in pool.map(gain_job,jobs):rows.extend(group)
    frame=pd.DataFrame(rows)
    if previous is not None:frame=pd.concat([previous,frame],ignore_index=True)
    frame.to_csv(OUT/f"{filename}.csv",index=False,lineterminator="\n")
    summary=gain_summary(frame)
    summary.to_csv(OUT/f"{filename}_summary.csv",index=False,lineterminator="\n")
    write_json(f"{filename}_method.json",dict(gains=GAINS,cases=cases,selected_model=model,jobs=len(jobs),
        source_sha256=sha(__file__),method="Same pre-origin controller/filter/integrator/actuator memories, "
        "same throttle and neutral future sticks; deliberate 5/12 deg releases with 0/40/80 deg/s inward rate, both axes/signs. "
        "0.5 deg and 10 deg/s settling with 1 s dwell, 6 s horizon. Censored settling uses 7 s ONLY for ranking. "
        "No hardware changes. 20 ms added transport reconstructs 2 s old-command actuator history; lever 0.8 is assumed stress, not measured uncertainty."))
    print(summary.sort_values(["tip_count","censored","median_settling_s"]).to_string(index=False),flush=True)


def finalize(runs):
    frame=pd.read_csv(OUT/"gain_robust.csv")
    keys=["ulog_base","model","stress","axis","sign","initial_tilt_deg","initial_inward_dps"]
    baseline=frame[frame.variant==CURRENT]
    paired=[]
    all_pairs=[]
    for name,group in frame.groupby("variant"):
        table=group.merge(baseline,on=keys,suffixes=("_new","_base"),validate="one_to_one")
        ds=table.settling_s_new.fillna(7)-table.settling_s_base.fillna(7)
        dr=table.rebound_deg_new-table.rebound_deg_base
        df=table.first_in_band_s_new.fillna(7)-table.first_in_band_s_base.fillna(7)
        paired.append(dict(variant=name,n=len(table),faster_settling=int((ds<-.005).sum()),
            smaller_rebound=int((dr<-.005).sum()),both_strict=int(((ds<-.005)&(dr<-.005)).sum()),
            neither_worse=int(((ds<=.005)&(dr<=.005)).sum()),
            mean_settling_change_s=float(ds.mean()),median_settling_change_s=float(ds.median()),
            median_first_band_change_s=float(df.median()),median_rebound_change_deg=float(dr.median()),
            worst_settling_loss_s=float(ds.max()),worst_rebound_loss_deg=float(dr.max())))
        for k in range(len(table)):
            all_pairs.append(dict(variant=name,**{key:table[key].iloc[k].item() if hasattr(table[key].iloc[k],"item") else table[key].iloc[k] for key in keys},
                settling_change_s=float(ds.iloc[k]),first_band_change_s=float(df.iloc[k]),rebound_change_deg=float(dr.iloc[k])))
    pd.DataFrame(paired).to_csv(OUT/"gain_paired_summary.csv",index=False,lineterminator="\n")
    pd.DataFrame(all_pairs).to_csv(OUT/"gain_paired_cases.csv",index=False,lineterminator="\n")
    scores=pd.read_csv(OUT/"forecast_scores.csv")
    chosen=json.loads((OUT/"validation.json").read_text())["selected_model"]
    names=["physical","past_constant",chosen]
    fig,axes=plt.subplots(1,3,figsize=(14.3,4.5))
    for model,label in zip(names,("original physics","unbounded past load","bounded past load")):
        data=scores[(scores.horizon_s==1.)&(scores.method==model)].sort_values("ulog_id")
        axes[0].plot(range(len(data)),data.tilt_rmse_deg,"o-",label=label,lw=1.2,ms=4)
    ids=sorted(runs)
    axes[0].set_xticks(range(len(ids)),ids,rotation=45)
    axes[0].axvline(4.5,color="black",ls="--",lw=.7)
    axes[0].set(xlabel="ULog ID (right of line: held out)",ylabel="1 s attitude endpoint RMSE (deg)")
    axes[0].legend(fontsize=7)
    summary=gain_summary(frame)
    labels={CURRENT:"2.25/9/5", "fast_2_8_5":"2/8/5","candidate_3_6_3.5":"3/6/3.5",
            "retuned_2_6_3.5":"2/6/3.5","old_1.6_4_3.5":"1.6/4/3.5",
            "a2.35_r9.5":"2.35/9.5/5","a2.4_r9.5":"2.4/9.5/5","a2.5_r9":"2.5/9/5","a2.25_r10":"2.25/10/5"}
    offsets={"a2.35_r9.5":(-65,-7),"a2.4_r9.5":(-28,20),CURRENT:(5,-13),
             "a2.5_r9":(-20,10),"old_1.6_4_3.5":(-48,4),"fast_2_8_5":(4,-14)}
    for _,r in summary.iterrows():
        axes[1].scatter(r.median_settling_s,r.median_rebound_deg,s=45,color="#c65f23" if r.variant==CURRENT else "#287da0")
        axes[1].annotate(labels.get(r.variant,r.variant),(r.median_settling_s,r.median_rebound_deg),
                         xytext=offsets.get(r.variant,(4,4)),textcoords="offset points",fontsize=7,
                         arrowprops=dict(arrowstyle="-",lw=.5,color="gray"))
    axes[1].set(xlabel="median settling time (s)",ylabel="median rebound (deg)",xlim=(2.38,3.19))
    pairs=pd.DataFrame(all_pairs)
    for name in ("a2.35_r9.5","a2.5_r9"):
        g=pairs[pairs.variant==name]
        axes[2].scatter(g.settling_change_s,g.rebound_change_deg,s=17,alpha=.6,label=labels[name])
    axes[2].axvline(0,color="black",lw=.7);axes[2].axhline(0,color="black",lw=.7)
    axes[2].set(xlabel="paired settling change from 2.25/9/5 (s)",ylabel="paired rebound change (deg)")
    axes[2].legend(fontsize=7)
    for ax in axes:ax.grid(alpha=.2)
    fig.suptitle("Whole-flight prediction and gain tradeoffs; simulated gains share identical starting conditions",fontsize=11)
    fig.tight_layout()
    for ext in ("png","svg"):fig.savefig(OUT/f"model_and_gain_comparison.{ext}",dpi=170)
    plt.close(fig)
    # Existing-state command replay: command burden, not predicted vibration.
    from r6b_r9_braking_sensitivity import ring_activity
    burden=[]
    for number in (113,117,119):
        run=runs[number];a=base_origin(run);d=run["log"];t=d["time"]
        b=int(np.searchsorted(t,t[a]+3.))
        for name in (CURRENT,"a2.35_r9.5","a2.4_r9.5","a2.5_r9"):
            ctrl=copy.deepcopy(run["snapshots"][a]);configure(ctrl,name)
            angles=[];sat=[]
            for k in range(a,b):
                cmd,_=ctrl.step(EstimatedState(quat=run["q"][k],omega_b=run["omega"][k]),d["dt_s"][k],True,run["pilots"][k])
                angles.append(np.degrees((cmd.gimbal_inner_rad,cmd.gimbal_outer_rad)));sat.append(int(cmd.sat_gimbal))
            burden.append(dict(ulog_id=number,variant=name,**ring_activity(t[a:b],np.asarray(angles),np.asarray(sat))))
    pd.DataFrame(burden).to_csv(OUT/"command_burden.csv",index=False,lineterminator="\n")
    print(pd.DataFrame(paired).to_string(index=False),flush=True)


def numerics(runs):
    import r6b_r9_prediction as pred
    import r6b_r9_braking as brake
    model=json.loads((OUT/"validation.json").read_text())["selected_model"]
    coarse=pd.read_csv(OUT/"gain_robust.csv")
    pred.PLANT_STEP=brake.PLANT_STEP=.001
    rows=[]
    for number in (113,119):
        run=runs[number];a=base_origin(run);t=run["log"]["time"]
        for index in (a,max(0,int(np.searchsorted(t,t[a]-.5)))):
            run["actuator_snapshots"][index]=delayed_chain(run,index,run["transport_s"])
        for name in (CURRENT,"a2.35_r9.5","a2.4_r9.5","a2.5_r9"):
            for case in ((0,1,5.,0.),(1,1,12.,80.),(0,-1,12.,40.)):
                row,_=gain_trial(run,a,name,model,case)
                base=coarse[(coarse.ulog_base==number)&(coarse.variant==name)&(coarse.model==model)&(coarse.stress=="nominal")&
                    (coarse.axis==case[0])&(coarse.sign==case[1])&(coarse.initial_tilt_deg==case[2])&(coarse.initial_inward_dps==case[3])].iloc[0]
                row.update(plant_step_s=.001,settling_change_from_2ms_s=None if row["settling_s"] is None or pd.isna(base.settling_s) else row["settling_s"]-base.settling_s,
                    rebound_change_from_2ms_deg=row["rebound_deg"]-base.rebound_deg)
                rows.append(row)
    pd.DataFrame(rows).to_csv(OUT/"integration_step_check.csv",index=False,lineterminator="\n")
    print(pd.DataFrame(rows)[["variant","ulog_base","initial_inward_dps","settling_change_from_2ms_s","rebound_change_from_2ms_deg"]].to_string(index=False),flush=True)


def path_job(job):
    run,names=job
    rows=[]
    for a,b in run["schedule"]:
        t=run["log"]["time"]
        for name in names:
            env,_=load_state(run,a,name)
            trace,tip=rollout(run,a,b,env)
            # Evaluation only, after all propagation is finished. Score the
            # complete path at 20 Hz so a lucky endpoint cannot hide a swing.
            ix=np.unique(np.r_[np.arange(0,len(trace),5),len(trace)-1])
            error=np.array([math.degrees(np.linalg.norm(attitude_error(trace[i,6:10],run["q"][a+i])[:2])) for i in ix])
            for horizon in (1.,3.):
                use=t[a+ix]-t[a]<=horizon+1e-6
                rows.append(dict(ulog_id=run["id"],origin_idx=a,start_s=float(t[a]),model=name,horizon_s=horizon,
                    path_rmse_deg=float(np.sqrt(np.mean(error[use]**2))),max_path_error_deg=float(error[use].max()),
                    initial_tilt_deg=float(run["log"]["tilt_deg"][a]),
                    initial_rate_dps=float(np.degrees(np.linalg.norm(run["omega"][a,:2]))),predicted_tip=tip))
    return rows


def diagnostics(runs):
    validation=json.loads((OUT/"validation.json").read_text())
    chosen=validation["selected_model"]
    names=list(dict.fromkeys(("physical","past_constant",chosen)))
    rows=[]
    with ProcessPoolExecutor(max_workers=2) as pool:
        for group in pool.map(path_job,[(r,names) for r in runs.values()]):rows.extend(group)
    frame=pd.DataFrame(rows)
    frame.to_csv(OUT/"path_errors.csv",index=False,lineterminator="\n")
    scores=frame.groupby(["ulog_id","model","horizon_s"]).agg(n=("origin_idx","size"),
        path_rmse_deg=("path_rmse_deg",lambda x:np.sqrt(np.mean(x**2))),max_error_deg=("max_path_error_deg","max")).reset_index()
    scores.to_csv(OUT/"path_scores.csv",index=False,lineterminator="\n")
    errors=pd.read_csv(OUT/"forecast_errors.csv")
    # Retrospective whole-flight model choice. Each fold selects its cap/decay
    # using other flights only; no new physical coefficient identification.
    scores0=score_forecasts(errors)
    fold_rows=[]
    for held in sorted(runs):
        other=scores0[(scores0.ulog_id!=held)&scores0.horizon_s.isin((1.,3.))&scores0.method.isin(MODELS)]
        losses=other.groupby("method").tilt_rmse_deg.mean()
        best=str(losses.idxmin())
        for h in (1.,3.):
            a=scores0[(scores0.ulog_id==held)&(scores0.horizon_s==h)&(scores0.method==best)].iloc[0]
            b=scores0[(scores0.ulog_id==held)&(scores0.horizon_s==h)&(scores0.method=="physical")].iloc[0]
            fold_rows.append(dict(held_out=held,horizon_s=h,selected_using_other_flights=best,
                selected_rmse_deg=float(a.tilt_rmse_deg),physical_rmse_deg=float(b.tilt_rmse_deg)))
    pd.DataFrame(fold_rows).to_csv(OUT/"whole_flight_selection.csv",index=False,lineterminator="\n")
    # Distributional calibration: report actual test coverage rather than
    # calling a wide or shifted band a guaranteed 90% prediction interval.
    coverage=[]
    for name in names:
        for h in (.25,1.,3.):
            cal=errors[(errors.ulog_id.isin(TRAIN))&(errors.method==name)&(errors.horizon_s==h)]
            test=errors[(errors.ulog_id.isin(VALID))&(errors.method==name)&(errors.horizon_s==h)]
            radius=float(cal.tilt_error_deg.quantile(.9))
            coverage.append(dict(method=name,horizon_s=h,calibration_90pct_radius_deg=radius,
                held_out_coverage=float(np.mean(test.tilt_error_deg<=radius)),test_n=len(test)))
    write_json("diagnostics.json",dict(path_models=names,whole_flight_folds=fold_rows,
        coverage=coverage,method="Whole 3 s trajectory scored at 20 Hz after propagation; all contacts retained. "
        "Retrospective whole-flight parameter selection uses no held-out labels. Coverage is observed, not an iid conformal guarantee."))
    print(scores[scores.ulog_id.isin(VALID)].to_string(index=False),flush=True)


def history(runs):
    old=pd.read_csv(ROOT/"out/r6b_r9_braking_20261103/flown/run_comparison.csv")
    configurations=pd.read_csv(ROOT/"out/r6b_r9_braking_20261103/flown/rebuilt_configurations.csv")
    rows=[]
    for _,r in old.iterrows():
        match=configurations[configurations.folder==r.folder].iloc[0]
        rows.append(dict(period="October 11 rebuilt",run=r.run,profile=r.profile,angle_p=float(r.angle_p),
            rate_p=float(r.rate_p),rate_i=float(r.rate_i),lpf_hz=float(r.lpf_hz),
            configuration_id=match.configuration_id,source=r.folder,source_sha256=sha(ROOT/"logs/pi"/r.folder/"controller.csv"),
            powered_definition="Pi armed/offboard/fly with positive requested thrust; motors enabled per run arguments",
            active_s=float(r.fly_seconds),full_tracking_rms_deg=None if pd.isna(r.fly_error_rms_deg) else float(r.fly_error_rms_deg),
            common_neutral_gate_s=float(r.gate_seconds),
            common_gate_error_rms_deg=None if pd.isna(r.gate_error_rms_deg) else float(r.gate_error_rms_deg),context=r.context))
    inventory=json.loads(SOURCE.read_text())
    native={r["id"]:r for r in inventory["sources"]}
    ground={r["ground_run"]:r for r in inventory["ground"]}
    gs_names={109:"20261103_231007_flight",110:"20261103_231301_flight",111:"20261103_231610_flight",
        113:"20261103_233713_flight",114:"20261104_002721_flight",115:GS[115],116:"20261104_004432_flight",
        117:"20261104_004711_flight",118:"20261104_004905_flight",119:GS[119]}
    for number,run in runs.items():
        gain=load_gains(run["gains"],run["settings"]/"gains.yaml")
        row=native[number]["intervals"][0]
        rows.append(dict(period="November 3 night/4 replacement motors",run=f"U{number}",profile=run["gains"],
            angle_p=gain.kp_angle,rate_p=gain.kp_rate,rate_i=gain.ki_rate,lpf_hz=gain.command_lowpass_hz,
            configuration_id="replacement_motors_20261103",source=native[number]["path"],source_sha256=native[number]["sha256"],
            powered_definition="Native max motor command >0.20",active_s=row["powered_s"],
            full_tracking_rms_deg=ground[gs_names[number]]["tracking_rms_20hz_deg"],
            common_neutral_gate_s=None,common_gate_error_rms_deg=None,
            context="Contact/input conditions in whole-session report; native+20Hz GS reconstruction" if run["derived"] else
                    "Pi CSV plus matched native ULog; contacts retained"))
    pd.DataFrame(rows).to_csv(OUT/"all_flown_gains.csv",index=False,lineterminator="\n")
    write_json("gain_history.json",dict(early_props_off=dict(angle_p=2.2,rate_p=7.,rate_i=10.,lpf_hz=0.,
        observation="12.7 Hz props-off/motors-stopped oscillation; not a flight gain comparison",
        raw_csv="logs/pi/20261006_140843_tilt_armed2/controller.csv",
        raw_csv_sha256=sha(ROOT/"logs/pi/20261006_140843_tilt_armed2/controller.csv"),
        gain_provenance="Gain numbers documented in contemporaneous bench report; this retained raw folder has no settings/run selection file",
        source="docs/vehicle/gimbal_shake.md",sha256=sha(ROOT/"docs/vehicle/gimbal_shake.md")),
        rows=rows,note="October and November hardware/support/input conditions differ. Numeric RMS across these rows is not a causal gain ranking. "
        "R7/R8b were fast 2/8/5, R9 returned to candidate 3/6/3.5, R10/R10b/R11 were retuned 2/6/3.5. "
        "R8 and R3 attempt are idle/no-arm evidence, not meaningful powered gain responses."))


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("stage",choices=("all","prepare","validate","refine","gains","robust","diagnostics","history","returns","finalize","numerics"))
    args=parser.parse_args()
    safe_output(OUT).mkdir(parents=True,exist_ok=True)
    for name in ("settings","prepared.pkl","preparation.json","forecast_errors.csv","forecast_scores.csv","validation.json",
                 "initial_validation.json","initial_forecast_scores.csv","gain_coarse.csv","gain_coarse_summary.csv",
                 "gain_robust.csv","gain_robust_summary.csv","gain_coarse_method.json","gain_robust_method.json",
                 "gain_paired_cases.csv","gain_paired_summary.csv","path_errors.csv","path_scores.csv",
                 "whole_flight_selection.csv","diagnostics.json","recovery_predictions.csv","recovery_scores.csv",
                 "recovery_traces.json","recovery_method.json","all_flown_gains.csv","gain_history.json",
                 "model_and_gain_comparison.png","model_and_gain_comparison.svg","command_burden.csv","integration_step_check.csv"):
        safe_output(OUT/name)
    for name in ("vehicle.yaml","gains.yaml","flight.yaml","px4.yaml"):safe_output(OUT/"settings"/name)
    safe_output(OUT/"source_versions").mkdir(exist_ok=True)
    safe_output(OUT/"source_versions"/(sha(__file__)+".py")).write_bytes(Path(__file__).read_bytes())
    if args.stage=="all":
        runs=prepare_runs()
        validate(runs)
        diagnostics(runs)
        history(runs)
        gain_search(runs,reuse=False)
        gain_search(runs,robust=True,reuse=False)
        recovery_validation(runs)
        finalize(runs)
        numerics(runs)
        return
    if args.stage=="prepare":
        prepare_runs()
    else:
        with (OUT/"prepared.pkl").open("rb") as stream:
            runs=pickle.load(stream)
        if args.stage in ("validate","refine"):
            validate(runs,append=args.stage=="refine")
        elif args.stage=="diagnostics":diagnostics(runs)
        elif args.stage=="history":history(runs)
        elif args.stage=="returns":recovery_validation(runs)
        elif args.stage=="finalize":finalize(runs)
        elif args.stage=="numerics":numerics(runs)
        else:
            gain_search(runs,robust=args.stage=="robust")


if __name__=="__main__":
    main()
