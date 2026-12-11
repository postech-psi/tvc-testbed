"""Compare nominal pilot target tracking, separately from the recorded disturbance returns.

python tools/analysis/r6b_r9_lean_steps.py
"""
import copy
import csv
import hashlib
import json
import math
import sys
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"src/tvc_control"))
from r6b_r9_braking import VARIANTS, configure
from r6b_r9_prediction import (TRAIN, UPRIGHT, advance, dataset, fit_model, physical_interval,
                                plant_command, prepare, projection, training_part)
from lean_response import allocated_body_moment, modelled
from tvc_control.control.flight import Pilot
from tvc_control.control.mathx import attitude_error
from tvc_control.control.types import EstimatedState
from verify_cleanup import local


OUT = "out/r6b_r9_braking_20261103/responsiveness"
DT = .01
AMPLITUDE = 3.
HOLD = 12.
TRIM = 20.
THROTTLE = .53125             # R9 stick curve requests 1.00 x weight
FIELDS = ("time_s","lean_deg","internal_target_deg","tilt_deg","rate_dps",
          "inner_deg","outer_deg","saturated","requested_thrust_N")


def csv_file(name,rows):
    with local(OUT+"/"+name).open("w",encoding="utf-8",newline="") as f:
        writer = csv.DictWriter(f,rows[0],lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def fresh(setup,plant,empirical):
    p = setup["params"]
    return dict(p=p, plain=modelled(p), ctrl=copy.deepcopy(setup["snapshots"][0]),
                motor_limit=setup["motor_limit"],transport=setup["transport_s"],
                actuators=copy.deepcopy(setup["actuator_snapshots"][0]),
                body=np.r_[[0.,0.,1.],np.zeros(3),UPRIGHT,np.zeros(3)],
                t=0.,plant=plant, empir=np.array(empirical["coefficients"]).T,
                lag=empirical["delay_s"], history=deque([(-math.inf,np.zeros(2))]))


def advance_one(s,pilot,body_free=True):
    x,p = s["body"],s["p"]
    q,w = x[6:10],x[10:]
    cmd,_ = s["ctrl"].step(EstimatedState(quat=q,omega_b=w),DT,True,pilot)
    proj = np.degrees(projection(q))
    row = [s["t"],proj[1],np.degrees(s["ctrl"].setpoint.yaw_des),np.linalg.norm(proj),
           np.degrees(np.linalg.norm(w[:2])),np.degrees(cmd.gimbal_inner_rad),
           np.degrees(cmd.gimbal_outer_rad),int(cmd.sat_gimbal),cmd.thrust_n]
    if s["plant"]=="physical":
        chain,pending = s["actuators"]
        plant_u = plant_command(p,s["motor_limit"],(cmd.motor_a,cmd.motor_b),
                                (cmd.gimbal_inner_rad,cmd.gimbal_outer_rad))
        result = physical_interval(x if body_free else None,chain,pending,s["t"],DT,
                                   plant_u,s["transport"],p)
        if body_free:
            s["body"]=result
    else:
        moment = allocated_body_moment((cmd.gimbal_inner_rad,cmd.gimbal_outer_rad),
                                        cmd.thrust_n,cmd.tau_p_nm,s["plain"])
        s["history"].append((s["t"],np.array([moment[0]/p.Ix,moment[1]/p.Iy])))
        while len(s["history"])>1 and s["history"][1][0]<=s["t"]-s["lag"]:
            s["history"].popleft()
        if body_free:
            gain, stiffness, damping, bias = s["empir"]
            body_tilt = -np.array(attitude_error(q,UPRIGHT)[:2])
            acceleration = gain*s["history"][0][1]-stiffness*body_tilt-damping*w[:2]+bias
            next_w = w.copy()
            next_w[:2] += DT*acceleration
            x[6:10] = advance(q,.5*(w+next_w),DT)
            x[10:] = next_w
    s["t"]+=DT
    return row


def warmup(setup,plant,empirical,trim_s=TRIM):
    s = fresh(setup,plant,empirical)
    # During synthetic spool-up, constrain the attitude at level. No physical
    # positioning/support force is supplied once the free neutral warmup begins.
    for i in range(600):
        advance_one(s,Pilot(throttle=0. if i<250 else THROTTLE),False)
    neutral = [advance_one(s,Pilot(throttle=THROTTLE)) for _ in range(round(trim_s/DT))]
    tail = np.array(neutral[-200:])
    return s,dict(neutral_before_step_s=trim_s,prestep_lean_deg=float(tail[-1,1]),
                  prestep_lean_span_2s_deg=float(np.ptp(tail[:,1])),
                  prestep_tilt_max_2s_deg=float(tail[:,3].max()),
                  prestep_rate_max_2s_dps=float(tail[:,4].max()),
                  prestep_thrust_N=float(tail[-1,8]))


def reach(t,y,threshold):
    inds = np.flatnonzero(y>=threshold)
    if not len(inds):
        return None
    i = inds[0]
    if not i:
        return float(t[i])
    return float(t[i-1] + (t[i]-t[i-1])*(threshold-y[i-1])/(y[i]-y[i-1]))


def settle(t,y):
    outside = np.flatnonzero(abs(y-AMPLITUDE)>.1*AMPLITUDE)
    i = outside[-1]+1 if len(outside) else 0
    return float(t[i]) if i<len(t) and t[-1]-t[i]>=1.-1e-8 else None


def trial(args):
    plant,variant,warm=args
    curves={}
    for sign in (0,-1,1):
        s=copy.deepcopy(warm)
        configure(s["ctrl"],variant)
        pilot=Pilot(throttle=THROTTLE,forward=sign*AMPLITUDE/5.)
        values = np.array([advance_one(s,pilot) for _ in range(round(HOLD/DT)+1)])
        values[:,0] = np.arange(len(values))*DT
        if np.max(values[:,3])>=45. or not np.isfinite(values).all():
            raise ValueError(f"out of nominal attitude domain: {plant}/{variant}/{sign}")
        curves[sign]=values
    rows,traces=[],[]
    for sign,curve in curves.items():
        if sign:
            t=curve[:,0]
            relative=sign*(curve[:,1]-curves[0][:,1]); absolute=sign*curve[:,1]
            t10,t90=reach(t,relative,.1*AMPLITUDE),reach(t,relative,.9*AMPLITUDE)
            rows.append(dict(plant=plant,variant=variant,sign=sign,t10_s=t10,t90_s=t90,
                             rise_10_90_s=None if t90 is None or t10 is None else t90-t10,
                             settling_10pct_s=settle(t,relative),absolute_settling_10pct_s=settle(t,absolute),
                             peak_over_target_deg=max(0.,float(relative.max()-AMPLITUDE)),
                             final_increment_deg=float(relative[-1]),final_absolute_deg=float(absolute[-1]),
                             sat_s=float(DT*curve[:-1,7].sum()),internal_t90_s=reach(t,sign*curve[:,2],.9*AMPLITUDE)))
        for row in curve[::5]:
            traces.append(dict(plant=plant,variant=variant,sign=sign,**dict(zip(FIELDS,row))))
    return rows,traces


def main():
    local(OUT).mkdir(parents=True,exist_ok=True)
    setup=dataset("R9")
    prepare(setup,{0})
    train={key:dataset(key) for key in TRAIN}
    empirical=fit_model([training_part(train[key],window) for key,window in TRAIN.items()])
    jobs=[]
    meta=dict(step_deg=AMPLITUDE,active_target="forward stick +/-0.6, right stick zero",
              response="world body-longitudinal-axis tilt projected about inertial +y; paired "
                       "neutral at same variant and same initial state subtracted before timing",
              settling="inside +/-0.3 deg until the last sample with at least one second remaining",
              controller_step_s=DT,physical_RK4_step_s=.002,hold_s=HOLD,initial_height_m=1.,
              vertical="pilot thrust equal to one archived reference weight; no ground/contact/altitude control",
              noise="none",training={k:v["hashes"]["controller.csv"] for k,v in train.items()},
              flight_setup=setup["hashes"], source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
              empirical_model=empirical)
    for plant in ("physical","empirical"):
        s,meta[plant+"_primary_trim"]=warmup(setup,plant,empirical)
        for variant in VARIANTS:
            jobs.append((plant,variant,s))
    long_trim,meta["empirical_120s_trim_sensitivity"]=warmup(setup,"empirical",empirical,120.)
    sensitivity_jobs=[("empirical",variant,long_trim) for variant in VARIANTS]
    rows,traces,sensitivity=[],[],[]
    with ProcessPoolExecutor(max_workers=3) as pool:
        for results,curves in pool.map(trial,jobs):
            rows.extend(results)
            traces.extend(curves)
        for results,_ in pool.map(trial,sensitivity_jobs):
            sensitivity.extend(results)
    csv_file("step_metrics.csv",rows)
    csv_file("step_20Hz.csv",traces)
    csv_file("empirical_long_trim.csv",sensitivity)
    local(OUT+"/method.json").write_text(json.dumps(meta,indent=2,allow_nan=False)+"\n",
                                        encoding="utf-8",newline="\n")
    print(len(rows),"paired signed steps")


if __name__=="__main__":
    main()
