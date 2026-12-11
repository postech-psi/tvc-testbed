"""Offline checks for braking proposals. No vehicle settings or hardware access.

python tools/analysis/r6b_r9_braking_sensitivity.py
"""
import copy
import csv
import hashlib
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np
from scipy.signal import welch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src/tvc_control"))
from r6b_r9_braking import VARIANTS, configure, initial_state, simulate
from r6b_r9_prediction import dataset, physical_interval, prepare
from r6b_r9_returns import detect_returns, load_run
from tvc_control.control.types import EstimatedState
from verify_cleanup import local


OUT = "out/r6b_r9_braking_20261103/robustness"
FOCAL_CROSSINGS = {"R6b":61.7732, "R9":94.2742}


def write_rows(name, rows):
    with local(f"{OUT}/{name}").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def ring_activity(t, angles, saturation):
    """Command RMS in 8–16 Hz. Uniform interpolation, Welch 2 s Hann, 50% overlap."""
    grid = np.arange(t[0],t[-1],.01)
    out = {}
    for axis, key in enumerate(("inner", "outer")):
        signal = np.interp(grid,t,angles[:,axis])
        hz, psd = welch(signal,fs=100.,window="hann",nperseg=200,noverlap=100,
                        detrend="constant",scaling="density")
        select = (hz>=8.) & (hz<=16.)
        out[f"{key}_band_rms_deg"] = float(np.sqrt(np.sum(psd[select])*(hz[1]-hz[0])))
        out[f"{key}_slew_rms_dps"] = float(np.sqrt(np.mean(np.diff(signal)**2))/.01)
    out["sat_s"] = float(np.sum(np.diff(t) * saturation[:-1]))
    return out


def quiet():
    r = dataset("R9")
    log = r["log"]
    t = log["time"]
    indices = np.flatnonzero((t>=25.) & (t<33.))
    if np.max(np.diff(t[indices]))>.03 or not np.all((log["phase"][indices]==3) & (log["armed"][indices]==1)):
        raise ValueError("R9 quiet window coverage changed")
    prepare(r,{indices[0]})
    archived = np.column_stack((log["gimbal_inner_deg"][indices],log["gimbal_outer_deg"][indices]))
    recorded = ring_activity(t[indices],archived,log["sat_gimbal"][indices].astype(bool))
    rows = []
    for variant, (angle, rate, cutoff) in VARIANTS.items():
        ctrl = copy.deepcopy(r["snapshots"][indices[0]])
        configure(ctrl,variant)
        angles, sat = [], []
        for i in indices:
            cmd, _ = ctrl.step(EstimatedState(quat=r["q"][i],omega_b=r["omega"][i]),
                               log["dt_s"][i],True,r["pilots"][i])
            angles.append(np.degrees([cmd.gimbal_inner_rad,cmd.gimbal_outer_rad]))
            sat.append(ctrl.controller.attitude.last_alloc.gimbal_saturated)
        angles = np.asarray(angles)
        measurement = ring_activity(t[indices],angles,np.asarray(sat))
        for key in ("inner","outer"):
            field = f"{key}_band_rms_deg"
            measurement[f"{key}_screen_limit_deg"] = recorded[field]+max(.02,.25*recorded[field])
        passes = (measurement["sat_s"]<=recorded["sat_s"]+.10 and
                  all(measurement[f"{k}_band_rms_deg"]<=measurement[f"{k}_screen_limit_deg"]
                      for k in ("inner","outer")))
        row = dict(variant=variant,kp_angle=angle,kp_rate=rate,cutoff_hz=cutoff,
                   rms_command_difference_vs_archived_deg=float(np.sqrt(np.mean((angles-archived)**2))),
                   **measurement,command_screen_pass=passes)
        rows.append(row)
    reference = dict(csv_sha256=r["hashes"]["controller.csv"],time_window_s=[25.,33.],
                     n=len(indices),max_dt_s=float(np.max(np.diff(t[indices]))),
                     recorded_max_tilt_deg=float(np.max(log["tilt_deg"][indices])),
                     recorded_target_error_rms_deg=float(np.sqrt(np.mean(
                         log["err_x_deg"][indices]**2+log["err_y_deg"][indices]**2))),
                     **recorded,
                     scope="Alternative commands on the same observed PX4 states and pilot input; "
                           "no predicted quiet-body outcome or measured vibration.")
    if rows[0]["rms_command_difference_vs_archived_deg"]>.02:
        raise ValueError("baseline reconstruction discrepancy changes quiet screen")
    write_rows("quiet_commands.csv",rows)
    local(OUT+"/quiet_reference.json").write_text(json.dumps(reference,indent=2,allow_nan=False)+"\n",
                                                  encoding="utf-8",newline="\n")
    return rows


def quiet_closed():
    """Five-second free response from the beginning of the selected R9 quiet clip."""
    r = dataset("R9")
    t = r["log"]["time"]
    i = int(np.searchsorted(t,25.))
    d = load_run("R9")
    direction = d["vector"][i] / np.linalg.norm(d["vector"][i])
    prepare(r,{i})
    state = initial_state(r,dict(direction_x=direction[0],direction_y=direction[1]),i)
    rows = []
    for variant in VARIANTS:
        _,trace = simulate(state,variant,"physical")
        if trace["time"][-1]<5.:
            raise ValueError("quiet model reached the stop before five seconds")
        tt = t[i]+trace["time"]
        tilt = np.interp(tt,t,r["log"]["tilt_deg"])
        raw_error = np.hypot(r["log"]["err_x_deg"],r["log"]["err_y_deg"])
        obs_error = np.interp(tt,t,raw_error)
        ref_error_rms = float(np.sqrt(np.mean(obs_error**2)))
        tilt_max = float(np.max(trace["tilt_deg"]))
        error_rms = float(np.sqrt(np.mean(trace["tracking_error_deg"]**2)))
        rows.append(dict(variant=variant,origin_s=t[i],pilot_throttle=state.pilot.throttle,
                         pilot_right=state.pilot.right,pilot_forward=state.pilot.forward,
                         tilt_max_deg=tilt_max,error_rms_deg=error_rms,
                         recorded_error_rms_deg=ref_error_rms,recorded_tilt_max_deg=float(np.max(tilt)),
                         total_tilt_trace_rmse_deg=float(np.sqrt(np.mean((trace["tilt_deg"]-tilt)**2))),
                         elapsed_s=float(trace["time"][-1]-trace["time"][0]),
                         saturation_s=float(np.diff(trace["time"])@trace["sat"][:-1])))
    for row in rows:
        row["model_tracking_screen_pass"] = (
            row["error_rms_deg"]<=rows[0]["error_rms_deg"]+.25 and
            row["tilt_max_deg"]<=rows[0]["tilt_max_deg"]+1.)
    write_rows("quiet_closed.csv",rows)
    return rows


def delayed_prefix(r, origins, delay):
    """Reconstruct the achieved actuators and pending commands at the alternative delay."""
    chain, pending = copy.deepcopy(r["actuator_snapshots"][0])
    t = r["log"]["time"]
    found = {}
    for i in range(max(origins)+1):
        if i in origins:
            found[i] = copy.deepcopy((chain,pending))
        if i < max(origins):
            physical_interval(None,chain,pending,t[i],t[i+1]-t[i],r["plant_commands"][i],delay,r["params"])
    return found


def focal_jobs():
    for name, crossing in FOCAL_CROSSINGS.items():
        detector = load_run(name)
        hits = [e for e in detect_returns(detector) if e["cross_s"] is not None
                and abs(e["cross_s"]-crossing)<.005]
        if len(hits)!=1:
            raise ValueError(f"ambiguous focal origin for {name}")
        e = hits[0]
        r = dataset(name)
        origins = {"crest":e["peak_idx"],"confirmed_return":e["peak_confirm_idx"]}
        prepare(r,{0,*origins.values()})
        for added_delay in (0.,.020):
            delay = r["transport_s"]+added_delay
            prefix = delayed_prefix(r,origins.values(),delay) if added_delay else r["actuator_snapshots"]
            for label,i in origins.items():
                state = replace(initial_state(r,e,i),actuators=prefix[i])
                for scale in (.8,1.,1.2):
                    yield name,label,delay,scale,state


def focal_batch(args):
    name,label,delay,scale,state = args
    p = replace(state.params,L=state.params.L*scale)
    rows = []
    for variant in VARIANTS:
        stats, _ = simulate(state,variant,"physical",physical_params=p,transport_s=delay)
        rows.append(dict(run=name,origin=label,origin_s=state.t,transport_s=delay,
                         plant_TVC_lever_ratio=scale,plant_TVC_lever_m=p.L,
                         controller_TVC_lever_m=state.params.L,variant=variant,**stats))
    return rows


def method_record():
    filenames = ("r6b_r9_braking_sensitivity.py","r6b_r9_braking.py","r6b_r9_prediction.py",
                 "r6b_r9_returns.py","r6b_r9_return_models.py")
    meta = dict(focal_crossings_s=FOCAL_CROSSINGS, controller_variants=VARIANTS,
                transport_s=[.013,.033], plant_TVC_lever_ratios=[.8,1.,1.2],
                origins=["crest (retrospective)","confirmed_return (1-degree reversal)"],
                physical_stress_scope="Same measured origin across variants. Lever changes only the "
                    "plant lateral thrust moment; other physical properties fixed. The delayed "
                    "actuator prefix is reconstructed from recorded commands at each delay. "
                    "No external wrench after origin. Values are design stress cases, not "
                    "uncertainty bounds or fitted historical conditions.",
                quiet_replay_scope="25 to 33 s after arm, measured state and pilot input, switched "
                    "controller with candidate memory, no counterfactual attitude outcome.",
                quiet_closed_scope="First sample at/after 25 s through the next 5 simulated seconds, "
                    "held pilot and no external wrench. Target error and max tilt are model outputs.",
                quiet_screens="RMS tracking increase <=0.25 deg and peak tilt increase <=1 deg "
                    "vs candidate in same closed-loop model; 8–16 Hz per-ring replay command RMS "
                    "increase <=max(0.02 deg,0.25*recorded RMS), saturation increase <=0.10 s.",
                sources_sha256={f:hashlib.sha256((ROOT/"tools/analysis"/f).read_bytes()).hexdigest()
                                for f in filenames})
    for name in FOCAL_CROSSINGS:
        meta[name+"_raw_sha256"] = dataset(name)["hashes"]
    local(OUT+"/method.json").write_text(json.dumps(meta,indent=2,allow_nan=False)+"\n",
                                         encoding="utf-8",newline="\n")


if __name__=="__main__":
    local(OUT).mkdir(parents=True,exist_ok=True)
    quiet()
    quiet_closed()
    # Parallelize independent offline plant scenarios, keeping each common origin together.
    with ProcessPoolExecutor(max_workers=3) as workers:
        rows=[]
        for batch in workers.map(focal_batch,list(focal_jobs())):
            rows.extend(batch)
    write_rows("focal_stress.csv",rows)
    method_record()
    print("Eight R9 quiet command checks and",len(rows),"focal physical scenarios.")
