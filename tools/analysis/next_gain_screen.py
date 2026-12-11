"""Offline local gain search around the flown 2/8/5 setting; no new fit or hardware.

python tools/analysis/next_gain_screen.py
python tools/analysis/next_gain_screen.py --stress a225_r9 a250_r9
python tools/analysis/next_gain_screen.py --refined-current
"""
import argparse
import copy
import hashlib
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np

from lean_response import modelled
from pilot_trial_compare import load_trial, table
from r6b_r9_braking import (VARIANTS, command_prefix, configure, initial_state, simulate)
from r6b_r9_braking_sensitivity import ring_activity, delayed_prefix
from r6b_r9_lean_steps import (DT, THROTTLE, advance_one, reach, warmup)
from r6b_r9_prediction import dataset, prepare
from r6b_r9_returns import detect_returns, load_run
from tvc_control.control.flight import Pilot
from tvc_control.control.mathx import attitude_error
from tvc_control.control.types import EstimatedState


OUT = Path("out/next_gain_20261104")
FAST_RUN = Path("logs/pi/20261103_143503_flight_session_fast")
MODEL = Path("out/r6b_r9_braking_20261103/parameters.json")
GRID = {"old": (3., 6., 3.5), "fast": (2., 8., 5.)}
GRID.update({f"a{int(a*100):03d}_r{int(r)}": (a, r, 5.)
             for a in (2., 2.25, 2.5) for r in (8., 9., 10.) if (a, r) != (2., 8.)})


def register():
    VARIANTS.update(GRID)


def trim(run, last):
    run["log"] = {k: v[:last+1] for k, v in run["log"].items()}


def settle(t, error, band=.3, dwell=1.):
    last_bad = np.flatnonzero(np.abs(error) > band)
    i = last_bad[-1]+1 if len(last_bad) else 0
    return float(t[i]) if i < len(t) and t[-1]-t[i] >= dwell-1e-8 else None


def small_step(job):
    plant, name, base = job
    register()
    warm = copy.deepcopy(base)
    configure(warm["ctrl"], name)
    for _ in range(500):
        advance_one(warm, Pilot(throttle=THROTTLE))
    curves = {}
    for sign in (0, -1, 1):
        state = copy.deepcopy(warm)
        pilot = Pilot(throttle=THROTTLE, forward=sign*.6)  # common 3 deg command
        curves[sign] = np.array([advance_one(state, pilot) for _ in range(601)])
    rows = []
    for sign in (-1, 1):
        curve = curves[sign]
        t = np.arange(len(curve))*DT
        response = sign*(curve[:, 1] - curves[0][:, 1])
        t10, t90 = reach(t, response, .3), reach(t, response, 2.7)
        error = abs(3. - response)
        rows.append(dict(plant=plant, variant=name, sign=sign,
                         rise_10_90_s=None if t10 is None or t90 is None else t90-t10,
                         settling_10pct_s=settle(t, response-3.),
                         peak_over_target_deg=max(0., float(response.max()-3.)),
                         error_integral_3s_deg_s=float(DT*error[t<3.].sum()),
                         sat_s=float(DT*curve[:-1, 7].sum()),
                         max_tilt_deg=float(curve[:, 3].max()),
                         reached_tilt_stop=bool(curve[:, 3].max() >= 45.)))
    return rows


def recovery_job(job):
    label, start, initial, prefix, empirical, variants, lever, extra_delay = job
    register()
    rows = []
    for plant in (("physical",) if lever != 1. or extra_delay else ("physical", "empirical")):
        for name in variants:
            p = replace(initial.params, L=initial.params.L*lever)
            stats, _ = simulate(initial, name, plant, empirical, prefix,
                                physical_params=p, transport_s=initial.delay+extra_delay)
            rows.append(dict(run=label, origin=start, plant=plant, variant=name,
                             lever_ratio=lever, extra_delay_s=extra_delay, **stats))
    return rows


def focal_inputs(empirical, reconstruct_delay_s=0.):
    jobs = []
    for name, crossing in (("R6b", 61.7732), ("R9", 94.2742)):
        observed = load_run(name)
        event, = [e for e in detect_returns(observed)
                  if e["cross_s"] is not None and abs(e["cross_s"]-crossing) < .005]
        run = dataset(name)
        starts = {"crest": event["peak_idx"], "confirmed_return": event["peak_confirm_idx"]}
        trim(run, max(starts.values()))
        prepare(run, {0, *starts.values()})
        alternate = (delayed_prefix(run, starts.values(), run["transport_s"]+reconstruct_delay_s)
                     if reconstruct_delay_s else None)
        for label, i in starts.items():
            initial = initial_state(run, event, i)
            if alternate is not None:
                initial = replace(initial, actuators=alternate[i])
            prefix = command_prefix(run, i, empirical["delay_s"])
            jobs.append((name, label, initial, prefix, empirical))
    return jobs


def current_commands(run):
    """Same observed new-flight states, changing command gains only: not a body prediction."""
    register()
    d = run["log"]
    t = d["time"]
    a, b = int(np.searchsorted(t, 6.)), int(np.searchsorted(t, 39.))
    rows = []
    for name in GRID:
        ctrl = copy.deepcopy(run["snapshots"][a])
        configure(ctrl, name)
        rings, sat = [], []
        for i in range(a, b):
            cmd, _ = ctrl.step(EstimatedState(quat=run["q"][i], omega_b=run["omega"][i]),
                               d["dt_s"][i], True, run["pilots"][i])
            rings.append(np.degrees((cmd.gimbal_inner_rad, cmd.gimbal_outer_rad)))
            sat.append(int(cmd.sat_gimbal))
        rows.append(dict(variant=name, **ring_activity(t[a:b], np.array(rings), np.array(sat))))
    return rows


def current_forecast(job):
    """Five-second branches with recorded future sticks, without later measured states."""
    label, initial, prefix, empirical, pilots, pilot_times, names, *residual = job
    from collections import deque
    from r6b_r9_prediction import advance, physical_interval, plant_command, projection
    from lean_response import allocated_body_moment
    from r6b_r9_braking import disturbed_interval
    from replacement_model_validation import ResidualMoment
    register()
    rows = []
    for plant in (("physical_residual",) if residual else ("physical", "empirical")):
        for name in names:
            p = initial.params
            ctrl = copy.deepcopy(initial.controller)
            configure(ctrl, name)
            chain, pending = copy.deepcopy(initial.actuators)
            history = deque(prefix)
            gain, stiffness, damping, bias = np.array(empirical["coefficients"]).T
            plain = modelled(p)
            state = np.r_[[0., 0., 1.], np.zeros(3), initial.q, initial.omega]
            trace = []
            steps = 300 if residual else 500
            for k in range(steps+1):
                t = k*DT
                j = max(0, min(len(pilots)-1, np.searchsorted(pilot_times, t, side="right")-1))
                q, w = state[6:10], state[10:]
                cmd, _ = ctrl.step(EstimatedState(quat=q, omega_b=w), DT, True, pilots[j])
                error = np.degrees(np.linalg.norm(ctrl.controller.attitude.last_error[:2]))
                tilt = np.degrees(np.linalg.norm(projection(q)))
                trace.append((t, error, tilt, int(cmd.sat_gimbal)))
                if tilt >= 45. or k == steps:
                    break
                if plant.startswith("physical"):
                    command = plant_command(p, initial.limit, (cmd.motor_a, cmd.motor_b),
                                            (cmd.gimbal_inner_rad, cmd.gimbal_outer_rad))
                    if residual:
                        state = disturbed_interval(state, chain, pending, initial.t+t, DT,
                                                    command, initial.delay, p, ResidualMoment(residual[0]))
                    else:
                        state = physical_interval(state, chain, pending, initial.t+t, DT,
                                                  command, initial.delay, p)
                else:
                    m = allocated_body_moment((cmd.gimbal_inner_rad, cmd.gimbal_outer_rad),
                                              cmd.thrust_n, cmd.tau_p_nm, plain)
                    history.append((initial.t+t, np.array((m[0]/p.Ix, m[1]/p.Iy))))
                    while len(history) > 1 and history[1][0] <= initial.t+t-empirical["delay_s"]:
                        history.popleft()
                    tilt_body = -np.asarray(attitude_error(q, (1., 0., 0., 0.))[:2])
                    acc = gain*history[0][1]-stiffness*tilt_body-damping*w[:2]+bias
                    new_w = w.copy()
                    new_w[:2] += DT*acc
                    state[6:10] = advance(q, .5*(w+new_w), DT)
                    state[10:] = new_w
            a = np.array(trace)
            assert np.isfinite(a).all()
            rows.append(dict(origin_s=label, plant=plant, variant=name,
                             target_error_rms_deg=float(np.sqrt(np.mean(a[:, 1]**2))),
                             error_integral_deg_s=float(DT*a[:-1, 1].sum()),
                             max_tilt_deg=float(a[:, 2].max()), sat_s=float(DT*a[:-1, 3].sum()),
                             simulated_s=float(a[-1, 0]), reached_tilt_stop=bool(a[-1, 2] >= 45.)))
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stress", nargs="+", help="Only physical lever/delay stress for named finalists plus fast")
    parser.add_argument("--refined-current", action="store_true", help="3 s new-flight branches with past-only residual moment")
    args = parser.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    register()
    archived = json.loads(MODEL.read_text(encoding="utf-8"))
    empirical = archived["empirical"]
    if args.refined_current:
        from replacement_model_validation import residual_moment
        fast, cutoff = load_trial(FAST_RUN, "abrupt")
        t = fast["log"]["time"]
        starts = [int(np.searchsorted(t, sec)) for sec in (7., 12., 24., 28., 32., 34.)]
        previous = [int(np.searchsorted(t, t[i]-.5)) for i in starts]
        prepare(fast, {0, *starts, *previous})
        jobs, estimates = [], []
        for i, before in zip(starts, previous):
            moment, valid = residual_moment(fast, i, before)
            assert valid
            initial = initial_state(fast, dict(direction_x=0., direction_y=1.), i)
            end = int(np.searchsorted(t, t[i]+3.))
            jobs.append((float(t[i]), initial, command_prefix(fast, i, empirical["delay_s"]), empirical,
                         fast["pilots"][i:end+1], t[i:end+1]-t[i], tuple(GRID), moment))
            estimates.append(dict(start_s=float(t[i]), past_residual_moment_Nm=moment.tolist()))
        rows = []
        with ProcessPoolExecutor(max_workers=3) as pool:
            for group in pool.map(current_forecast, jobs):
                rows.extend(group)
        table(OUT / "refined_current.csv", rows)
        (OUT / "refined_method.json").write_text(json.dumps(dict(variants=GRID, origins=estimates,
            horizon_s=3., pilot_inputs="recorded future controls only",
            correction="same past-only residual moment for every gain at each origin; frozen over 3 s",
            validation="out/replacement_model_20261104", raw_sha256=fast["hashes"],
            source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()), indent=2)+"\n",
            encoding="utf-8", newline="\n")
        print("Refined new-flight gain branches complete", len(rows), flush=True)
        return
    focal = focal_inputs(empirical)
    print("Focal starts prepared", flush=True)
    if args.stress:
        names = list(dict.fromkeys(["fast", *args.stress]))
        jobs = [(name, label, initial, prefix, emp, names, scale, 0.)
                for name, label, initial, prefix, emp in focal if label == "confirmed_return"
                for scale in (.8, 1.2)]
        delayed = focal_inputs(empirical, reconstruct_delay_s=.02)
        jobs.extend((name, label, initial, prefix, emp, names, 1., .02)
                    for name, label, initial, prefix, emp in delayed if label == "confirmed_return")
        rows = []
        with ProcessPoolExecutor(max_workers=3) as pool:
            for group in pool.map(recovery_job, jobs):
                rows.extend(group)
        table(OUT / "stress.csv", rows)
        (OUT / "stress_method.json").write_text(json.dumps(dict(variants=names,
            lever_ratios=[.8, 1.2], added_transport_s=.02,
            delayed_actuator_prefix_reconstructed=True,
            source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()), indent=2)+"\n",
            encoding="utf-8", newline="\n")
        print("Physical sensitivity complete", len(rows), flush=True)
        return
    fast, cutoff = load_trial(FAST_RUN, "abrupt")
    t = fast["log"]["time"]
    origins = {int(np.searchsorted(t, sec)) for sec in (6., 7., 12., 24., 28., 32., 34.)}
    prepare(fast, {0, *origins})
    command_rows = current_commands(fast)
    table(OUT / "current_commands.csv", command_rows)
    print("New-flight command replay complete", flush=True)
    forecasts = []
    for sec in (7., 12., 24., 28., 32., 34.):
        i = int(np.searchsorted(t, sec))
        initial = initial_state(fast, dict(direction_x=0., direction_y=1.), i)
        end = int(np.searchsorted(t, t[i]+5.))
        forecasts.append((sec, initial, command_prefix(fast, i, empirical["delay_s"]), empirical,
                          fast["pilots"][i:end+1], t[i:end+1]-t[i], tuple(GRID)))
    jobs = [(name, label, initial, prefix, emp, tuple(GRID), 1., 0.)
            for name, label, initial, prefix, emp in focal]
    with ProcessPoolExecutor(max_workers=3) as pool:
        rows = []
        for group in pool.map(recovery_job, jobs):
            rows.extend(group)
        table(OUT / "recoveries.csv", rows)
        print("Focal recovery grid complete", len(rows), flush=True)
        rows = []
        for group in pool.map(current_forecast, forecasts):
            rows.extend(group)
        table(OUT / "current_counterfactuals.csv", rows)
        print("New-flight conditional branches complete", len(rows), flush=True)
    bases = {}
    for plant in ("physical", "empirical"):
        bases[plant], _ = warmup(fast, plant, empirical)
    rows = []
    with ProcessPoolExecutor(max_workers=3) as pool:
        for group in pool.map(small_step, [(p, v, bases[p]) for p in bases for v in GRID]):
            rows.extend(group)
    table(OUT / "small_steps.csv", rows)
    metadata = dict(variants=GRID, source_run=str(FAST_RUN), common_prefix_end_after_arm_s=cutoff,
                    raw_sha256=fast["hashes"], frozen_model_sha256=hashlib.sha256(MODEL.read_bytes()).hexdigest(),
                    frozen_model=archived, source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                    methods="No new fit or hardware. Rate I 4.8, D 0 and filter 5 Hz fixed for local grid. "
                    "Old 3/6/3.5 comparator included. R6b/R9 starts inherit common pre-branch controller "
                    "memory and actuator history. New-flight 5 s branches know future pilot inputs only; "
                    "no later observed attitudes or ring commands. Small +/-3 deg steps use paired neutral "
                    "subtraction after common 20 s fast warmup and 5 s variant neutral warmup. "
                    "8-16 Hz command replay uses observed new-flight states, not predicted vibration. "
                    "Neither plant has a measured replacement-motor force map, line/hand forces or loaded ring angles.")
    (OUT / "method.json").write_text(json.dumps(metadata, indent=2, allow_nan=False)+"\n", encoding="utf-8", newline="\n")
    print("Grid complete", len(GRID), flush=True)


if __name__ == "__main__":
    main()
