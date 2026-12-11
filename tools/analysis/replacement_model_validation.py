"""Identify effective responses from replacement-motor logs; leave a whole run out.

python tools/analysis/replacement_model_validation.py

These fits include unmeasured support and output dynamics. They are not servo,
motor, inertia, or free-flight calibration and never update vehicle settings.
"""
import copy
import hashlib
import json
from collections import deque
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import lsq_linear

from flight_evidence import intervals
from lean_response import allocated_body_moment, modelled, signals
from pilot_trial_compare import load_trial, table
from r6b_r9_flown_forecast import at_time, origins
from r6b_r9_prediction import advance, prepare, physical_interval, plant_command
from r6b_r9_braking import disturbed_interval
from tvc_control.control.mathx import attitude_error
from tvc_control.control.types import EstimatedState


OUT = Path("out/replacement_model_20261104")
RUNS = ("20261103_140903_hover1_candidate", "20261103_141233_hover1b_candidate",
        "20261103_141531_hover1c_candidate", "20261103_143503_flight_session_fast")


def training(run):
    d = run["log"]
    use = (d["armed"] == 1) & (d["offboard"] == 1) & (d["phase"] == 3) & (d["thrust_N"] > 0)
    parts = []
    for a, b in intervals(use):
        if d["time"][b-1]-d["time"][a] < 2.:
            continue
        t, tilt, rate, command = signals(d, a, b, run["params"])
        dt = float(np.median(np.diff(t)))
        tilt, rate, command = [gaussian_filter1d(x, .05/dt, axis=0, mode="nearest")
                               for x in (tilt, rate, command)]
        support = gaussian_filter1d(np.maximum(0., 1.-d["thrust_N"][a:b]/
                                     (run["params"].m*run["params"].g)), .05/dt, mode="nearest")
        ix = np.flatnonzero((t >= .5) & (t <= t[-1]-.5))[::max(1, round(.05/dt))]
        if len(ix):
            parts.append(dict(t=t, tilt=tilt, rate=rate, command=command, support=support,
                              ix=ix, accel=np.gradient(rate, t, axis=0)[ix]))
    return parts


def fit(groups, support_term):
    """Equal weight by run/axis acceleration variance; fixed nonnegative G,K,D."""
    trials = []
    for delay in np.linspace(0., .30, 31):
        coefficients, loss, conditions = [], 0., []
        for axis in range(2):
            xs, ys = [], []
            for parts in groups:
                n = sum(len(p["ix"]) for p in parts)
                accel = np.concatenate([p["accel"][:, axis] for p in parts])
                weight = 1./(np.sqrt(n)*max(float(np.std(accel)), 1e-8))
                for p in parts:
                    ix, t = p["ix"], p["t"]
                    u = np.interp(t[ix]-delay, t, p["command"][:, axis])
                    cols = [u, -p["tilt"][ix, axis], -p["rate"][ix, axis]]
                    if support_term:
                        cols.append(-p["support"][ix]*p["tilt"][ix, axis])
                    cols.append(np.ones(len(ix)))
                    xs.append(weight*np.column_stack(cols))
                    ys.append(weight*p["accel"][:, axis])
            x, y = np.concatenate(xs), np.concatenate(ys)
            low = [0.]*(x.shape[1]-1)+[-np.inf]
            result = lsq_linear(x, y, bounds=(low, np.full(x.shape[1], np.inf)), tol=1e-10)
            coefficients.append(result.x.tolist())
            loss += float(np.sum((x@result.x-y)**2))
            conditions.append(float(np.linalg.cond(x)))
        trials.append(dict(delay_s=float(delay), coefficients=coefficients,
                           weighted_training_sse=loss, design_condition_number=conditions))
    best = min(trials, key=lambda x: x["weighted_training_sse"])
    near = [x["delay_s"] for x in trials
            if x["weighted_training_sse"] <= best["weighted_training_sse"]*1.01]
    return dict(best, support_term=support_term, near_1pct_loss_delay_range_s=[min(near), max(near)])


def forecast(run, a, b, model):
    """Known future pilot only. No post-origin observed attitude/rate/command."""
    d, p = run["log"], run["params"]
    t = d["time"]
    ctrl = copy.deepcopy(run["snapshots"][a])
    q, w = run["q"][a].copy(), run["omega"][a].copy()
    plain = modelled(p)
    delay = model["delay_s"]
    start = max(0, int(np.searchsorted(t, t[a]-delay))-1)
    history = deque((t[k], run["nominal"][k]) for k in range(start, a))
    qtrace, wtrace = [q], [w]
    coefficients = np.asarray(model["coefficients"])
    for i in range(a, b):
        dt = t[i+1]-t[i]
        cmd, _ = ctrl.step(EstimatedState(quat=q, omega_b=w), d["dt_s"][i], True, run["pilots"][i])
        moment = allocated_body_moment((cmd.gimbal_inner_rad, cmd.gimbal_outer_rad),
                                       cmd.thrust_n, cmd.tau_p_nm, plain)
        history.append((t[i], np.array((moment[0]/p.Ix, moment[1]/p.Iy))))
        while len(history) > 1 and history[1][0] <= t[i]-delay:
            history.popleft()
        tilt = -np.asarray(attitude_error(q, (1., 0., 0., 0.))[:2])
        terms = [history[0][1], -tilt, -w[:2]]
        if model["support_term"]:
            terms.append(-max(0., 1.-cmd.thrust_n/(p.m*p.g))*tilt)
        terms.append(np.ones(2))
        acc = np.sum(coefficients*np.column_stack(terms), axis=1)
        new_w = w.copy()
        new_w[:2] += dt*acc
        q = advance(q, .5*(w+new_w), dt)
        w = new_w
        qtrace.append(q)
        wtrace.append(w)
    return np.asarray(qtrace), np.asarray(wtrace)


class ResidualMoment:
    def __init__(self, moment):
        self.moment = tuple(moment)

    def wrench(self, time, pos, vel, rotation, omega):
        return (0., 0., 0.), self.moment


def residual_moment(run, a, before):
    """Past-only 0.5 s rate increment minus physics; two constant BODY moments."""
    d, p = run["log"], run["params"]
    use = ((d["armed"][before:a+1] == 1) & (d["phase"][before:a+1] == 3) &
           (d["thrust_N"][before:a+1] > 0))
    elapsed = d["time"][a]-d["time"][before]
    if elapsed < .45 or not np.all(use):
        return np.zeros(3), False
    chain, pending = copy.deepcopy(run["actuator_snapshots"][before])
    predicted_increment = np.zeros(3)
    for k in range(before, a):
        x = np.r_[[0., 0., 1.], np.zeros(3), run["q"][k], run["omega"][k]]
        step = physical_interval(x, chain, pending, d["time"][k],
                                 d["time"][k+1]-d["time"][k], run["plant_commands"][k],
                                 run["transport_s"], p)
        predicted_increment += step[10:]-run["omega"][k]
    acceleration = (run["omega"][a]-run["omega"][before]-predicted_increment)/elapsed
    inertia = np.array(((p.Ix, p.Ixy, p.Ixz), (p.Ixy, p.Iy, p.Iyz), (p.Ixz, p.Iyz, p.Iz)))
    moment = inertia@acceleration
    moment[2] = 0.
    return moment, True


def physical_residual_forecast(run, a, b, moment):
    d, p = run["log"], run["params"]
    ctrl = copy.deepcopy(run["snapshots"][a])
    chain, pending = copy.deepcopy(run["actuator_snapshots"][a])
    x = np.r_[[0., 0., 1.], np.zeros(3), run["q"][a], run["omega"][a]]
    history = [x.copy()]
    env = ResidualMoment(moment)
    for k in range(a, b):
        cmd, _ = ctrl.step(EstimatedState(quat=x[6:10], omega_b=x[10:]),
                           d["dt_s"][k], True, run["pilots"][k])
        command = plant_command(p, run["motor_limit"], (cmd.motor_a, cmd.motor_b),
                                (cmd.gimbal_inner_rad, cmd.gimbal_outer_rad))
        x = disturbed_interval(x, chain, pending, d["time"][k],
                                d["time"][k+1]-d["time"][k], command, run["transport_s"], p, env)
        history.append(x.copy())
    trace = np.asarray(history)
    assert np.isfinite(trace).all()
    return trace[:, 6:10], trace[:, 10:]


def audit_future_boundary(run, a, b, before, models):
    """Poison every future observed state/output; retain only known pilot and cadence."""
    poisoned = dict(run)
    for key in ("q", "omega", "nominal"):
        poisoned[key] = run[key].copy()
        poisoned[key][a+1:] = np.nan
    poisoned["log"] = {k:v.copy() for k,v in run["log"].items()}
    for key, values in poisoned["log"].items():
        if key not in ("time", "dt_s"):
            values[a+1:] = np.nan
    poisoned["plant_commands"] = (run["plant_commands"][:a+1] +
                                  [(np.full(2, np.nan), np.nan, np.nan)]*(len(run["plant_commands"])-a-1))
    original, valid = residual_moment(run, a, before)
    replaced, valid_poisoned = residual_moment(poisoned, a, before)
    assert valid and valid_poisoned and np.linalg.norm(original) > 1e-4
    np.testing.assert_allclose(original, replaced, atol=1e-12, rtol=0)
    maximum = 0.
    for key in models:
        normal = forecast(run, a, b, models[key])
        damaged = forecast(poisoned, a, b, models[key])
        for first, second in zip(normal, damaged):
            np.testing.assert_allclose(first, second, atol=1e-12, rtol=0)
            maximum = max(maximum, float(np.max(abs(first-second))))
    for first, second in zip(physical_residual_forecast(run, a, b, original),
                             physical_residual_forecast(poisoned, a, b, replaced)):
        np.testing.assert_allclose(first, second, atol=1e-12, rtol=0)
        maximum = max(maximum, float(np.max(abs(first-second))))
    return dict(origin_after_arm_s=float(run["log"]["time"][a]),
                future_observations_poisoned=True, predictions_unchanged=True,
                maximum_absolute_difference=maximum)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    runs, parts = {}, {}
    for name in RUNS:
        run, cutoff = load_trial(Path("logs/pi")/name, "abrupt")
        run["cutoff"] = cutoff
        runs[name] = run
        parts[name] = training(run)
        assert parts[name], name
        print("training prepared", name, sum(len(p["ix"]) for p in parts[name]), flush=True)
    folds, rows, residuals, long_rows, audit = {}, [], [], [], None
    for name, run in runs.items():
        train = [parts[n] for n in RUNS if n != name]
        models = {"new_constant": fit(train, False), "new_support_proxy": fit(train, True)}
        folds[name] = dict(training_runs=[n for n in RUNS if n != name], models=models)
        schedule = origins(run)
        past = {a:max(0, int(np.searchsorted(run["log"]["time"], run["log"]["time"][a]-.5)))
                for a, _, _ in schedule}
        prepare(run, {*past, *past.values()})
        d = run["log"]
        for a, b, near in schedule:
            actual, actual_rate = at_time(d["time"][a:b+1], run["q"][a:b+1],
                                          run["omega"][a:b+1], d["time"][a]+1.)
            moved = bool(np.any(abs(d["stick_right"][a:b+1]) > .1) or
                         np.any(abs(d["stick_forward"][a:b+1]) > .1))
            for label, model in models.items():
                q, w = forecast(run, a, b, model)
                predicted, rate = at_time(d["time"][a:b+1], q, w, d["time"][a]+1.)
                rows.append(dict(run=name, after_arm_s=float(d["time"][a]), origin_idx=a,
                                 method=label, near_weight_neutral_1s=near, pilot_moved=moved,
                                 tilt_error_deg=float(np.degrees(np.linalg.norm(
                                     attitude_error(predicted, actual)[:2]))),
                                 rate_error_dps=float(np.degrees(np.linalg.norm(rate[:2]-actual_rate[:2])))))
            moment, valid = residual_moment(run, a, past[a])
            if "fast" in name and round(d["time"][a]) == 32:
                audit = audit_future_boundary(run, a, b, past[a], models)
            residuals.append(dict(run=name, origin_idx=a, after_arm_s=float(d["time"][a]),
                                  valid=valid, moment_x_Nm=float(moment[0]), moment_y_Nm=float(moment[1])))
            q, w = physical_residual_forecast(run, a, b, moment)
            predicted, rate = at_time(d["time"][a:b+1], q, w, d["time"][a]+1.)
            rows.append(dict(run=name, after_arm_s=float(d["time"][a]), origin_idx=a,
                             method="physical_residual", near_weight_neutral_1s=near, pilot_moved=moved,
                             tilt_error_deg=float(np.degrees(np.linalg.norm(attitude_error(predicted, actual)[:2]))),
                             rate_error_dps=float(np.degrees(np.linalg.norm(rate[:2]-actual_rate[:2])))))
            # Sparse 3 s starts with continuous powered data; same start for both methods.
            end = int(np.searchsorted(d["time"], d["time"][a]+3.))
            continuous = end < len(d["time"]) and np.all((d["armed"][a:end+1] == 1) &
                          (d["phase"][a:end+1] == 3) & (d["thrust_N"][a:end+1] > 0))
            if round(d["time"][a]) % 3 == 0 and continuous:
                actual3, _ = at_time(d["time"][a:end+1], run["q"][a:end+1],
                                      run["omega"][a:end+1], d["time"][a]+3.)
                for label, value in (("physical", np.zeros(3)), ("physical_residual", moment)):
                    q3, w3 = physical_residual_forecast(run, a, end, value)
                    predicted3, _ = at_time(d["time"][a:end+1], q3, w3, d["time"][a]+3.)
                    long_rows.append(dict(run=name, origin_idx=a, method=label, horizon_s=3.,
                                          tilt_error_deg=float(np.degrees(np.linalg.norm(
                                              attitude_error(predicted3, actual3)[:2])))))
        print("held-out predictions", name, len(schedule),
              {k:round(v["delay_s"], 3) for k, v in models.items()}, flush=True)
    new = pd.DataFrame(rows)
    old = pd.read_csv("out/hover_gain_compare_20261103/prediction_errors.csv")
    old = old[(old.condition == "known_pilot") & (old.horizon_s == 1.) &
              old.method.isin(["closed_loop", "physical_closed", "persistence"])].copy()
    old["method"] = old.method.replace({"closed_loop": "old_empirical", "physical_closed": "physical"})
    old = old.merge(new[["run", "origin_idx", "pilot_moved"]].drop_duplicates(),
                    on=["run", "origin_idx"], validate="many_to_one")
    both = pd.concat([new, old], ignore_index=True)
    scores = []
    for scope in ("all", "pilot_moved"):
        subset = both if scope == "all" else both[both.pilot_moved]
        for (name, method), group in subset.groupby(["run", "method"]):
            scores.append(dict(run=name, scope=scope, method=method, n=len(group),
                               tilt_rmse_deg=float(np.sqrt(np.mean(group.tilt_error_deg**2))),
                               rate_rmse_dps=float(np.sqrt(np.mean(group.rate_error_dps**2)))))
    table(OUT/"scores.csv", scores)
    table(OUT/"new_prediction_errors.csv", rows)
    table(OUT/"past_residual_moments.csv", residuals)
    table(OUT/"three_second_errors.csv", long_rows)
    full_models = {"new_constant": fit(list(parts.values()), False),
                   "new_support_proxy": fit(list(parts.values()), True)}
    metadata = dict(folds=folds, full_data_models=full_models, future_boundary_audit=audit,
                    sources={n:r["hashes"] for n,r in runs.items()},
                    script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                    coefficient_order=["command_gain", "constant_stiffness", "rate_damping",
                                       "optional_support_proxy_stiffness", "constant_bias"],
                    residual_physics_method="Additional two constant body moments estimated from ONLY "
                    "the previous 0.5 s observed rate increment minus integrated nominal-physics "
                    "increment, multiplied by the inertia tensor. No future state/command used; "
                    "constant moment then frozen throughout each 1 or 3 s branch. Zero correction "
                    "if continuous powered prehistory unavailable. No gain/geometry/servo fit.",
                    method="Entire held-out run excluded from fit. Fixed model families, 0-300 ms "
                    "effective delay grid, 50 ms training smoothing, 0.5 s segment edges excluded. "
                    "G,K,D and optional proxy stiffness constrained nonnegative; bias unrestricted. "
                    "Equal run/axis-variance weights. Support proxy=max(0,1-requested_T/W). "
                    "Same preexisting common abrupt-motion prefix and same 1 s forecast origins "
                    "as old models. Future pilot inputs known; no later observed state/command. "
                    "Fits are fixture/operating-condition effective dynamics; closed-loop regression "
                    "and unmeasured line force prevent physical hardware attribution. Full-data "
                    "models are calibration results, not independently scored predictions.")
    (OUT/"method.json").write_text(json.dumps(metadata, indent=2, allow_nan=False)+"\n",
                                   encoding="utf-8", newline="\n")
    # Compatible explicit candidate for subsequent empirical simulation, not deployment.
    calibrated = dict(empirical=full_models["new_constant"],
                      empirical_training_windows={n:"powered common-prefix segments" for n in RUNS},
                      validation_record=str(OUT/"method.json"), deployment_allowed=False)
    (OUT/"effective_model.json").write_text(json.dumps(calibrated, indent=2)+"\n",
                                            encoding="utf-8", newline="\n")
    score_frame = pd.DataFrame(scores)
    plot = score_frame[score_frame.scope == "all"].pivot(index="run", columns="method", values="tilt_rmse_deg")
    plot = plot[["persistence", "physical", "physical_residual", "old_empirical", "new_constant", "new_support_proxy"]]
    plot.index = ["Old gain 1a", "Old gain 1b", "Old gain 1c", "Fast 2/8/5"]
    ax = plot.plot.bar(figsize=(10, 4.7), rot=0)
    ax.set_ylabel("1 s tilt prediction RMSE (deg)")
    ax.set_xlabel("")
    ax.set_title("Entire flight held out from new-model fitting; recorded future pilot inputs")
    ax.grid(axis="y", alpha=.2)
    ax.legend(fontsize=8)
    ax.figure.tight_layout()
    ax.figure.savefig(OUT/"held_out_prediction.png", dpi=160)
    plt.close(ax.figure)
    print(score_frame.to_string(index=False), flush=True)


if __name__ == "__main__":
    main()
