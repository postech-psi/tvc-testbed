"""Measure every observable neutral-stick return in the complete November ULogs.

python tools/analysis/session_onboard_20261104.py
python tools/analysis/session_returns_20261104.py

Hand/line forces are unobserved, not grounds for discarding a return. They also
must not be inferred from the response and then treated as measured inputs.
All predictors use information at or before the upright crossing. Validation
holds out whole flights. Nothing is deployed and no hardware is accessed.
"""
import hashlib
import json
from collections import Counter
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from pyulog import ULog
from scipy.optimize import nnls
from scipy.signal import welch
from scipy.spatial.transform import Rotation
from scipy.stats import spearmanr

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src/tvc_control"))
from tvc_control.config import load_vehicle_params
from tvc_control.control.allocation import allocated_body_moment
from tvc_control.physics.actuators import GimbalActuator
from r6b_r9_returns import BROAD, PRIMARY, counts, detect_returns
from session_onboard_20261104 import native_topic, stamp, zoh

OUT = ROOT / "out/todays_tests_20261104"
DT = .01
PROFILES = {**dict.fromkeys(range(109, 113), "3/6/3.5"),
            **dict.fromkeys(range(113, 119), "2/8/5"), 119: "2.25/9/5"}


def tilt_vectors(axis):
    h = np.hypot(axis[:, 0], axis[:, 1])
    scale = np.divide(np.arctan2(h, axis[:, 2]), h, out=np.ones_like(h), where=h > 0)
    return np.column_stack((-axis[:, 1]*scale, axis[:, 0]*scale))


def tilt_jacobian(rotation):
    eps = 1e-5
    columns = []
    for direction in (-rotation[:, :, 1], rotation[:, :, 0]):
        plus = rotation[:, :, 2]*np.cos(eps) + direction*np.sin(eps)
        minus = rotation[:, :, 2]*np.cos(eps) - direction*np.sin(eps)
        columns.append((tilt_vectors(plus)-tilt_vectors(minus))/(2*eps))
    return np.stack(columns, axis=2)


def prepare(record, p):
    """100 Hz analysis grid; past-only held attitude/gyro, commands and RC.

    PX4 FRD/NED -> project FLU/ENU-like axes is diag(1,-1,-1) on both sides.
    Heading is deliberately arbitrary: all event axes rotate with the vehicle.
    Motor A is the UPPER rotor / PX4 Motor 2 in this as-built configuration.
    """
    topics = ["vehicle_attitude", "vehicle_angular_velocity", "actuator_motors",
              "actuator_servos", "manual_control_setpoint", "battery_status"]
    u = ULog(record["path"], topics)
    att, gyro, mot, servo, rc, batt = [native_topic(u, name) for name in topics]
    interval = record["intervals"][0]
    start, end = interval["start_boot_s"], interval["end_boot_s"]
    grid = np.arange(max(start-2., stamp(att, True)[0], stamp(gyro, True)[0]), end, DT)
    at = stamp(att, True)
    qraw = np.column_stack([att[f"q[{i}]"] for i in range(4)]).astype(float)
    # Continuous-sign quaternion, held from the last native sample at/before
    # each grid point. No bracketing post-origin observation enters a feature.
    flip = np.r_[1., np.where(np.sum(qraw[1:]*qraw[:-1], axis=1) < 0, -1., 1.)]
    qraw *= np.cumprod(flip)[:, None]
    q = np.column_stack([zoh(at, qraw[:, i], grid) for i in range(4)])
    q /= np.linalg.norm(q, axis=1)[:, None]
    q *= (1., 1., -1., -1.)
    rotation = Rotation.from_quat(q[:, [1, 2, 3, 0]]).as_matrix()
    vector = np.degrees(tilt_vectors(rotation[:, :, 2]))
    rate = np.column_stack([zoh(stamp(gyro, True), gyro[f"xyz[{i}]"], grid)
                            for i in range(3)]) * (1., -1., -1.)
    jac = tilt_jacobian(rotation)
    world_rate = np.degrees(np.einsum("nij,nj->ni", jac, rate[:, :2]))
    motors = np.column_stack([zoh(stamp(mot), mot[f"control[{i}]"], grid) for i in range(2)])
    motors = np.nan_to_num(motors, nan=0.)
    T, Q = p.surface.forward_norm(2*motors[:, 1]-1, 2*motors[:, 0]-1)
    fraction = np.maximum(0., T)/(p.m*p.g)
    live = (grid >= start) & (grid < end) & (np.max(motors, axis=1) > .20)
    sticks = np.column_stack([zoh(stamp(rc), rc[key], grid) for key in ("roll", "pitch")])
    commands, angles = [], []
    for i, (axis_name, channel) in enumerate((("inner", 5), ("outer", 6))):
        value = zoh(stamp(servo), servo[f"control[{i}]"], grid)
        commands.append(value)
        low, center, high = [record["initial_parameters"][f"PWM_AUX_{name}{channel}"]
                             for name in ("MIN", "CENT", "MAX")]
        pulse = center + value*np.where(value >= 0, high-center, center-low)
        angles.append(np.radians(p.gimbal_axes[axis_name].pwm_to_deg(pulse)))
    commands, angles = np.column_stack(commands), np.column_stack(angles)
    # The OLD loaded-bench model is carried forward unchanged. Substepping is
    # necessary near 12 Hz. Its ring state is an estimate, never an observation.
    ring = GimbalActuator(p)
    ring_angles = np.empty_like(angles)
    for i, command in enumerate(angles):
        for _ in range(5):
            ring.update(command, DT/5)
        ring_angles[i] = ring.delta
    inverse_inertia = 1/np.array((p.Ix, p.Iy))
    nominal, loaded = [], []
    for i in range(len(grid)):
        nominal.append(np.array(allocated_body_moment(angles[i], T[i], Q[i], p)[:2])*inverse_inertia)
        loaded.append(np.array(allocated_body_moment(ring_angles[i], T[i], Q[i], p)[:2])*inverse_inertia)
    acc = [np.degrees(np.einsum("nij,nj->ni", jac, np.asarray(x))) for x in (nominal, loaded)]
    d = dict(time=grid-start, vector=vector, fraction=fraction, armed=live.astype(int),
             offboard=live.astype(int), phase=np.where(live, 3, 0),
             stick_right=sticks[:, 0], stick_forward=sticks[:, 1],
             rate_x_dps=np.degrees(rate[:, 0]), rate_y_dps=np.degrees(rate[:, 1]),
             err_x_deg=vector[:, 0], err_y_deg=vector[:, 1])
    extra = dict(world_rate=world_rate, body_rate_dps=np.degrees(rate[:, :2]),
                 live=live, nominal_acc=acc[0], ring_acc=acc[1],
                 command=commands, angles_deg=np.degrees(angles),
                 ring_angles_deg=np.degrees(ring_angles),
                 voltage=np.interp(grid, stamp(batt), batt["voltage_v"]))
    # Geometric/gyro kinematic agreement detects sign/frame mistakes but is not
    # independent validation of a physical mounting reference.
    finite_difference = np.gradient(vector, DT, axis=0)
    ok = live & (np.linalg.norm(vector, axis=1) < 20.)
    extra["kinematic_rate_rmse_dps"] = float(np.sqrt(np.mean((finite_difference[ok]-world_rate[ok])**2)))
    return d, extra


def gate_data(d, cohort):
    if cohort == PRIMARY:
        return d, PRIMARY
    assert cohort == "powered_neutral"
    # phase is an ANALYSIS mask here, not an unlogged flight-sequence claim.
    gated = dict(d)
    neutral = (abs(d["stick_right"]) <= .1) & (abs(d["stick_forward"]) <= .1)
    gated["phase"] = np.where(neutral, d["phase"], 0)
    return gated, BROAD


def add_measurements(row, d, extra):
    k, i = row["cross_idx"], row["trigger_idx"]
    if k is None:
        return
    direction = np.array((row["direction_x"], row["direction_y"]))
    speed = extra["world_rate"] @ direction
    cmd = extra["nominal_acc"] @ direction
    ring = extra["ring_acc"] @ direction
    # Positive projected acceleration brakes a negative returning velocity.
    row["inward_dps"] = float(max(0., -speed[k]))
    row["nominal_brake_dps2"] = float(cmd[k])
    row["estimated_ring_brake_dps2"] = float(ring[k])
    row["ring_brake_difference_dps2"] = float(ring[k]-cmd[k])
    row["cross_voltage_v"] = float(extra["voltage"][k])
    row["cross_nominal_TW"] = float(d["fraction"][k])
    row["cross_command_rail"] = bool(np.any(abs(extra["command"][k]) >= .995))
    first = max(i, k-round(.1/DT))
    row["pre_cross_100ms_rail_fraction"] = float(np.mean(np.any(abs(extra["command"][first:k+1]) >= .995, axis=1)))
    row["observed_pre_cross_net_decel_dps2"] = float(np.polyfit(d["time"][first:k+1]-d["time"][k],
                                                             speed[first:k+1], 1)[0]) if k > first else None
    if cmd[k] > 0:
        before = np.flatnonzero(cmd[i:k+1] <= 0)
        onset = i+before[-1]+1 if len(before) else i
        row["command_brake_lead_s"] = float(d["time"][k]-d["time"][onset])
        row["command_brake_lead_lower_bound"] = bool(not len(before))
    else:
        row["command_brake_lead_s"] = None
        row["command_brake_lead_lower_bound"] = False
    row["return_duration_s"] = float(row["cross_s"]-row["peak_s"])
    if row["opposite_peak_idx"] is not None:
        row["first_rebound_time_s"] = float(d["time"][row["opposite_peak_idx"]]-d["time"][k])


def eligible(rows, endpoint):
    key = "max_opposite_deg" if endpoint == "window_2s" else "opposite_peak_deg"
    return [r for r in rows if r["cross_idx"] is not None and r["near_vertical"] and r.get(key) is not None
            and not r["left_censored_trigger"]]


FEATURES = {"training_mean": (), "speed": ("inward_dps",),
            "prior_peak": ("peak_projected_deg",), "peak_speed": ("peak_projected_deg", "inward_dps"),
            "speed_command": ("inward_dps", "nominal_brake_dps2"),
            "speed_gimbal_model": ("inward_dps", "estimated_ring_brake_dps2"),
            "speed_net_decel": ("inward_dps", "observed_pre_cross_net_decel_dps2")}


def cross_validate(rows, endpoint):
    """Each test flight is excluded entirely; same target examples for all models.

    Simple nonnegative no-intercept size/speed fits follow the October study.
    Command vs gimbal additions have the same two-feature ridge regression,
    fixed dimensionless L2=1 after training-only scaling; no hyperparameter search.
    """
    label = "max_opposite_deg" if endpoint == "window_2s" else "opposite_peak_deg"
    examples = eligible(rows, endpoint)
    predictions, fits = [], []
    for held in sorted({r["ulog_id"] for r in examples}):
        train = [r for r in examples if r["ulog_id"] != held]
        test = [r for r in examples if r["ulog_id"] == held]
        if len(train) < 6 or len({r["ulog_id"] for r in train}) < 2:
            continue
        y = np.array([r[label] for r in train])
        for model, keys in FEATURES.items():
            coeff = [float(y.mean())]
            center = scale = None
            if keys:
                x = np.array([[r[key] for key in keys] for r in train])
                if model in ("speed_command", "speed_gimbal_model", "speed_net_decel"):
                    center, scale = x.mean(axis=0), x.std(axis=0)
                    scale = np.maximum(scale, 1e-9)
                    z = (x-center)/scale
                    beta = np.linalg.solve(z.T@z+np.eye(len(keys)), z.T@(y-y.mean()))
                    coeff = np.r_[y.mean(), beta].tolist()
                else:
                    coeff = nnls(x, y)[0].tolist()
            fits.append(dict(held_out=held, model=model, train_n=len(train), features=keys,
                             coefficients=coeff, center=None if center is None else center.tolist(),
                             scale=None if scale is None else scale.tolist()))
            for event in test:
                x = np.array([event[key] for key in keys])
                if not keys:
                    pred = coeff[0]
                elif center is not None:
                    pred = coeff[0]+((x-center)/scale)@np.array(coeff[1:])
                else:
                    pred = x@np.array(coeff)
                domain = None if not keys else bool(np.all((x >= np.min([[r[key] for key in keys] for r in train], axis=0)) &
                                                           (x <= np.max([[r[key] for key in keys] for r in train], axis=0))))
                predictions.append(dict(event_id=event["event_id"], ulog_id=held, model=model,
                    inside_training_feature_range=domain,
                    measured_deg=event[label], predicted_deg=float(max(0., pred)),
                    error_deg=float(max(0., pred)-event[label])))
    return predictions, fits


def score(predictions):
    output = {}
    for model in FEATURES:
        selected = [r for r in predictions if r["model"] == model]
        if not selected:
            continue
        error = np.array([r["error_deg"] for r in selected])
        y = np.array([r["measured_deg"] for r in selected])
        per_flight = {str(run):float(np.mean([abs(r["error_deg"]) for r in selected if r["ulog_id"] == run]))
                      for run in sorted({r["ulog_id"] for r in selected})}
        output[model] = dict(n=len(error), flights=len({r["ulog_id"] for r in selected}),
            mae_deg=float(np.mean(abs(error))), rmse_deg=float(np.sqrt(np.mean(error**2))),
            equally_weighted_flight_mae_deg=float(np.mean(list(per_flight.values()))),
            out_of_training_range=sum(r["inside_training_feature_range"] is False for r in selected),
            r2=float(1-np.sum(error**2)/np.sum((y-y.mean())**2)) if np.std(y)>0 else None,
            per_flight_mae=per_flight)
    return output


def paired_cluster_uncertainty(predictions):
    """Descriptive cluster bootstrap of frozen held-out errors; not causal inference."""
    result = []
    pairs = (("training_mean", "speed"), ("speed_command", "speed_gimbal_model"))
    for old, new in pairs:
        grouped = {}
        for row in predictions:
            if row["model"] in (old, new):
                grouped.setdefault(row["ulog_id"], {}).setdefault(row["model"], []).append(abs(row["error_deg"]))
        runs = sorted(grouped)
        if len(runs)<2:
            continue
        rng = np.random.default_rng(20261104)
        change = []
        for _ in range(4000):
            sample = rng.choice(runs, len(runs), replace=True)
            a = np.concatenate([grouped[r][old] for r in sample]).mean()
            b = np.concatenate([grouped[r][new] for r in sample]).mean()
            change.append(b-a)
        result.append(dict(reference=old, candidate=new, flights=len(runs),
            candidate_minus_reference_mae_deg_bootstrap_95pct=np.percentile(change, (2.5, 97.5)).tolist()))
    return result


def flight_diagnostics(d, e):
    """Use all powered motion, including large contacts; no outcome-based removal."""
    from flight_evidence import intervals
    spectra, weights = [], []
    for left, right in intervals(e["live"]):
        if right-left < 256:
            continue
        f, power = welch(e["body_rate_dps"][left:right], fs=1/DT,
                         nperseg=256, axis=0, detrend="constant")
        spectra.append(power.sum(axis=1))
        weights.append(right-left)
    band = {}
    if spectra:
        psd = np.average(spectra, axis=0, weights=weights)
        for lo, hi in ((0., 4.), (9., 15.)):
            mask = (f>=lo)&(f<=hi)
            band[f"{lo:g}_{hi:g}_Hz_rate_rms_dps"] = float(np.sqrt(np.trapezoid(psd[mask], f[mask])))
    rail = np.any(abs(e["command"])>=.995, axis=1) & e["live"]
    return dict(**band, nominal_TW_powered_p10_p50_p90=np.percentile(d["fraction"][e["live"]], (10,50,90)).tolist(),
        rail_time_below10deg_s=float(DT*np.sum(rail&(np.linalg.norm(d["vector"],axis=1)<=10.))),
        rail_time_above10deg_s=float(DT*np.sum(rail&(np.linalg.norm(d["vector"],axis=1)>10.))))


def descriptive(rows, endpoint):
    use = eligible(rows, endpoint)
    label = "max_opposite_deg" if endpoint == "window_2s" else "opposite_peak_deg"
    buckets = []
    for lo, hi in ((0, 10), (10, 20), (20, 40), (40, 80), (80, np.inf)):
        subset = [r for r in use if lo <= r["inward_dps"] < hi]
        buckets.append(dict(speed_min_dps=lo, speed_max_dps=None if not np.isfinite(hi) else hi,
            n=len(subset), flights=len({r["ulog_id"] for r in subset}),
            rebound_median_deg=float(np.median([r[label] for r in subset])) if subset else None,
            rebound_min_max_deg=[min(r[label] for r in subset), max(r[label] for r in subset)] if subset else None))
    correlation = spearmanr([r["inward_dps"] for r in use], [r[label] for r in use]) if len(use)>2 else None
    return dict(n=len(use), spearman=None if correlation is None else float(correlation.statistic),
                speed_buckets=buckets,
                per_profile={profile:dict(n=len(s), median_speed_dps=float(np.median([r["inward_dps"] for r in s])),
                    median_rebound_deg=float(np.median([r[label] for r in s])),
                    median_peak_deg=float(np.median([r["peak_projected_deg"] for r in s])),
                    crossing_rail_fraction=float(np.mean([r["cross_command_rail"] for r in s])),
                    median_command_brake_lead_s=float(np.median([r["command_brake_lead_s"] for r in s
                        if r["command_brake_lead_s"] is not None])),
                    command_braking_crossings=sum(r["nominal_brake_dps2"] > 0 for r in s),
                    command_braking_but_observed_accelerating=sum(r["nominal_brake_dps2"] > 0 and
                        r["observed_pre_cross_net_decel_dps2"] < 0 for r in s))
                    for profile in PROFILES.values() if (s := [r for r in use if r["profile"] == profile])})


def plot(rows, comparisons, traces):
    selected = eligible(rows, "first_lobe")
    fig, axes = plt.subplots(1, 3, figsize=(13.5, 4.2))
    colors = {"3/6/3.5":"#777777", "2/8/5":"#267da5", "2.25/9/5":"#d36b22"}
    for profile in dict.fromkeys(PROFILES.values()):
        use = [r for r in selected if r["profile"] == profile]
        if use:
            axes[0].scatter([r["inward_dps"] for r in use], [r["opposite_peak_deg"] for r in use],
                            s=32, alpha=.8, color=colors[profile], label=f"{profile} (n={len(use)})")
    axes[0].set(xlabel="inward speed at upright (deg/s)", ylabel="first confirmed rebound (deg)")
    axes[0].legend(fontsize=8)
    models = [k for k in FEATURES if k in comparisons]
    axes[1].barh(range(len(models)), [comparisons[k]["mae_deg"] for k in models], color="#267da5")
    names = dict(training_mean="training mean", speed="crossing speed", prior_peak="prior tilt",
                 peak_speed="tilt + speed", speed_command="speed + command", speed_gimbal_model="speed + estimated ring",
                 speed_net_decel="speed + recent net decel.")
    axes[1].set_yticks(range(len(models)), [names[k] for k in models])
    axes[1].set_xlabel("whole-flight-held-out MAE (deg)")
    axes[1].invert_yaxis()
    # A single deterministic example: largest *completed* new-gain rebound,
    # selected explicitly for illustration, never for the aggregate score.
    new = [r for r in selected if r["ulog_id"] == 119]
    if new:
        event = max(new, key=lambda r:r["opposite_peak_deg"])
        d, e = traces[119]
        direction = np.array([event["direction_x"], event["direction_y"]])
        t = d["time"]-event["cross_s"]
        use = (t>=max(-.6, event["trigger_s"]-event["cross_s"])) & (t<=min(1.5,d["time"][event["window_end_idx"]]-event["cross_s"]))
        axes[2].plot(t[use], (d["vector"]@direction)[use], label="signed tilt (deg)", color="#267da5")
        axes[2].plot(t[use], (e["world_rate"]@direction)[use]/10, label="tilt rate / 10", color="#d36b22")
        axes[2].axvline(0, color="black", lw=.7)
        axes[2].axhline(0, color="black", lw=.7)
        axes[2].set_title(event["event_id"], fontsize=9)
        axes[2].set_xlabel("seconds from upright crossing")
        axes[2].legend(fontsize=8)
    for ax in axes:
        ax.grid(alpha=.2)
    fig.suptitle("Hand/line-disturbed returns: conditional behavior, not matched force or measured ring motion", fontsize=10)
    fig.tight_layout()
    fig.savefig(OUT/"return_dynamics.png", dpi=180)
    plt.close(fig)


def braking_examples(rows, traces):
    """Deterministically selected illustrations; aggregate analysis uses all events."""
    use = eligible(rows, "first_lobe")
    new = [r for r in use if r["ulog_id"] == 119]
    old = [r for r in use if r["profile"] == "2/8/5"]
    calm = [r for r in new if 10 <= r["peak_projected_deg"] <= 15 and 20 <= r["inward_dps"] <= 40]
    choices = []
    if calm:
        choices.append(("new gain: smallest rebound, prior tilt 10–15°, speed 20–40°/s", min(calm, key=lambda r:r["opposite_peak_deg"])))
    if new:
        choices.append(("new gain: largest confirmed rebound", max(new, key=lambda r:r["opposite_peak_deg"])))
    if old:
        choices.append(("old gain: largest confirmed rebound", max(old, key=lambda r:r["opposite_peak_deg"])))
    fig, axes = plt.subplots(len(choices), 3, figsize=(12.5, 2.7*len(choices)), squeeze=False)
    receipts = []
    for n, (reason, event) in enumerate(choices):
        d, extra = traces[event["ulog_id"]]
        direction = np.array((event["direction_x"], event["direction_y"]))
        t = d["time"]-event["cross_s"]
        use = (t >= max(-.6, event["trigger_s"]-event["cross_s"])) & (t <= min(1.3, d["time"][event["window_end_idx"]]-event["cross_s"]))
        axes[n, 0].plot(t[use], (d["vector"]@direction)[use], color="#267da5")
        axes[n, 1].plot(t[use], (extra["world_rate"]@direction)[use], color="#d36b22")
        for key, label, style in (("nominal_acc", "command geometry", "-"), ("ring_acc", "old bench ring estimate", "--")):
            axes[n, 2].plot(t[use], (extra[key]@direction)[use], style, label=label, lw=1.2)
        axes[n, 2].scatter([0], [event["observed_pre_cross_net_decel_dps2"]], marker="x", color="black",
                           s=45, label="observed prior 100 ms net slope")
        for j, ylabel in enumerate(("signed tilt (deg)", "signed tilt rate (deg/s)", "projected accel. proxy (deg/s²)")):
            ax = axes[n, j]
            ax.axvline(0, color="black", lw=.7)
            ax.axhline(0, color="black", lw=.7)
            ax.set_ylabel(ylabel)
            ax.grid(alpha=.2)
            if n == len(choices)-1:
                ax.set_xlabel("seconds from crossing")
        axes[n, 0].set_title(reason, fontsize=8)
        axes[n, 1].set_title(f"{event['event_id']} · {event['profile']}", fontsize=8)
        receipts.append(dict(selection_rule=reason, **event))
    axes[0, 2].legend(fontsize=7)
    fig.suptitle("A braking command is not a measured net braking torque under hand/line contact", fontsize=11)
    fig.tight_layout()
    fig.savefig(OUT/"braking_examples.png", dpi=180)
    plt.close(fig)
    return receipts


def main():
    inventory = json.loads((OUT/"summary.json").read_text())
    # Use the archived as-run configuration, not a later edit of vehicle.yaml.
    vehicle = ROOT/"logs/pi/20261103_154402_station_fast_20261104_004351/settings/vehicle.yaml"
    p = load_vehicle_params(str(vehicle))
    rows, cases, traces, audits = [], {}, {}, []
    for record in inventory["sources"]:
        if not record["intervals"] or not record["intervals"][0]["powered_s"]:
            continue
        d, extra = prepare(record, p)
        run = record["id"]
        traces[run] = (d, extra)
        audits.append(dict(ulog_id=run, kinematic_rate_rmse_dps=extra["kinematic_rate_rmse_dps"],
                           **flight_diagnostics(d, extra)))
        for threshold, cohort in ((5., "powered_neutral"), (5., PRIMARY),
                                  (3., "powered_neutral"), (7., "powered_neutral")):
            gated, detector_cohort = gate_data(d, cohort)
            events = detect_returns(gated, threshold, detector_cohort)
            case = f"{cohort}_{threshold:g}deg"
            for n, row in enumerate(events):
                row.update(ulog_id=run, profile=PROFILES[run], cohort=cohort, threshold_deg=threshold,
                           event_id=f"U{run}-{cohort}-{threshold:g}-{n:02d}")
                add_measurements(row, d, extra)
            cases.setdefault(case, []).extend(events)
            if threshold == 5 and cohort == "powered_neutral":
                rows.extend(events)
                # Falsification check: crossing features/axis survive truncation
                # at the crossing. Labels and post-cross commands are withheld.
                fields = ("trigger_idx", "peak_idx", "peak_confirm_idx", "direction_x", "direction_y", "cross_idx")
                for row in events:
                    k = row["cross_idx"]
                    if k is None:
                        continue
                    prefix = {key:val[:k+1] for key, val in gated.items()}
                    matched = [r for r in detect_returns(prefix, threshold, detector_cohort)
                               if r["trigger_idx"] == row["trigger_idx"]]
                    assert len(matched) == 1 and all(matched[0][key] == row[key] for key in fields)
                    prefix_extra = {key:val[:k+1] for key, val in extra.items() if isinstance(val, np.ndarray)}
                    add_measurements(matched[0], prefix, prefix_extra)
                    for feature in ("inward_dps", "nominal_brake_dps2", "estimated_ring_brake_dps2",
                                    "command_brake_lead_s", "observed_pre_cross_net_decel_dps2"):
                        assert matched[0][feature] == row[feature], (run, row["event_id"], feature)
        print("Returns extracted", run, "kinematic RMS", extra["kinematic_rate_rmse_dps"], flush=True)
    outputs, predictions = {}, []
    for case, examples in cases.items():
        info = dict(counts=counts(examples), per_flight={str(run):counts([r for r in examples if r["ulog_id"] == run])
                    for run in sorted(traces)})
        for endpoint in ("window_2s", "first_lobe"):
            pred, fits = cross_validate(examples, endpoint)
            info[endpoint] = dict(descriptive=descriptive(examples, endpoint), held_out=score(pred), fits=fits,
                                 paired_cluster_uncertainty=paired_cluster_uncertainty(pred))
            for row in pred:
                predictions.append(dict(case=case, endpoint=endpoint, **row))
        outputs[case] = info
    pd.DataFrame(rows).to_csv(OUT/"all_neutral_returns.csv", index=False, lineterminator="\n")
    pd.DataFrame(predictions).to_csv(OUT/"return_held_out_predictions.csv", index=False, lineterminator="\n")
    illustrations = braking_examples(rows, traces)
    (OUT/"return_summary.json").write_text(json.dumps(dict(cases=outputs, frame_audits=audits,
        illustrations=illustrations,
        analysis_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        archived_vehicle_sha256=hashlib.sha256(vehicle.read_bytes()).hexdigest(),
        method="5 deg excursion, 1 deg crest/trough confirmation, 2 deg rearm; 3 s crossing timeout; "
        "2 s maximum opposite tilt and first confirmed opposite lobe. Neutral sticks <=0.1 and "
        "motor command >0.20; requested nominal thrust inferred using old surface, not measured new thrust. "
        "RC changes >0.1 and nominal T/W changes >0.05 censor. Hand contact is unobserved and retained. "
        "Near-vertical <=5 deg at projected crossing; left-censored excursions excluded from prediction. "
        "Whole-flight-held-out regression. Command and gimbal models use equal feature count and fixed "
        "ridge; gimbal parameters are unchanged old bench values, not tuned to these flights. "
        "Only held pre-crossing native observations; axis AND all forecast/braking feature prefix checks "
        "passed for all main-cohort crossings. Command/ring features are geometric acceleration proxies, "
        "not the complete moving-stack-reaction plant or a free-running physical forecast."),
        indent=2, allow_nan=False)+"\n", encoding="utf-8", newline="\n")
    plot(rows, outputs["powered_neutral_5deg"]["first_lobe"]["held_out"], traces)
    for case, info in outputs.items():
        print(case, info["counts"], flush=True)
        print("First-lobe held-out", info["first_lobe"]["held_out"], flush=True)


if __name__ == "__main__":
    main()
