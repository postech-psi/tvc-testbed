"""Compare pilot trials with frozen earlier-run forecasts.

python tools/analysis/pilot_trial_compare.py logs/pi/RUN [logs/pi/RUN ...]

The last 0.5 s before the first marked rate event and everything after it
are excluded from the prefix comparison. --censor selects the event rule.
The mark does not establish contact or the cause of acceleration. Full-record
metrics are retained separately. No coefficients are fitted.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from flight_evidence import intervals
from lean_response import read
from r6b_r9_flown_forecast import MODES, at_time, forecast_view, origins, score
from r6b_r9_prediction import forecast, prepare
from tvc_control.control.mathx import attitude_error


def table(path, rows):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def load_trial(folder, censor="high_rate"):
    run = read(folder)
    log = run["log"]
    armed = log["armed"] == 1
    log["time"] = log["t_s"] - log["t_s"][armed][0]
    lateral = np.hypot(log["rate_x_dps"], log["rate_y_dps"])
    if censor == "abrupt":
        previous = np.searchsorted(log["time"], log["time"] - .06)
        rates = np.column_stack((log["rate_x_dps"], log["rate_y_dps"]))
        jump = np.linalg.norm(rates - rates[previous], axis=1)
        rapid = np.flatnonzero(armed & (log["phase"] == 3) & (log["thrust_N"] > 0) &
                              (lateral >= 30.) & (jump >= 22.))
    else:
        rapid = np.flatnonzero(armed & (lateral >= 100.))
    cutoff = float(log["time"][rapid[0]] - .5) if len(rapid) else float(log["time"][armed][-1])
    keep = log["time"] <= cutoff
    run["uncensored_log"] = log
    run["log"] = {key: value[keep] for key, value in log.items()}
    run["hashes"] = {name: hashlib.sha256((folder / name).read_bytes()).hexdigest()
                     for name in ("controller.csv", "run.txt", "settings/gains.yaml",
                                  "settings/vehicle.yaml", "settings/flight.yaml", "settings/px4.yaml")}
    return run, cutoff


def metrics(run, cutoff):
    d = run["log"]
    dt = np.r_[np.diff(d["time"]), 0.]
    active = (d["armed"] == 1) & (d["offboard"] == 1) & (d["phase"] == 3) & (d["thrust_N"] > 0)
    weight = run["params"].m * run["params"].g
    moved = (abs(d["stick_right"]) > .1) | (abs(d["stick_forward"]) > .1)
    neutral_near = active & ~moved & (d["thrust_N"] >= .9 * weight) & (d["thrust_N"] <= 1.15 * weight)
    out = dict(run=run["name"], cutoff_after_arm_s=cutoff, active_s=float(dt @ active),
               stick_input_active_s=float(dt @ (active & moved)),
               max_abs_right_stick=float(max(abs(d["stick_right"][active]))),
               max_abs_forward_stick=float(max(abs(d["stick_forward"][active]))))
    near_pilot = active & moved & (d["thrust_N"] >= .9 * weight) & (d["thrust_N"] <= 1.15 * weight)
    for label, mask in (("all_active", active), ("near_weight_neutral", neutral_near),
                        ("near_weight_pilot", near_pilot)):
        error = np.hypot(d["err_x_deg"][mask], d["err_y_deg"][mask])
        rate = np.hypot(d["rate_x_dps"][mask], d["rate_y_dps"][mask])
        out[label + "_s"] = float(dt @ mask)
        out[label + "_tilt_error_rms_deg"] = float(np.sqrt(np.mean(error**2))) if len(error) else None
        out[label + "_max_tilt_deg"] = float(max(d["tilt_deg"][mask])) if np.any(mask) else None
        out[label + "_rate_rms_dps"] = float(np.sqrt(np.mean(rate**2))) if len(rate) else None
        out[label + "_saturation_s"] = float(dt @ (mask & (d["sat_gimbal"] == 1)))
    out["min_battery_v"] = float(min(d["battery_V"][active]))
    cadence = np.diff(d["time"])[active[:-1] & active[1:]]
    out["sample_interval_ms_p50_p99_max"] = (np.percentile(cadence, (50, 99, 100)) * 1000).tolist()
    out["release_observations"] = releases(d, active, moved, weight)
    out["stick_holds_over_half_second"] = [
        dict(start_s=float(d["time"][a]), duration_s=float(d["time"][b-1]-d["time"][a]))
        for a, b in intervals(active & moved) if d["time"][b-1]-d["time"][a] >= .5]
    return out


def releases(d, active, moved, weight):
    """Every >=0.5 s stick hold followed by >=1 s neutral, at most 5 s.

    The screening dwell is body tilt <=2 deg and lateral rate <=10 deg/s
    continuously for 1 s. This is not a predeclared hover qualification.
    Retain low-thrust cases, and report their requested T/W explicitly.
    """
    t = d["time"]
    rate = np.hypot(d["rate_x_dps"], d["rate_y_dps"])
    out = []
    for a, b in intervals(active & moved):
        if b >= len(t) or t[b-1] - t[a] < .5:
            continue
        end = min(len(t), int(np.searchsorted(t, t[b] + 5.)))
        stop = np.flatnonzero(~active[b:end] | moved[b:end])
        if len(stop):
            end = b + stop[0]
        if end-b < 2 or t[end-1] - t[b] < 1.:
            continue
        good = (d["tilt_deg"][b:end] <= 2.) & (rate[b:end] <= 10.)
        settling = next((float(t[b+g] - t[b]) for g, h in intervals(good)
                         if t[b+h-1] - t[b+g] >= 1.), None)
        out.append(dict(start_s=float(t[a]), release_s=float(t[b]),
                        hold_s=float(t[b-1]-t[a]), neutral_observed_s=float(t[end-1]-t[b]),
                        release_tilt_deg=float(d["tilt_deg"][b]),
                        max_tilt_after_deg=float(max(d["tilt_deg"][b:end])),
                        final_tilt_deg=float(d["tilt_deg"][end-1]),
                        requested_T_W_min=float(min(d["thrust_N"][b:end])/weight),
                        requested_T_W_max=float(max(d["thrust_N"][b:end])/weight),
                        settle_2deg_10dps_1s_s=settling))
    return out


def predict(run, model):
    schedule = origins(run)
    replay = prepare(run, {a for a, _, _ in schedule})
    d = run["log"]
    rows = []
    for a, b, near in schedule:
        start = d["time"][a]
        for condition in ("held_pilot", "known_pilot"):
            view = forecast_view(run, a, b, condition)
            end = len(view["log"]["time"]) - 1
            for method in MODES:
                q, w = forecast(view, a, end, model, method)
                for horizon in (.25, 1.):
                    actual, actual_rate = at_time(d["time"][a:b+1], run["q"][a:b+1],
                                                 run["omega"][a:b+1], start+horizon)
                    predicted, predicted_rate = at_time(view["log"]["time"][a:end+1], q, w, start+horizon)
                    rows.append(dict(run=run["name"], profile=run["gains"], origin_idx=a,
                                     after_arm_s=float(start), near_weight_neutral_1s=near,
                                     horizon_s=horizon, condition=condition, method=method,
                                     tilt_error_deg=float(np.degrees(np.linalg.norm(
                                         attitude_error(predicted, actual)[:2]))),
                                     rate_error_dps=float(np.degrees(np.linalg.norm(
                                         predicted_rate[:2]-actual_rate[:2])))))
    return replay, rows


def draw(runs, path):
    fig, axes = plt.subplots(4, len(runs), figsize=(5*len(runs), 9), squeeze=False, sharex="col")
    for col, run in enumerate(runs):
        d = run["log"]
        use = d["armed"] == 1
        t = d["time"][use]
        series = [
            (("stick_right", "right"), ("stick_forward", "forward")),
            (("tilt_deg", "total tilt"), ("err_x_deg", "pitch error"), ("err_y_deg", "yaw error")),
            (("gimbal_inner_deg", "inner"), ("gimbal_outer_deg", "outer")),
            (("throttle", "pilot throttle"),),
        ]
        for row, fields in enumerate(series):
            for field, label in fields:
                axes[row, col].plot(t, d[field][use], lw=1, label=label)
            axes[row, col].grid(alpha=.2)
            axes[row, col].legend(fontsize=8, loc="upper left")
        fraction = d["thrust_N"][use] / (run["params"].m * run["params"].g)
        axes[3, col].plot(t, fraction, lw=1, label="requested T/W")
        axes[3, col].legend(fontsize=8)
        axes[0, col].set_title(run["name"].split("_", 2)[-1])
        axes[3, col].set_xlabel("seconds after arm, before first marked event")
    for ax, label in zip(axes[:, 0], ("stick", "degrees", "ring command, degrees", "normalized")):
        ax.set_ylabel(label)
    fig.tight_layout()
    fig.savefig(path, dpi=160)
    plt.close(fig)


def draw_full(run, cutoff, path):
    """Show the excluded suffix rather than hiding it behind prefix statistics."""
    d = run["uncensored_log"]
    use = d["armed"] == 1
    active = use & (d["phase"] == 3) & (d["thrust_N"] > 0)
    t = d["time"]
    fig, axes = plt.subplots(4, 1, figsize=(11, 9), sharex=True)
    axes[0].plot(t[use], d["tilt_deg"][use], label="body tilt", color="C0")
    error = np.hypot(d["err_x_deg"], d["err_y_deg"])
    axes[0].plot(t[active], error[active], label="target tracking error", color="C1", alpha=.8)
    axes[0].set_ylabel("degrees")
    axes[1].plot(t[use], d["stick_right"][use], label="right")
    axes[1].plot(t[use], d["stick_forward"][use], label="forward")
    axes[1].set_ylabel("stick")
    for key, label in (("gimbal_inner_deg", "inner"), ("gimbal_outer_deg", "outer")):
        axes[2].plot(t[active], d[key][active], label=label)
    axes[2].set_ylabel("ring command, deg")
    rate = np.hypot(d["rate_x_dps"], d["rate_y_dps"])
    axes[3].plot(t[use], rate[use], label="lateral body rate")
    axes[3].set_ylabel("deg/s")
    axes[3].set_xlabel("seconds after arm")
    for ax in axes:
        ax.axvline(cutoff, color="0.4", ls="--", lw=1)
        ax.axvspan(cutoff, t[use][-1], color="0.85", alpha=.6)
        ax.grid(alpha=.2)
        ax.legend(loc="upper left", fontsize=9)
    axes[0].set_title("Fast 2 / 8 / 5 Hz: entire armed record\n"
                      "Grey: excluded from gain comparison; contact timing/cause unmeasured")
    fig.tight_layout()
    fig.savefig(path, dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="+", type=Path)
    parser.add_argument("--out", type=Path, default=Path("out/hover1_20261103"))
    parser.add_argument("--model", type=Path,
                        default=Path("out/r6b_r9_braking_20261103/parameters.json"))
    parser.add_argument("--censor", choices=("high_rate", "abrupt"), default="high_rate")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    archived = json.loads(args.model.read_text(encoding="utf-8"))
    model = archived["empirical"]
    rows, summaries, runs = [], [], []
    for folder in args.runs:
        run, cutoff = load_trial(folder, args.censor)
        result = metrics(run, cutoff)
        full = dict(run, log=run["uncensored_log"])
        full_time = full["log"]["time"]
        full_end = float(full_time[full["log"]["armed"] == 1][-1])
        result["uncensored"] = metrics(full, full_end)
        replay, predicted = predict(run, model)
        result.update(replay=replay, forecast_origins=len(predicted)//16, source_sha256=run["hashes"])
        summaries.append(result)
        rows.extend(predicted)
        runs.append(run)
        if run["gains"] == "fast":
            draw_full(run, cutoff, args.out / "fast_full_record.png")
        print(run["name"], json.dumps(result, ensure_ascii=False), flush=True)
    table(args.out / "prediction_errors.csv", rows)
    table(args.out / "prediction_scores.csv", score(rows, "all_active") + score(rows, "near_weight_neutral"))
    censor_rule = ("Lateral rate >=30 deg/s and vector-rate change >=22 deg/s over 60 ms"
                   if args.censor == "abrupt" else "Lateral rate >=100 deg/s")
    metadata = dict(method="Frozen R2/R5b model and unchanged nominal physical plant. No new fit. "
                          "Integer-second starts, valid powered spans through 1 second. "
                          "Held-pilot predictions use the origin's inputs and past sample cadence; "
                          "known-pilot predictions additionally use recorded pilot inputs/cadence. "
                          "Neither uses future observed attitudes or ring commands. "
                          "Observations from Pi CSV share the flight estimator. "
                          "Exclude the final 0.5 seconds before the first marked event and all later samples "
                          "as uncertain contact/support, not a causal diagnosis.",
                    censor_rule=censor_rule,
                    frozen_model_file=str(args.model),
                    frozen_model_sha256=hashlib.sha256(args.model.read_bytes()).hexdigest(),
                    empirical=model, training_windows=archived["empirical_training_windows"], runs=summaries)
    metadata["release_rule"] = ("Stick magnitude >0.1 on either axis held >=0.5 s, followed by "
                                ">=1 s with both sticks <=0.1 while powered. Observe until next "
                                "stick input, power-off, prefix cutoff or 5 s. Screening settling: "
                                "body tilt <=2 deg AND lateral rate <=10 deg/s for a continuous "
                                "1 s. Post-hoc descriptive rule; not hover qualification.")
    metadata["analysis_sources_sha256"] = {
        name: hashlib.sha256((Path(__file__).parent / name).read_bytes()).hexdigest()
        for name in ("pilot_trial_compare.py", "lean_response.py", "r6b_r9_prediction.py",
                     "r6b_r9_flown_forecast.py")}
    (args.out / "summary.json").write_text(json.dumps(metadata, indent=2, allow_nan=False)+"\n",
                                         encoding="utf-8", newline="\n")
    draw(runs, args.out / "pilot_response.png")


if __name__ == "__main__":
    main()
