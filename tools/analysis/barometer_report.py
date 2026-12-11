"""Reproduce the existing-record height-reference and barometer audit, without hardware.

    python tools/analysis/barometer_report.py

The five named October trials were documented as strapped to the floor. November
records have no independent airborne height reference: their statistics describe
signals, not altitude accuracy. Candidate filters are causal and fixed in advance.
No estimator, control gain, or pressure-bias coefficient is changed by this tool.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np

from flight_report import read


ROOT = Path(__file__).resolve().parents[2]
FLOOR_RUNS = (
    "20261006_161736_held_050_strapped",
    "20261006_161849_held_080_strapped",
    "20261006_162128_held_100_strapped",
    "20261006_162826_held_080_roll_lp",
    "20261006_162927_held_100_roll_lp",
)
NOVEMBER = (
    "px4_109_20261103_141042.ulg",
    "px4_113_20261103_143816.ulg",
    "px4_118_20261103_155052.ulg",
    "px4_119_20261103_160020.ulg",
)
TOPICS = (
    "vehicle_status", "actuator_motors", "vehicle_local_position",
    "vehicle_air_data", "sensor_baro", "estimator_aid_src_baro_hgt",
    "vehicle_acceleration",
)
FILTERS = {"fused": (1, 0.0), "lpf_0p2s": (1, 0.2),
           "median5_lpf_0p2s": (5, 0.2)}


def checked_path(path):
    """Only named, non-link paths inside this checkout are read or written."""
    path = Path(path)
    if not path.is_absolute():
        path = ROOT / path
    lexical = path.absolute()
    lexical.relative_to(ROOT)
    cursor = lexical
    while cursor != ROOT:
        if cursor.is_symlink() or (hasattr(cursor, "is_junction") and cursor.is_junction()):
            raise ValueError(f"Refusing linked path: {cursor}")
        cursor = cursor.parent
    lexical.resolve().relative_to(ROOT)
    return lexical


def fingerprint(path):
    path = checked_path(path)
    return {"path": path.relative_to(ROOT).as_posix(), "bytes": path.stat().st_size,
            "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}


def causal_filter(t, values, median_samples=1, tau_s=0.0):
    """Trailing median and exact one-pole update; no future samples or smoothing."""
    t, values = np.asarray(t, float), np.asarray(values, float)
    result = np.empty_like(values)
    for i, value in enumerate(values):
        current = float(np.median(values[max(0, i + 1 - median_samples):i + 1]))
        if i == 0 or tau_s <= 0:
            result[i] = current
        else:
            dt = max(0.0, float(t[i] - t[i - 1]))
            result[i] = result[i - 1] + (-np.expm1(-dt / tau_s)) * (current - result[i - 1])
    return result


def filter_checks():
    checks = []
    for hz in (100.0, 10.0):
        t = np.arange(0.0, 3.0, 1.0 / hz)
        step = (t >= 1.0).astype(float)
        for name, (median, tau) in FILTERS.items():
            y = causal_filter(t, step, median, tau)
            cut = int(1.4 * hz)
            prefix = causal_filter(t[:cut], step[:cut], median, tau)
            if not np.array_equal(prefix, y[:cut]):
                raise AssertionError("A filter used future samples")
            checks.append({"filter": name, "sample_hz": hz,
                           "step_50pct_delay_s": float(t[np.flatnonzero(y >= .5)[0]] - 1.0),
                           "step_90pct_delay_s": float(t[np.flatnonzero(y >= .9)[0]] - 1.0),
                           "prefix_invariant": True})
    return checks


def floor_trial(name):
    path = checked_path(Path("logs/pi") / name / "controller.csv")
    d = read(path)
    t, z, armed = d["t_s"], d["z_m"], d["armed"] == 1
    entries = np.flatnonzero(armed & ~np.r_[False, armed[:-1]])
    if len(entries) != 1:
        raise ValueError(f"{name}: expected exactly one armed interval")
    arm_t = t[entries[0]]
    pre = (t >= arm_t - 10.0) & (t < arm_t) & (d["armed"] == 0)
    plateau = d["thrust_N"] > .99 * np.max(d["thrust_N"])
    end = np.max(t[plateau])
    tail = plateau & (t >= end - 1.0)
    steady = plateau & (t >= end - 5.0)
    baseline = float(np.mean(z[pre]))
    steady_t = t[steady] - t[steady][0]
    steady_z = z[steady] - baseline
    centered_t = steady_t - np.mean(steady_t)
    slope = float(np.dot(centered_t, steady_z - np.mean(steady_z)) / np.dot(centered_t, centered_t))
    p05, p95 = np.percentile(steady_z, [5, 95])
    filters = {}
    for key, (median, tau) in FILTERS.items():
        y = causal_filter(t, z, median, tau)
        reference = float(np.mean(y[pre]))
        # All samples are known stationary through the historical restraint report.
        filters[key] = {"pre_std_m": float(np.std(y[pre], ddof=1)),
                        "baseline_m": reference,
                        "plateau_rms_m": float(np.sqrt(np.mean((y[plateau] - reference) ** 2))),
                        "end_offset_m": float(np.median(y[tail]) - reference),
                        "max_departure_from_fused_m": float(np.max(abs(y - z)))}
    row = {"run": name, "source": fingerprint(path), "armed_entries": len(entries),
           "arm_t_s": float(arm_t), "baseline_samples": int(np.sum(pre)),
           "baseline_window_s": [float(t[pre][0]), float(t[pre][-1])],
           "baseline_mean_m": baseline,
           "baseline_median_m": float(np.median(z[pre])),
           "baseline_range_m": float(np.ptp(z[pre])),
           "plateau_window_s": [float(t[plateau][0]), float(t[plateau][-1])],
           "end_window_samples": int(np.sum(tail)),
           "final_five_seconds": {
               "requested_duration_s": 5.0, "samples": int(np.sum(steady)),
               "window_s": [float(t[steady][0]), float(t[steady][-1])],
               "actual_span_s": float(np.ptp(t[steady])),
               "min_relative_z_m": float(np.min(steady_z)),
               "max_relative_z_m": float(np.max(steady_z)),
               "peak_to_peak_m": float(np.ptp(steady_z)),
               "p05_relative_z_m": float(p05), "p95_relative_z_m": float(p95),
               "p95_minus_p05_m": float(p95 - p05),
               "linear_slope_mps": slope,
               "meaning": "Height-estimate variability of a documented fixed body; not an airborne bias measurement."},
           "existing_ground_reference_end_m": float(np.median(d["height_m"][tail])),
           "filters": filters}
    filtered = causal_filter(t, z, 5, .2)
    trace = {"t": t - arm_t, "baseline_z": z - baseline, "existing_height": d["height_m"],
             "thrust": d["thrust_N"], "filtered": filtered - np.mean(filtered[pre]),
             "final_five_window": (float(t[steady][0] - arm_t), float(t[steady][-1] - arm_t))}
    return row, trace


def native(u, name):
    return next((x.data for x in u.data_list if x.name == name and x.multi_id == 0), None)


def stamp(d):
    return d["timestamp"].astype(float) * 1e-6


def november_trial(name):
    from pyulog import ULog
    path = checked_path(Path("logs/px4") / name)
    u = ULog(str(path), list(TOPICS))
    lp, air, status, motors, aid = [native(u, x) for x in
        ("vehicle_local_position", "vehicle_air_data", "vehicle_status", "actuator_motors",
         "estimator_aid_src_baro_hgt")]
    t, z, vz = stamp(lp), -lp["z"].astype(float), -lp["vz"].astype(float)
    st = stamp(status)
    armed = status["arming_state"] == 2
    first_arm = float(st[armed][0]) if armed.any() else None
    previous = np.searchsorted(st, t, side="right") - 1
    disarmed = (previous >= 0) & (status["arming_state"][np.maximum(previous, 0)] != 2)
    pre = np.zeros(len(t), bool) if first_arm is None else (
        (t >= first_arm - 10.0) & (t < first_arm) & disarmed)
    # First-second anchors allow comparison only; they are NOT a ground calibration.
    anchor = t <= t[0] + 1.0
    at = stamp(air)
    baro = np.interp(t, at, air["baro_alt_meter"])
    zr, br = z - np.median(z[anchor]), baro - np.median(baro[anchor])
    common = (t >= at[0]) & (t <= at[-1])
    disagreement = br - zr
    motor_t = stamp(motors)
    motor = np.max(np.nan_to_num(np.array([motors[f"control[{i}]"] for i in range(2)]), nan=0), axis=0)
    mi = np.clip(np.searchsorted(motor_t, t, side="right") - 1, 0, len(motor_t) - 1)
    motor = motor[mi]
    corr = None
    if np.std(motor[common]) > 1e-9 and np.std(disagreement[common]) > 1e-9:
        corr = float(np.corrcoef(motor[common], disagreement[common])[0, 1])
    filters = {}
    for key, (median, tau) in FILTERS.items():
        y = causal_filter(t, z, median, tau)
        filters[key] = {"rms_change_from_fused_m": float(np.sqrt(np.mean((y - z) ** 2))),
                        "max_change_from_fused_m": float(np.max(abs(y - z)))}
    row = {"file": name, "source": fingerprint(path), "file_corruption": bool(u.file_corruption),
           "independent_height_truth": False, "duration_s": float(t[-1] - t[0]),
           "local_position_hz": float(1 / np.median(np.diff(t))),
           "air_data_hz": float(1 / np.median(np.diff(at))),
           "available_prearm_samples": int(np.sum(pre)),
           "available_prearm_span_s": float(np.ptp(t[pre])) if pre.any() else 0.0,
           "fused_z_range_m": float(np.ptp(z)), "baro_alt_range_m": float(np.ptp(air["baro_alt_meter"])),
           "max_abs_fused_vz_mps": float(np.max(abs(vz))),
           "anchored_baro_fused_disagreement_rms_m": float(np.sqrt(np.mean(disagreement[common] ** 2))),
           "motor_disagreement_correlation_not_causation": corr,
           "z_reset_events": int(np.sum(np.diff(lp["z_reset_counter"].astype(int)) != 0)),
           "vz_reset_events": int(np.sum(np.diff(lp["vz_reset_counter"].astype(int)) != 0)),
           "invalid_z_samples": int(np.sum(~lp["z_valid"].astype(bool))),
           "baro_innovation_rms_m": float(np.sqrt(np.mean(aid["innovation"] ** 2))),
           "baro_rejected_samples": int(np.sum(aid["innovation_rejected"])),
           "recorded_topics": [x.name for x in u.data_list if x.multi_id == 0], "filters": filters}
    trace = {"t": t - t[0], "fused": zr, "baro": br, "motor": motor}
    return row, trace


def plots(out, floors, floor_traces, november, november_traces):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(5, 1, figsize=(10, 13), sharey=True)
    for ax, row, d in zip(axs, floors, floor_traces):
        ax.plot(d["t"], d["baseline_z"], label="PX4 z - pre-arm 10 s mean", lw=1.2)
        ax.plot(d["t"], d["filtered"], label="trailing median 5 + 0.2 s LPF", lw=1)
        ax.axvspan(*d["final_five_window"], color="gray", alpha=.12, label="final 5 s at plateau")
        ax.axhline(0, color="black", lw=.6)
        ax.axvline(0, color="gray", ls=":", lw=.8)
        ax.set(title=row["run"], ylabel="Relative estimate (m)", xlabel="Seconds from arm")
        ax.grid(alpha=.2)
    axs[0].legend(fontsize=8)
    fig.suptitle("Vehicle restrained on floor: initial zero does not remove motor-on height bias")
    fig.tight_layout()
    fig.savefig(checked_path(out / "floor_reference.png"), dpi=160)
    plt.close(fig)
    fig, axs = plt.subplots(4, 1, figsize=(10, 11))
    for ax, row, d in zip(axs, november, november_traces):
        ax.plot(d["t"], d["fused"], label="PX4 fused z (up)", lw=1)
        ax.plot(d["t"], d["baro"], label="barometric altitude", lw=.8, alpha=.8)
        ax.set(title=row["file"], ylabel="First-second-relative (m)", xlabel="Seconds in record")
        ax.grid(alpha=.2)
    axs[0].legend(fontsize=8)
    fig.suptitle("November signals: separate first-second zeros; no independent ground height")
    fig.tight_layout()
    fig.savefig(checked_path(out / "november_signals.png"), dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", default="out/barometer_20261106")
    args = parser.parse_args()
    out = checked_path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    floors, floor_traces, november, november_traces = [], [], [], []
    for name in FLOOR_RUNS:
        row, trace = floor_trial(name)
        floors.append(row)
        floor_traces.append(trace)
    offsets = [x["filters"]["fused"]["end_offset_m"] for x in floors]
    for i, row in enumerate(floors):
        other_run_offset = float(np.median(offsets[:i] + offsets[i + 1:]))
        row["leave_one_run_out_constant_offset_m"] = other_run_offset
        row["held_out_end_residual_m"] = offsets[i] - other_run_offset
    for name in NOVEMBER:
        row, trace = november_trial(name)
        november.append(row)
        november_traces.append(trace)
    result = {"date_kst": "2026-11-06", "baseline_seconds": 10.0,
              "method": "Last ten disarmed seconds before first arm; mean fused z. End is median of final second above 99% of peak requested thrust.",
              "limits": ["Five floor restraints, original propulsion; no independent airborne height truth.",
                         "The final five seconds of each thrust plateau are selected uniformly; they are not assumed to have reached steady state.",
                         "November first-second zeros are comparison anchors, not stationary ground calibrations.",
                         "Filters fixed before comparison; no held-out flight validation of any pressure correction.",
                         "Leave-one-run-out constant is diagnostic only; it never enters runtime settings."],
              "filter_checks": filter_checks(), "floor_trials": floors, "november_trials": november}
    checked_path(out / "summary.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8", newline="\n")
    with checked_path(out / "floor_metrics.csv").open("w", newline="", encoding="utf-8") as f:
        fields = ("run", "filter", "pre_std_m", "plateau_rms_m", "end_offset_m")
        writer = csv.DictWriter(f, fieldnames=fields, lineterminator="\n")
        writer.writeheader()
        for row in floors:
            for name, metrics in row["filters"].items():
                writer.writerow({"run": row["run"], "filter": name,
                                 **{key: metrics[key] for key in fields[2:]}})
    plots(out, floors, floor_traces, november, november_traces)
    print(json.dumps({"out": out.relative_to(ROOT).as_posix(), "floor_end_offsets_m": offsets,
                      "november_records": len(november), "prefix_checks_passed": True}, indent=2))


if __name__ == "__main__":
    main()
