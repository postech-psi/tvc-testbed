"""Recompute the two October 11 excursions from the recovered PX4 ULogs.

The fixed windows are retrospective. Match Pi/ULog clocks by existing trace
alignment first. Every event within a ULog is evaluated on the PX4 clock.
"""
import json

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from pyulog import ULog

from flight_evidence import RUNS, intervals
from flight_report import read
from r6b_r9_review import WINDOWS
from ulog_coverage import compare, load_ulog
from verify_cleanup import digest, local


def stats(values):
    values = np.asarray(values)
    return {key: float(fun(values)) for key, fun in
            [("min", np.min), ("median", np.median), ("max", np.max)]}


def run_event(name, source, axes):
    path = local("logs/px4/" + source)
    pi = read(local("logs/pi/20261010_" + RUNS[name] + "/controller.csv"))
    armed = pi["t_s"][pi["armed"] == 1]
    segment, = load_ulog(path)
    match = compare(pi, armed[0], armed[-1], segment)
    if match is None or match["tilt_correlation"] < .98:
        raise ValueError(f"Unconfirmed Pi association for {source}")
    log = ULog(str(path))
    if log.file_corruption:
        raise ValueError(f"Invalid ULog: {source}")
    with path.open("rb") as stream:
        sha = digest(stream)
    arm = segment["start_boot_s"]
    shift = match["alignment_shift_s"]
    start, first_end, end = np.array(WINDOWS[name]) + shift

    def channel(topic, instance=0):
        data = log.get_dataset(topic, instance).data
        return data, data["timestamp"].astype(float) * 1e-6 - arm

    # Body down axis expressed in NED. The dot product with the first
    # horizontal direction is invariant under a constant heading-frame change.
    att, t = channel("vehicle_attitude")
    quat = np.vstack([att[f"q[{i}]"] for i in range(4)]).astype(float)
    w, x, y, z = quat / np.linalg.norm(quat, axis=0)
    horizontal = np.column_stack([2*(x*z + w*y), 2*(y*z - w*x)])
    radius = np.linalg.norm(horizontal, axis=1)
    tilt = np.degrees(np.arctan2(radius, 1 - 2*(x*x + y*y)))
    vec = horizontal * (tilt / np.maximum(radius, 1e-12))[:, None]
    first = np.flatnonzero((t >= start) & (t < first_end))
    peak = first[np.argmax(tilt[first])]
    projection = vec @ (vec[peak] / np.linalg.norm(vec[peak]))
    later = np.flatnonzero((t >= t[peak]) & (t < end))
    i = later[np.flatnonzero(projection[later] <= 0)[0]]
    zero = float(np.interp(0, projection[i-1:i+1][::-1], t[i-1:i+1][::-1]))
    other = later[np.argmin(projection[later])]
    gyro, gt = channel("vehicle_angular_velocity")
    rate = np.degrees(np.hypot(gyro["xyz[0]"], gyro["xyz[1]"]))
    servo, st = channel("actuator_servos")
    servo_use = (st >= start) & (st < end)
    servo_age_ms = (servo["timestamp"].astype(float) - servo["timestamp_sample"]) * 1e-3
    pwm, pt = channel("actuator_outputs", 1)
    rail = log.initial_parameters["PWM_AUX_MAX5"]
    if log.initial_parameters["PWM_AUX_FUNC5"] != 201:
        raise ValueError("AUX 5 is not mapped to Servo 1")
    pwm_use = (pt >= start) & (pt < end)
    measured = pwm["output[4]"]

    def rail_spans(times, at_limit):
        return [[float(times[a]), float(times[b-1]), int(b-a)]
                for a, b in intervals((times >= start) & (times < end) & at_limit)]

    # Check effective values at arming, not merely the initialization header.
    params = dict(log.initial_parameters)
    for stamp, key, value in log.changed_parameters:
        if stamp * 1e-6 <= arm:
            params[key] = value
    batt, bt = channel("battery_status")
    result = dict(path=str(path.relative_to(local("."))).replace("\\", "/"),
                  sha256=sha, match=match, firmware=log.msg_info_dict["ver_sw"],
                  changed_param_entries_since_arm=sum(stamp * 1e-6 >= arm for stamp, _, _ in log.changed_parameters),
                  arm_boot_s=arm, pi_to_px4_shift_s=shift, logger_dropouts=len(log.dropouts),
                  first_peak_s=t[peak], first_peak_deg=tilt[peak],
                  zero_s=zero, crossing_lateral_rate_dps=float(np.interp(zero, gt, rate)),
                  opposite_peak_s=t[other], opposite_projection_deg=projection[other],
                  opposite_total_tilt_deg=tilt[other],
                  max_logged_servo_interval_ms=float(1e3*np.diff(st[servo_use]).max()),
                  state_to_servo_stamp_ms=stats(servo_age_ms[servo_use]),
                  battery_V=stats(batt["voltage_v"][(bt >= start) & (bt < end)]),
                  aux5_max_us=rail, aux5_pwm_period_s=float(np.median(np.diff(pt[pwm_use]))),
                  aux5_pwm_samples=int(pwm_use.sum()),
                  aux5_pwm_rail_spans_s_samples=rail_spans(pt, measured == rail),
                  servo1_request_rail_spans_s_samples=rail_spans(st, servo["control[0]"] >= .999),
                  quiet_R9=None)
    if name == "R9":
        qstart, qend = 25+shift, 33+shift
        loc, lt = channel("vehicle_local_position")
        selected = (lt >= qstart) & (lt < qend)
        land, land_t = channel("vehicle_land_detected")
        land_i = np.searchsorted(land_t, lt[selected], side="right")-1
        if (land_i < 0).any():
            raise ValueError("Missing land-detection coverage")
        result["quiet_R9"] = dict(
            tilt_max_deg=float(tilt[(t >= qstart) & (t < qend)].max()),
            local_z_spread_m=float(np.ptp(loc["z"][selected])),
            estimator_vz_mps=stats(loc["vz"][selected]),
            all_landed_flag=bool(np.all(land["landed"][land_i])),
            horizontal_valid_samples=int(loc["xy_valid"][selected].sum()),
            distance_bottom_valid_samples=int(loc["dist_bottom_valid"][selected].sum()),
            position_samples=int(selected.sum()))

    def draw(ax, times, values, color, step=False):
        use = (times >= start-.15) & (times <= end+.10)
        ax.plot(times[use]-zero, values[use], color=color,
                drawstyle="steps-post" if step else "default", linewidth=1.6)
    draw(axes[0], t, projection, "#1d5a7b")
    axes[0].plot([t[other]-zero], [projection[other]], "o", color="#1d5a7b")
    draw(axes[1], gt, rate, "#266354")
    # Mark individually sampled output writes. Connecting samples does not
    # establish sub-sample PWM timing or physical servo angle.
    axes[2].plot(pt[pwm_use]-zero, measured[pwm_use], ".-", color="#a55324", lw=1)
    axes[2].axhline(rail, color="#888", linestyle=":", linewidth=1)
    axes[0].set_title(f"{name}  /  ULog {path.name[4:7]}")
    for ax in axes:
        ax.axvline(0, color="#888", linestyle="--", linewidth=.8)
        ax.grid(alpha=.17)
    return result, params


def main():
    figures, axes = plt.subplots(3, 2, figsize=(10, 7.0), sharey="row", sharex="col")
    runs, settings = {}, {}
    for col, (name, source) in enumerate([
            ("R6b", "px4_098_20261010_184056.ulg"),
            ("R9", "px4_102_20261010_191556.ulg")]):
        runs[name], settings[name] = run_event(name, source, axes[:, col])
    diffs = {}
    for key in sorted(settings["R6b"].keys() | settings["R9"].keys()):
        a, b = (settings[name].get(key) for name in ("R6b", "R9"))
        if a != b and not (isinstance(a, float) and isinstance(b, float) and np.isnan(a) and np.isnan(b)):
            diffs[key] = [a, b]
    axes[0, 0].set_ylabel("Projected tilt (deg)")
    axes[1, 0].set_ylabel("Lateral rate (deg/s)")
    axes[2, 0].set_ylabel("AUX 5 PWM (µs)")
    for ax in axes[2]:
        ax.set_xlabel("Time from first projected upright crossing (s)")
    figures.suptitle("Recovered onboard records: braking on the return through upright")
    figures.tight_layout(rect=(0, 0, 1, .96))
    out = local("out/r6b_r9_20261103/onboard")
    out.mkdir(parents=True, exist_ok=True)
    figures.savefig(local("out/r6b_r9_20261103/onboard/onboard.png"), dpi=160)
    plt.close(figures)
    text = json.dumps(dict(runs=runs, at_arm_parameter_differences=diffs), indent=2, allow_nan=False)
    local("out/r6b_r9_20261103/onboard/onboard.json").write_text(text+"\n", encoding="utf8", newline="\n")
    print(text)


if __name__ == "__main__":
    main()
