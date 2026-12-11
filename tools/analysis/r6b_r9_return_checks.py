"""Check return labels against the onboard attitude and gyro; plot model comparisons.

Run after r6b_r9_returns.py and r6b_r9_return_models.py. All inputs are offline.
"""
import csv
import re

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from pyulog import ULog

from r6b_r9_prediction import dataset, physical_forecast, prepare
from r6b_r9_returns import OUT, PRIMARY, detect_returns, load_run
from ulog_coverage import load_ulog
from verify_cleanup import local


def checks(name, filename, pi_shift):
    d = load_run(name)
    events = [e for e in detect_returns(d) if e["cross_idx"] is not None]
    path = local("logs/px4/" + filename)
    log = ULog(str(path), ["vehicle_attitude", "vehicle_angular_velocity", "actuator_outputs"])
    segment, = load_ulog(path)
    origin = segment["start_boot_s"] + pi_shift
    console = local(f"logs/pi/20261011_hover_{name.lower()}_candidate_console.txt").read_text(encoding="utf8")
    heading = np.radians(float(re.search(r"world x is PX4 heading ([-.\d]+) deg", console)[1]))

    def channel(topic, instance=0):
        data = log.get_dataset(topic, instance).data
        return data, data["timestamp"].astype(float)*1e-6 - origin

    att, t = channel("vehicle_attitude")
    quat = np.array([att[f"q[{i}]"] for i in range(4)], dtype=float)
    w, x, y, z = quat / np.linalg.norm(quat, axis=0)
    north, east = 2*(x*z+w*y), 2*(y*z-w*x)
    scale = np.degrees(np.arctan2(np.hypot(north, east), 1-2*(x*x+y*y))) / np.maximum(np.hypot(north, east), 1e-12)
    # NED body-down to the project's signed world tilt rotation vector.
    c, s = np.cos(heading), np.sin(heading)
    vectors = np.column_stack((s*north-c*east, -c*north-s*east)) * scale[:, None]
    gyro, gt = channel("vehicle_angular_velocity")
    speed = np.degrees(np.hypot(gyro["xyz[0]"], gyro["xyz[1]"]))
    pwm, pt = channel("actuator_outputs", 1)
    plant = dataset(name)
    prepare(plant, {e["peak_idx"] for e in events})
    rows = []
    for e in events:
        key = e["cross_idx"]
        axis = np.array([e["direction_x"], e["direction_y"]])
        projected = vectors @ axis
        crossing = e["cross_s"]
        # The previous whole-flight registration resolved the records to about
        # one 10 ms grid. Use PX4 samples around the Pi event to verify identity.
        near = np.flatnonzero((t[1:] >= crossing-.08) & (t[1:] <= crossing+.08)
                              & (projected[:-1] > 0) & (projected[1:] <= 0))+1
        row = dict(run=name, cross_idx=key, pi_cross_s=crossing,
                   pi_projected_inward_dps=-e["cross_projected_rate_dps"],
                   pi_total_lateral_dps=e["cross_speed_dps"], px4_cross_s=None,
                   px4_inward_dps=None, px4_total_lateral_dps=None,
                   px4_window_max_deg=None, pi_window_max_deg=e["opposite_lower_bound_deg"],
                   window_complete=e["window_complete"])
        if len(near):
            j = near[np.argmin(abs(t[near]-crossing))]
            zero = np.interp(0, projected[j-1:j+1][::-1], t[j-1:j+1][::-1])
            end = crossing + 2 if e["window_complete"] else d["time"][e["window_end_idx"]]
            sides = (t >= crossing) & (t <= end)
            ends = np.interp([crossing,end], t, projected)
            row.update(px4_cross_s=float(zero),
                       px4_inward_dps=float(-(projected[j]-projected[j-1])/(t[j]-t[j-1])),
                       px4_total_lateral_dps=float(np.interp(zero,gt,speed)),
                       px4_window_max_deg=float(max(0.,-min(np.r_[projected[sides],ends]))))
        # State only at the initial crest. Commands on this earlier interval
        # are supplied as a diagnostic, not as a forecast available at crest.
        _, rates = physical_forecast(plant, e["peak_idx"], key, "physical_commands")
        row["nominal_command_driven_rate_at_pi_crossing_dps"] = float(np.degrees(np.linalg.norm(rates[-1,:2])))
        row["measured_rate_at_initial_crest_dps"] = float(np.hypot(d["rate_x_dps"][e["peak_idx"]],d["rate_y_dps"][e["peak_idx"]]))
        use = (pt >= crossing) & (pt < crossing+.5)
        rail = np.zeros(int(use.sum()), dtype=bool)
        for idx,num in ((4,5),(5,6)):
            val = pwm[f"output[{idx}]"][use]
            rail |= (val == log.initial_parameters[f"PWM_AUX_MIN{num}"]) | (val == log.initial_parameters[f"PWM_AUX_MAX{num}"])
        row["pwm_at_either_rail_next_half_second"] = int(rail.sum())
        row["pwm_samples_next_half_second"] = int(use.sum())
        rows.append(row)
    return rows


def plot(events):
    events = events.loc[(events["endpoint"] == "window_2s") & (events["cohort"] == PRIMARY)].copy()
    events = events[events["cross_idx"].notna()]
    fig, axes = plt.subplots(1,3,figsize=(12.7,4.5))
    hues = {"R6b":"#aa571e", "R9":"#145e73"}
    limits = []
    for name, color in hues.items():
        part = events.loc[(events["model"] == "projected_speed") & (events["run"] == name)]
        measured = part[part["observed_deg"].notna()]
        v = -measured["cross_projected_rate_dps"]
        axes[0].scatter(v, measured["observed_deg"], color=color, label=name, s=31)
        lower = part[part["observed_deg"].isna() & part["observed_lower_bound_deg"].notna()]
        if len(lower):
            axes[0].scatter(-lower["cross_projected_rate_dps"], lower["observed_lower_bound_deg"],
                            edgecolor=color, facecolor="none", marker="^", s=55)
        for ax,model in zip(axes[1:], ("projected_speed","nominal_loaded")):
            m = events.loc[(events["model"] == model) & (events["run"] == name)].dropna(subset=["observed_deg","prediction_deg"])
            ax.scatter(m["observed_deg"],m["prediction_deg"],color=color,s=31,alpha=.83)
            limits.extend([*m["observed_deg"],*m["prediction_deg"]])
    axes[0].set(title="All measured crossings",xlabel="Inward projected speed (°/s)",ylabel="Opposite tilt within 2 s (°)")
    axes[0].legend(frameon=False)
    maxval = max(limits)*1.07 if limits else 10
    for ax,title in zip(axes[1:], ("Speed only · other run fit", "Physical model · dynamic rings")):
        ax.plot([0,maxval],[0,maxval],color="#888",ls=":",lw=1)
        ax.set(title=title, xlabel="Observed maximum (°)", ylabel="Predicted maximum (°)",
               xlim=(0,maxval),ylim=(0,maxval),aspect="equal")
    for ax in axes:
        ax.grid(alpha=.16)
        ax.spines[["top","right"]].set_visible(False)
    fig.suptitle("R6b and R9  |  Return magnitude after crossing",x=.06,ha="left",fontsize=17)
    fig.text(.06,.02,"Solid points: complete observation. Open triangle: measured lower bound only. Diagonal: exact prediction.",fontsize=10)
    fig.tight_layout(rect=(0,.08,1,.92))
    fig.savefig(local(OUT+"/all_return_predictions.png"),dpi=170)
    plt.close(fig)


def main():
    rows = checks("R6b", "px4_098_20261010_184056.ulg", .02) + checks("R9", "px4_102_20261010_191556.ulg", .03)
    with local(OUT+"/onboard_checks.csv").open("w", newline="", encoding="utf8") as f:
        writer = csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    plot(pd.read_csv(local(OUT+"/model_events.csv")))


if __name__ == "__main__":
    main()
