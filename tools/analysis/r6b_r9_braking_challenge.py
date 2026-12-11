"""Expose timing and unmeasured external-moment sensitivity of braking changes.

Two recorded starts per selected run: crest, and the first subsequent measured
half-angle. Use an unfitted, common external pulse for the crest sensitivity.
Each case branches before the recorded crossing. No hardware access.
"""
import csv
import math

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from r6b_r9_braking import VARIANTS, initial_state, simulate
from r6b_r9_prediction import dataset, prepare
from r6b_r9_returns import detect_returns, load_run
from verify_cleanup import local


OUT = "out/r6b_r9_braking_20261103"


def focus_figure():
    """Overlay logged tilt only up to the same event's documented input boundary."""
    traces = pd.read_csv(local(OUT+"/focal_traces.csv"))
    styles = [("candidate", "Flown gains, simulated", "#096483", "-"),
              ("angle_2_rate_8", "Angle P 2, rate P 8, 3.5 Hz", "#B64B27", "-"),
              ("fast", "Angle P 2, rate P 8, 5 Hz", "#806096", "--")]
    fig, axes = plt.subplots(2,2,figsize=(11.2,6.7),sharex=True,sharey=True)
    for col,(name, crossing) in enumerate([("R6b",61.7732),("R9",94.2742)]):
        d = load_run(name)
        event, = [e for e in detect_returns(d) if e["cross_s"] is not None and abs(e["cross_s"]-crossing)<.02]
        start = event["peak_confirm_idx"]
        use = slice(start,event["window_end_idx"]+1)
        signed = d["vector"][use] @ [event["direction_x"],event["direction_y"]]
        logged_time = d["time"][use]-d["time"][start]
        for row,plant in enumerate(("physical","empirical")):
            ax = axes[row,col]
            ax.plot(logged_time,signed,color="#222222",lw=2.4,label="Recorded")
            for variant,label,color,ls in styles:
                part = traces[(traces.run==name) & (traces.plant==plant) &
                              (traces.origin=="confirmed_return") & (traces.variant==variant)]
                ax.plot(part.time,part.signed_deg,label=label,color=color,ls=ls,lw=1.6)
            ax.axhline(0,color="#999999",lw=.65)
            ax.set(xlim=(0,2.35))
            ax.grid(alpha=.16)
            ax.spines[["top","right"]].set_visible(False)
            ax.set_title(f"{name}  /  "+("Rigid body and actuators" if plant=="physical" else "Plant fitted on R2 and R5b"),loc="left",fontsize=11)
            if col==0:
                ax.set_ylabel("Signed tilt (°)")
            if row==1:
                ax.set_xlabel("Time from confirmed return (s)")
    handles,labels=axes[0,0].get_legend_handles_labels()
    fig.suptitle("Braking from the same measured state",x=.08,ha="left",fontsize=17)
    fig.legend(handles,labels,ncol=4,loc="upper center",bbox_to_anchor=(.52,.94),frameon=False)
    fig.text(.08,.02,"Measured trace ends at the event boundary. Simulated trajectories hold the initial pilot inputs; external torque is zero.",fontsize=9)
    fig.tight_layout(rect=(0,.055,1,.86))
    fig.savefig(local(OUT+"/focal_braking.png"),dpi=165)
    plt.close(fig)


class TorquePulse:
    """Pure inward torque along the peak's world axis for the first 200 ms."""

    def __init__(self, start, strength, axis):
        self.start = start
        self.world_moment = -strength*np.array([*axis, 0.])

    def wrench(self, time, pos, vel, rotation, omega):
        if self.start <= time < self.start+.20:
            moment = np.asarray(rotation).T @ self.world_moment
            return (0., 0., 0.), moment
        return (0., 0., 0.), (0., 0., 0.)


def main():
    rows = []
    for run_name, known_crossing in [("R6b", 61.7732), ("R9", 94.2742)]:
        d = load_run(run_name)
        event, = [e for e in detect_returns(d) if e["cross_s"] is not None
                  and abs(e["cross_s"]-known_crossing) < .02]
        k, peak = event["cross_idx"], event["peak_idx"]
        axis = np.array([event["direction_x"],event["direction_y"]])
        signed = d["vector"] @ axis
        half = peak + np.flatnonzero(signed[peak:k] <= signed[peak]/2)[0]
        run = dataset(run_name)
        prepare(run, {peak,half})
        p = run["params"]
        scale = p.m*p.g*abs(p.L)*math.sin(math.radians(p.gimbal_max_deg))
        for label, start, levels in [("crest",peak,(0,1,2)),("half_angle",half,(0,))]:
            initial = initial_state(run,event,start)
            for level in levels:
                pulse = TorquePulse(initial.t, level*scale, axis) if level else None
                for variant in VARIANTS:
                    metrics, _ = simulate(initial,variant,"physical",env=pulse)
                    rows.append(dict(run=run_name, start=label,
                                     pi_after_arm_s=d["time"][start],
                                     real_time_to_crossing_s=d["time"][k]-d["time"][start],
                                     measured_start_signed_deg=signed[start],
                                     measured_start_rate_dps=np.hypot(d["rate_x_dps"][start],d["rate_y_dps"][start]),
                                     pulse_factor=level, pulse_Nm=level*scale,
                                     pulse_duration_s=.20,variant_name=variant,**metrics))
    out = local(OUT)
    out.mkdir(exist_ok=True,parents=True)
    with local(OUT+"/challenge.csv").open("w",encoding="utf8",newline="") as stream:
        writer = csv.DictWriter(stream,fieldnames=list(rows[0]),lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    focus_figure()


if __name__ == "__main__":
    main()
