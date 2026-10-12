"""Overlay a Gazebo run on the Python simulation started the same way.

    sh tools/sim/run_gazebo_docker.sh gazebo_matched.csv 75
    python tools/sim/compare_gazebo_python.py out/gazebo_matched.csv
    python tools/sim/compare_gazebo_python.py out/gazebo_matched.csv out/gazebo_ideal.csv

Each CSV is the controller's log from `tvc.py gazebo` (or a run script). The Python run uses the
world file's starting pose, the gains in settings/gains.yaml, 100 Hz, altitude and position hold
on. Both plants carry the measured lateral CG offset. What is left between the curves is the
rigid-body and contact physics, the placeholder gimbal-part masses, the plugin's own servo
response and, unless Gazebo ran with vehicle_sensors:=false, the vehicle's sensor model: the
Python simulation here is given the exact state.

Altitude: Gazebo's odometry is the base_link frame, a centimetre or so above the true CG, and the
Python state is the CG, so the Python run starts at the height of Gazebo's first sample.
"""
import argparse
import csv
import math
import re
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src" / "tvc_control"))
from tvc_control.config import load_gains, load_vehicle_params  # noqa: E402
from tvc_control.simulation import SimConfig, simulate               # noqa: E402

WORLD = ROOT / "src/tvc_control/gazebo/worlds/tvc_flight.sdf"


def world_start():
    """(z, pitch_deg, yaw_deg, roll_deg) in the rocket convention, from the world's include pose.

    SDF roll/pitch/yaw are rotations about x, y, z applied as Rz Ry Rx, which is how
    control.mathx.euler_to_quat builds its quaternion, with x called pitch and y called yaw."""
    m = re.search(r"<include>.*?<pose>([^<]+)</pose>", WORLD.read_text(encoding="utf-8"), re.S)
    x, y, z, r, p, w = (float(v) for v in m.group(1).split())
    return z, math.degrees(r), math.degrees(p), math.degrees(w)


def read_gazebo(path):
    with open(path, newline="", encoding="utf-8") as f:
        rows = list(csv.reader(line for line in f if not line.startswith("#")))
    head, data = rows[0], np.array(rows[1:], dtype=float)
    return {name: data[:, i] for i, name in enumerate(head)}


def settle(t, err, band):
    """Last time err was outside the band; the end of the run if it never settles."""
    bad = np.where(err > band)[0]
    if len(bad) == 0:
        return 0.0
    return float(t[bad[-1]]) if err[-1] <= band else float(t[-1])


def overshoot(series):
    """Largest excursion past zero, on the other side from where the series starts [same unit]."""
    return float(max(0.0, np.max(-np.sign(series[0]) * series))) if abs(series[0]) > 0.5 else 0.0


def metrics(t, pitch, yaw, roll, x, y, z):
    tilt = np.hypot(pitch, yaw)
    return dict(
        tilt_settle_s=settle(t, tilt, 0.5),
        pitch_overshoot_deg=overshoot(pitch),
        yaw_overshoot_deg=overshoot(yaw),
        roll_peak_deg=float(np.abs(roll).max()),
        tilt_final_deg=float(tilt[-1]),
        z_min_m=float(z.min()), z_final_m=float(z[-1]),
        xy_final_m=float(np.hypot(x[-1], y[-1])),
    )


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="+", type=Path, help="Gazebo controller logs")
    ap.add_argument("--out", type=Path, default=Path("out/gazebo_vs_python.png"))
    ap.add_argument("--seconds", type=float, default=None, help="compare only the first N seconds")
    args = ap.parse_args(argv)

    runs = {p.stem: read_gazebo(p) for p in args.csv}
    t_end = min(r["t_s"][-1] for r in runs.values())
    if args.seconds:
        t_end = min(t_end, args.seconds)
    first = next(iter(runs.values()))
    z0, pitch0, yaw0, roll0 = world_start()

    vp, gains = load_vehicle_params(), load_gains()
    r = simulate(vp, gains, SimConfig(
        t_final=t_end, dt_ctrl=0.01, init_z=float(first["z_m"][0]), z_des=2.0,
        init_att_pitch_deg=pitch0, init_att_yaw_deg=yaw0, init_att_roll_deg=roll0,
        altitude_hold=True, position_hold=True))
    e = r["euler_deg"]
    py = {"Python": dict(t_s=r["t"], z_m=r["pos"][:, 2], x_m=r["pos"][:, 0], y_m=r["pos"][:, 1],
                         pitch_deg=e[:, 0], yaw_deg=e[:, 1], roll_deg=e[:, 2])}

    series = {**{k: v for k, v in py.items()}, **runs}
    rows = {}
    for name, s in series.items():
        keep = s["t_s"] <= t_end
        rows[name] = metrics(*(s[k][keep] for k in ("t_s", "pitch_deg", "yaw_deg", "roll_deg",
                                                      "x_m", "y_m", "z_m")))
    names = list(rows)
    print("Gazebo start (world file): z %.3f m, pitch %.2f, yaw %.2f, roll %.2f deg;  compared over %.1f s"
          % (z0, pitch0, yaw0, roll0, t_end))
    print("%-22s %s" % ("", "  ".join("%18s" % n[:18] for n in names)))
    for key in next(iter(rows.values())):
        print("%-22s %s" % (key, "  ".join("%18.3f" % rows[n][key] for n in names)))

    print("\nRMS difference from each Python curve over the same span (Gazebo sampled at its own times;"
          " deg and m):")
    for refname, ref in py.items():
        for name in runs:
            keep = runs[name]["t_s"] <= t_end
            t = runs[name]["t_s"][keep]
            d = {k: np.sqrt(np.mean((runs[name][k][keep] - np.interp(t, ref["t_s"], ref[k])) ** 2))
                 for k in ("pitch_deg", "yaw_deg", "roll_deg", "z_m", "x_m", "y_m")}
            print("  %-16s vs %-20s %s" % (name[:16], refname,
                                          "  ".join("%s %.3f" % (k.replace("_deg", "").replace("_m", ""), v)
                                                    for k, v in d.items())))

    import matplotlib
    matplotlib.use("Agg")
    from matplotlib.figure import Figure
    fig = Figure(figsize=(11, 11), dpi=110)
    ax = fig.subplots(4, 1, sharex=True)
    colors = {"Python": "#2a78d6"}
    extra = ["#eb6834", "#9467bd", "#8c564b"]
    for name, s in series.items():
        c = colors.get(name) or extra.pop(0)
        ls = "-" if name in runs else "--"
        keep = s["t_s"] <= t_end
        t = s["t_s"][keep]
        ax[0].plot(t, s["z_m"][keep], ls, color=c, label=name)
        ax[1].plot(t, s["pitch_deg"][keep], ls, color=c)
        ax[1].plot(t, s["yaw_deg"][keep], ":", color=c)
        ax[2].plot(t, s["roll_deg"][keep], ls, color=c)
        ax[3].plot(t, s["x_m"][keep], ls, color=c)
        ax[3].plot(t, s["y_m"][keep], ":", color=c)
    for a, lab in zip(ax, ("altitude [m]", "pitch (solid) / yaw (dotted) [deg]", "roll [deg]",
                           "x (solid) / y (dotted) [m]")):
        a.set_ylabel(lab)
        a.grid(alpha=0.3)
    ax[3].set_xlabel("time [s]")
    ax[0].legend(loc="best")
    fig.suptitle("Gazebo against the Python simulation, same start and gains")
    fig.tight_layout()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.out)
    print("\nplot:", args.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
