"""Summarise a controller log of a flight: what happened, how well, and how late.

    python tools/analysis/flight_report.py logs/pi/<run>/controller.csv
    python tools/analysis/flight_report.py out/gazebo_flight.csv --plot out/run.png

The log is the CSV controller_node writes (on the vehicle: controller.csv in the run folder;
from Gazebo: out/*.csv). Prints the phases with their times, the height, attitude and gimbal
figures while the attitude loop was on, how the height estimate moved with the thrust, and
the timing of the loop as the controller saw it. With --plot it also draws the run.

The same figures for a Python rehearsal come from `python tvc.py fly`.
"""
import argparse
import csv
import sys

import numpy as np

PHASES = ("idle", "spool", "climb", "fly", "land", "done")


def read(path):
    with open(path, newline="", encoding="utf-8") as f:
        rows = list(csv.reader(line for line in f if not line.startswith("#")))
    if len(rows) < 3:
        raise SystemExit("%s holds no samples" % path)
    head = rows[0]
    def number(v):
        try:
            return float(v)
        except ValueError:      # text columns (controller, gains, protect_reason) and empty cells
            return np.nan
    data = np.array([[number(v) for v in row] for row in rows[1:]])
    return {name: data[:, i] for i, name in enumerate(head)}


def percentile_text(values, scale=1e3, unit="ms"):
    values = values[np.isfinite(values)]
    if not len(values):
        return "no data"
    return "mean %.2f, 95 %% %.2f, max %.2f %s" % (
        scale * values.mean(), scale * np.percentile(values, 95), scale * values.max(), unit)


def report(d):
    """Lines of text for a log."""
    t = d["t_s"]
    lines = ["%d control steps over %.1f s" % (len(t), t[-1] - t[0])]
    if "phase" not in d:
        return lines + ["this log has no flight columns (an older controller)"]
    phase = d["phase"].astype(int)
    for k, name in enumerate(PHASES):
        sel = phase == k
        if sel.any():
            lines.append("  %-5s %7.2f to %7.2f s" % (name, t[sel][0], t[sel][-1]))
    armed = d["armed"] > 0
    if armed.any():
        lines.append("armed %.2f to %.2f s" % (t[armed][0], t[armed][-1]))

    if (phase < 0).all():
        lines.append("no flight sequence in this log (the hold task)")
    hover = (phase >= PHASES.index("climb")) & (phase <= PHASES.index("land")) & (d["thrust_N"] > 0.0)
    if hover.any():
        tilt = d["tilt_deg"][hover]
        rate = np.hypot(d["rate_x_dps"][hover], d["rate_y_dps"][hover])
        error = np.hypot(d["err_x_deg"][hover], d["err_y_deg"][hover])
        inner, outer = d["gimbal_inner_deg"][hover], d["gimbal_outer_deg"][hover]
        lines += [
            "attitude loop on: %.1f s, thrust %.2f to %.2f N" % (
                hover.sum() * np.median(np.diff(t)), d["thrust_N"][hover].min(), d["thrust_N"][hover].max()),
            "  body tilt            mean %.2f, max %.2f deg" % (tilt.mean(), tilt.max()),
            "  attitude error       rms %.2f, max %.2f deg (tilt part)" % (np.sqrt(np.mean(error ** 2)), error.max()),
            "  tilt rate            rms %.1f, max %.1f deg/s" % (np.sqrt(np.mean(rate ** 2)), rate.max()),
            "  roll rate            rms %.1f, max %.1f deg/s" % (
                np.sqrt(np.mean(d["rate_z_dps"][hover] ** 2)), np.abs(d["rate_z_dps"][hover]).max()),
            "  gimbal inner         mean %+.2f, std %.2f, range %+.2f to %+.2f deg" % (
                inner.mean(), inner.std(), inner.min(), inner.max()),
            "  gimbal outer         mean %+.2f, std %.2f, range %+.2f to %+.2f deg" % (
                outer.mean(), outer.std(), outer.min(), outer.max()),
            "  gimbal at a limit    %.1f %% of the time; roll torque %.1f %%; thrust %.1f %%" % (
                100 * d["sat_gimbal"][hover].mean(), 100 * d["sat_roll"][hover].mean(),
                100 * d["sat_thrust"][hover].mean()),
            "  motor commands       A %.2f to %.2f, B %.2f to %.2f" % (
                d["motor_a"][hover].min(), d["motor_a"][hover].max(),
                d["motor_b"][hover].min(), d["motor_b"][hover].max()),
        ]
        target = d["height_target_m"][hover]
        if np.isfinite(target).any():
            held = hover & (phase == PHASES.index("fly")) & np.isfinite(d["height_target_m"])
            lines.append("  height estimate      %.2f to %.2f m above the floor it started from" % (
                np.nanmin(d["height_m"][hover]), np.nanmax(d["height_m"][hover])))
            if held.any():
                error = d["height_m"][held] - d["height_target_m"][held]
                lines.append("  height hold          target %.2f m; estimate off by mean %+.3f, std %.3f m" % (
                    np.nanmean(d["height_target_m"][held]), error.mean(), error.std()))
        lines += height_against_thrust(d, phase)
        if np.isfinite(d["battery_V"][hover]).any():
            lines.append("  battery              %.2f to %.2f V" % (
                np.nanmax(d["battery_V"][hover]), np.nanmin(d["battery_V"][hover])))
    else:
        lines.append("the attitude loop never ran (not armed, or the thrust stayed under the floor)")

    lines += [
        "loop timing, as the controller saw it:",
        "  step period          " + percentile_text(d["dt_s"]),
        "  state age when used  " + percentile_text(d["state_age_s"]),
        "  computing time       " + percentile_text(d["compute_s"]),
    ]
    late = np.isfinite(d["dt_s"]) & (d["dt_s"] > 1.5 * np.nanmedian(d["dt_s"]))
    lines.append("  steps later than 1.5 periods: %d of %d" % (late.sum(), len(t)))
    return lines


def height_against_thrust(d, phase):
    """How far the height estimate moves when the thrust comes up with the vehicle on the
    floor: the barometer's error under the propellers' air. Read from the seconds before
    the thrust rises and from the steadiest second at thrust."""
    thrust, height = d["thrust_N"], d["height_m"]
    if np.isfinite(d["height_target_m"]).any():
        return []                       # a flight: the height changed because the vehicle climbed
    ok = np.isfinite(height) & (phase > 0)
    if not ok.any() or thrust[ok].max() <= 0.0:
        return []
    quiet = ok & (thrust <= 0.0)
    loud = ok & (thrust > 0.8 * thrust[ok].max())
    if quiet.sum() < 20 or loud.sum() < 20:
        return []
    moved = np.median(height[loud]) - np.median(height[quiet])
    return ["  height estimate at thrust minus at idle: %+.2f m. On a vehicle held on the floor "
            "this is the barometer's error under thrust" % moved]


def plot(d, path):
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib.figure import Figure

    t = d["t_s"]
    fig = Figure(figsize=(11, 12), dpi=110)
    ax = fig.subplots(5, 1, sharex=True)
    ax[0].plot(t, d["pitch_deg"], label="pitch")
    ax[0].plot(t, d["yaw_deg"], label="yaw")
    ax[0].plot(t, d["tilt_deg"], color="0.4", lw=0.8, label="tilt")
    ax[0].set_ylabel("attitude [deg]")
    ax[1].plot(t, d["rate_x_dps"], label="x")
    ax[1].plot(t, d["rate_y_dps"], label="y")
    ax[1].plot(t, d["rate_z_dps"], label="z (roll)", lw=0.8)
    ax[1].set_ylabel("body rates [deg/s]")
    ax[2].plot(t, d["gimbal_inner_deg"], label="inner")
    ax[2].plot(t, d["gimbal_outer_deg"], label="outer")
    ax[2].set_ylabel("gimbal command [deg]")
    ax[3].plot(t, d["motor_a"], label="motor A")
    ax[3].plot(t, d["motor_b"], label="motor B")
    ax[3].plot(t, d["thrust_N"] / max(np.nanmax(d["thrust_N"]), 1e-9), color="0.4", lw=0.8,
               label="thrust / max")
    if "height_m" in d:
        ax[3].plot(t, d["height_m"], color="tab:green", label="height estimate [m]")
        ax[3].plot(t, d["height_target_m"], color="tab:green", lw=0.8, ls="--", label="target [m]")
    ax[3].set_ylabel("motors [0..1], height [m]")
    ax[4].plot(t, 1e3 * d["state_age_s"], label="state age")
    ax[4].plot(t, 1e3 * d["dt_s"], label="step period", lw=0.8)
    ax[4].plot(t, 1e3 * d["compute_s"], label="computing")
    ax[4].set_ylabel("timing [ms]")
    ax[4].set_xlabel("time [s]")
    if "phase" in d:
        phase = d["phase"].astype(int)
        for k in np.where(np.diff(phase) != 0)[0]:
            for a in ax:
                a.axvline(t[k + 1], color="0.7", lw=0.8, ls="--")
            if 0 <= phase[k + 1] < len(PHASES):
                ax[0].annotate(PHASES[phase[k + 1]], (t[k + 1], ax[0].get_ylim()[1]), fontsize=8,
                               va="top", xytext=(3, -2), textcoords="offset points")
    for a in ax:
        a.grid(alpha=0.3)
        a.legend(loc="upper right", fontsize=8, ncol=4)
    fig.tight_layout()
    fig.savefig(path)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("log", help="controller CSV")
    ap.add_argument("--plot", help="also write this PNG")
    args = ap.parse_args(argv)
    d = read(args.log)
    print("\n".join(report(d)))
    if args.plot:
        plot(d, args.plot)
        print("plot:", args.plot)
    return 0


if __name__ == "__main__":
    sys.exit(main())
