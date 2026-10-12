"""Does the gimbal shake? Rehearse the flight with the motor stack's reaction on the body.

    python tools/sim/stack_reaction.py
    python tools/sim/stack_reaction.py --plot out/stack_reaction.png

The motor stack on the gimbal is heavy. Swinging it turns the body the other way, and the
servo that carries it resonates near 10 to 12 Hz (settings/vehicle.yaml, section gimbal;
measured on the hanging vehicle on 2026-10-06, docs/vehicle/gimbal_shake.md). Through the
rate loop that is a second feedback path, and with the gains of 2026-10-04 it shook the
gimbal from limit to limit on the vehicle.

Each row is the flight of settings/flight.yaml in the Python rehearsal, shortened to a 6 s
hold, a virtual pilot on the lean stick. "Shake" is the gimbal's motion above 6 Hz while
airborne, where a quiet loop has none. The rows scale the rate gains of two designs:

    old   kp_angle 2.2, kp_rate 7, ki_rate 10, no low-pass (until 2026-10-06)
    now   settings/gains.yaml

and repeat them on a plant without the reaction, and with the measured values off.
A rehearsal, not a measurement: it shows which way the margins lie.
"""
import argparse
import copy
from dataclasses import replace
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src" / "tvc_control"))
from tvc_control.config import load_gains, load_vehicle_params  # noqa: E402
from tvc_control.flight_sim import FlightConfig, simulate_flight  # noqa: E402

SHAKE_ABOVE_HZ = 6.0


def with_stack(plant, reaction=1.0, damping=1.0, resonance=1.0):
    """The plant with the measured stack values multiplied by these factors."""
    axes = {}
    for name, axis in plant.gimbal_axes.items():
        axes[name] = copy.copy(axis)
        axes[name].reaction_inertia = axis.reaction_inertia * reaction
        axes[name].damping = axis.damping * damping
        axes[name].natural_hz = axis.natural_hz * resonance
    return replace(plant, gimbal_axes=axes)


def shake(t, angle_deg):
    """(rms [deg], strongest frequency [Hz]) of a ring's motion above SHAKE_ABOVE_HZ."""
    y = angle_deg - angle_deg.mean()
    spectrum = np.abs(np.fft.rfft(y * np.hanning(len(y)))) * 4.0 / len(y)
    f = np.fft.rfftfreq(len(y), t[1] - t[0])
    band = f > SHAKE_ABOVE_HZ
    return float(np.sqrt((spectrum[band] ** 2).sum() / 2.0)), float(f[band][spectrum[band].argmax()])


def rehearse(gains, plant=None, **config):
    try:
        r = simulate_flight(FlightConfig(t_final=22.0, hold_s=6.0, pilot_holds_position=True, **config),
                            vparams=plant, gains=gains)
    except RuntimeError:
        return None
    air = r["feet_m"] > 0.005
    r["shake"] = [shake(r["t_s"][air], r[name][air]) for name in ("gimbal_inner_deg", "gimbal_outer_deg")]
    return r


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--plot", help="write a figure of two of the flights to this file")
    args = parser.parse_args(argv)

    now = load_gains()
    old = replace(now, kp_angle=2.2, kp_rate=7.0, ki_rate=10.0, command_lowpass_hz=0.0)
    plant = load_vehicle_params()

    def scaled(gains, k):
        return replace(gains, kp_rate=gains.kp_rate * k, ki_rate=gains.ki_rate * k)

    cases = [("old", old, 1.0, None, {}), ("old x1.5", old, 1.5, None, {}), ("old x2", old, 2.0, None, {}),
             ("old x1.5, no reaction", old, 1.5, with_stack(plant, reaction=0.0), {}),
             ("old x3, no reaction", old, 3.0, with_stack(plant, reaction=0.0), {}),
             ("now", now, 1.0, None, {}), ("now x2", now, 2.0, None, {}), ("now x3", now, 3.0, None, {}),
             ("now x4", now, 4.0, None, {}),
             ("now, reaction x2", now, 1.0, with_stack(plant, reaction=2.0), {}),
             ("now, servo damping x0.5", now, 1.0, with_stack(plant, damping=0.5), {}),
             ("now, resonance 20 % lower", now, 1.0, with_stack(plant, resonance=0.8), {}),
             ("now, 40 ms more delay", now, 1.0, None, {"extra_command_delay_s": 0.040}),
             ("now, thrust 15 % low", now, 1.0, None, {"thrust_scale": 0.85})]
    print("%-28s %8s %22s %22s %9s %9s  %s" % ("case", "kp_rate", "inner shake", "outer shake",
                                               "at limit", "max tilt", "ended by"))
    kept = {}
    for label, gains, k, body, config in cases:
        r = rehearse(scaled(gains, k), body, **config)
        if r is None:
            print("%-28s %8.1f  diverged" % (label, gains.kp_rate * k))
            continue
        kept[label] = r
        m = r["metrics"]
        (inner, inner_hz), (outer, outer_hz) = r["shake"]
        print("%-28s %8.1f %10.2f deg %5.1f Hz %10.2f deg %5.1f Hz %7.0f %% %7.1f deg  %s"
              % (label, gains.kp_rate * k, inner, inner_hz, outer, outer_hz,
                 100.0 * m.get("gimbal_sat_frac", float("nan")), m["max_tilt_deg"], m["end"]))

    if args.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(2, 1, figsize=(9, 5.5), sharex=True)
        for ax, label in zip(axes, ("old x1.5", "now")):
            r = kept[label]
            ax.plot(r["t_s"], r["gimbal_inner_deg"], lw=0.6, label="inner ring")
            ax.plot(r["t_s"], r["gimbal_outer_deg"], lw=0.6, label="outer ring")
            ax.set_ylabel("gimbal [deg]")
            ax.set_ylim(-7.5, 7.5)
            ax.set_title("%s: inner ring %.2f deg rms above %g Hz" % (label, r["shake"][0][0], SHAKE_ABOVE_HZ),
                         fontsize=10, loc="left")
            ax.grid(alpha=0.3)
        axes[0].legend(loc="upper right", fontsize=8)
        axes[1].set_xlabel("time [s]")
        fig.tight_layout()
        Path(args.plot).parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(args.plot, dpi=130)
        print("wrote", args.plot)


if __name__ == "__main__":
    main()
