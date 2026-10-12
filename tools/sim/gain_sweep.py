"""Sweep controller gains on the built vehicle and compare them with a hand-tuned set.

    python tools/sim/gain_sweep.py                  # all three channels, then the comparison
    python tools/sim/gain_sweep.py --quick          # small sweep, a few minutes
    python tools/sim/gain_sweep.py --channels lateral

Each channel is tuned on its own, because the lateral (gimbal), roll (differential
motor torque) and altitude loops are nearly decoupled:

    lateral   attitude P, rate P, rate I        (rate D stays 0)
    roll      roll attitude P, roll rate P
    altitude  altitude P, vertical-speed P

Position gains are not swept: PX4 has no horizontal position estimate on this vehicle.

The plant is the one the GUI simulates: settings/vehicle.yaml with its motor lag
(0.10 s) and servo dead time (30 ms). The cost is stated in the CASES and *_cost
functions below and is in "seconds-equivalent": settling time plus penalties for
overshoot, gimbal saturation and using more than 85 % of the gimbal travel. Each
candidate must also survive a 25 % heavier inertia, 20 ms of extra gimbal latency, a
3.7 mm CG offset and a 0.9x thrust error, so the winner is not a knife-edge. Change the
weights if you value something else. Results go to out/gain_sweep/.
"""
import argparse
import json
import math
import sys
import time
from dataclasses import replace
from multiprocessing import Pool
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src" / "tvc_control"))
import tvc_control.simulation as _sim                       # noqa: E402
from tvc_control.config import load_gains, load_vehicle_params  # noqa: E402
from tvc_control.simulation import SimConfig, simulate      # noqa: E402

# --- plant override ---------------------------------------------------------------
# simulate() hands the controller and the physics the same VehicleParams. To ask "what if
# the real inertia is 25 % larger than the controller believes", the physics call is
# redirected to a modified copy; the controller keeps the nominal numbers.
_real_dynamics = _sim.dynamics
_PLANT = {"params": None, "kT": 1.0}


def _dynamics(t, x, T, delta, params, tau_p=0.0):
    p = _PLANT["params"] or params
    k = _PLANT["kT"]
    return _real_dynamics(t, x, T * k, delta, p, tau_p * k)


_sim.dynamics = _dynamics

# What the user entered in the GUI (screenshot of 2026-10-04), the reference to beat.
USER = dict(kp_angle=2.2, kp_rate=7.0, ki_rate=10.0, kd_rate=0.0,
            kp_angle_roll=5.0, kp_rate_roll=15.0,
            kp_alt=5.0, kp_vz=3.0, kp_pos=0.0, kd_pos=0.2)
# The GUI run that screenshot came from (reproduced: final position -0.304/-0.331 m,
# pitch minimum -4.66 deg, altitude minimum 1.9834 m).
USER_RUN = dict(t_final=5.0, init_att_pitch_deg=8.0, init_att_yaw_deg=-8.0,
                init_att_roll_deg=2.0, altitude_hold=True, position_hold=True,
                tilt_compensation=False)
CG_OFFSET = dict(dx=3.71e-3, dy=-0.32e-3)       # pivot relative to the CG, docs/vehicle/mass_properties.md 4.2

# search boxes: (low, high, log-scale?)
BOX = {
    "lateral": {"kp_angle": (1.0, 12.0, True), "kp_rate": (3.0, 60.0, True), "ki_rate": (0.0, 30.0, False)},
    "roll": {"kp_angle_roll": (0.5, 12.0, True), "kp_rate_roll": (2.0, 120.0, True)},
    "altitude": {"kp_alt": (1.0, 12.0, True), "kp_vz": (1.0, 12.0, True)},
}


def run(vparams, gains, plant=None, kT=1.0, **cfg):
    """simulate() with an optional different plant and a thrust error factor."""
    _PLANT["params"] = replace(vparams, **plant) if plant else None
    _PLANT["kT"] = kT
    try:
        return simulate(vparams, gains, SimConfig(**cfg))
    finally:
        _PLANT["params"], _PLANT["kT"] = None, 1.0


def _settle(t, err, band):
    """Last time |err| exceeded band; the horizon plus 1 s if it never stays inside."""
    bad = np.where(err > band)[0]
    if len(bad) == 0:
        return 0.0
    return float(t[bad[-1]]) if err[-1] <= band else float(t[-1]) + 1.0


def _overshoot_pct(series, start):
    """Largest excursion past zero as a percentage of the starting error."""
    if abs(start) < 0.5:
        return 0.0
    return 100.0 * max(0.0, float(np.max(-math.copysign(1.0, start) * series))) / abs(start)


# --- lateral channel --------------------------------------------------------------
LAT_BASE = dict(t_final=4.0, altitude_hold=False, position_hold=False, att_pitch_des_deg=0.0,
                att_yaw_des_deg=0.0)
LAT_CASES = {
    "8/-8 deg upset": dict(init_att_pitch_deg=8.0, init_att_yaw_deg=-8.0),
    "3/-4 deg upset": dict(init_att_pitch_deg=3.0, init_att_yaw_deg=-4.0),
    "Ixx,Iyy +25 %": dict(init_att_pitch_deg=8.0, init_att_yaw_deg=-8.0, plant=("inertia",)),
    "+20 ms gimbal latency": dict(init_att_pitch_deg=8.0, init_att_yaw_deg=-8.0, latency=0.020),
    "3.7 mm CG offset": dict(init_att_pitch_deg=8.0, init_att_yaw_deg=-8.0, plant=("offset",)),
}


def _lateral_case(vp, gains, name):
    spec = dict(LAT_CASES[name])
    plant = None
    kind = spec.pop("plant", ())
    if "inertia" in kind:
        plant = dict(Ix=vp.Ix * 1.25, Iy=vp.Iy * 1.25)
    if "offset" in kind:
        plant = dict(CG_OFFSET)
    latency = spec.pop("latency", 0.0)
    v = replace(vp, gimbal_deadtime_s=vp.gimbal_deadtime_s + latency)
    r = run(v, gains, plant=plant, **LAT_BASE, **spec)
    e = r["euler_deg"]
    t = r["t"]
    tilt = np.hypot(e[:, 0], e[:, 1])
    d = np.deg2rad(r["delta_deg"])
    frac = np.where(d >= 0, d / np.array(vp.delta_max), d / np.array(vp.delta_min))
    m = dict(ts=_settle(t, tilt, 0.5),
             os=max(_overshoot_pct(e[:, 0], spec["init_att_pitch_deg"]),
                    _overshoot_pct(e[:, 1], spec["init_att_yaw_deg"])),
             peak=float(frac.max()), sat=float(r["saturated"][:, 0].mean()),
             final=float(tilt[-1]), worst=float(tilt.max()))
    m["j"] = (m["ts"] + 0.02 * m["os"] + 20.0 * m["sat"] + 3.0 * max(0.0, m["peak"] - 0.85)
              + (20.0 if (m["worst"] > 30 or m["final"] > 2.0) else 0.0))
    return m


def lateral_cost(x, base=None):
    vp, g0 = load_vehicle_params(), (base or load_gains())
    g = replace(g0, kp_angle=float(x[0]), kp_rate=float(x[1]), ki_rate=float(x[2]), kd_rate=0.0)
    cases = {}
    for name in LAT_CASES:
        try:
            cases[name] = _lateral_case(vp, g, name)
        except Exception:                                   # noqa: BLE001  (integration blow-up)
            cases[name] = dict(ts=9.0, os=999.0, peak=9.0, sat=1.0, final=999.0, worst=999.0, j=1e3)
    return float(np.mean([c["j"] for c in cases.values()])), cases


# --- roll channel -----------------------------------------------------------------
ROLL_CASES = {
    "20 deg roll upset": dict(init_att_roll_deg=20.0),
    "5 deg roll upset": dict(init_att_roll_deg=5.0),
    "motor lag 0.20 s": dict(init_att_roll_deg=20.0, motor_tau_s=0.20),
}


def _roll_case(vp, gains, name):
    spec = dict(ROLL_CASES[name])
    r = run(vp, gains, t_final=4.0, altitude_hold=False, position_hold=False,
            init_att_pitch_deg=0.0, init_att_yaw_deg=0.0, **spec)
    e = r["euler_deg"]
    roll = e[:, 2]
    m = dict(ts=_settle(r["t"], np.abs(roll), 0.5), os=_overshoot_pct(roll, spec["init_att_roll_deg"]),
             sat=float(r["saturated"][:, 1].mean()), coupling=float(np.max(np.abs(e[:, :2]))),
             final=float(abs(roll[-1])), worst=float(np.max(np.abs(roll))))
    m["j"] = (m["ts"] + 0.02 * m["os"] + 5.0 * m["sat"] + 0.5 * m["coupling"]
              + (20.0 if (m["worst"] > 60 or m["final"] > 2.0) else 0.0))
    return m


def roll_cost(x, base=None):
    vp, g0 = load_vehicle_params(), (base or load_gains())
    g = replace(g0, kp_angle_roll=float(x[0]), kp_rate_roll=float(x[1]))
    cases = {}
    for name in ROLL_CASES:
        try:
            cases[name] = _roll_case(vp, g, name)
        except Exception:                                   # noqa: BLE001
            cases[name] = dict(ts=9.0, os=999.0, sat=1.0, coupling=99.0, final=999.0, worst=999.0, j=1e3)
    return float(np.mean([c["j"] for c in cases.values()])), cases


# --- altitude channel -------------------------------------------------------------
def _alt_cases(vp, gains):
    out = {}
    r = run(vp, gains, t_final=8.0, init_z=0.0, z_des=2.0, altitude_hold=True, position_hold=False,
            init_att_pitch_deg=0.0, init_att_yaw_deg=0.0)
    z = r["pos"][:, 2]
    m = dict(ts=_settle(r["t"], np.abs(z - 2.0), 0.05), os=100.0 * max(0.0, z.max() - 2.0) / 2.0,
             sat=float(r["saturated"][:, 2].mean()))
    m["j"] = m["ts"] + 0.02 * m["os"] + 20.0 * m["sat"]
    out["climb 0 -> 2 m"] = m

    r = run(vp, gains, t_final=6.0, init_z=2.0, z_des=2.0, altitude_hold=True, position_hold=False,
            tilt_compensation=False, init_att_pitch_deg=8.0, init_att_yaw_deg=-8.0)
    z = r["pos"][:, 2]
    m = dict(sag_cm=100.0 * float(np.max(2.0 - z)), ts=_settle(r["t"], np.abs(z - 2.0), 0.01))
    m["j"] = 0.1 * m["sag_cm"] + m["ts"]
    out["hold during 8/-8 upset"] = m

    r = run(vp, gains, kT=0.9, t_final=8.0, init_z=2.0, z_des=2.0, altitude_hold=True,
            position_hold=False, init_att_pitch_deg=0.0, init_att_yaw_deg=0.0)
    m = dict(err_cm=100.0 * float(abs(2.0 - r["pos"][-1, 2])))
    m["j"] = 0.1 * m["err_cm"]
    out["hold with 0.9x thrust"] = m

    r = run(vp, gains, t_final=8.0, init_z=0.0, z_des=2.0, altitude_hold=True, position_hold=False,
            init_att_pitch_deg=0.0, init_att_yaw_deg=0.0, motor_tau_s=0.20)
    z = r["pos"][:, 2]
    m = dict(ts=_settle(r["t"], np.abs(z - 2.0), 0.05), os=100.0 * max(0.0, z.max() - 2.0) / 2.0,
             sat=float(r["saturated"][:, 2].mean()))
    m["j"] = m["ts"] + 0.02 * m["os"] + 20.0 * m["sat"]
    out["climb, motor lag 0.20 s"] = m
    return out


def altitude_cost(x, base=None):
    vp, g0 = load_vehicle_params(), (base or load_gains())
    g = replace(g0, kp_alt=float(x[0]), kp_vz=float(x[1]))
    try:
        cases = _alt_cases(vp, g)
    except Exception:                                       # noqa: BLE001
        cases = {"failed": dict(j=1e3)}
    return float(np.mean([c["j"] for c in cases.values()])), cases


COST = {"lateral": lateral_cost, "roll": roll_cost, "altitude": altitude_cost}
FIELDS = {k: list(v) for k, v in BOX.items()}
FIELDS_NOW = []                                             # gain names of the channel being printed


def _base_gains():
    """Default gains with everything not swept set to the user's values, so the
    channels are tuned against the loops the user is actually running."""
    return replace(load_gains(), **{k: v for k, v in USER.items()})


def _eval(args):
    channel, x = args
    return COST[channel](x, _base_gains())


def _scale(channel, u):
    """Unit cube -> physical gains."""
    out = []
    for ui, (lo, hi, lg) in zip(u, BOX[channel].values()):
        out.append(math.exp(math.log(lo) + ui * (math.log(hi) - math.log(lo))) if lg else lo + ui * (hi - lo))
    return np.array(out)


def sweep(channel, n1, n2, pool, seed=0):
    """Two rounds: Sobol over the whole box, then Sobol in a box shrunk around the best few."""
    from scipy.stats import qmc
    dim = len(BOX[channel])
    pts = [_scale(channel, u) for u in qmc.Sobol(dim, seed=seed).random(n1)]
    pts.append(np.array([USER[k] for k in BOX[channel]]))
    res = pool.map(_eval, [(channel, p) for p in pts], chunksize=1)
    hist = [(p, r[0], r[1]) for p, r in zip(pts, res)]
    top = sorted(hist, key=lambda h: h[1])[:3]
    centre = np.mean([h[0] for h in top], axis=0)
    pts2 = []
    for u in qmc.Sobol(dim, seed=seed + 1).random(n2):
        p = []
        for ui, c, (lo, hi, lg) in zip(u, centre, BOX[channel].values()):
            if lg:      # +/-15 % of the box's log range around the centre
                half = 0.15 * (math.log(hi) - math.log(lo))
                p.append(min(hi, max(lo, math.exp(math.log(max(c, lo)) + (2 * ui - 1) * half))))
            else:
                half = 0.15 * (hi - lo)
                p.append(min(hi, max(lo, c + (2 * ui - 1) * half)))
        pts2.append(np.array(p))
    res2 = pool.map(_eval, [(channel, p) for p in pts2], chunksize=1)
    hist += [(p, r[0], r[1]) for p, r in zip(pts2, res2)]
    return sorted(hist, key=lambda h: h[1])


def _fmt(x):
    return ", ".join("%s %.3g" % (k, v) for k, v in zip(FIELDS_NOW, x))


def compare_full(gains_by_name, out_dir):
    """Run the user's exact GUI scenario for each gain set and save an overlay plot."""
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib.figure import Figure
    vp = load_vehicle_params()
    base = load_gains()
    fig = Figure(figsize=(10, 11), dpi=110)
    axes = fig.subplots(4, 1, sharex=True)
    colors = ["#2a78d6", "#eb6834", "#1baf7a", "#9467bd"]
    rows = []
    for (name, gset), col in zip(gains_by_name.items(), colors):
        g = replace(base, **gset)
        r = run(vp, g, **USER_RUN)
        t, e, d, z = r["t"], r["euler_deg"], r["delta_deg"], r["pos"][:, 2]
        axes[0].plot(t, z, color=col, label=name)
        axes[1].plot(t, e[:, 0], color=col, label=name + " pitch")
        axes[1].plot(t, e[:, 1], color=col, ls="--")
        axes[2].plot(t, e[:, 2], color=col)
        axes[3].plot(t, d[:, 0], color=col)
        axes[3].plot(t, d[:, 1], color=col, ls="--")
        tilt = np.hypot(e[:, 0], e[:, 1])
        rows.append((name, _settle(t, tilt, 0.5), _overshoot_pct(e[:, 0], 8.0), float(np.abs(d).max()),
                     float(100 * np.mean(r["saturated"][:, 0])), float(np.max(2.0 - z) * 100),
                     float(np.max(np.abs(e[:, 2]))), _settle(t, np.abs(e[:, 2]), 0.5)))
    for ax, lab in zip(axes, ("altitude [m]", "pitch (solid) / yaw (dashed) [deg]", "roll [deg]",
                              "gimbal inner (solid) / outer (dashed) [deg]")):
        ax.set_ylabel(lab)
        ax.grid(alpha=0.3)
    axes[3].axhline(7, color="red", lw=0.8, ls=":")
    axes[3].axhline(-7, color="red", lw=0.8, ls=":")
    axes[3].set_xlabel("time [s]")
    axes[0].legend(loc="lower right")
    fig.suptitle("Your GUI scenario (8/-8/2 deg start, altitude hold, tilt comp off), built vehicle")
    fig.tight_layout()
    path = out_dir / "compare.png"
    fig.savefig(path)
    return rows, path


def main(argv=None):
    global FIELDS_NOW
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--channels", nargs="+", default=["lateral", "roll", "altitude"], choices=list(BOX))
    ap.add_argument("--quick", action="store_true", help="fewer samples")
    ap.add_argument("--n1", type=int, default=None, help="samples over the whole box")
    ap.add_argument("--n2", type=int, default=None, help="samples in the shrunk box")
    ap.add_argument("--workers", type=int, default=None)
    ap.add_argument("--out", type=Path, default=Path("out/gain_sweep"))
    args = ap.parse_args(argv)
    n1 = args.n1 or (64 if args.quick else 256)
    n2 = args.n2 or (32 if args.quick else 128)
    args.out.mkdir(parents=True, exist_ok=True)

    summary = {}
    best = {}
    with Pool(args.workers) as pool:
        for ch in args.channels:
            t0 = time.time()
            FIELDS_NOW = FIELDS[ch]
            hist = sweep(ch, n1, n2, pool)
            user_x = np.array([USER[k] for k in FIELDS[ch]])
            user_j, user_cases = COST[ch](user_x, _base_gains())
            bx, bj, bcases = hist[0]
            best[ch] = dict(zip(FIELDS[ch], map(float, bx)))
            print("\n=== %s: %d candidates in %.0f s" % (ch, len(hist), time.time() - t0))
            print("  your set : %s   cost %.3f" % (_fmt(user_x), user_j))
            print("  best     : %s   cost %.3f" % (_fmt(bx), bj))
            print("  next best distinct sets:")
            shown = [bx]
            for x, j, _ in hist[1:]:
                if all(np.max(np.abs(x - s) / np.maximum(np.abs(s), 1e-9)) > 0.15 for s in shown):
                    shown.append(x)
                    print("           %s   cost %.3f" % (_fmt(x), j))
                if len(shown) >= 4:
                    break
            print("  per-case, yours vs best:")
            for name in bcases:
                u, b = user_cases[name], bcases[name]
                keys = [k for k in b if k != "j"]
                print("    %-24s yours: %s" % (name, "  ".join("%s %.3g" % (k, u[k]) for k in keys)))
                print("    %-24s best : %s" % ("", "  ".join("%s %.3g" % (k, b[k]) for k in keys)))
            summary[ch] = dict(user=dict(zip(FIELDS[ch], map(float, user_x))), user_cost=user_j,
                               best=best[ch], best_cost=bj,
                               top=[dict(gains=dict(zip(FIELDS[ch], map(float, x))), cost=j) for x, j, _ in hist[:10]])
            if ch == "lateral":
                _heatmap(ch, pool, best[ch], args.out)

        sets = {"yours": dict(USER)}
        opt = dict(USER)
        for ch in args.channels:
            opt.update(best[ch])
        sets["swept best"] = opt
    rows, path = compare_full(sets, args.out)
    print("\n=== your exact GUI scenario")
    print("  %-12s %9s %9s %10s %9s %9s %10s %9s" % ("set", "tilt ts s", "pitch os%", "peak gimb", "sat %", "alt dip cm", "roll peak", "roll ts s"))
    for r in rows:
        print("  %-12s %9.2f %9.0f %10.2f %9.1f %9.2f %10.2f %9.2f" % r)
    summary["gui_scenario"] = [dict(zip(("set", "tilt_settle_s", "pitch_overshoot_pct", "peak_gimbal_deg", "gimbal_sat_pct",
                                         "altitude_dip_cm", "roll_peak_deg", "roll_settle_s"), r)) for r in rows]
    (args.out / "summary.json").write_text(json.dumps(summary, indent=2))
    print("\nswept-best gains for the GUI:", {k: round(v, 3) for k, v in opt.items()})
    print("wrote", path, "and", args.out / "summary.json")
    return 0


def _heatmap(channel, pool, best, out_dir):
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib.figure import Figure
    ka = np.geomspace(1.0, 12.0, 13)
    kr = np.geomspace(3.0, 60.0, 13)
    fig = Figure(figsize=(11, 4.6), dpi=110)
    for i, (ki, label) in enumerate(((USER["ki_rate"], "rate I = %g (yours)" % USER["ki_rate"]),
                                     (best["ki_rate"], "rate I = %.3g (swept best)" % best["ki_rate"]))):
        jobs = [(channel, np.array([a, r, ki])) for r in kr for a in ka]
        vals = np.array([r[0] for r in pool.map(_eval, jobs, chunksize=1)]).reshape(len(kr), len(ka))
        ax = fig.add_subplot(1, 2, i + 1)
        im = ax.pcolormesh(ka, kr, np.log10(np.clip(vals, 0.3, 200)), shading="nearest", cmap="viridis_r")
        ax.set_xscale("log")
        ax.set_yscale("log")
        ax.plot(USER["kp_angle"], USER["kp_rate"], "wo", mec="k", label="yours")
        ax.plot(best["kp_angle"], best["kp_rate"], "r*", ms=13, mec="k", label="swept best")
        ax.set_xlabel("attitude P")
        ax.set_ylabel("rate P")
        ax.set_title(label)
        ax.legend(loc="upper left", fontsize=8)
        fig.colorbar(im, ax=ax, label="log10 cost (dark = good; >2 means a case failed)")
    fig.tight_layout()
    fig.savefig(out_dir / "lateral_cost_map.png")


if __name__ == "__main__":
    sys.exit(main())
