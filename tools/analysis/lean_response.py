"""How the vehicle answers the right stick and the gimbal with the propellers turning.

    python tools/analysis/lean_response.py logs/pi/<run> [<run> ...]
    python tools/analysis/lean_response.py logs/pi/<run> --predict simulation candidate

For a run of docs/FLIGHT_TEST.md, "Restrained RC target response": the vehicle hangs on its line
at a fixed thrust, the pilot pushes the right stick to its stop, holds it and lets go. Each
argument is a run folder (controller.csv, settings/, run.txt). For every run this prints

  the pushes  one line per push: what was asked, what the rings were told, how far the body
              went. On a line that is a small part of the way: the line is far stiffer than
              the loop, so a push is in effect a known step of the rings
  the fit     the body's angular acceleration against the commanded gimbal moment, over the
              whole time at thrust, in body x and y:

                  rate' = G nominal(t - delay) - K angle - D rate + bias

              nominal is the acceleration the allocation's own geometry expects from the two
              ring commands. G is vehicle.yaml's allocation.lateral_moment_response as this run
              measured it: identity when the vehicle answers as modelled, off-diagonal terms
              when a ring also turns the body about the other axis. delay runs from the state
              a command was computed from to the body answering it, one per ring. K and D are
              the line.

--predict runs the vehicle's own attitude loop, with the named gain profiles, on that fitted
model: the same step on the line (compare it with the steps measured, of this run and of a run
flown with the other profile), and a lift-off without the line against a steady torque nobody
told the controller about, in eight directions. The second is the fitted model carried to a
condition it was not measured in.

Limits. Commands and motion are both made by the feedback loop, so a quiet run fits nothing:
the tool says when a ring was not moved enough. The ring angles are commands, not measurements,
so the delay is of the whole chain. One run in one fixture is not a validated model.
"""
import argparse
import math
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src/tvc_control"))
from tvc_control.config import load_gains, load_vehicle_params  # noqa: E402
from tvc_control.control.allocation import allocated_body_moment  # noqa: E402
from tvc_control.control.controller import TvcController  # noqa: E402
from tvc_control.control.mathx import attitude_error, euler_to_quat  # noqa: E402

UPRIGHT = (1.0, 0.0, 0.0, 0.0)
FLY = 3                             # index of the phase "fly" in the log
DELAYS = np.arange(0.0, 0.3001, 0.01)
SMOOTH_S = 0.05                     # smoothing of every signal before the fit
EDGE_S = 0.4                        # left out at each end of a stretch at thrust
QUIET = math.radians(10.0)          # a ring's nominal acceleration below this RMS [rad/s^2] fits nothing
SHORT_S, LONG_S = 0.08, 0.12        # the two delay families of the 2026-10-10 comparison
EXPLAINED = 0.2                     # a fit explaining less of the acceleration concludes nothing
RESOLVED_S = 0.08                   # nor does a delay known no better than this


def read(folder):
    """A run folder -> its log as arrays, the vehicle as that run was configured, its arguments."""
    folder = Path(folder)
    with open(folder / "controller.csv", encoding="utf-8") as f:
        lines = [line for line in f if not line.startswith("#")]
    head = lines[0].strip().split(",")
    data = np.genfromtxt(lines[1:], delimiter=",")
    log = {name: data[:, i] for i, name in enumerate(head)}
    args = {}
    for line in (folder / "run.txt").read_text(encoding="utf-8").splitlines():
        key, _, value = line.partition(": ")
        args[key] = value
    control = yaml.safe_load((folder / "settings/flight.yaml").read_text(encoding="utf-8"))["control"]
    if float(args.get("pilot_lean_deg", -1.0)) >= 0.0:
        control["pilot_lean_deg"] = float(args["pilot_lean_deg"])
    params = load_vehicle_params(str(folder / "settings/vehicle.yaml"))
    return dict(name=folder.name, log=log, params=params, control=control, args=args,
                gains=args.get("gains") or "default", settings=folder / "settings")


def modelled(params):
    """The vehicle as the allocation's plain geometry has it: no response map, no CG trim."""
    return replace(params, lateral_moment_response=((1.0, 0.0), (0.0, 1.0)),
                   cg_trim_x=0.0, cg_trim_y=0.0)


def smooth(x, dt):
    """Zero-phase Gaussian smoothing of SMOOTH_S."""
    n = max(int(round(3.0 * SMOOTH_S / dt)), 1)
    kernel = np.exp(-0.5 * (np.arange(-n, n + 1) * dt / SMOOTH_S) ** 2)
    return np.convolve(np.pad(x, n, mode="edge"), kernel / kernel.sum(), mode="valid")


def stretches(log):
    """Index ranges of the log armed, in the fly phase and at thrust."""
    use = (log["armed"] == 1) & (log["phase"] == FLY) & (log["thrust_N"] > 0.0)
    edges = np.flatnonzero(np.diff(np.concatenate(([0], use.astype(int), [0]))))
    return [(a, b) for a, b in zip(edges[::2], edges[1::2]) if b - a > 50]


def signals(log, a, b, params):
    """One stretch -> time, body tilt, body rate, nominal acceleration: rad, s, body x and y."""
    t = log["stamp_s"][a:b] - log["stamp_s"][a]
    plain = modelled(params)
    tilt, nominal = np.empty((b - a, 2)), np.empty((b - a, 2))
    for k in range(a, b):
        q = euler_to_quat(*np.radians([log["pitch_deg"][k], log["yaw_deg"][k], log["roll_deg"][k]]))
        e = attitude_error(q, UPRIGHT)                  # upright minus attitude, body axes
        tilt[k - a] = (-e[0], -e[1])
        delta = np.radians([log["gimbal_inner_deg"][k], log["gimbal_outer_deg"][k]])
        m = allocated_body_moment(delta, log["thrust_N"][k], log["tau_p_Nm"][k], plain)
        nominal[k - a] = (m[0] / params.Ix, m[1] / params.Iy)
    rate = np.radians(np.column_stack((log["rate_x_dps"][a:b], log["rate_y_dps"][a:b])))
    return t, tilt, rate, nominal


def fit(run):
    """Least squares of the model at the top, over a grid of the two rings' delays."""
    parts, seconds = [], 0.0
    for a, b in stretches(run["log"]):
        t, tilt, rate, nominal = signals(run["log"], a, b, run["params"])
        dt = float(np.median(np.diff(t)))
        keep = (t >= EDGE_S + DELAYS[-1]) & (t <= t[-1] - EDGE_S)
        if keep.sum() < 100:
            continue
        s = lambda x: np.column_stack([smooth(x[:, i], dt) for i in range(2)])
        parts.append(dict(t=t, keep=keep, tilt=s(tilt), rate=s(rate), nominal=s(nominal),
                          accel=s(np.gradient(rate, t, axis=0))))
        seconds += keep.sum() * dt
    if not parts:
        return None
    accel = np.vstack([p["accel"][p["keep"]] for p in parts])
    excitation = np.sqrt(np.mean(np.vstack([p["nominal"][p["keep"]] for p in parts]) ** 2, axis=0))
    scale = accel.var(axis=0)

    def solve(delay_x, delay_y):
        """delay_x: of the ring that turns the body about x (outer); delay_y: inner."""
        rows = [[], []]
        for p in parts:
            shifted = [np.interp(p["t"] - d, p["t"], p["nominal"][:, i])[p["keep"]]
                       for i, d in enumerate((delay_x, delay_y))]
            for axis in range(2):
                rows[axis].append(np.column_stack((
                    shifted[0], shifted[1], -p["tilt"][p["keep"], axis],
                    -p["rate"][p["keep"], axis], np.ones(p["keep"].sum()))))
        coefficients, cost = [], 0.0
        for axis in range(2):
            x = np.vstack(rows[axis])
            c = np.linalg.lstsq(x, accel[:, axis], rcond=None)[0]
            residual = accel[:, axis] - x @ c
            coefficients.append((c, 1.0 - residual.var() / scale[axis], np.linalg.cond(x[:, :2])))
            cost += residual.var() / scale[axis]
        return cost, coefficients

    costs = np.array([[solve(dx, dy)[0] for dy in DELAYS] for dx in DELAYS])
    ix, iy = np.unravel_index(costs.argmin(), costs.shape)
    cost, coefficients = solve(DELAYS[ix], DELAYS[iy])
    # Delays that fit almost as well: one parameter at 95 %, with about five independent
    # samples a second after the smoothing.
    near = costs <= cost * (1.0 + 3.84 / max(5.0 * seconds, 1.0))
    span = [(DELAYS[near.any(axis=1)].min(), DELAYS[near.any(axis=1)].max()),
            (DELAYS[near.any(axis=0)].min(), DELAYS[near.any(axis=0)].max())]
    return dict(
        seconds=seconds, excitation=excitation, delay=(DELAYS[ix], DELAYS[iy]), delay_span=span,
        G=np.array([coefficients[0][0][:2], coefficients[1][0][:2]]),
        K=np.array([coefficients[0][0][2], coefficients[1][0][2]]),
        D=np.array([coefficients[0][0][3], coefficients[1][0][3]]),
        bias=np.array([coefficients[0][0][4], coefficients[1][0][4]]),
        explained=(coefficients[0][1], coefficients[1][1]), condition=coefficients[0][2])


def steps(run):
    """Every push of the right stick -> what was asked, what the rings were told and how far
    the body went. Degrees. On a line the body goes a small part of the way: the line is far
    stiffer than the loop, and with the integrators held nothing makes up the difference."""
    log = run["log"]
    lean = float(run["control"]["pilot_lean_deg"])
    found = []
    for a, b in stretches(log):
        t = log["stamp_s"][a:b] - log["stamp_s"][a]
        dt = float(np.median(np.diff(t)))
        for stick, angle, other, name in (("stick_right", "pitch_deg", "yaw_deg", "right"),
                                          ("stick_forward", "yaw_deg", "pitch_deg", "forward")):
            s = log[stick][a:b]
            pushed = (np.abs(s) > 0.5).astype(int)
            edges = np.flatnonzero(np.diff(np.concatenate(([0], pushed, [0]))))
            for on, off in zip(edges[::2], edges[1::2]):
                before, hold = int(0.3 / dt), off - on
                if hold < int(0.5 / dt) or on < before:
                    continue
                end = min(off + int(2.0 / dt), b - a)
                base, held = slice(a + on - before, a + on), slice(a + on, a + off)
                settled, after = slice(a + on + hold // 2, a + off), slice(a + on, a + end)
                moved = log[angle][held] - log[angle][base].mean()
                found.append(dict(
                    at=t[on], stick=name, hold=hold * dt, asked=lean * float(np.median(s[on:off])),
                    inner=float(np.median(log["gimbal_inner_deg"][settled]) - np.median(log["gimbal_inner_deg"][base])),
                    outer=float(np.median(log["gimbal_outer_deg"][settled]) - np.median(log["gimbal_outer_deg"][base])),
                    body=float(log[angle][settled].mean() - log[angle][base].mean()),
                    peak=float(moved[np.abs(moved).argmax()]),
                    other=float(np.abs(log[other][held] - log[other][base].mean()).max()),
                    swing=float(np.ptp(log[angle][a + off:a + end])) if end > off else math.nan,
                    rate=float(np.sqrt(np.mean(log["rate_x_dps"][after] ** 2 + log["rate_y_dps"][after] ** 2))),
                    spin=float(np.abs(log["rate_z_dps"][after]).max()),
                    limit=float(log["sat_gimbal"][after].mean()),
                    complete=end - off >= int(1.9 / dt)))
    return sorted(found, key=lambda s: s["at"])


class Plant:
    """The fitted model with the rings' own dynamics from vehicle.yaml, stepped at 1 ms."""

    DT = 0.001

    def __init__(self, params, model, line=True, bias=(0.0, 0.0)):
        self.p, self.plain = params, modelled(params)
        self.G = np.asarray(model["G"], float)
        self.K = np.asarray(model["K"], float) * line
        self.D = np.asarray(model["D"], float) * line
        self.bias = np.asarray(bias, float)
        hz, zeta = np.array(params.delta_natural_hz), np.array(params.delta_damping)   # inner, outer
        self.wn, self.zeta = 2.0 * np.pi * hz, zeta
        # The fitted delay is of the whole chain; the ring's own lag at low frequency is in it.
        delay = np.array([model["delay"][1], model["delay"][0]]) - 2.0 * zeta / self.wn
        self.steps = np.maximum(np.rint(delay / self.DT), 0).astype(int)
        self.lo, self.hi = np.array(params.delta_min), np.array(params.delta_max)
        self.speed = np.array(params.delta_rate_max)
        self.reaction = np.array(params.delta_reaction_inertia)
        self.sent = [np.zeros(2)] * (int(self.steps.max()) + 1)
        self.ring, self.ring_rate = np.zeros(2), np.zeros(2)
        self.tilt, self.rate = np.zeros(2), np.zeros(2)

    def step(self, command, thrust):
        self.sent = self.sent[1:] + [np.clip(np.asarray(command, float), self.lo, self.hi)]
        target = np.array([self.sent[-1 - self.steps[i]][i] for i in range(2)])
        ring_accel = self.wn ** 2 * (target - self.ring) - 2.0 * self.zeta * self.wn * self.ring_rate
        new_rate = np.clip(self.ring_rate + ring_accel * self.DT, -self.speed, self.speed)
        ring_accel = (new_rate - self.ring_rate) / self.DT
        self.ring_rate = new_rate
        self.ring = np.clip(self.ring + self.ring_rate * self.DT, self.lo, self.hi)
        m = allocated_body_moment(self.ring, thrust, 0.0, self.plain)
        nominal = np.array([m[0] / self.p.Ix, m[1] / self.p.Iy])
        # Swinging the motor stack turns the body the other way: outer about x, inner about y.
        push = -np.array([self.reaction[1] * ring_accel[1] / self.p.Ix,
                          self.reaction[0] * ring_accel[0] / self.p.Iy])
        accel = self.G @ nominal + push - self.K * self.tilt - self.D * self.rate + self.bias
        self.rate = self.rate + accel * self.DT
        self.tilt = self.tilt + self.rate * self.DT


def closed_loop(params, gains, model, seconds, thrust, target=None, line=True, bias=(0.0, 0.0),
                integrate=False):
    """The vehicle's attitude loop on the fitted model. target(t) -> (pitch, yaw) [rad].
    -> time, tilt (n, 2) [rad], gimbal on a limit (n,), and the whole record at 100 Hz as
    columns t, tilt x y, rate x y [rad/s], command inner outer [rad], on a limit."""
    plant = Plant(params, model, line, bias)
    attitude = TvcController(params, gains).attitude
    every = int(round(0.01 / Plant.DT))
    command, rows = np.zeros(2), []
    for k in range(int(seconds / Plant.DT)):
        if k % every == 0:
            pitch, yaw = target(k * Plant.DT) if target else (0.0, 0.0)
            q = euler_to_quat(plant.tilt[0], plant.tilt[1], 0.0)
            command = np.array(attitude.update(q, (plant.rate[0], plant.rate[1], 0.0), pitch, yaw,
                                               thrust, 0.01, roll_hold=False,
                                               hold_integrators=not integrate))
            rows.append((k * Plant.DT, *plant.tilt, *plant.rate, *command,
                         float(attitude.last_alloc.gimbal_saturated)))
        plant.step(command, thrust)
        if np.abs(plant.tilt).max() > math.radians(60.0):
            break
    rows = np.array(rows)
    return rows[:, 0], rows[:, 1:3], rows[:, 7], rows


def predict_step(run, model, gains, asked_deg, hold_s, thrust, axis=1):
    """The measured kind of push, on the line: -> the figures steps() gives, in degrees.
    axis 1 is the forward stick, which the inner ring answers on an untwisted vehicle."""
    tau, amplitude = float(run["control"]["pilot_lean_tau_s"]), math.radians(asked_deg)
    state = [0.0]

    def target(t):
        wanted = amplitude if 0.5 <= t < 0.5 + hold_s else 0.0
        state[0] += 0.01 / (tau + 0.01) * (wanted - state[0])
        return (state[0], 0.0) if axis == 0 else (0.0, state[0])

    seconds = 0.5 + hold_s + 2.0
    rows = closed_loop(run["params"], gains, model, seconds, thrust, target)[3]
    on, off = int(0.5 / 0.01), int((0.5 + hold_s) / 0.01)
    angle, settled = np.degrees(rows[:, 1 + axis]), slice(on + (off - on) // 2, off)
    return dict(body=float(angle[settled].mean()), peak=float(angle[on:off][np.abs(angle[on:off]).argmax()]),
                other=float(np.abs(np.degrees(rows[on:off, 2 - axis])).max()),
                inner=float(np.degrees(np.median(rows[settled, 5]))),
                outer=float(np.degrees(np.median(rows[settled, 6]))),
                swing=float(np.ptp(angle[off:])) if len(rows) > off else math.nan,
                diverged=len(rows) < int(seconds / 0.01))


def predict_liftoff(run, model, gains, accel_dps2, extra_delay=0.0):
    """Free, at the weight, integrators on, against a steady unknown torque in eight directions.
    -> worst peak tilt in the first 1.1 s [deg], worst tilt at 3 s [deg], how many passed 45 deg."""
    params = run["params"]
    model = dict(model, delay=tuple(d + extra_delay for d in model["delay"]))
    first, late, lost = 0.0, 0.0, 0
    for k in range(8):
        direction = k * math.pi / 4.0
        bias = math.radians(accel_dps2) * np.array([math.cos(direction), math.sin(direction)])
        t, tilt, _, _ = closed_loop(params, gains, model, 8.0, params.m * params.g, line=False,
                                    bias=bias, integrate=True)
        size = np.degrees(np.hypot(tilt[:, 0], tilt[:, 1]))
        over = size.max() > 45.0 or len(t) < 800
        lost += over
        first = max(first, size[t <= 1.1].max())
        late = max(late, 99.0 if over else size[np.argmin(np.abs(t - 3.0))])
    return first, late, lost


def step_line(s):
    return "%+5.1f / %+5.1f   %+6.2f  %+6.2f  %5.2f  %5.2f" % (
        s["inner"], s["outer"], s["body"], s["peak"], s["other"], s["swing"])


def report(run, predict):
    log = run["log"]
    out = ["%s   gains %s, thrust %.2f of weight" % (
        run["name"], run["gains"], float(run["args"].get("thrust_fraction", "nan")))]
    found = steps(run)
    out.append("  pushes of the right stick: %d (full stick asks %.1f deg). Degrees; the line holds the body back"
               % (len(found), float(run["control"]["pilot_lean_deg"])))
    if found:
        out.append("     at s  stick    asked  rings inner / outer  body: settled, peak, other axis, swing after"
                   "   tilt rate RMS   spin  on limit")
        for s in found:
            out.append("  %7.1f  %-7s  %+4.1f        %s        %5.1f dps  %4.0f dps  %3.0f %%%s" % (
                s["at"], s["stick"], s["asked"], step_line(s), s["rate"], s["spin"], 100.0 * s["limit"],
                "" if s["complete"] else "  (cut short)"))
    if run["args"].get("motors_enabled", "true").lower() != "true":
        return out + ["  the motors were not enabled: the thrust in this log is a request, and there "
                      "was no gimbal moment to fit"], None
    model = fit(run)
    if model is None:
        return out + ["  no stretch at thrust long enough to fit"], None
    quiet = model["excitation"] < QUIET
    out.append("  fit over %.1f s at thrust; it explains %.0f %% (body x) and %.0f %% (body y) of the acceleration"
               % (model["seconds"], 100 * model["explained"][0], 100 * model["explained"][1]))
    for i, (ring, axis) in enumerate((("outer", "x"), ("inner", "y"))):
        out.append("    %s ring -> body %s   commanded %5.1f deg/s^2 RMS   delay %3.0f ms (%3.0f to %3.0f)%s" % (
            ring, axis, math.degrees(model["excitation"][i]), 1e3 * model["delay"][i],
            1e3 * model["delay_span"][i][0], 1e3 * model["delay_span"][i][1],
            "   NOT MOVED ENOUGH: ignore this ring's numbers" if quiet[i] else ""))
    G = model["G"]
    out.append("    response G (rows body x, y; columns nominal x, y): [[%.2f, %.2f], [%.2f, %.2f]]"
               "   condition %.1f" % (G[0, 0], G[0, 1], G[1, 0], G[1, 1], model["condition"]))
    out.append("    line: stiffness %.1f, %.1f /s^2   damping %.2f, %.2f /s   steady %.1f, %.1f deg/s^2" % (
        *model["K"], *model["D"], *np.degrees(model["bias"])))
    if quiet.any():
        out.append("  a ring was not moved enough: no conclusion about the delay or the response from this run")
        return out, None
    if min(model["explained"]) < EXPLAINED:
        out.append("  the fit explains under %.0f %% of an axis: something else moved the body (a hand, "
                   "the line going taut, the floor). No conclusion from this run" % (100 * EXPLAINED))
        return out, None
    if max(model["delay"]) >= DELAYS[-1] - 0.011 or np.mean(log["sat_gimbal"][(log["phase"] == FLY) & (log["armed"] == 1)]) > 0.05:
        out.append("  the delay sits at the end of the search or the rings spent over 5 % of the time on a limit: "
                   "one swing repeated, or the vehicle was pushed from outside. No conclusion from this run" )
        return out, None
    if min(G[0, 0], G[1, 1]) <= 0.0:
        out.append("  A RING TURNS THE BODY THE WRONG WAY in this fit (a diagonal of G is not positive). "
                   "Do not fly; check the ring signs")
        return out, None
    width = max(hi - lo for lo, hi in model["delay_span"])
    worst = max(model["delay"])
    if width > RESOLVED_S:
        verdict = "not resolved (to within %.0f ms): push harder or longer" % (1e3 * width)
    elif worst <= SHORT_S:
        verdict = ("short (%.0f ms or less): the family in which the candidate recovered in the 2026-10-10 "
                   "comparison" % (1e3 * SHORT_S))
    elif worst >= LONG_S:
        verdict = ("long (%.0f ms or more): the family in which the candidate failed in every case. "
                   "Keep the baseline gains" % (1e3 * LONG_S))
    else:
        verdict = "between the two families of the 2026-10-10 comparison: undecided"
    out.append("  delay: " + verdict)
    off = max(abs(G[0, 1] / G[0, 0]), abs(G[1, 0] / G[1, 1]))
    out.append("  one ring turns the other axis by up to %.0f %% of its own. Enter G as "
               "allocation.lateral_moment_response only if another run repeats it" % (100 * off))
    if predict:
        thrust = float(np.median(log["thrust_N"][(log["phase"] == FLY) & (log["armed"] == 1)]))
        asked = float(np.median([abs(s["asked"]) for s in found])) if found else 3.0
        hold = float(np.median([s["hold"] for s in found])) if found else 2.0
        profiles = yaml.safe_load((run["settings"] / "gains.yaml").read_text(encoding="utf-8"))["profiles"]
        out.append("  the attitude loop on this fitted model, with this run's vehicle.yaml:")
        out.append("    on the line, forward stick %+.1f deg for %.1f s (compare with the pushes above):" % (asked, hold))
        out.append("      gains         rings inner / outer  body: settled, peak, other axis, swing after")
        rows = []
        for name in predict:
            gains = load_gains(name, path=str(run["settings"] / "gains.yaml") if name in profiles else None)
            s = predict_step(run, model, gains, asked, hold, thrust)
            out.append("      %-12s        %s%s" % (name, step_line(s), "   DIVERGED" if s["diverged"] else ""))
            rows.append((name, gains))
        out.append("    free and at the weight, integrators on, a steady torque the controller does not know, "
                   "eight directions:")
        out.append("      gains         60 deg/s^2: first peak, at 3 s, lost   100 deg/s^2: same   "
                   "60 with 30 ms more delay: same")
        for name, gains in rows:
            cells = [predict_liftoff(run, model, gains, 60.0), predict_liftoff(run, model, gains, 100.0),
                     predict_liftoff(run, model, gains, 60.0, extra_delay=0.03)]
            out.append("      %-12s " % name + "   ".join(
                "%5.1f deg, %5.1f deg, %d of 8" % cell for cell in cells))
    return out, model


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("runs", nargs="+", type=Path, help="run folders")
    parser.add_argument("--predict", nargs="*", metavar="PROFILE",
                        help="gain profiles to run on each run's fitted model")
    args = parser.parse_args()
    for folder in args.runs:
        lines, _ = report(read(folder), args.predict)
        print("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
