"""Fit causal, recorded-command lateral models to the first hover.

    python tools/analysis/hover_identification.py

Only the initial body angle/rate is taken from the measured airborne state.
All later body states are propagated from commands, a thrust-scaled constant
bias, and fitted effectiveness/damping. The held-out tail uses recorded
commands: it is NOT a closed-loop prediction for a changed controller.

The nominal servo is the archived props-off second-order fit, with a declared
40 ms command-to-actuation delay. Recorded commands and thrust are held with
a right-continuous zero-order hold: no next command is anticipated. The plant
uses a 2 ms model step. A long-delay fit and a cross-axis fit expose model
ambiguity; neither establishes a hardware delay, mounting angle, or trim.
The linear servo may overshoot its calibrated angle limits. Those excursions
are reported, and physical stops must be stressed separately for candidates.
"""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import pandas as pd
from pyulog import ULog
from scipy.integrate import cumulative_trapezoid
from scipy.optimize import least_squares
from scipy.signal import coherence, cont2discrete, csd, lfilter
import yaml


ROOT = Path(__file__).resolve().parents[2]
RUN = ROOT / "logs/pi/20261006_192053_hover_01c"
ULOG = ROOT / "logs/px4/px4_082_20261006_192106.ulg"
DT = 0.002


def hold_samples(sample_times, values, query_times):
    """Right-continuous hold, taking the latest sample at or before each query."""
    times = np.asarray(sample_times)
    indices = np.searchsorted(times, query_times, side="right") - 1
    return np.asarray(values)[np.clip(indices, 0, len(times) - 1)]


def load(run=RUN, ulog=ULOG):
    """Load the original CSV and align its sample times using PX4 timestamps."""
    run, ulog = Path(run), Path(ulog)
    data = pd.read_csv(run / "controller.csv", comment="#")
    log = ULog(str(ulog))

    def topic(name):
        return next(d.data for d in log.data_list
                    if d.name == name and d.multi_id == 0)

    status, motor = topic("vehicle_status"), topic("actuator_motors")
    armed = status["timestamp"][status["arming_state"] == 2][0] * 1e-6
    first_motor = np.flatnonzero((motor["timestamp"] * 1e-6 >= armed)
                                & (motor["control[0]"] > 0))[0]
    command_start = float(motor["timestamp"][first_motor] * 1e-6)
    sample_start = float(motor["timestamp_sample"][first_motor] * 1e-6)
    first_csv = np.flatnonzero((data.motor_a > 0) & (data.armed == 1))[0]
    data["t"] = (data.stamp_s - data.stamp_s.iloc[first_csv]
                 + sample_start - command_start)
    data.attrs["vehicle"] = yaml.safe_load(
        (run / "settings/vehicle.yaml").read_text(encoding="utf-8"))
    data.attrs["sources"] = {"csv": str(run / "controller.csv"),
                             "settings": str(run / "settings/vehicle.yaml"),
                             "ulog": str(ulog)}
    data.attrs["timing"] = dict(command_start_px4_s=command_start,
                                sample_start_px4_s=sample_start,
                                initial_state_s=2.60, final_model_s=3.70)
    return data


class Axis:
    """One lateral axis. Angles are degrees, rates degrees/s, time seconds.

    Direct model parameters are [bias, effectiveness, damping, optional delay].
    bias is the zero-ring acceleration at weight thrust, in degrees/s^2;
    effectiveness multiplies the archived thrust/lever/inertia moment map;
    damping is in s^-1. They are fit parameters, not independent measurements.
    """

    def __init__(self, data, axis="y", start=2.60, stop=3.70):
        if axis not in ("x", "y"):
            raise ValueError("axis must be x or y")
        vehicle = data.attrs["vehicle"]
        properties = vehicle["mass_properties"]
        ring = "inner" if axis == "y" else "outer"
        servo = vehicle["gimbal"]["axes"][ring]
        self.axis, self.start = axis, start
        self.I = properties["inertia_kg_m2"]["iyy" if axis == "y" else "ixx"]
        self.L = properties["cg_mm"][2] * 0.001
        self.weight = properties["mass_kg"] * vehicle["env"]["gravity"]
        self.f, self.zeta = servo["natural_hz"], servo["damping"]
        self.J = servo["reaction_inertia_kg_m2"]
        self.limits = [servo["min_deg"], servo["max_deg"]]
        self.slew_limit = servo["rate_max_deg"]
        self.ts = np.arange(1.8, stop + DT / 2, DT)
        self.keep = self.ts >= start - 1e-9
        self.t = self.ts[self.keep]
        self.data = data
        self.cmdname = "gimbal_" + ring + "_deg"
        self.ratename = "rate_" + axis + "_dps"
        self.anglename = "yaw_deg" if axis == "y" else "pitch_deg"
        self.T = hold_samples(data.t, data.thrust_N, self.t)
        self.omega = np.interp(self.t, data.t, data[self.ratename])
        self.angle = np.interp(self.t, data.t, data[self.anglename])

    def servo(self, delay, extra_lag=0):
        """Pre-propagate from 1.8 s; do not reset the servo at lift-off.

        Returns angle and acceleration on self.t. The second derivative is a
        finite-difference approximation for recorded-command identification;
        an online predictor must use its own simulated actuator state.
        """
        wn = 2 * np.pi * self.f
        numerator, denominator, _ = cont2discrete(
            ([wn * wn], [1, 2 * self.zeta * wn, wn * wn]), DT)
        command = hold_samples(self.data.t, self.data[self.cmdname], self.ts - delay)
        delta = lfilter(numerator[0], denominator, command)
        if extra_lag > 1e-5:
            alpha = np.exp(-DT / extra_lag)
            delta = lfilter([1 - alpha], [1, -alpha], delta)
        acceleration = np.gradient(np.gradient(delta, DT), DT)
        return delta[self.keep], acceleration[self.keep]

    def integrate(self, forcing, damping):
        """Causal ZOH force integration from a single initial measured rate."""
        decay = np.exp(-damping * DT)
        step = (1 - decay) / damping if damping > 1e-7 else DT
        rate = np.r_[self.omega[0], lfilter(
            [step], [1, -decay], forcing[:-1], zi=[decay * self.omega[0]])[0]]
        angle = self.angle[0] + cumulative_trapezoid(rate, self.t, initial=0)
        return rate, angle

    def predict(self, pars, fixed_delay=None, fixed_lag=0):
        bias, effectiveness, damping = pars[:3]
        delay = pars[3] if fixed_delay is None else fixed_delay
        lag = pars[4] if len(pars) > 4 else fixed_lag
        delta, acceleration = self.servo(delay, lag)
        forcing = (bias * self.T / self.weight
                   - effectiveness * self.T * self.L / self.I * delta
                   - self.J / self.I * acceleration)
        return self.integrate(forcing, damping)

    def metrics(self, rate, angle, keep):
        return dict(rate_rmse=float(np.sqrt(np.mean((rate[keep] - self.omega[keep]) ** 2))),
                    angle_rmse=float(np.sqrt(np.mean((angle[keep] - self.angle[keep]) ** 2))),
                    angle_maxerr=float(np.max(np.abs(angle[keep] - self.angle[keep]))))

    def fit(self, end=3.70, delay=None, lag=0):
        """Fit a prefix, then propagate the untouched parameter set into tail."""
        if delay is None:
            # A held recorded command makes delay a discontinuous parameter.
            # Finite-difference least_squares would see a zero delay derivative
            # and silently retain its starting value. Search delay explicitly.
            def score(result):
                return result["train"]["rate_rmse"] ** 2 + 4 * result["train"]["angle_rmse"] ** 2

            candidates = [self.fit(end, float(value), lag)
                          for value in np.arange(.01, .24001, .005)]
            coarse = min(candidates, key=score)
            lower, upper = max(.01, coarse["delay"] - .005), min(.24, coarse["delay"] + .005)
            candidates.extend(self.fit(end, float(value), lag)
                              for value in np.arange(lower, upper + .00001, .001))
            best = min(candidates, key=score)
            best["delay_search"] = "10..240 ms in 5 ms steps, then local 1 ms refinement"
            return best
        use = self.t <= end + 1e-8

        def residual(pars):
            rate, angle = self.predict(pars, delay, lag)
            return np.r_[(rate - self.omega)[use], 2 * (angle - self.angle)[use]]

        initial, lower, upper = [80, .8, 1], [-350, .15, 0], [350, 2.5, 12]
        fit = least_squares(residual, initial, bounds=(lower, upper), max_nfev=120)
        rate, angle = self.predict(fit.x, delay, lag)
        tail = ~use
        return dict(axis=self.axis, end=end,
                    delay=float(delay), lag=lag,
                    pars=fit.x[:3].tolist(), train=self.metrics(rate, angle, use),
                    tail=self.metrics(rate, angle, tail) if tail.any() else None,
                    end_angle_pred=float(angle[-1]), end_angle_meas=float(self.angle[-1]),
                    optimizer_success=bool(fit.success),
                    jac_singular=np.linalg.svd(fit.jac, compute_uv=False).tolist())

    def fit_cross(self, end=3.70, delay=.04, lag=0):
        """Fit cross-axis effectiveness; parameters [bias, own, cross, damping].

        Reaction torque retains the archived diagonal assumption. Fitted cross
        effectiveness is an empirical moment map, not a measured axis rotation.
        """
        other = Axis(self.data, "y" if self.axis == "x" else "x", self.start, self.t[-1])
        own, acceleration = self.servo(delay, lag)
        cross, _ = other.servo(delay, lag)
        use = self.t <= end + 1e-8

        def predict(pars):
            bias, effectiveness, cross_gain, damping = pars
            forcing = (bias * self.T / self.weight
                       - self.T * self.L / self.I * (effectiveness * own + cross_gain * cross)
                       - self.J / self.I * acceleration)
            return self.integrate(forcing, damping)

        def residual(pars):
            rate, angle = predict(pars)
            return np.r_[(rate - self.omega)[use], 2 * (angle - self.angle)[use]]

        fit = least_squares(residual, [80, 1, 0, 1],
                            bounds=([-350, .15, -1, 0], [350, 2.5, 1, 12]))
        rate, angle = predict(fit.x)
        tail = ~use
        return dict(axis=self.axis, end=end, delay=delay, lag=lag, pars=fit.x.tolist(),
                    train=self.metrics(rate, angle, use),
                    tail=self.metrics(rate, angle, tail) if tail.any() else None,
                    optimizer_success=bool(fit.success),
                    command_condition=float(np.linalg.cond(np.column_stack([own, cross])[use])),
                    jac_singular=np.linalg.svd(fit.jac, compute_uv=False).tolist())


def fit_rotation(data, end=3.70, delay=.04):
    """Constrain thrust and reaction coupling to one common rotation.

    Commands and moments use [outer/x, inner/y] order. ``matrix`` maps the
    nominal thrust moments [-T*L*outer, -T*L*inner] to body x/y moments, and
    ``reaction_matrix`` maps [-J_outer*outer_accel, -J_inner*inner_accel].
    In both cases apply the returned matrix BEFORE dividing each body moment
    by its matching body inertia. ``bias`` is in body x/y degrees/s^2 at weight
    thrust. The fitted phi is an effective model parameter, not a mounting
    calibration. Servo angle, rate, and acceleration remain independently
    simulated from recorded commands; only initial body states are measured.
    """
    axes = [Axis(data, "x"), Axis(data, "y")]
    x, y = axes
    measured_rate = np.column_stack([x.omega, y.omega])
    measured_angle = np.column_stack([x.angle, y.angle])
    outer, outer_accel = x.servo(delay)
    inner, inner_accel = y.servo(delay)
    thrust_moment = -np.column_stack([x.T * x.L * outer, y.T * y.L * inner])
    reaction_moment = -np.column_stack([x.J * outer_accel, y.J * inner_accel])
    inertia = np.array([x.I, y.I])
    use = x.t <= end + 1e-8

    def matrices(pars):
        angle = np.radians(pars[4])
        c, s = np.cos(angle), np.sin(angle)
        rotation = np.array([[c, s], [-s, c]])
        return rotation @ np.diag(pars[2:4]), rotation

    def predict(pars):
        matrix, rotation = matrices(pars)
        forcing = ((thrust_moment @ matrix.T + reaction_moment @ rotation.T) / inertia
                   + np.column_stack([x.T / x.weight, y.T / y.weight]) * pars[:2])
        rate = np.empty_like(forcing)
        angle = np.empty_like(forcing)
        for index, axis in enumerate(axes):
            rate[:, index], angle[:, index] = axis.integrate(forcing[:, index], 0.0)
        return rate, angle

    def residual(pars):
        rate, angle = predict(pars)
        return np.r_[(rate - measured_rate)[use].ravel(),
                     2 * (angle - measured_angle)[use].ravel()]

    fit = least_squares(residual, [60, 60, .8, .8, 30],
                        bounds=([-350, -350, .15, .15, -60],
                                [350, 350, 2.5, 2.5, 60]))
    rate, angle = predict(fit.x)

    def metrics(keep):
        return dict(
            rate_rmse=np.sqrt(np.mean((rate[keep] - measured_rate[keep]) ** 2, axis=0)).tolist(),
            angle_rmse=np.sqrt(np.mean((angle[keep] - measured_angle[keep]) ** 2, axis=0)).tolist(),
            angle_maxerr=np.max(np.abs(angle[keep] - measured_angle[keep]), axis=0).tolist())

    matrix, rotation = matrices(fit.x)
    return dict(end=end, delay=delay, bias=fit.x[:2].tolist(), gains=fit.x[2:4].tolist(),
                phi_deg=float(fit.x[4]), matrix=matrix.tolist(),
                reaction_matrix=rotation.tolist(), damping=[0.0, 0.0],
                train=metrics(use), tail=metrics(~use) if (~use).any() else None,
                optimizer_success=bool(fit.success),
                jac_singular=np.linalg.svd(fit.jac, compute_uv=False).tolist())


def sweep_cross():
    """Independent single-ring experiments: complex cross/own rate response.

    Frequencies are selected by own-axis coherence > .7. Ratios depend on the
    fixture and frequency; real ratios cannot alone calibrate a mounting angle.
    """
    paths = [("inner", "20261006_2345_gimbal_sweep_hanging"),
             ("outer", "20261006_2345_gimbal_sweep_hanging"),
             ("outer", "20261007_0013_gimbal_sweep_hanging_outer25"),
             ("inner", "20261006_2332_gimbal_sweep_standing"),
             ("outer", "20261006_2332_gimbal_sweep_standing")]
    results, sources = [], []
    for ring, folder in paths:
        path = ROOT / "logs/pi" / folder / ("sweep_" + ring + ".csv")
        sources.append(path)
        data = pd.read_csv(path)
        data = data.loc[data.t_s >= 0]
        fs = 1 / np.median(np.diff(data.stamp_s))
        options = dict(fs=fs, nperseg=int(4 * fs), noverlap=int(3 * fs))
        command = data[ring + "_cmd_deg"].to_numpy()
        own = data["rate_" + ("y" if ring == "inner" else "x") + "_dps"].to_numpy()
        cross = data["rate_" + ("x" if ring == "inner" else "y") + "_dps"].to_numpy()
        frequency, own_spectrum = csd(command, own, **options)
        _, cross_spectrum = csd(command, cross, **options)
        _, own_coherence = coherence(command, own, **options)
        _, cross_coherence = coherence(command, cross, **options)
        for lower, upper in [(2, 5), (5, 9), (9, 14), (14, 18)]:
            keep = ((frequency >= lower) & (frequency <= upper) & (own_coherence > .7))
            result = dict(source=str(path.relative_to(ROOT)), ring=ring,
                          band_hz=[lower, upper], n=int(keep.sum()))
            if keep.any():
                ratio = cross_spectrum[keep] / own_spectrum[keep]
                result.update(cross_ratio_real=float(np.median(ratio.real)),
                              cross_ratio_imag=float(np.median(ratio.imag)),
                              cross_coherence_median=float(np.median(cross_coherence[keep])))
            results.append(result)
    return results, sources


def safe_output(path):
    """Only an explicitly named regular file below this repository's out/."""
    path = Path(path).absolute()
    if not path.resolve().is_relative_to((ROOT / "out").resolve()):
        raise ValueError("output must be inside repository out/")
    for entry in [path, *path.parents]:
        if entry.exists() and (entry.is_symlink() or getattr(entry, "is_junction", lambda: False)()):
            raise ValueError("output must not traverse a symbolic link or junction")
    path.parent.mkdir(parents=True, exist_ok=True)
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--run", type=Path, default=RUN)
    parser.add_argument("--ulog", type=Path, default=ULOG)
    parser.add_argument("--out", type=Path, default=ROOT / "out/hover_compare/identification.json")
    args = parser.parse_args()
    data = load(args.run, args.ulog)
    models = {name: [] for name in ("direct_measured_delay", "long_effective_delay", "coupled_measured_delay")}
    servo_ranges = []
    for axis in ["x", "y"]:
        model = Axis(data, axis)
        angle, _ = model.servo(.04)
        servo_ranges.append(dict(axis=axis, minimum_deg=float(angle.min()),
                                 maximum_deg=float(angle.max()), calibrated_limits_deg=model.limits,
                                 peak_slew_dps=float(np.max(np.abs(np.gradient(angle, DT)))),
                                 calibrated_slew_dps=model.slew_limit))
        for end in [3.20, 3.40, 3.70]:
            models["direct_measured_delay"].append(model.fit(end, .04))
            models["long_effective_delay"].append(model.fit(end, None))
            models["coupled_measured_delay"].append(model.fit_cross(end, .04))
    models["rotated_thrust_reaction"] = [fit_rotation(data, end, .04)
                                        for end in [3.20, 3.40, 3.70]]
    sweeps, sweep_sources = sweep_cross()
    sources = [Path(p) for p in data.attrs["sources"].values()] + sweep_sources + [Path(__file__)]
    summary = dict(
        method="Causal recorded-command identification; no measured acceleration or later state injection.",
        model_step_s=DT, command_sampling="right-continuous zero-order hold; no future command anticipation",
        fit_residual="[rate error (deg/s), 2 * angle error (deg)]",
        timing=data.attrs["timing"], sources=data.attrs["sources"], models=models,
        reconstructed_linear_servo=servo_ranges, independent_sweep_cross_response=sweeps,
        sha256={str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest()
                for path in sources},
        limitations=[
            "One ~1.1 s flight under feedback; fitted effectiveness and bias are not unique physical measurements.",
            "Held-out tail preserves recorded commands; changed-controller prediction needs a separate closed loop.",
            "40 ms servo delay and resonance came from props-off supported sweeps, not thrusting free flight.",
            "Long effective delay can absorb missing coupling and dynamics; it is not measured hardware delay.",
            "Cross gains retain nominal diagonal reaction terms and do not uniquely measure mounting or inertia.",
            "Thrust uses command, not measured force; scalar angle integration neglects full quaternion coupling.",
            "Linear servo may cross calibrated stops; candidate responses require physical-limit stress checks.",
            "Initial lift-off time is approximate; ground contact and prior integral learning are not identified.",
        ])
    output = safe_output(args.out)
    output.write_text(json.dumps(summary, indent=2, ensure_ascii=False, allow_nan=False) + "\n",
                      encoding="utf-8", newline="\n")
    print("Wrote", output)


if __name__ == "__main__":
    main()
