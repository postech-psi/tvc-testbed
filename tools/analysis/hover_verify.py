"""Independently check the hover comparison's causality and numerical consistency.

    python tools/analysis/hover_verify.py

Fits only the coupled model to the original record once, then holds its
parameters fixed. No pre-existing comparison output is required. Writes
out/hover_compare/verification.json; does not connect to the vehicle.
"""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

import hover_compare as comparison
from hover_identification import Axis, safe_output


def fixed_model(data):
    """Fit the two coupled axes once, before any record is modified."""
    fits = [Axis(data, axis).fit_cross(3.70, .04) for axis in "xy"]
    parameters = np.asarray([fit["pars"] for fit in fits])
    return dict(name="coupled_3.70", bias=parameters[:, 0].tolist(),
                matrix=[[parameters[0, 1], parameters[0, 2]],
                        [parameters[1, 2], parameters[1, 1]]],
                damping=parameters[:, 3].tolist(), delay=[.04, .04], fits=fits)


def trajectory_difference(first, second):
    """Compare propagated states/commands, excluding measured-target metrics."""
    if first.shape != second.shape:
        return None
    return float(np.max(np.abs(first.to_numpy() - second.to_numpy())))


def verify(data, params, cases, model):
    """Run checks without fitting to poisoned data or candidate trajectories."""
    original_dt = comparison.DT
    comparison.DT = .002
    try:
        result = dict(model=model["name"], fixed_model=model,
                      refit_after_record_modification=False)
        columns = ["pitch_deg", "yaw_deg", "roll_deg", "rate_x_dps",
                   "rate_y_dps", "rate_z_dps"]
        next_sample = float(data.t[data.t > comparison.RELEASE].iloc[0])
        poisoned = data.copy()
        poisoned.loc[poisoned.t > comparison.RELEASE, columns] = 999.
        baseline, _ = comparison.simulate(data, params, cases["baseline"], model,
                                           duration=1.1)
        strict, _ = comparison.simulate(poisoned, params, cases["baseline"], model,
                                         duration=1.1)
        strict_difference = trajectory_difference(baseline, strict)
        result["future_poison"] = dict(
            preserved_release_interpolation_bracket_until_s=next_sample,
            strict_after_2_60=dict(
                unchanged=strict_difference == 0.0,
                reason=("The defined offline release state interpolates the samples "
                        "bracketing 2.60 s. Changing its later bracket changes the "
                        "initial condition; this is not sustained teacher forcing."),
                original_initial_angle_xy_deg=baseline[["angle_x", "angle_y"]].iloc[0].tolist(),
                poisoned_initial_angle_xy_deg=strict[["angle_x", "angle_y"]].iloc[0].tolist(),
                original_trajectory_samples=len(baseline), poisoned_trajectory_samples=len(strict),
                trajectory_max_abs_difference=strict_difference),
            checks=[])

        # Preserve the one sample used to define the interpolated release state.
        # Every later measured angle/rate is then deliberately unusable.
        poisoned = data.copy()
        poisoned.loc[poisoned.t > next_sample, columns] = 999.
        for name in ("baseline", "mix36"):
            for duration in (1.1, 8.):
                first, _ = comparison.simulate(data, params, cases[name], model, duration=duration)
                second, _ = comparison.simulate(poisoned, params, cases[name], model, duration=duration)
                difference = trajectory_difference(first, second)
                result["future_poison"]["checks"].append(dict(
                    candidate=name, duration_s=duration,
                    trajectory_max_abs_difference=difference))
        result["future_poison"]["controlled_snapshot_passed"] = all(
            check["trajectory_max_abs_difference"] == 0.0
            for check in result["future_poison"]["checks"])

        result["step_refinement"] = []
        state_columns = ["angle_x", "angle_y", "rate_x", "rate_y", "tilt"]
        for name in ("baseline", "mix36"):
            for duration in (1.1, 8.):
                comparison.DT = .002
                coarse, coarse_metrics = comparison.simulate(
                    data, params, cases[name], model, duration=duration)
                comparison.DT = .001
                fine, fine_metrics = comparison.simulate(
                    data, params, cases[name], model, duration=duration)
                overlap = coarse.t <= fine.t.iloc[-1] + 1e-8
                interpolated = np.column_stack([
                    np.interp(coarse.t[overlap], fine.t, fine[column])
                    for column in state_columns])
                error = np.abs(coarse.loc[overlap, state_columns].to_numpy() - interpolated)
                result["step_refinement"].append(dict(
                    candidate=name, duration_s=duration, coarse=coarse_metrics, fine=fine_metrics,
                    max_abs_state_difference=dict(zip(state_columns, map(float, error.max(axis=0))))))

        comparison.DT = .002
        replay, _ = comparison.simulate(data, params, cases["baseline"], model,
                                         duration=1.1, recorded_command=True)
        axes = [Axis(data, axis) for axis in "xy"]
        servos = [axis.servo(model["delay"][index]) for index, axis in enumerate(axes)]
        result["identification_vs_causal_replay"] = []
        for index, axis in enumerate(axes):
            forcing = (model["bias"][index] * axis.T / axis.weight
                       - axis.T * axis.L / axis.I
                       * (model["matrix"][index][0] * servos[0][0]
                          + model["matrix"][index][1] * servos[1][0])
                       - axis.J / axis.I * servos[index][1])
            rate, angle = axis.integrate(forcing, model["damping"][index])
            predicted = np.column_stack([
                np.interp(replay.t + comparison.RELEASE, axis.t, value)
                for value in (angle, rate)])
            actual = replay[["angle_" + axis.axis, "rate_" + axis.axis]].to_numpy()
            error = actual - predicted
            result["identification_vs_causal_replay"].append(dict(
                axis=axis.axis,
                angle_max_abs_difference_deg=float(np.abs(error[:, 0]).max()),
                rate_max_abs_difference_dps=float(np.abs(error[:, 1]).max()),
                angle_rmse_difference_deg=float(np.sqrt(np.mean(error[:, 0] ** 2))),
                rate_rmse_difference_dps=float(np.sqrt(np.mean(error[:, 1] ** 2)))))
        return result
    finally:
        comparison.DT = original_dt


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=Path,
                        default=comparison.ROOT / "out/hover_compare/verification.json")
    args = parser.parse_args()
    # Validate the exact output file and every existing ancestor before writing.
    output = safe_output(args.out)
    data = comparison.load()
    params = comparison.load_vehicle_params(str(comparison.RUN / "settings/vehicle.yaml"))
    gains = comparison.load_gains(path=str(comparison.RUN / "settings/gains.yaml"))
    cases = {case["name"]: case for case in comparison.candidates(gains)}
    model = fixed_model(data)
    result = verify(data, params, cases, model)
    sources = [Path(__file__), Path(comparison.__file__),
               Path(__file__).with_name("hover_identification.py"),
               *[Path(value) for value in data.attrs["sources"].values()],
               comparison.RUN / "settings/gains.yaml",
               *[comparison.ROOT / "src/tvc_control/tvc_control/control" / name for name in
                 ("experimental.py", "attitude.py", "allocation.py", "pid.py", "lowpass.py",
                  "mathx.py", "params.py")],
               comparison.ROOT / "src/tvc_control/tvc_control/config.py"]
    result["source_sha256"] = {
        str(path.relative_to(comparison.ROOT)): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in sources}
    result["limitations"] = [
        "The release snapshot uses its bracketing measured samples; the strict-after-release "
        "mutation deliberately changes that initial condition.",
        "The controlled-snapshot check preserves the bracket and changes all later measured "
        "angles/rates. Recorded thrust and pilot commands remain common external inputs.",
        "Causal replay uses actuator velocity increments; identification approximates actuator "
        "acceleration with centred differences. Their discrepancy is reported.",
        "The model propagates two scalar lateral angles, omits axial motion after release, "
        "and does not validate altitude, lateral excursion or full 3D flight.",
        "Numerical consistency and causality checks do not establish physical model validity.",
    ]
    output.write_text(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False) + "\n",
                      encoding="utf-8", newline="\n")
    print("Controlled-snapshot causality:", result["future_poison"]["controlled_snapshot_passed"])
    for check in result["step_refinement"]:
        print(check["candidate"], check["duration_s"], "s: peak tilt, 2 ms / 1 ms:",
              round(check["coarse"]["peak_all"], 6), round(check["fine"]["peak_all"], 6))
    print("Wrote", output)


if __name__ == "__main__":
    main()
