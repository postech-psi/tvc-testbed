"""Test frame-only explanations against independent single-ring sweep records.

    python tools/analysis/gimbal_frame_validation.py

Reads five props-off standing/hanging sweeps. Does not contact hardware or
change settings. Fits a real, constant two-axis rotation with an unrestricted
complex response for each ring/frequency. That lets a ring have its own gain,
resonance and delay without attributing those to a mounting rotation.

The fixed-servo delay comparisons use each SAME sweep, fixture, ring and
frequency/time interval. Archived hover servo parameters are a reference
response shape, not a saved sweep configuration or independent validation.
"""

import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import sys

import numpy as np
import pandas as pd
from scipy.optimize import minimize_scalar
from scipy.signal import coherence, cont2discrete, csd, lfilter, welch
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src/tvc_control"))
from tvc_control.ros.px4_convert import frame_matrix, state_from_px4

SPECS = [
    ("standing_inner", "standing", "inner", "20261006_2332_gimbal_sweep_standing"),
    ("standing_outer", "standing", "outer", "20261006_2332_gimbal_sweep_standing"),
    ("hanging_inner", "hanging", "inner", "20261006_2345_gimbal_sweep_hanging"),
    ("hanging_outer12", "hanging", "outer", "20261006_2345_gimbal_sweep_hanging"),
    ("hanging_outer25", "hanging", "outer", "20261007_0013_gimbal_sweep_hanging_outer25"),
]
REFERENCE = ROOT / "logs/pi/20261006_192053_hover_01c/settings/vehicle.yaml"


def hold(times, values, query):
    indices = np.searchsorted(times, query, side="right") - 1
    return np.asarray(values)[np.clip(indices, 0, len(times) - 1)]


def read_sweep(spec, segment_s=4.0):
    name, fixture, ring, folder = spec
    directory = ROOT / "logs/pi" / folder
    source = directory / ("sweep_" + ring + ".csv")
    bridge = directory / ("bridge_" + ring + ".txt")
    bench = directory / ("bench_" + ring + ".txt")
    raw = pd.read_csv(source)
    raw = raw.loc[raw.t_s >= 0].copy()
    raw_time = raw.stamp_s.to_numpy(copy=True)
    raw_time -= raw_time[0]
    dt = float(np.median(np.diff(raw_time)))
    t = np.arange(0, raw_time[-1] + dt * .01, dt)
    command = hold(raw_time, raw[ring + "_cmd_deg"], t)
    rates = np.column_stack([np.interp(t, raw_time, raw["rate_" + axis + "_dps"])
                             for axis in "xyz"])
    command_time = hold(raw_time, raw.t_s, t)
    fs = 1 / dt
    n = round(segment_s * fs)
    options = dict(fs=fs, nperseg=n, noverlap=3 * n // 4, window="hann")
    f, pxx = welch(command, **options)
    response = np.column_stack([csd(command, rates[:, j], **options)[1] / pxx
                                for j in range(3)])
    coh = np.column_stack([coherence(command, rates[:, j], **options)[1]
                           for j in range(3)])
    bridge_text = bridge.read_text(encoding="utf-8")
    bench_text = bench.read_text(encoding="utf-8")
    mount = re.search(r"mounting ([-\d.]+) deg", bridge_text)
    heading = re.search(r"heading ([-\d.]+) deg", bridge_text)
    sweep = re.search(r"for ([\d.]+) s:.*sine ([\d.]+) deg at ([\d.]+) Hz to ([\d.]+) Hz", bench_text)
    duration, amplitude, f0, f1 = map(float, sweep.groups())
    meta = dict(name=name, fixture=fixture, ring=ring, source=str(source.relative_to(ROOT)),
                mounting_logged_deg=float(mount[1]) if mount else None,
                world_heading_logged_deg=float(heading[1]) if heading else None,
                settings_snapshot_present=(directory / "settings").exists(),
                duration_s=duration, commanded_amplitude_deg=amplitude,
                chirp_hz=[f0, f1], raw_samples=len(raw), resampled_samples=len(t),
                median_step_ms=dt * 1000,
                largest_raw_gap_ms=float(np.max(np.diff(raw_time)) * 1000),
                raw_gaps_over_15ms=int(np.sum(np.diff(raw_time) > .015)),
                resampling="command right-continuous ZOH; rate linear interpolation; uniform median sample interval")
    return dict(meta=meta, t=t, dt=dt, command=command, rates=rates,
                command_time=command_time, f=f, response=response, coherence=coh,
                sources=[source, bridge, bench])


def selected(sweep, band):
    """Require both lateral outputs coherent before inferring their direction."""
    return ((sweep["f"] >= band[0]) & (sweep["f"] <= band[1])
            & (np.min(sweep["coherence"][:, :2], axis=1) > .7))


def axis_direction(phi_deg, ring):
    phi = math.radians(phi_deg)
    return (np.array([math.sin(phi), math.cos(phi)]) if ring == "inner"
            else np.array([math.cos(phi), -math.sin(phi)]))


def rotation_error(sweep, phi_deg, band):
    use = selected(sweep, band)
    h = sweep["response"][use, :2]
    direction = axis_direction(phi_deg, sweep["meta"]["ring"])
    # Fit an independent complex scalar at EVERY frequency. A scalar contains
    # all common servo gain/phase; only the two-axis direction is being tested.
    projected = h @ direction
    orthogonal = h - projected[:, None] * direction
    ratio = np.sum(np.abs(orthogonal) ** 2, axis=1) / np.sum(np.abs(h) ** 2, axis=1)
    return dict(n=int(use.sum()),
                normalized_complex_rmse=float(np.sqrt(np.mean(ratio))) if len(ratio) else None,
                median_unexplained_energy_fraction=float(np.median(ratio)) if len(ratio) else None)


def fit_rotation(sweeps, band):
    if not any(selected(sweep, band).any() for sweep in sweeps):
        return dict(phi_deg=None, normalized_complex_rmse=None,
                    training_sweeps=[s["meta"]["name"] for s in sweeps], band_hz=list(band))
    def loss(phi):
        errors = [rotation_error(sweep, phi, band) for sweep in sweeps]
        return np.mean([e["normalized_complex_rmse"] ** 2 for e in errors if e["n"]])
    grid = np.linspace(-89, 89, 357)
    best = grid[np.argmin([loss(phi) for phi in grid])]
    fit = minimize_scalar(loss, bounds=(max(-89, best - 1), min(89, best + 1)), method="bounded")
    return dict(phi_deg=float(fit.x), normalized_complex_rmse=float(np.sqrt(fit.fun)),
                training_sweeps=[s["meta"]["name"] for s in sweeps], band_hz=list(band))


def summaries(sweep):
    own_index = 1 if sweep["meta"]["ring"] == "inner" else 0
    cross_index = 1 - own_index
    results = []
    for band in [(2, 5), (5, 9), (9, 14), (14, 18)]:
        # Both numerator and denominator must be coherent with the input.
        use = ((sweep["f"] >= band[0]) & (sweep["f"] <= band[1])
               & (np.min(sweep["coherence"][:, :2], axis=1) > .7))
        result = dict(band_hz=list(band), n=int(use.sum()))
        if use.any():
            h = sweep["response"][use]
            ratio = h[:, cross_index] / h[:, own_index]
            axial = h[:, 2] / h[:, own_index]
            result.update(cross_over_own_real_median=float(np.median(ratio.real)),
                          cross_over_own_imag_median=float(np.median(ratio.imag)),
                          cross_phase_relative_deg_median=float(np.median(np.degrees(np.angle(ratio)))),
                          cross_coherence_median=float(np.median(sweep["coherence"][use, cross_index])),
                          axial_over_own_magnitude_median=float(np.median(np.abs(axial))),
                          axial_coherence_median=float(np.median(sweep["coherence"][use, 2])))
        results.append(result)
    return results


def delay_checks(sweep, vehicle, band=(6, 16)):
    """Same record and same reference servo shape; no fixture substitution.

    Time fit permits independent signed real gains into x/y (no phase fudge).
    Spectral fit permits independent constant complex gains into x/y, which
    removes absolute phase as a nuisance but retains phase slope over frequency.
    Neither method measures loaded servo motion or directly identifies latency.
    """
    ring = sweep["meta"]["ring"]
    params = vehicle["gimbal"]["axes"][ring]
    wn = 2 * np.pi * params["natural_hz"]
    zeta = params["damping"]
    model_dt = .001
    model_time = np.arange(0, sweep["t"][-1] + model_dt, model_dt)
    numerator, denominator, _ = cont2discrete(([wn * wn, 0], [1, 2 * zeta * wn, wn * wn]), model_dt)
    f0, f1 = sweep["meta"]["chirp_hz"]
    instantaneous = f0 * (f1 / f0) ** (sweep["command_time"] / sweep["meta"]["duration_s"])
    keep_time = (instantaneous >= band[0]) & (instantaneous <= band[1])
    measured = sweep["rates"][keep_time, :2]
    measured = measured - measured.mean(axis=0)
    keep_frequency = selected(sweep, band)
    frequency = sweep["f"][keep_frequency]
    h = sweep["response"][keep_frequency, :2]
    s = 2j * np.pi * frequency
    reference = -s * wn ** 2 / (s * s + 2 * zeta * wn * s + wn * wn)

    def evaluate(delay):
        shifted = hold(sweep["t"], sweep["command"], model_time - delay)
        model_velocity = lfilter(numerator[0], denominator, shifted)
        velocity = np.interp(sweep["t"][keep_time], model_time, model_velocity)
        velocity -= velocity.mean()
        coefficients = velocity @ measured / (velocity @ velocity)
        predicted = velocity[:, None] * coefficients
        error = np.sqrt(np.sum((predicted - measured) ** 2) / np.sum(measured ** 2))
        model = reference * np.exp(-s * delay)
        complex_gain = np.conj(model) @ h / (np.conj(model) @ model)
        spectral_error = np.sqrt(np.sum(np.abs(h - model[:, None] * complex_gain) ** 2)
                                 / np.sum(np.abs(h) ** 2))
        return dict(delay_ms=float(delay * 1000), time_normalized_rmse=float(error),
                    spectral_normalized_rmse=float(spectral_error),
                    time_fitted_xy_gain=coefficients.tolist())

    tested = [evaluate(delay) for delay in [.04, .171, .205]]
    grid = [evaluate(float(delay)) for delay in np.arange(0, .2501, .002)]
    return dict(band_hz=list(band), same_record=True,
                time_model_step_s=model_dt,
                reference_servo_natural_hz=params["natural_hz"], reference_servo_damping=zeta,
                time_samples=int(keep_time.sum()), frequency_bins=int(keep_frequency.sum()),
                fixed_delay_comparison=tested,
                best_grid_time=min(grid, key=lambda row: row["time_normalized_rmse"]),
                best_grid_spectral=min(grid, key=lambda row: row["spectral_normalized_rmse"]))


def frame_checks():
    body = frame_matrix(math.radians(-150))
    rate_input = (0.2, -.5, .13)
    rates = []
    for heading in [-150, -30, 0, 70, 175]:
        state = state_from_px4((1, 0, 0, 0), rate_input, (0, 0, 0), (0, 0, 0),
                               False, body, frame_matrix(math.radians(heading)))
        rates.append(state[3])
    return dict(body_rotation_determinant=float(np.linalg.det(body)),
                orthogonality_max_error=float(np.max(np.abs(body @ body.T - np.eye(3)))),
                changing_only_world_heading_rate_max_difference=float(np.max(np.ptp(rates, axis=0))),
                conclusion="World heading does not enter the body-rate conversion. A mounting change rotates all rates equally without adding frequency-dependent phase.")


def synthetic_check():
    """Recover a known real rotation with unrelated complex ring responses."""
    frequency = np.arange(2, 18, .25)
    sweeps = []
    truth = 27.5
    for ring in ["inner", "outer"]:
        direction = axis_direction(truth, ring)
        response = ((1 + .1 * frequency)
                    * np.exp(1j * frequency * (.3 if ring == "inner" else -.5)))
        sweeps.append(dict(meta=dict(ring=ring, name=ring), f=frequency,
                           response=response[:, None] * direction,
                           coherence=np.ones((len(frequency), 2))))
    fit = fit_rotation(sweeps, (5, 9))
    passed = (abs(fit["phi_deg"] - truth) < 1e-5
              and fit["normalized_complex_rmse"] < 1e-6)
    if not passed:
        raise AssertionError("Synthetic constant-rotation recovery failed")
    return dict(passed=passed, true_rotation_deg=truth, fitted_rotation_deg=fit["phi_deg"],
                normalized_complex_rmse=fit["normalized_complex_rmse"],
                independent_complex_phase_per_ring=True)


def make_plot(sweeps, phi_deg, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    if any(font.name == "Malgun Gothic" for font in font_manager.fontManager.ttflist):
        plt.rcParams["font.family"] = "Malgun Gothic"
    plt.rcParams["axes.unicode_minus"] = False
    plt.rcParams.update({"font.size": 11, "axes.spines.top": False,
                         "axes.spines.right": False})
    fig, axes = plt.subplots(2, 2, figsize=(12, 8), sharex=True, layout="constrained")
    fig.suptitle("짐벌 한 축만 움직인 기록: 좌표 방향 차이만으로 설명되는가?\n"
                 f"바닥 시험 5–9 Hz에서 구한 방향 {phi_deg:.1f}°를 다른 구간에도 그대로 적용",
                 fontsize=16)
    styles = {
        "standing_inner": ("바닥 · 내측", "#616b78", "o"),
        "standing_outer": ("바닥 · 외측", "#616b78", "o"),
        "hanging_inner": ("매달림 · 내측", "#2464a5", "s"),
        "hanging_outer12": ("매달림 · 외측 ±1.2°", "#388865", "^"),
        "hanging_outer25": ("매달림 · 외측 ±2.5°", "#c46529", "s"),
    }
    for sweep in sweeps:
        ring = sweep["meta"]["ring"]
        column = 0 if ring == "inner" else 1
        own = 1 if ring == "inner" else 0
        cross = 1 - own
        keep = selected(sweep, (2, 18))
        h = sweep["response"][keep, :2]
        frequency = sweep["f"][keep]
        ratio = h[:, cross] / h[:, own]
        # A common positive rotation predicts opposite response signs for the
        # outer ring. Match that sign so the frame-only phase target is zero.
        phase = np.degrees(np.angle(ratio if ring == "inner" else -ratio))
        direction = axis_direction(phi_deg, ring)
        residual = h - (h @ direction)[:, None] * direction
        unexplained = np.sqrt(np.sum(np.abs(residual) ** 2, axis=1)
                              / np.sum(np.abs(h) ** 2, axis=1))
        label, color, marker = styles[sweep["meta"]["name"]]
        axes[0, column].plot(frequency, phase, linestyle="none", marker=marker,
                             color=color, ms=4, label=label)
        axes[1, column].plot(frequency, unexplained, linestyle="none", marker=marker,
                             color=color, ms=4, label=label)
    for column, ring in enumerate(["내측 링", "외측 링"]):
        axes[0, column].set_title(ring + "만 움직임")
        axes[0, column].axhline(0, color="#a5aab0", lw=1)
        axes[0, column].set_ylim(-185, 185)
        axes[0, column].set_yticks([-180, -90, 0, 90, 180])
        axes[0, column].legend(fontsize=9, loc="lower left")
        axes[1, column].set_ylim(-.03, 1.03)
        axes[1, column].set_xlabel("짐벌을 움직인 빈도 (Hz = 초당 반복 횟수)")
        for row in [0, 1]:
            axes[row, column].set_xlim(1.5, 18.5)
            axes[row, column].grid(axis="y", color="#e8ebed")
            axes[row, column].axvspan(5, 9, color="#b4bbc2", alpha=.13)
    axes[0, 0].set_ylabel("두 몸체 축 사이 위상 차이 (도)\n방향 부호를 맞춘 뒤 비교")
    axes[1, 0].set_ylabel("고정 방향으로 설명되지 않는 비율\n0 = 모두 설명됨")
    axes[0, 0].text(.02, .97, "좌표 방향 차이만 있다면 모든 점이 0° 부근",
                    transform=axes[0, 0].transAxes, va="top", fontsize=9)
    fig.supxlabel("두 축 모두 입력과의 일관성(코히어런스) > 0.7인 점만 표시  ·  "
                  "회색 띠: 방향을 맞춘 구간  ·  추정 방향은 장착각 측정값이 아님", fontsize=9)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def safe_output(path):
    path = Path(path).absolute()
    if not path.resolve().is_relative_to((ROOT / "out").resolve()):
        raise ValueError("output must be inside repository out/")
    for entry in [path, *path.parents]:
        if entry.exists() and (entry.is_symlink() or getattr(entry, "is_junction", lambda: False)()):
            raise ValueError("output must not traverse a link or junction")
    path.parent.mkdir(parents=True, exist_ok=True)
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=Path, default=ROOT / "out/frame_validation/sweeps.json")
    parser.add_argument("--segment-s", type=float, default=4.0)
    args = parser.parse_args()
    sweeps = [read_sweep(spec, args.segment_s) for spec in SPECS]
    vehicle = yaml.safe_load(REFERENCE.read_text(encoding="utf-8"))
    training = [s for s in sweeps if s["meta"]["fixture"] == "standing"]
    rotation = fit_rotation(training, (5, 9))
    by_sweep = []
    for sweep in sweeps:
        use = (sweep["f"] >= 2) & (sweep["f"] <= 18)
        by_sweep.append(dict(
            metadata=sweep["meta"], ratio_summary=summaries(sweep),
            rotation_validation=[dict(band_hz=list(band), **rotation_error(sweep, rotation["phi_deg"], band))
                                 for band in [(2, 5), (5, 9), (9, 14), (14, 18)]],
            independently_fitted_directions=[fit_rotation([sweep], band)
                                             for band in [(2, 5), (5, 9), (9, 14), (14, 18)]],
            delay_checks=delay_checks(sweep, vehicle),
            spectrum=dict(frequency_hz=sweep["f"][use].tolist(),
                          response_xy_z_real=sweep["response"][use].real.tolist(),
                          response_xy_z_imag=sweep["response"][use].imag.tolist(),
                          coherence_xy_z=sweep["coherence"][use].tolist())))
    source_paths = [path for sweep in sweeps for path in sweep["sources"]]
    source_paths += [REFERENCE, Path(__file__), ROOT / "src/tvc_control/tvc_control/ros/px4_convert.py",
                     ROOT / "src/tvc_control/tvc_control/ros/bench_command.py"]
    result = dict(
        method="Independent single-ring props-off sweep analysis; no hover trajectory fit or hardware contact.",
        spectral_method=dict(segment_s=args.segment_s, overlap_fraction=.75, window="hann",
                             vector_bin_gate="both x and y input-output coherence > 0.7"),
        rotation_training=rotation, frame_software_checks=frame_checks(),
        synthetic_rotation_check=synthetic_check(), sweeps=by_sweep,
        model_reference=str(REFERENCE.relative_to(ROOT)),
        sha256={str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest()
                for path in source_paths},
        interpretation_limits=[
            "Sweep folders lack full settings snapshots. Mounting/heading are read from their bridge logs; reference servo parameters come from the later hover archive.",
            "A constant frame rotation requires frequency-independent real cross/own ratios, with opposite signs for orthogonal axes; arbitrary scalar servo gain/phase cancels from those ratios.",
            "Inertia cross terms alone produce same-sign cross responses for separately aligned moments; support/structural dynamics and mixtures can break that simple inference.",
            "Fixture and frequency dependence reject a frame-only explanation without determining how much constant mounting error is present.",
            "Standing low-frequency direction cannot calibrate the mounting; leg restraint has its own directional mechanics.",
            "Same-record delay comparisons test a fixed props-off servo model shape. They do not prove an actuator delay under thrust or validate the hover long-delay surrogate.",
            "Raw time fits remain poor for many sweeps, and time/spectral delay rankings can differ; this analysis does not establish one universal actuator latency.",
            "The CSV logs the latest issued command beside a sensor-state timestamp, not measured actuator angle or actual PWM-edge time; inferred phase contains that timestamp convention.",
            "Chirp spectra are finite-window estimates with correlated bins, not independent confidence intervals; repeat using --segment-s 2 or 6 as a sensitivity check.",
            "Actual ring angle is unmeasured. Sensor alignment, structural response, inertia, motion-estimator filtering and fixtures remain partly confounded.",
        ])
    output = safe_output(args.out)
    output.write_text(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False) + "\n",
                      encoding="utf-8", newline="\n")
    plot_path = safe_output(output.with_suffix(".png"))
    make_plot(sweeps, rotation["phi_deg"], plot_path)
    print("Wrote", output)
    print("Standing 5-9 Hz fitted direction:", rotation)
    for row in by_sweep:
        print(row["metadata"]["name"], "delay comparison:", row["delay_checks"]["fixed_delay_comparison"])


if __name__ == "__main__":
    main()
