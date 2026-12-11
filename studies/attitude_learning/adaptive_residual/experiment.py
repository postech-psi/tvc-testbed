"""Fit on November 6, evaluate on November 15, then run matched model trials."""

import argparse
from concurrent.futures import ProcessPoolExecutor
import hashlib
import itertools
import json
from pathlib import Path
import sys

import numpy as np
import pandas as pd
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
PACKAGE = ROOT / "src/tvc_control"
SETTINGS = PACKAGE / "tvc_control/settings"
sys.path.insert(0, str(PACKAGE))

from tvc_control.config import load, load_flight, load_gains, load_vehicle_params
from tvc_control.control.attitude_candidates import CandidateSettings

from .flight_data import Segment, predict, replay_recording
from .models import FILTERED_ADAPTIVE, METHODS, SIGNALS, Compensation, basis_from_training, fit_residual


def checksum(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def file_receipts(paths):
    receipts = {}
    for path in paths:
        resolved = path.resolve(strict=True)
        if path.is_symlink() or not resolved.is_relative_to(ROOT):
            raise ValueError(f"Input outside the repository: {path}")
        receipts[path.relative_to(ROOT).as_posix()] = checksum(path)
    return receipts


def setup():
    config = yaml.safe_load((HERE / "settings.yaml").read_text(encoding="utf-8"))
    names = [name for role in ("train", "validation", "test") for name in config[role]]
    if len(names) != len(set(names)):
        raise ValueError("Each recording must have one role")
    recordings = {role: [ROOT / "logs/pi" / name / "controller.csv" for name in config[role]]
                  for role in ("train", "validation", "test")}
    flight = load_flight(SETTINGS / "flight.yaml")
    candidate = CandidateSettings(**flight["attitude_candidates"])
    return config, recordings, flight, candidate


def archive_segments(path, segments):
    lengths = np.array([len(s.time) for s in segments])
    offsets = np.r_[0, np.cumsum(lengths)]
    np.savez_compressed(path, offsets=offsets, names=[s.flight for s in segments],
                        **{name: np.concatenate([getattr(s, name) for s in segments])
                           for name in ("time", "rate", "nominal", "raw")})


def load_segments(path):
    with np.load(path, allow_pickle=False) as data:
        spans = zip(data["offsets"][:-1], data["offsets"][1:], data["names"])
        arrays = [data[name] for name in ("time", "rate", "nominal", "raw")]
        return [Segment(str(name), *(values[start:stop].copy() for values in arrays))
                for start, stop, name in spans]


def replay_splits(config, recordings, candidate, params, output, receipt):
    digest = hashlib.sha256(json.dumps(receipt, sort_keys=True).encode()).hexdigest()
    result = {}
    for role, paths in recordings.items():
        cache = output / f"{role}_{digest[:12]}.npz"
        if cache.exists():
            segments = load_segments(cache)
        else:
            segments = []
            for path in paths:
                print(f"Replaying {role}: {path.parent.name}", flush=True)
                segments.extend(replay_recording(path, params, candidate, config["motor_limit"],
                                                 config["replay"]))
            if not segments:
                raise ValueError(f"No eligible samples for {role}")
            archive_segments(cache, segments)
        result[role] = segments
        print(f"{role}: {len({s.flight for s in segments})} arms, "
              f"{sum(s.time[-1]-s.time[0] for s in segments):.1f} s eligible", flush=True)
    return result


def target_blocks(segments, block_s):
    values, flights = [], []
    for segment in segments:
        target = segment.block_average(segment.residual, block_s)
        values.append(target)
        flights.extend([segment.flight] * len(target))
    return np.concatenate(values), np.asarray(flights)


def design_blocks(model, segments, block_s):
    return np.concatenate([s.block_average(model.basis(s.raw[:-1]), block_s) for s in segments])


def flight_rmse(error, flights):
    """Equal flight weight. A long recording contributes the same as a short one."""
    mse = [float(np.mean(error[flights == flight]**2)) for flight in np.unique(flights)]
    return float(np.sqrt(np.mean(mse)))


def replay_prediction(estimator, segments, block_s):
    return np.concatenate([s.block_average(predict(s, estimator), block_s) for s in segments])


def fit_study(config, candidate, splits):
    training, validation = splits["train"], splits["validation"]
    learn, width = config["learner"], config["replay"]["block_s"]
    y, flights = target_blocks(training, width)
    y_val, f_val = target_blocks(validation, width)
    _, idx, counts = np.unique(flights, return_inverse=True, return_counts=True)
    sample_weight = float(len(flights)) / (len(counts) * counts[idx])
    raw = np.concatenate([s.raw[:-1] for s in training])
    bias = np.average(y, axis=0, weights=sample_weight)

    choices, selected = [], None
    for count in (0, learn["kernel_centres"]):
        basis = basis_from_training(raw, count, learn["feature_clip"])
        design = design_blocks(basis, training, width)
        # Use causal clipped estimates in validation, exactly as in feedback.
        for ridge in learn["ridge"]:
            fit = fit_residual(basis, design, y, sample_weight, ridge)
            estimator = Compensation("LQR + frozen residual", candidate, learn, fit=fit)
            predicted = replay_prediction(estimator, validation, width)
            error = flight_rmse(predicted - y_val, f_val)
            choices.append(dict(method="LQR + frozen residual", centres=count, ridge=ridge,
                                validation_rmse_rad_s2=error))
            if selected is None or error < selected[0]:
                selected = error, fit, ridge
    _, fit, ridge = selected

    online = {}
    for method in ("LQR + adaptive bias", "LQR + adaptive residual"):
        best = None
        for memory, strength in itertools.product(learn["memory_s"], learn["online_prior_strength"]):
            choice = dict(memory_s=memory, strength=strength)
            estimator = Compensation(method, candidate, learn, fit=fit, bias=bias, online=choice)
            predicted = replay_prediction(estimator, validation, width)
            error = flight_rmse(predicted - y_val, f_val)
            choices.append(dict(method=method, **choice, validation_rmse_rad_s2=error))
            if best is None or error < best[0]:
                best = error, choice
        online[method] = best[1]
    # The filtered candidate inherits the same fitted head and adaptation settings.
    # Its low-pass corner comes from the existing ESO bandwidth.
    online[FILTERED_ADAPTIVE] = online["LQR + adaptive residual"]
    return fit, bias, online, ridge, choices


def evaluate_replay(config, candidate, splits, fit, bias, online, output):
    width = config["replay"]["block_s"]
    records, blocks = [], []
    for split in ("validation", "test"):
        segments = splits[split]
        target, flight_ids = target_blocks(segments, width)
        for method in METHODS:
            est = Compensation(method, candidate, config["learner"], fit=fit, bias=bias,
                               online=online.get(method))
            forecast = replay_prediction(est, segments, width)
            for flight in np.unique(flight_ids):
                mask = flight_ids == flight
                err = forecast[mask] - target[mask]
                records.append(dict(split=split, flight=flight, method=method, blocks=int(mask.sum()),
                                    rmse_rad_s2=float(np.sqrt(np.mean(err**2))),
                                    x_rmse_rad_s2=float(np.sqrt(np.mean(err[:, 0]**2))),
                                    y_rmse_rad_s2=float(np.sqrt(np.mean(err[:, 1]**2)))))
            blocks.append(pd.DataFrame(dict(split=split, flight=flight_ids, method=method,
                                           residual_x=target[:, 0], residual_y=target[:, 1],
                                           predicted_x=forecast[:, 0], predicted_y=forecast[:, 1])))
    df = pd.DataFrame(records)
    df.to_csv(output / "flight_prediction.csv", index=False)
    pd.concat(blocks, ignore_index=True).to_csv(output / "flight_blocks.csv", index=False)
    summary = (df.assign(mse=df.rmse_rad_s2**2).groupby(["split", "method"]).mse.mean()
               .pow(0.5).rename("rmse_rad_s2").reset_index())
    summary.to_csv(output / "prediction_summary.csv", index=False)
    print(summary.to_string(index=False), flush=True)


def evaluate_simulation(config, fit, bias, online, output, workers, quick):
    from .recovery import scenarios, run_case

    scenarios = scenarios(config["simulation"])
    scenarios = scenarios[:1] if quick else scenarios
    pairs = list(itertools.product(scenarios, METHODS))
    jobs = [(case, method, config, fit, bias, online.get(method), SETTINGS) for case, method in pairs]
    results = []
    traces = output / "traces"
    traces.mkdir(exist_ok=True)
    with ProcessPoolExecutor(max_workers=workers) as pool:
        for metrics, samples in pool.map(run_case, jobs):
            results.append(metrics)
            safe_name = METHODS.index(metrics["method"])
            samples.to_csv(traces / f"{metrics['case']}_{safe_name}.csv", index=False)
            print(f"{metrics['case']}: {metrics['method']} | {metrics['stop']}", flush=True)
    pd.DataFrame(results).to_csv(output / "recovery_metrics.csv", index=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path,
                        default=ROOT / "out" / "attitude_learning" / "adaptive_residual_20261118_settled")
    parser.add_argument("--replay-only", action="store_true")
    parser.add_argument("--quick", action="store_true", help="Run just the first simulation condition.")
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    output = args.out.resolve()
    if not output.is_relative_to(ROOT / "out"):
        raise ValueError("Use a destination under the repository's out directory")
    output.mkdir(parents=True, exist_ok=True)
    if (output / "provenance.json").exists():
        raise ValueError("This destination contains a result. Choose a fresh --out directory.")
    config, recordings, _, candidate = setup()
    params = load_vehicle_params(SETTINGS / "vehicle.yaml")
    active_sources = [SETTINGS / name for name in ("flight.yaml", "vehicle.yaml", "gains.yaml")]
    package = PACKAGE / "tvc_control"
    active_sources += [package / "config.py"]
    active_sources += sorted(
        [path for folder in ("control", "physics") for path in (package / folder).glob("*.py")]
    )
    study_sources = [HERE / name for name in
                     ("experiment.py", "flight_data.py", "models.py", "recovery.py", "settings.yaml")]
    sources = file_receipts(active_sources + study_sources)
    logs = file_receipts([path for paths in recordings.values() for path in paths])
    receipt = dict(sources=sources, logs=logs, settings=config, features=SIGNALS)
    splits = replay_splits(config, recordings, candidate, params, output, receipt)
    fit, bias, online, ridge, choices = fit_study(config, candidate, splits)
    pd.DataFrame(choices).to_csv(output / "validation_selection.csv", index=False)
    np.savez_compressed(output / "trained_model.npz", centre=fit.centre, scale=fit.scale,
                        centres=fit.centres, length_scale=fit.length_scale, clip=fit.clip,
                        weights=fit.weights, bias=bias)
    receipt.update(selected=dict(centres=len(fit.centres), ridge=ridge, online=online),
                   segments={role: [dict(flight=s.flight, begin_stamp_s=float(s.time[0]),
                                         end_stamp_s=float(s.time[-1]), samples=len(s.time))
                                   for s in part] for role, part in splits.items()},
                   simulation="skipped" if args.replay_only else ("one_case" if args.quick else "full"))
    (output / "provenance.json").write_text(json.dumps(receipt, indent=2), encoding="utf-8", newline="\n")
    evaluate_replay(config, candidate, splits, fit, bias, online, output)
    if not args.replay_only:
        evaluate_simulation(config, fit, bias, online, output, args.workers, args.quick)
    if file_receipts(active_sources + study_sources) != sources:
        raise RuntimeError("A source file changed during the study. Run again with one stable snapshot.")


if __name__ == "__main__":
    main()
