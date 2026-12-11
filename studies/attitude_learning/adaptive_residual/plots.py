"""Plot the recorded residual forecast and matched closed-loop outcomes."""

import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import FixedLocator, FormatStrFormatter, NullLocator
import numpy as np
import pandas as pd

from .experiment import ROOT
from .models import FILTERED_ADAPTIVE, FILTERED_FROZEN, METHODS


LABELS = (
    "LQR only", "ESO", "Adaptive bias", "Frozen residual", "Adaptive residual",
    "Frozen residual + ESO", "Filtered adaptive + ESO", "Filtered frozen + ESO",
)
COLORS = {METHODS[1]: "#2b3b55", FILTERED_ADAPTIVE: "#0b6fa4", FILTERED_FROZEN: "#087f6a"}


def summarize(recovery, prediction):
    paired = recovery.pivot(index="case", columns="method", values="xy_peak_m")
    table = recovery.groupby("method").agg(
        completed=("completed", "sum"),
        calm_before_load=("precondition", "sum"),
        returned_to_band=("recovered_in_band", "sum"),
        trial_passes=("contained_and_recovered", "sum"),
        median_peak_xy_m=("xy_peak_m", "median"),
        median_xy_rms_m=("xy_rms_m", "median"),
        median_gimbal_limit_after_s=("gimbal_limit_after_s", "median"),
        median_desktop_update_p99_ms=("desktop_update_p99_ms", "median"),
    )
    table["peak_xy_change_m"] = paired.sub(paired[METHODS[1]], axis=0).median()
    return table.join(prediction.set_index("method")).reindex(METHODS)


def comparison(output):
    recovery = pd.read_csv(output / "recovery_metrics.csv")
    forecast = pd.read_csv(output / "flight_prediction.csv").query("split == 'test'")
    prediction = pd.read_csv(output / "prediction_summary.csv").query("split == 'test'").drop(columns="split")
    summary = summarize(recovery, prediction)
    summary.to_csv(output / "comparison_summary.csv")
    paired = recovery.pivot(index="case", columns="method", values="xy_peak_m")
    limit = recovery.pivot(index="case", columns="method", values="gimbal_limit_after_s")
    forecasts = forecast.pivot(index="flight", columns="method", values="rmse_rad_s2")
    inputs = (
        (forecasts, summary.rmse_rad_s2),
        (limit, summary.median_gimbal_limit_after_s),
        (paired.sub(paired[METHODS[1]], axis=0), summary.peak_xy_change_m),
    )
    with plt.rc_context({"font.family": "DejaVu Sans", "font.size": 10, "text.color": "black",
                         "axes.labelcolor": "black", "xtick.color": "black", "ytick.color": "black",
                         "axes.spines.top": False, "axes.spines.right": False}):
        fig, axes = plt.subplots(1, 3, sharey=True, figsize=(13.3, 5.1), layout="constrained")
        for ax, (points, aggregate) in zip(axes, inputs):
            ax.grid(axis="x", color="#dce1e6", linewidth=.7)
            ax.set_axisbelow(True)
            ax.set_yticks(range(len(METHODS)), LABELS)
            ax.set_ylim(len(METHODS) - .45, -.55)
            ax.tick_params(axis="y", length=0, pad=8)
            for i, method in enumerate(METHODS):
                color = COLORS.get(method, "#627185")
                y = i + np.linspace(-.14, .14, len(points))
                ax.scatter(points[method], y, facecolors="none", edgecolors=color, alpha=.42,
                           linewidths=.8, s=19, zorder=2)
                ax.scatter(aggregate[method], i, color=color, marker="D", edgecolors="white",
                           linewidths=.6, s=52, zorder=3)
        axes[0].set_title("15 Nov flight logs", loc="left", weight="bold")
        axes[0].set_xlabel("Residual forecast RMSE (rad/s², log scale)\n4 arms and equal-arm score")
        axes[0].set_xscale("log")
        axes[0].set_xlim(.228, 1.97)
        axes[0].xaxis.set_major_locator(FixedLocator((.25, .35, .5, .8, 1.2, 1.8)))
        axes[0].xaxis.set_major_formatter(FormatStrFormatter("%g"))
        axes[0].xaxis.set_minor_locator(NullLocator())
        axes[0].axvline(summary.rmse_rad_s2[METHODS[1]], linestyle="--", color="#607087", linewidth=.8)
        axes[1].set_title("Simulated gimbal limits", loc="left", weight="bold")
        axes[1].set_xlabel("Time at gimbal limit after pulse onset (s)\n16 trials and median")
        axes[1].set_xlim(-.24, 6.75)
        axes[1].set_xticks(range(7))
        axes[2].set_title("Simulated XY excursion", loc="left", weight="bold")
        axes[2].set_xlabel("Paired peak XY change vs ESO (m, symlog)\nNegative is closer to the target")
        axes[2].set_xscale("symlog", linthresh=.10)
        axes[2].set_xlim(min(-.15, 1.15 * inputs[2][0].min().min()), 1.25 * inputs[2][0].max().max())
        axes[2].xaxis.set_major_locator(FixedLocator((-1., -.1, 0., .1, 1., 10.)))
        axes[2].xaxis.set_major_formatter(FormatStrFormatter("%g"))
        axes[2].axvline(0., linestyle="--", color="#607087", linewidth=.8)
        fig.suptitle("TVC hover with the same delay-aware LQR", fontsize=16, weight="bold")
        fig.savefig(output / "comparison.png", dpi=240, facecolor="white")
        plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    output = parser.parse_args().output.resolve(strict=True)
    if not output.is_relative_to(ROOT / "out"):
        raise ValueError("Use a completed study directory under the repository's out directory")
    comparison(output)


if __name__ == "__main__":
    main()
