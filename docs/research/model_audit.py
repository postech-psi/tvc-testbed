"""Reproduce the model-derived quantities in the research feasibility review.

Run from the checkout with its normal requirements installed:
    python docs/research/model_audit.py > docs/research/model_audit.json
    python docs/research/model_audit.py --figure docs/research/authority.png

This is a model inspection, not a hardware characterization or safety certificate.
"""
import json
import hashlib
import argparse
import math
from pathlib import Path
import subprocess
import sys

import numpy as np
import scipy
from scipy.optimize import minimize

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src/tvc_control"))
from tvc_control.config import load, load_vehicle_params
from tvc_control.control.allocation import allocate, roll_limits
from tvc_control.control.mathx import thrust_axis


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--figure", type=Path, help="Optional static authority plot")
    args = parser.parse_args()
    vehicle = load()
    p = load_vehicle_params()
    surface = p.surface
    weight = p.m * p.g
    # Maximize fitted thrust subject to zero net axial reaction torque.
    # Multiple local solves are evidence about this fit, not a global certificate.
    candidates = []
    for a in (-0.5, 0.0, 0.5, 1.0):
        for b in (-0.5, 0.0, 0.5, 1.0):
            result = minimize(
                lambda u: -surface.forward_norm(*u)[0], (a, b),
                method="SLSQP", bounds=[(-1.0, 1.0)] * 2,
                constraints={"type": "eq",
                             "fun": lambda u: surface.forward_norm(*u)[1]},
                options={"ftol": 1e-11, "maxiter": 300},
            )
            if result.success and abs(surface.forward_norm(*result.x)[1]) < 1e-7:
                candidates.append(result)
    if not candidates:
        raise RuntimeError("No feasible zero-torque thrust candidate found")
    best = min(candidates, key=lambda r: r.fun)
    balanced_max = -float(best.fun)

    # Rank of the static wrench differential in physical coordinates
    # v = (T, Q, delta_inner, delta_outer), about an upright centered hover.
    # Units differ between rows; do not interpret these singular values as an
    # actuator condition number or a normalized control-authority margin.
    def wrench(v):
        T, Q, inner, outer = v
        axis = np.asarray(thrust_axis((inner, outer)))
        force = T * axis
        moment = np.cross(np.array([p.dx, p.dy, -p.L]), force) + Q * axis
        return np.concatenate((force, moment))

    v0 = np.array([weight, 0.0, 0.0, 0.0])
    jacobian = np.column_stack([
        (wrench(v0 + np.eye(4)[i] * 1e-6)
         - wrench(v0 - np.eye(4)[i] * 1e-6)) / 2e-6
        for i in range(4)
    ])

    command_probes = []
    for T, Q in ((weight, 0.0), (17.4, 0.0), (p.T_max, 0.0)):
        command = allocate((0.0, 0.0, Q), T, p)
        pwm_a = surface.pwm_min + command.u_a * (surface.pwm_max - surface.pwm_min)
        pwm_b = surface.pwm_min + command.u_b * (surface.pwm_max - surface.pwm_min)
        actual = surface.forward_norm(surface._norm(pwm_a), surface._norm(pwm_b))
        command_probes.append({
            "requested_T_N": T, "requested_Q_Nm": Q,
            "allocation_T_N": command.T_cmd, "allocation_Q_Nm": command.tau_p,
            "motor_command_implied_T_N": actual[0],
            "motor_command_implied_Q_Nm": actual[1],
        })

    report = {
        "evidence": "Configured-model calculations only; not hardware measurements",
        "base_commit": subprocess.check_output(
            ["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(),
        "vehicle_yaml_sha256": hashlib.sha256((
            ROOT / "src/tvc_control/tvc_control/settings/vehicle.yaml"
        ).read_bytes()).hexdigest(),
        "python_version": sys.version.split()[0],
        "numpy_version": np.__version__, "scipy_version": scipy.__version__,
        "mass_kg": p.m, "weight_N": weight, "configured_T_max_N": p.T_max,
        "nominal_thrust_to_weight": p.T_max / weight,
        "hover_fraction_of_configured_T_max": weight / p.T_max,
        "ideal_vertical_acceleration_headroom_m_s2": p.T_max / p.m - p.g,
        "uniform_thrust_effectiveness_floor_for_ideal_hover": weight / p.T_max,
        "zero_axial_torque_fit_max_T_N": balanced_max,
        "zero_axial_torque_fit_max_solver": "16-start local SLSQP; not global proof",
        "zero_axial_torque_fit_max_normalized_ab": best.x.tolist(),
        "hover_axial_torque_limits_Nm": list(roll_limits(weight, p)),
        "hover_symmetric_axial_torque_Nm": surface.max_torque_at(weight),
        "nominal_single_axis_gimbal_moments_at_hover_Nm": {
            "inner_positive": weight * p.L * math.sin(p.delta_max[0]),
            "outer_positive": weight * p.L * math.sin(p.delta_max[1]),
        },
        "static_wrench_jacobian_rank": int(np.linalg.matrix_rank(jacobian)),
        "static_wrench_jacobian_rows_Fxyz_Mxyz_columns_T_Q_dinner_douter": jacobian.tolist(),
        "delay_phase_lag_degrees": {
            str(f): 360.0 * f * p.gimbal_deadtime_s for f in (2, 5, 10)
        },
        "motor_first_order_cutoff_Hz": 1.0 / (2 * math.pi * vehicle.motor_dynamics["tau_s"]),
        "plus_20pct_mass_ideal_thrust_to_weight": p.T_max / (1.2 * weight),
        "plus_20pct_mass_and_10pct_thrust_loss_ideal_ratio": 0.9 * p.T_max / (1.2 * weight),
        "command_vs_forward_model_probes": command_probes,
    }
    if args.figure:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        a, b = np.meshgrid(np.linspace(-1, 1, 321), np.linspace(-1, 1, 321))
        thrust, torque = surface.forward_norm(a, b)
        fig, ax = plt.subplots(figsize=(9, 5.4), layout="constrained")
        ax.scatter(thrust.ravel(), torque.ravel(), s=0.15, color="#b6cbdc",
                   rasterized=True, label="Fitted motor-command grid")
        ax.axhline(0, color="#485668", lw=1)
        ax.axvline(weight, color="#007f73", lw=1.6, ls="--",
                   label=f"Nominal hover: {weight:.2f} N")
        qlo, qhi = roll_limits(weight, p)
        ax.plot([weight, weight], [qlo, qhi], color="#007f73", lw=5,
                label="Allocator interval at hover")
        ax.scatter([balanced_max], [0], color="#b14e1f", s=45, zorder=5)
        ax.annotate(f"Zero-Q maximum candidate: {balanced_max:.2f} N",
                    (balanced_max, 0), (7.3, -0.15),
                    arrowprops={"arrowstyle": "->", "color": "#b14e1f"},
                    color="#893a15", fontsize=10)
        ax.axvline(p.T_max, color="#b14e1f", lw=1.3, ls=":",
                   label=f"Configured thrust ceiling: {p.T_max:.2f} N")
        ax.set(xlabel="Total thrust T [N]", ylabel="Axial reaction torque Q [N m]",
               xlim=(-0.4, 18.4), ylim=(-0.20, 0.21))
        ax.set_title("Coupled coaxial motor authority\nConfigured polynomial fit; not new hardware measurements",
                     loc="left", fontsize=13)
        ax.grid(alpha=0.2)
        ax.legend(loc="upper left", fontsize=9, framealpha=0.94)
        args.figure.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(args.figure, dpi=180)
        plt.close(fig)
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
