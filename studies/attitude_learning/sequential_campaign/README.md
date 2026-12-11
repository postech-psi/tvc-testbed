# Sequential A–E research campaign — 2026-11-14

Start with [REPORT.md](REPORT.md) and the [gallery](../../../out/attitude_learning/sequential_campaign_20261114/index.html). This folder owns the new offline campaign requested after the Linsen/Spannagl comparison. No node, deployment, actuator command or production setting is added.

[Continuous recovery, tracking, and changing mass](CONTINUOUS_RECOVERY.md) records the braking walkthrough simulation, sequential disturbances, trajectory comparison, and software-label versus changing-plant mass study.

[Adaptive and predictive control on the TVC testbed](ADVANCED_TVC.md) records the L1, GP-MPC, adaptive NMPC, and differentiable policy experiments and the prospective matched hardware comparison.

| File | Owns |
|---|---|
| `engine.py` | Calibrated coupled plant, private authority changes, measured/constructed initialization, common physical scores |
| `stages.py` | A local PID development/authority comparison and B reactive comparison |
| `orchestrate.py` | Sequential dispatch, stage-specific imported-source locks and explicit source snapshots |
| `predictive.py`, `METHODS_C.md` | New19-state hidden-actuator/voltage predictor; RTI-SQP/QP and NLP numerical variants, distinct from original paper ports |
| `tasks.py`, `learning_guidance.py`, `METHODS_DE.md` | Fixed full-position paths, norm-optimal ILC and original-equation guidance replay |
| `horizontal_ff.py`, `vertical_ff.py` | Combined feedback and feedforward before the archived vehicle's speed, angle, slew, integral, and thrust limits |
| `solver_check.py` | Same-QP Clarabel fallback after an OSQP failure |
| `timing.py`, `rerun_limits.py`, `desktop_latency.py` | Correct solver timing and separate latency sensitivities, plus matched tracking and guidance reruns |
| `lqr.py`, `lqr_compare.py` | Standalone delay-augmented hover LQR with optional ESO, evaluated under the historical limits |
| `publish.py` | Completed-output figures/report/gallery, without importing the simulator |
| `AUDIT.md`, `test_*.py` | Independent physical/math/information-boundary checks and the specific integration regressions |

## Interpretation

A expands software/plant limits as hypotheses, not measured/authorized hardware changes: innernegative15°, total-request cap1.50weight, normalized motor1.0. All controller candidates share the same chosen authority. B/C use A's development-selected gains as an additional research baseline; the original production gains are retained. Every measured evaluation is retrospective, and the three old plant families are unvalidated sensitivity hypotheses. The strong event's0.5494s evidence window is distinct from its6s unobserved continuation.

The physical model retains the old voltage correction and quiet-flight residual, measured geometry/inertia/maps and modeled servo/motor dynamics. Controllers receive measured/simulated rigid state and past issued commands, never actual latent actuators or true model identity. Voltage is frozen at the origin; the1850us measured force/voltage slope applied at other commands remains a model assumption. Future feedback is ideal and no extra-current battery sag is predicted.

Reference velocity enters the horizontal and vertical speed targets before their caps. The horizontal acceleration term joins the velocity PI tilt before the combined angle and slew limits, which also govern directional anti-windup. Vertical acceleration enters before force and slew clipping. ILC changes horizontal acceleration feedforward and scoring uses the original trajectory.

## Completed outputs and reproduction

Generated files live in `out/attitude_learning/sequential_campaign_20261114/`. Inspect `A/declaration.json`, `A/selection.json`, each stage protocol/metrics, and `source_lock.json` / `source_snapshot/`. B–E save imported research bytes as well as hashes. These are provenance snapshots, not a self-contained checkout containing all original logs/dependencies. The archived physical package is separately verified by `paper_reproduction.bootstrap` against its original complete manifest.

The original campaign used A, B, C, D, and E in sequence. To reproduce its exact numerical behavior, use the source snapshots stored with those stages. Run the corrected comparisons in the current source with:

```text
python -m studies.attitude_learning.sequential_campaign.rerun_limits C
python -m studies.attitude_learning.sequential_campaign.desktop_latency
python -m studies.attitude_learning.sequential_campaign.lqr_compare
python -m studies.attitude_learning.sequential_campaign.rerun_limits D
python -m studies.attitude_learning.sequential_campaign.rerun_limits E
python -m studies.attitude_learning.sequential_campaign.rerun_limits E18
```

Optional `Dexpanded` and `E18expanded` rerun the corrected controls under the earlier hypothetical limits. These comparisons reuse archived cases and are post-hoc.

Existing completed stages deliberately refuse silent replacement. Numerical reruns require the matching stored source version and a separately chosen output root; do not overwrite completed results or live flight code. Current inspection needs only:

```text
python -m pytest studies/attitude_learning/sequential_campaign -q
python -m studies.attitude_learning.sequential_campaign.publish
```

Dependencies are the repository's scientific stack plus CasADi3.8.2/IPOPT, OSQP and CVXPY/Clarabel. None is added to the Pi image by this study. Solver wall times are laptop profiling and instant-computation algorithmic comparison, not Pi deadline certification.

## Corrections retained

The first constant-thrust development setup reached its ground domain in all54cases and was unsuitable for closed-hover selection. Those branches and interrupted evaluation are preserved under `invalid_constant_thrust_development/`; the same27gain grid was rerun with constructed XY/height loops. The first E connection placed vertical FF after dynamic thrust clipping and created a ratchet through next-step slew bounds. Its18branches are preserved under `invalid_vertical_ff_E/` and excluded. The accepted correction reproduces the archived law at zero FF and passes a closed-descent regression.

Original D's5/12iteration-capped learning updates are preserved. The same QP with another numerical backend is a labelled follow-up, with identical objective/constraints/learning gain. Reference-velocity follow-ups then check whether a method still adds value over available planned-reference information. These corrections and comparisons do not authorize a physical flight or establish new control-theory guarantees.

Source provenance is stage-local. Each new output retains the inputs and source hashes for that run, alongside a production-file preservation check.
