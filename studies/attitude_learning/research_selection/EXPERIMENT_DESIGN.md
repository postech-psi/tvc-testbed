# Convex experiment allocation and its limits

2026-11-10. Code: [experiment_design.py](experiment_design.py). Evidence: [protocol](../../../out/attitude_learning/research_selection/experiment_design/protocol.json), [selection](../../../out/attitude_learning/research_selection/experiment_design/selection.json), [scores](../../../out/attitude_learning/research_selection/experiment_design/information_scores.csv).

## Why measure an aggregate response

The present sensor set provides body attitude/gyro and commanded inputs, not actual ring position/RPM. Those signals can identify a useful command-to-body response without uniquely factorizing servo motion, propulsion effectiveness, inertia and CG. Closed-loop commands are correlated with disturbances/noise, so ordinary least-squares fits to hover logs can be biased. A prescribed external reference supplies an independent excitation; an appropriate closed-loop prediction-error/IV estimator is still needed. [Gilson and Van den Hof, Automatica2005](https://doi.org/10.1016/j.automatica.2004.09.016).

This implementation plans information collection for three **aggregate** model parameters: moment effectiveness, combined gimbal delay, and damping multiplier. It does not claim to estimate two separate physical servos or replace a future identification experiment.

## Convex formulation

For a fixed library of probes, finite-difference predicted observation sensitivities are J_i(theta). Under the explicitly assumed observation covariance R, the local information is F_i = J_i' R^-1 J_i. Normalize parameter units by declared scales and use a common whitening matrix W. Choose nonnegative proportions w_i with sumw=1 to maximize

    min_j logdet(0.02 I + W [sum_i w_i F_i(theta_j)] W).

Each scenario's matrix is affine in w. A scalar lower bound on the concave logdet objectives, with affine energy/weight constraints, gives a convex problem. The implementation checks CVXPY's DCP rules and solves with Clarabel. Each probe weight is at most0.35, each axis receives at least0.2, and worst-design-model mean command energy cannot exceed the uniform allocation's budget. These are design constraints, not vehicle safety proofs. [Boyd/Vandenberghe, experiment design](https://web.stanford.edu/~boyd/cvxbook/), [Vandenberghe/Boyd/Wu, determinant maximization](https://web.stanford.edu/~boyd/papers/maxdet.html).

This is **allocation over a fixed library**, not globally optimal time-waveform synthesis. Amplitude-constrained waveform design is generally nonconvex; Manchester's approach is a convex relaxation with a recovery step. We do not implement or claim that theorem here. [Manchester2010](https://arxiv.org/abs/1009.5614).

## Physical and statistical assumptions

Twelve candidate8-second reference probes use each body axis at0.35/0.7/1.2/2/3.5/5Hz with0.8° peak and a smooth envelope. The local rotational plant includes the stored full inertia, ring-reaction coupling, second-order rings and fractional command delay. Feedback is an explicit nominal PD2.25/9 with first-order5Hz command filter; this **is not an exact simulation of the deployed PID**. It isolates a proposed identification mechanism around trim. It has no height/translation/rig-contact model and supplies no executable flight sequence.

All three design-model versions passed the declared small-motion/command/ring/rate screen. These modeled limits do not establish that an actual vehicle or fixture can execute the signal. Observation noise is an assumed independent angle0.03°/gyro0.5°/s at20Hz after thinning. EKF and filtered gyro errors are correlated in reality; the reported variance proxy is not a measured confidence interval or CRLB for the actual closed-loop data.

Each probe starts from the same trim state in an independent simulated trial. Adding their information matrices assumes that reset and the stated observation model. The 96-second allocation is **not** a validated single concatenated maneuver: residual motion between probes would change both information and constraint margins. Noise enters the information weighting only; it is not injected into these feedback trajectories. A later physical design must include reset/settling time, correlated estimation error and the real retained PID.

Design models vary effectiveness0.85–1.15, gimbal delay20–50ms and damping0.75–1.25. Three separately declared evaluation models include a60ms case outside that range. The selection is frozen before these evaluation scores are computed. No parameters are refitted from their outcomes.

## Result

The continuous design concentrates on0.35Hz and2Hz probes, plus a smaller1.2Hz x-axis component. The twelve-slot rounded schedule is x0.35Hz×4, x1.2Hz×1, x2Hz×2, y0.35Hz×3, y2Hz×2. It totals96seconds of active probing before pauses/setup and is a **planning artifact**, not permission or a recommended immediate flight script. Rounding is heuristic rather than a globally optimal integer design; this particular rounded schedule stays within the stated average-energy and weight cap.

| Separately declared model | Uniform variance proxy | Convex allocation | Change |
|---|---:|---:|---:|
| effectiveness0.92,delay43ms,damping1.10 | 2.1034 | 1.9288 | 8.3% lower |
| effectiveness1.08,delay37ms,damping0.85 | 1.8627 | 1.1675 | 37.3% lower |
| effectiveness0.80,delay60ms,damping1.30 | 1.0332 | 1.9504 | 88.8% worse |

The result supports selecting probes systematically **after** establishing a credible uncertainty range. It does not support blindly replacing broad excitation with a narrow optimal schedule. The out-of-range deterioration is retained. Five focused mathematical/model tests pass; the receipt records unchanged sources and no hardware operation.

![Allocation and evaluation](../../../out/attitude_learning/research_selection/experiment_design/experiment_design.png)
