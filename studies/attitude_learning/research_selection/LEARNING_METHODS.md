# Learning and data-driven control: selection audit

2026-11-10. This document extends the frozen [flight-domain comparison](../flight_domain/REPORT.md) and [adaptive-setup audit](../adaptive_setups/AUDIT.md). It is research, with no change to flight code, limits, hardware or deployed parameters. Numerical results from the new constrained ILC experiment are owned by `out/attitude_learning/research_selection/robust_ilc/REPORT.md`. The machine-readable source and implementation register is [learning_sources.json](learning_sources.json).

The most valuable next question is whether body measurements and known command histories identify enough of the delayed command-to-attitude response to improve a constrained controller. Another network added to a constant disturbance compensator is a weaker question. The two previous studies already show that simple ESO and tuned PID plus feedforward are strong comparators, and that a wrong delay can erase a predictive controller's advantage.

The completed 360-branch ILC extension does not change that ranking. With repeatable support and query pulses, projected/exact learning improves the same ESO+FF comparator by 2.775% on average; the three-model QP improves it by 2.158%. Opposite pulses worsen those methods by 5.026% and 4.085%, respectively. Alternating support removes almost all incremental gain. Tuned PID+FF wins the aggregate comparison, and adding the exact constraints does not change the single-model ILC result here. These are synthetic attitude-assay results, not physical-test evidence.

## What the vehicle and logs actually tell us

The existing pipeline provides measured attitude and angular velocity, recorded requested ring/motor commands, voltage, geometry, full inertia, static servo mapping, bench thrust surfaces and a historical servo response model. It does **not** measure ring angle, RPM, in-flight thrust or hand-applied force. Those absent signals cannot be supplied to a learner through simulation truth and then described as a deployable method.

The flight-domain training windows contain approximately 12.567–14.339 N **requested** thrust and 10.086–10.385 V. That is useful for scheduling, feature normalization and domain coverage; it is not an independently measured force label. U135/U139 were inspected in earlier work, so a new time split prevents fitting leakage but does not turn them into unseen flight validation. Initial-condition prediction and subsequent physically closed-loop flight are different experiments.

Near hover, a simplified single-axis command-to-body-angle relation has the form

\[
 G_{\theta u}(s) \approx \frac{K_{\rm eff}\,\omega_n^2 e^{-\tau s}}
 {s^2(s^2+2\zeta\omega_n s+\omega_n^2)},\qquad
 K_{\rm eff}=T L k_{\rm servo}/I.
\]

This is an explanatory local model, not the complete simulator: ring inertia creates an input-dependent reaction term, and two-axis coupling, filters, asymmetric travel and rate limits matter. Without independent calibration, body data identify combinations such as effective gain, not all of thrust, lever arm, servo gain and inertia separately. A learner can exploit aggregate dynamics without inventing a physical interpretation for each parameter.

## Methods that deserve comparison

| Candidate | Why it can beat a well-tuned PID | What our vehicle can supply | Key limitation and next comparison |
|---|---|---|---|
| Closed-loop SPC / ARX predictor with constrained QP | Predicts delayed response and upcoming reference; fits dynamics omitted by a nominal model | Past commands, body angles/rates, voltage/thrust scheduling; repeated excitation | Closed-loop noise bias and insufficient excitation. Compare IV/PBSID or closed-loop predictor against ordinary least squares, and against same-data parametric MPC |
| Regularized DeePC / gamma-DDPC | Uses informative trajectories and handles prediction uncertainty | Same input/output histories as SPC; no encoder inherently required | No additional information is created by a Hankel matrix. Compare matched SPC, rank truncation and uncertainty penalties before claiming a benefit from the direct formulation |
| Uncertainty-aware FCE predictive control | Penalizes directions with large predictive uncertainty rather than pretending the fitted predictor is exact | Estimated predictor covariance or block-resampled uncertainty, with held-out prediction checks | Covariance under feedback/model mismatch must be credible; deterministic model ensembles are not calibrated probability distributions |
| Constrained norm-optimal ILC | Uses completed repeated trials to anticipate reproducible error; optimization happens between trials | Error histories and a known repeated reference; no instantaneous acceleration or encoder requirement | Cannot predict a new unannounced hand push. Must beat identical feedback plus nominal feedforward; account for all support trials |
| Integral concurrent learning / composite adaptation | Reuses informative past data to identify persistent parameters and can avoid numerical state derivatives | Integrated rates and model regressors driven by commands; existing geometry/thrust hypotheses | Finite excitation and a correct regressor remain necessary. Hidden servo states and contact forces contaminate identification |
| L1 / ESO plus a slowly learned model | Separates rapidly changing lumped disturbance from persistent parameters | Body rates, actuator observer, bounded residual correction | Delay and unmodeled dynamics limit achievable bandwidth. Existing ESO is not a faithful full L1 implementation |
| INDI / learned INDI | Local acceleration feedback reduces dependence on a complete rigid-body model | Filtered gyro derivative, matched filtered command-driven ring estimate | Actual actuator state is missing; time alignment and uncertain delay remain. Learning a surrogate cannot recover missing excitation or guarantee a correct teacher |
| Learned residual representation | Shares structured residuals across different operating conditions | Voltage, thrust estimate, rates and command history; separate domain support/query sets | A constant disturbance estimator already explains much of the observed gain. Must beat constant/physical/linear bases with the same adaptation, not only original PID |

The rows identify opportunities, not results. Robust MPC, LMIs, control allocation, reference governors and sequential convex programming are treated by the companion convex-method audit rather than re-labelled here as learning algorithms.

## DeePC and SPC: what the original results establish

Elokda et al.'s [quadcopter DeePC paper](https://pmc.ncbi.nlm.nih.gov/articles/PMC9291934/) controls outer-loop position while retaining an inner body-rate controller. It uses motion capture and runs at 25 Hz with a one-second horizon. Its nominal MPC comparison assumes fast inner rate tracking; data can absorb dynamics missing from that approximation. This supports testing command-to-body prediction here, but does not demonstrate replacement of our 100 Hz delayed servo attitude loop. The author's simulation repository is linked by the paper; its landing page was found, but its contents were not retrievable for this audit, so no source-level reproduction is claimed.

For the deterministic LTI case, DeePC uses

\[
 \begin{bmatrix}U_p\\Y_p\\U_f\\Y_f\end{bmatrix}g
 =\begin{bmatrix}u_{\rm ini}\\y_{\rm ini}\\u\\y\end{bmatrix},
 \quad \min \|y-r\|_Q^2+\|u\|_R^2,
\]

with sufficiently informative data and input/output constraints. Noisy variants soften the past-output equality and regularize coefficients. Linear equalities, convex bounds and quadratic penalties make this a QP. Persistence of excitation, adequate memory and local model validity are substantive assumptions. [Coulson et al.](https://arxiv.org/abs/1811.05890) supply the foundational behavioral formulation; their [distributionally robust extension](https://arxiv.org/abs/1903.06804) connects selected regularizers with uncertainty sets under its stated assumptions. That is not a blanket guarantee for nonlinear saturation and an unidentified gimbal.

[Dörfler, Coulson and Markovsky](https://arxiv.org/html/2101.01273) show why regularization has an identification interpretation. A penalty on the component outside the identified trajectory subspace is not equivalent to arbitrarily shrinking every coefficient. [Mattsson et al.](https://arxiv.org/html/2403.05860) further clarify direct/indirect equivalences and finite-data regularization effects. For this vehicle, a fair experiment must give DeePC and SPC the same trajectories, measured channels, conditioning, prediction horizon, constraints and development budget; comparison only against an inaccurate nominal plant would answer a different question.

Feedback-correlated measurement noise is especially relevant because our records were collected under control, not open-loop probing. [Dinkla et al.'s CL-DeePC/CL-SPC work](https://arxiv.org/html/2402.14374) addresses the closed-loop identification problem and establishes method relationships. The [official implementation](https://github.com/TUDelft-DataDrivenControl/Automatica2024_CL-DeePC/tree/a68df8afaeb636531794c8daca7665c577b74283) was inspected at commit `a68df8afaeb636531794c8daca7665c577b74283` (MIT license). Its predictor construction, analytical solver and YALMIP input/output/slew bounds were read. The repository supports particular configurations, not every conceivable option; selecting one class is not itself proof of unbiased estimation. The code was not executed or copied into flight software.

The [gamma-DDPC stochastic framework](https://arxiv.org/abs/2203.10846) separates initial-condition fitting and future optimization. The later [FCE paper, Automatica 173 (2025) 112070](https://arxiv.org/html/2312.14788), derives a certainty-equivalence cost plus predictive-uncertainty term. In its linear predictor setting,

\[
 \mathbb E\!\left[\|r-Y\|_Q^2\mid D\right]
 =\|r-\mathbb E[Y\mid D]\|_Q^2+
 \operatorname{tr}\!\left(Q\operatorname{Var}[Y\mid D]\right).
\]

The uncertainty term remains convex quadratic when prediction is affine in the command and the parameter covariance is fixed positive semidefinite. This is a more motivated candidate than an arbitrary extra norm penalty. Its [official MATLAB code](https://github.com/marcofabris92/a-separation-principle-in-d3pc/tree/a467dc3c2a3641d4fd16e97dae5e7d7e92eaecd0) was inspected, not executed. The repository warns that its general constrained CVX code is insufficiently tested; numerical examples and a Kalman oracle are not embedded flight validation. No license was located, so this study does not vendor its source.

### A concrete data-driven predictive experiment

1. Fix the existing stabilizing inner architecture and identify the closed-loop map from a small additive attitude reference to body tilt/rates. This reduces risk and gives a clear repeated-reference use case. A later direct-ring controller is a separate experiment.
2. Estimate effective delay/gain/damping with prior command histories and intentional low-amplitude, band-limited excitation. Include both axes and command history long enough to span the delay, servo dynamics and filters. Validate multi-step prediction on whole held-out maneuvers and changed voltage; do not randomly split adjacent samples.
3. Compare nominal scheduled prediction, closed-loop identified SPC, regularized DeePC and covariance-aware SPC/FCE with identical horizons and bounds. Fit scaling on training only. Report rank, smallest informative singular values, condition numbers and predictive residual autocorrelation.
4. Use the same PID+FF and ESO+FF comparators, then score body error, command saturation, predicted/observed constraint mismatch, solver failures, latency distribution and recovery after unknown impulses. No true simulated actuator state goes to a non-oracle controller.
5. Measure finite-horizon computation on Pi only after simulation and interface review; laptop timing does not certify a 10 ms onboard deadline. Existing flight stops remain unchanged.

The matrix dimension can become large with long data. Rank reduction or a small identified predictor should be included from the start. Collecting more weakly informative hover samples may increase cost without adding useful dynamics.

## Constrained ILC: implementation and precise claim

[Pereida et al.](https://arxiv.org/html/1807.05289) combine L1 feedback with lifted predictive learning across repeated trajectories. Their update includes an iteration-domain disturbance estimator and constraints. [Bristow's robust norm-optimal ILC analysis](https://scholarsmine.mst.edu/mec_aereng_facwork/3393/) shows that uncertainty limits weighting choices for robust monotonic convergence. These are reasons to include feedback, regularization and constraints; they do not imply that our finite model grid inherits those theorems.

The new independent implementation is `robust_ilc.py`, with an eight-coefficient, smooth, zero-DC correction `B w`. From a completed previous trial's measured error `e`, it solves

\[
 \min_w \frac1M\sum_{j=1}^M
 \|e-S_j(w-w_{\rm old})\|^2+
 \lambda\|w\|^2+\beta\|w-w_{\rm old}\|^2
\]

subject to `-2 deg <= B w <= 2 deg` and each declared model's **predicted command** bounds `u_min <= u0_j+C_j w <= u_max`. Three fixed model sensitivities approximate uncertainty in delay/effectiveness. This is a convex **mean-loss** QP, not min-max learning and not probabilistically calibrated robust control. The applied change is a fixed 0.35 convex interpolation between the old feasible coefficients and the optimizer. It remains feasible for these linear constraints, but the relaxed point is not itself the exact optimizer.

The original projected update, exact single-model constrained QP and regularized three-model QP share the same eight-dimensional basis and starting ESO nominal feedforward. The tuned PID receives its own feedforward under the same construction. Both reference and command sensitivities come from the same declared closed-loop model. These forecasts remain fixed about a zero-correction, no-pulse model trial; they are not refreshed about each disturbed support. Command limits here do not constrain measured ring angles or certify true nonlinear trajectories; motor thrust and actual ring rate are not additional ILC decision constraints.

The frozen protocol uses two development conditions and only beta multipliers 0.3/3 for the multi-model choice. Each final condition has four completed support trials, then coefficients freeze. Final queries change noise, reverse pulse direction or change pulse timing/direction without informing the learner. Three physical parameter hypotheses, crossed with two support patterns, are distinct from the many noise repetitions. They are prospective synthetic configurations, not new physical flights. Expected cost is 68 model branches, 40 development branches, 72 final support branches and 180 final queries. Generated receipts own actual counts and hashes.

### Why the earlier six-percent result was insufficient

The prior repeated-pulse assay gave approximately 0.466 to 0.438 degrees for ESO+FF versus ESO+FF+ILC: about 6% incremental improvement. The larger improvement against tuned PID+FF included the feedback-controller change, so it was not all a learning gain. Opposite pulses worsened about 11.7%, and random timing/direction about 3.4%. Repeated motions without repeatable pulses showed essentially zero incremental gain. These numbers are recorded in the previous adaptive-setups output and audit, not new results here.

The correct inference is that anticipating a repeatable residual can help. It does not establish recovery from an unpredictable hand push. If the next pulse can reverse with no prior indicator, any nonzero anticipatory correction can be wrong. No causal learning law can guarantee improvement over zero anticipatory correction against every such future disturbance. Multi-model regularization can reduce the size of the gamble; it cannot recover unavailable future information. Repeated-sign learning should therefore be a task-specific feedforward mode, not the proposed universal emergency-recovery mechanism.

These attitude-only trials also propagate unregulated translation and prescribed thrust. Some older trajectories travel tens of metres or pass below nominal ground. They are not plausible full hover tests. Physical selection must include the companion full-loop validation and actual clearance, not just an attitude RMS percentage.

## Adaptive methods and the missing actuator state

Integral concurrent learning replaces derivative-based regression with finite-window integrals and stores informative past data. [Parikh, Kamalapurkar and Dixon](https://arxiv.org/html/1512.03464) require a finite excitation/rank condition; eliminating persistent excitation does not eliminate excitation. A plausible TVC adaptation identifies aggregate gain and thrust-proportional trim, with projected bounded parameters, saturation-aware update and retirement of stale records after a hardware change. Claims of exact physical parameter convergence require the assumed regressor to be correct, which an unmeasured delayed ring makes uncertain.

Composite adaptation adds a prediction-error channel to tracking-error adaptation. It can use historical information to estimate a persistent mismatch even when feedback already keeps tracking error small. Neural-Fly's [paper](https://arxiv.org/abs/2205.06908) and [official implementation](https://github.com/aerorobotics/neural-fly) motivate learned features and a constant-basis comparator; the previous study already inspected the implementation. Their learned residual is a force/position problem, while ours is body angular acceleration with latent actuation. A structured physics basis and a constant bias remain essential controls. Training loss alone does not justify a paper claim.

For L1, fast parameter estimation is filtered before reaching the plant, and sufficient robustness margins must be demonstrated for the unknown delay. Simply naming an ESO or sigma-modified adaptive term “L1” would be incorrect. The prior local candidate is an ESO, not a full reproduction of L1Quad. For INDI, [LINDI](https://arxiv.org/html/2503.09441v2) is a particularly relevant learned replacement, but its teacher/actuator-information assumptions must be kept explicit. Our command-observer substitute is a distinct approximation, not measured servo state. A useful research experiment would ablate delay identification, filter alignment and actuator-state uncertainty before adding network capacity.

## Closest TVC learning work: novelty must be narrower

The 2026 [PIDNet preprint](https://arxiv.org/html/2607.27793) combines bounded nonlinear PD with online RBF integral compensation on a fixed-base two-linear-actuator mechanism. Its measurements are actuator displacements; its reported adaptive gain is relative to that mechanism and baseline. A convex Lyapunov function is a stability-analysis device, not a convex optimization controller. Our free-flying body-attitude problem without encoders is different, but “neural adaptation on TVC” is not new.

The same group's [DD-DOB paper, Applied Sciences 16(16), 8330](https://www.mdpi.com/2076-3417/16/16/8330), published 21 August 2026, jointly adapts gain and disturbance from encoder/control data. Its experiment is two encoder-equipped motors in HIL, with a PID comparator lacking feedforward. Coupled-mechanism validation remains future work; data are available on request. No official executable implementation was verified. Our comparison therefore retains PID+FF and ESO+FF.

Its tracking proof assumes inactive saturation and aligned gains. Our algebraic audit finds an edge case in Proposition 2: allowed `delta=0` gives `B=I-eta*u*u^T`; a vector perpendicular to `u` has eigenvalue one, contradicting strict contraction. This does not invalidate its positive-regularization experiment, but prevents importing that theorem unqualified.

The [EPFL TVC drone work](https://doi.org/10.1109/ICRA46639.2022.9811938) already combines model-based optimization and estimation on a free-flying TVC platform. Adding an observer to TVC MPC is therefore not itself a sufficient novelty claim. Our possible contribution is an experimentally quantified **information and authority limit**: when only body sensing exists, which aggregate actuator dynamics can be identified, and does exploiting their uncertainty improve recovery compared with strong simple feedback?

An even closer adaptive-flight precedent is [QuadRocket, accepted TAES 2026](https://arxiv.org/html/2607.02474), DOI `10.1109/TAES.2026.3706328`. Its reduced-attitude backstepping adapts to constant disturbances, shifts the controlled point by `j_perp/(m L)` to address force/torque coupling, and uses dynamic-surface filtering for thrust-vector tracking. VICON measures both the main body and its quadrotor actuator. The authors explicitly avoid servo travel/rate/backlash limitations by using that quadrotor instead of a servo gimbal. This makes it a relevant integrated position/attitude comparator, not a drop-in encoder-free servo controller. Its stated convergence assumptions do not cover arbitrary impulses or our actuator uncertainty. No official executable repository was verified. **Generic adaptive free-flight TVC is already demonstrated**; the testable distinction here must concern our hidden actuation, measured uncertainty and limited authority.

## Experiment design and paper hypotheses

[Manchester's input-design work](https://arxiv.org/html/1009.5614) distinguishes convex relaxations from generally nonconvex bounded waveform design. Selecting weights over a fixed library of probes can maximize `logdet(eps I + sum w_i M_i)` over simplex/time/energy constraints; that allocation is convex. Designing every sample under amplitude constraints is not automatically convex. [Closed-loop experiment-design results](https://doi.org/10.3182/20090706-3-FR-2004.00154) also require explicit assumptions about model class and signal correlation. The accompanying OED study owns the actual probe-selection calculation.

| Falsifiable hypothesis | Required evidence | Closest alternatives that must be beaten | Value if supported |
|---|---|---|---|
| Delay/gain uncertainty explains most predictive-controller failure; body-only identification plus uncertainty-aware prediction recovers benefit | Held-out multistep prediction and closed-loop disturbance response across independently changed voltage/payload; delay confidence coverage | Tuned PID+FF, ESO+FF, identified nominal MPC and finite-scenario MPC | Strongest coherent system/control paper direction; novelty rests on measured sensor/actuator limits and reproducible evaluation |
| Constrained repeated-task learning offers a useful incremental benefit inside a measurable repeatability region | All support cost, repeated/changed disturbance distribution, new repeated motions, loss under distribution shift | Same ESO+FF, projected ILC, exact QP and cautious scenario QP | Useful task-level result; weak if only a single synthetic pulse improves |
| A learned history representation predicts body residuals beyond constant/physical features and transfers after hardware change | Disjoint whole-flight/payload domains, same adaptation gains, untrained network/feature ablations, residual and closed-loop metrics | Constant ESO/composite estimator, physics basis, ARX predictor | Potentially strong; current results do not yet support it |
| Integral concurrent learning estimates persistent effects with less probing than repeated online adaptation | Finite-data rank, parameter repeatability, confidence and behavior after a model change; no contact data treated as truth | Projected RLS, ESO, nominal scheduled model | Practical but established method; TVC-specific hidden-actuation evidence is essential |

A physical test should first be an informative identification and matched-controller comparison, not a contest involving every method name. Keep the flight PID unchanged until a candidate improves the actual full-loop assessment and its relevant measured operating domain. The study has not established that a new controller will prevent the U139 crash.

## Reproducibility and source fidelity

Primary sources were searched and read on 2026-11-10. Full method/equation reads are distinguished from abstract-only leads in the JSON register. Ten official source files from the two DDPC repositories were downloaded for read-only inspection, with commits and SHA-256 hashes in `out/attitude_learning/research_selection/literature/learning/code_manifest.json`; none was executed or used as a source of hidden plant measurements. The new ILC solver is an independent NumPy/OSQP implementation, not author code. Production and inherited simulation sources are hashed by the frozen experiment protocol and checked before and after final evaluation. A provenance omission was found during final execution: the inherited parameter-study lock omitted two reused ILC helpers. Both matched the earlier 2026-11-07 ILC final lock; `source_annex.json` records that check before reading new final outcomes. The post-run audit checks both locks. No numerical method was changed.

Concurrent production edits were detected immediately after completion. Their filesystem times are later than the last numerical branch CSV, but the sequential end hash scan is not an atomic snapshot. The original receipt is preserved; the current tree is explicitly **not** declared unchanged. `concurrent_edits_annex.json` records source differences and timestamp evidence. Standalone plotting/audit imports no vehicle modules and validates saved outputs without reverting anyone's edits.
