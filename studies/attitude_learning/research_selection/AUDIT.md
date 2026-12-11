# Independent mathematical and information-boundary audit

2026-11-10. Scope: `robust_ilc.py`, `robust_ilc_study.py`,
`experiment_design.py`, `full_loop.py`, `evaluate_full_loop.py`, their inherited
model/control helpers, and the new predictive controller. This audit did not
change frozen experiment code, tune a controller from evaluation outcomes, or
operate hardware. Final result tables remain owned by the generated reports.

## Findings that affect interpretation

| Finding | Consequence | Status |
|---|---|---|
| ILC QP implements the stated finite-model mean quadratic loss | It is not minimax learning or a robust monotonic-convergence theorem | Correctly labeled in implementation and learning review |
| ILC's applied update is a 0.35 convex interpolation toward its optimizer | Feasibility is retained, but the applied point is not the exact QP optimum | Correctly disclosed |
| Command constraints use a fixed zero-correction local model | They do not certify a new disturbed nonlinear trial or actual ring motion | Explicit report limitation required |
| OED sums information from individually reset probe simulations | A back-to-back schedule without reset/settling is not validated by that information sum | Planning-only qualification |
| A draft run criterion differed from the general selection note | Decision rules must be fixed before final outcomes | Resolved by the validation owner before main execution; live protocol is authoritative |
| Plant ring angles and rates are clipped by construction | Absence of simulated physical limit excess cannot validate real actuator limits | Compare model saturation/reserve and predicted slack separately |
| Local ring reaction changes the input-to-tilt relative degree and zero locations | A simple four-integrator or universally RHP-zero story is incorrect | Derived below with numeric evidence |

No future measured thrust, attitude target, selection flag, or hidden actuator
state leak was found in the primary full-loop forecast path. This is a code
audit finding, not evidence that the model predicts the real aircraft accurately.

## Constrained ILC equations and causality

Let `b` be the coefficient vector used for the completed trial, `e` its measured
tracking error, and `S_j` each fixed model's output sensitivity. The implemented
objective is

\[
 J(w)=\frac1M\sum_j\|e-S_j(w-b)\|^2+
       \lambda\|w\|^2+\beta\|w-b\|^2.
\]

The code's Hessian is
`2 [mean(S_j' S_j) + (lambda+beta) I]`; its linear term is
`-2 [mean(S_j' (e+S_j b)) + beta b]`. Both match the expansion. With nonnegative
regularizers and a positive sum, the eight-variable QP has a positive definite
Hessian. Basis-offset and predicted-command constraints are affine.

The old coefficients must be feasible. After an accepted solve, the method
applies `(1-eta)b + eta w*`, with `eta=0.35`. The feasible set is convex, so the
applied coefficients remain feasible up to the checked solver tolerance. Convex
objective decrease is predicted for this *fixed error/model problem*, not
guaranteed for the next nonlinear, noisy trial. A rejected solve preserves the
old coefficients and is recorded.

The implementation requires a complete finite error vector, a strictly newer
trial ID, and matching coefficients when provided. `support()` supplies the
coefficients actually used and calls the update only after a completed trial.
After four support trials, `freeze()` prevents query updates. The learner does
not receive pulse time, direction, future query error, or latent ring state.
Those pulse parameters exist in the simulator task, not in the learner API.

Nominal feedforward and each sensitivity come from declared model-only
simulations. The single-model exact QP and original projected update share
the same initial coefficients, basis, regularization, and relaxation. When
constraints are inactive, equality between them is expected algebraically;
it is not evidence that the exact QP was omitted. The tuned PID receives its
own feedforward constructed by the same procedure. The multi-model beta choice
uses only the two named development configurations before final evaluation.

The command model is `u0_j + C_j w`, obtained by central finite differences
around zero correction in a disturbance-free nominal trial. It is not updated
around each disturbed support trajectory. Therefore the bounds certify only
that linear prediction, not true future commands or achieved ring states. The
same caveat applies to linear model error predictions even though the command
and output sensitivities were generated from the same closed-loop model.

One reusable-API edge remains: the QP accepts a maximum constraint residual of
`2e-7 rad`, whereas the inherited trial runner rejects reference offsets above
`2 degrees + 1e-10 rad`. A future active-bound solution could pass the former
and fail the latter. This does not affect an experiment whose relevant bounds
remain inactive; it should be harmonized in a separate future protocol before
claiming active-bound nonlinear results. Frozen source was not changed.

## Experiment-design audit

`information()` computes local finite-difference sensitivities with declared
parameter scales and observation standard deviations. The same whitening
matrix and positive prior are used for all designs. The max-min log-determinant
problem is convex: each information matrix is affine in nonnegative weights,
and `floor <= log_det(matrix)` is a hypograph constraint of a concave function.
Energy, weight-cap, axis-share, and simplex constraints are affine.

The source freezes weights before evaluating separately declared model
hypotheses. The 60 ms case outside the design range is retained even though it
deteriorates. No algebraic error was found in the information construction or
convex allocation. Integer rounding is explicitly heuristic, and the actual
recorded schedule satisfies energy and cap checks. Its current axis shares are
7/12 and 5/12, which also exceed the required 0.2 minimum.

The information addition assumes independent probe trials with the modeled
initial state. `response()` resets the plant and feedback filter for every
eight-second probe. Thus 96 seconds is active-probe time, not a validated
continuous waveform without pauses or reinitialization. Observation noise is
used in the information scoring, not injected into feedback trajectories.
The resulting normalized variance quantity is consequently a conditional
information proxy, not a measured closed-loop CRLB or predicted estimation
accuracy. The stated independent-noise assumption is especially optimistic
for EKF/filtered gyro measurements.

The model's local PD and first-order command filter are clearly identified as
a surrogate. Hidden rings do not enter that feedback. It is appropriate to
use this experiment to investigate excitation allocation, but not to claim
that the exact deployed PID can already execute every selected probe.

## Full-loop forecast audit

The archive snapshot reconstructs controller memory and actuator history from
the prefix before each origin. The retained quiet force/moment residual was
identified before the first scored push. Coordinate registration was previously
audited using a longer archive window; the new study is therefore retrospective,
not an untouched real-data validation set.

The new forecast resets the prefix-only target override and supplies a narrow
input frame containing time, time increment, RC inputs, and voltage. Primary
forecasts freeze RC/voltage at the origin. They close altitude, horizontal, and
attitude feedback on the propagated state. Future recorded thrust, inferred
attitude targets, armed flags, and GPS/ALT selections are not passed into that
loop. Native future time increments remain a disclosed conditioning input.

Each new actuator observer receives prior commands and observed quaternion/
angular velocity only. The scenario-bank hook reads only the corresponding
observation slices even when a wider state array is supplied. The common first
command is computed by the same copied PID and copied into allocator and
command-history memory; subsequent actions belong to the candidate. The raw
candidate difference is recorded before this handoff synchronization.

The delay sensitivity changes the future plant FIFO using a strict-past command
replay while retaining the same physical origin angle/rate. This is a
post-origin model sensitivity, not evidence that the earlier real aircraft had
each alternative delay. It does not supply the true delay to the controller.

Ground crossing uses a frozen relative-height reference and rigid leg geometry.
It is an offline domain boundary, not a contact-dynamics model or a new flight
stop. Ideal navigation after the origin omits estimator errors and delay. The
strong-event windows last less than one second and are censored, so an absence
of exit is not successful recovery. The primary aggregate appropriately keeps
those strong windows separate from the two small-event comparisons. Different
origins and plant hypotheses are correlated sensitivities, not extra flights.

Two issues were checked for reporting:

- An inspected draft had 10% and 0.5 degrees thresholds, inconsistent with
  `SELECTION_PROTOCOL.md`. The validation owner resolved this before main
  execution. Readback of the live protocol confirms the intended at least
  15% and 0.2 degrees improvement, with worst-event/height/XY qualifications.
  This was a pre-execution correction, not selection between thresholds after
  observing final outcomes. The live protocol hash is authoritative.
- The nonlinear actuator model clips achieved ring angle and rate. Predicted
  linear-MPC excursions and slacks are meaningful diagnostics, but real ring
  overshoot, compliance, and stop impacts are not validated by this model.

## Predictive solver budget and numerical checks

The new soft/scenario implementation originally allowed 4,000 OSQP iterations,
versus 1,500 in the existing hard MPC. Before the full-loop protocol was frozen,
the validation owner changed the new limit to **1,500**, retained the same
tolerances, and reran the eight predictive tests plus ten harness tests. The
primary comparison therefore matches the iteration cap. The earlier 4,000-cap
development smoke is not the reported matched-budget evaluation.

The soft-state QP has hard command bounds, explicit nonnegative state slack,
and an exact first-move handoff inside its constraints. Finite scenario costs
are averaged, not maximized. All scenarios share one command sequence. Separate
observers propagate the same known past commands with different gimbal-delay
hypotheses; none is initialized from hidden simulated rings. One causal ESO is
shared, rather than allowing each model a separate bias that could hide timing
mismatch.

The focused tests establish convex assembly, unavoidable-excursion relaxation,
fractional-delay propagation, command/handoff behavior, and an information
boundary. A timing-only laptop smoke of four scenario solves had no failures
but approximately 69 ms p99 update time. It is not 100 Hz Pi qualification;
observer updates, matrix construction, and solver setup all count toward an
eventual computation budget.

## Ring-reaction zeros: model-internal calculation

Evidence and source hashes are in
[`local_zero_audit.json`](../../../out/attitude_learning/research_selection/local_zero_audit.json).
The calculation uses current stored vehicle parameters, the existing
`continuous_model()`, and full inertia. It is algebraic model analysis, not
an identification of measured aircraft zeros.

With `delta` the two ring angles, the local model has

\[
 \ddot\theta=G\delta+R\ddot\delta,
 \qquad
 H_\delta(s)=\operatorname{diag}\!\left(
 \frac{\omega_n^2}{s^2+2\zeta\omega_ns+\omega_n^2}\right).
\]

Factoring out pure input delay gives
`H_theta_u(s) = (G + R s^2) H_delta(s) / s^2`.
Consequently the finite transmission zeros satisfy
`s^2 = eigenvalues(-R^-1 G)`. Because `R` is nonzero, the ring command can
affect body angular acceleration through reaction after the delay. The
paired scalar channels have relative degree two; removing reaction gives
relative degree four. Neither permits ignoring the pure delay in a CBF.

At model thrust 13.4 N and zero axial torque, the paired coefficients are:

| Channel | Static G [1/s²] | Reaction R | Positive-imaginary zero [rad/s] |
|---|---:|---:|---:|
| Outer ring to body x tilt | -38.297679 | -0.020919643 | 42.786730 i |
| Inner ring to body y tilt | -37.523988 | -0.020208333 | 43.091265 i |

The zero-axial-torque MIMO zeros are also on the imaginary axis. Across model
thrust 12.567–14.339 N they span about 6.59–7.09 Hz. This supports a modeled
antiresonance/inversion concern, **not a claim of RHP zeros in that operating
condition**. The thrust interval originated as a requested-thrust range and
is used here as a hypothetical model input; achieved thrust was not measured.

Nonzero axial torque changes the two-axis geometric coupling. At the same
13.4 N, a hypothetical 0.01 Nm gives zeros including
`+0.0640 +/- 42.9393 i rad/s`; 0.02 Nm gives
`+0.2932 +/- 42.9403 i rad/s`, with mirrored left-half-plane partners. Thus
paired SISO channels alone can miss MIMO RHP zeros. These are frozen-coefficient
model cases, not extracted flight torque or an equilibrium identification.

Conclusions must remain conditional: the current model does not justify
calling the aircraft universally minimum phase or universally RHP-zero
dominated. Removing modeled reaction from a feedforward compensator is an
ablation of uncertain acceleration-dependent feedforward; it is not proof
that the physical reaction disappears. Learning/preview may avoid demanding a
causal exact inverse, but cannot remove missing information, actuator limits,
or uncertain model validity.

## Result-report audit status

The constrained-ILC numerical audit is complete. Independent checks counted
360 branches: 68 model, 40 development, 72 support, and 180 query. Every final
task/phase/method cell contains the declared two paired noise queries. Group
means independently regenerated from `metrics.csv` match the final report,
and all 402 output hashes recorded in its receipt match. All 48 final QP
updates were accepted, with decreasing applied objective and maximum predicted
constraint residual about `8.51e-17 rad`.

For repeated support and the same query pulse, exact and scenario ILC improve
over the **same ESO plus feedforward** by 2.775% and 2.158%, respectively. With
the opposite query pulse they worsen by 5.026% and 4.085%. Tuned PID plus
feedforward has lower mean pointing RMS in all six support/query groups.
Exact and projected query RMS agree within about `3.5e-13 deg`; the added
constraints did not change these optimizers. This does not establish that all
constraint rows have strict slack, nor that constraints cannot matter elsewhere.
Actual correction peaks at 1.566 degrees, so the solver/runner active-bound
tolerance mismatch described above did not affect these cases.

This is an attitude-only prospective synthetic assay, not a new flight
validation: it permits up to 41.30 m horizontal displacement and 30.29 m final
height. Its results do not support ILC as a replacement for general unexpected
hand-push recovery. They preserve a narrower hypothesis about repeated tasks.

The ILC source annex also verifies the two reused ILC modules omitted from the
initial new source map against their earlier frozen lock. Later source checking
detected concurrent production edits. Their filesystem modification times are
after the last numerical CSV (`2026-11-10T10:25:12.316815Z`), with the earliest
listed production edit at `10:25:13.144440Z`. The original receipt is preserved;
the report marks `source_unchanged_now = false`. This supports the ordering of
events but is not cryptographic proof of every process-loaded source. No audit
claim assumes the current workspace still equals that run's source snapshot.

The full-loop numerical audit is also complete. The original end guard rejected
concurrent production edits. The validation owner recovered the exact three
changed imported files from a SHA-matched archived deployment and reran all
168 branches in an independent source tree. The inventory is explicit: 206
original entries minus 33 unused modules, plus two package/postprocessing files,
giving 175. All 173 shared hashes are identical. The live workspace was not
reverted to manufacture a passing guard.

Independent checks verified all 168 declared IDs (144 measured origins and 24
delay sensitivities), all 175 isolated source hashes, and all 19 published
artifact hashes. Every nonruntime trace column and solve-status value matches
the first calculation. Recomputing each penalized RMS directly from its trace
differs by at most `2.3e-13 deg`; recomputing the event/model aggregate differs
by at most `4.5e-16 deg`. Every first applied command matches the common baseline
exactly. Evidence is in
[`full_loop_independent_audit.json`](../../../out/attitude_learning/research_selection/full_loop_independent_audit.json).

The frozen ESO configuration reduces event-weighted pointing RMS from 2.237 to
1.835 degrees: **17.957% and 0.402 degrees** versus the current PID. It meets the
declared descriptive improvement/regression screen in this dataset. Hard,
soft-state, and scenario MPC instead increase the aggregate by 20.540%, 28.282%,
and 33.273%. The solver repair nevertheless has a real effect: across all
branches, failures fall from **93/2338** for hard MPC to **2/2338** for soft MPC
and **0/2338** for scenario MPC. On the 108 primary small-event branches, the
corresponding counts are 41/1800, 0/1800, and 0/1800. Better QP feasibility is
not equivalent to better closed-loop recovery.

Post-release/late origin sensitivities can favor MPC substantially, while early
origins favor PID. Averaged across the two small events and three model
hypotheses, hard/soft MPC improve about 35% at the declared release origins and
67% at late origins, but worsen about 114%/132% at early origins. The origins
are specified timestamps, not independent evidence that hand contact ended
then. The simulation removes future external forcing at every chosen origin.
These are counterfactual recoveries from measured initial conditions; unknown
contact timing and actual free-response/model errors remain. Removing the
early cases after seeing this result would not satisfy the frozen primary
selection rule.

Strong-push windows remain censored, and no method avoids the same counted
domain exit there. This comparison does not show prevention of the observed
crash. Concurrent laptop timing is not Pi deadline evidence: median branch
p99 update times are about 29 ms hard, 41 ms soft, and 124 ms scenario MPC.

## Selection implications

| Priority | Physical-test decision supported by current evidence | Paper value and missing evidence |
|---|---|---|
| 1 | Preserve PID as the reference; advance the frozen ESO configuration to independent repeatable validation and an on-device timing check before considering a flight change | Useful comparator; ESO itself is established, and two physical events in one flight do not establish general superiority |
| 2 | Acquire informative command-to-body data with bounded, independently reset experiments; validate delay/phase uncertainty and observer bandwidth | The strongest foundation for a sensor-poor TVC paper; OED here is planning-only and its outside-grid result worsens |
| 3 | Keep soft/scenario MPC in simulation and timing work; diagnose early-origin sensitivity rather than selecting favorable origins | Feasibility repair is demonstrated, performance superiority is not; uncertainty-aware output feedback or data-based prediction needs measured uncertainty and fresh held-out data |
| 4 | Consider a PID reference governor for deliberate position-test trajectories, not as a claimed emergency-push rescue method | Mature literature includes TVC governors; this study has not yet simulated the candidate |
| 5 | Restrict ILC to genuinely repeated tasks; do not select it for unpredictable push recovery on these results | Repeated-task benefit is small, transfer reversals hurt, and tuned PID+FF wins aggregate conditions |

The defensible paper question is whether body measurements and command history
can bound delayed-actuator uncertainty tightly enough to improve constrained
control without ring/RPM sensing. A generic MPC, ESO, finite scenario grid, or
constrained ILC implementation is not by itself a new contribution. Any future
learning claim should beat matched PID/ESO and model-based predictive baselines
on new physical conditions, including adverse transfer and computation cost.
