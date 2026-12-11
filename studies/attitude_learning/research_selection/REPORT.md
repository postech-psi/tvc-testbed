# Selecting the next TVC experiment and research contribution

2026-11-10. This study expands the earlier PID/INDI/adaptation/learning work with deeper primary-source and author-code review, new convex formulations, and stronger comparisons. It does not change or deploy flight control. The shared workspace received unrelated production edits during execution; those are preserved and separately documented below.

**Follow-up scope:** the user's later questions about onboard LP/QP/SOCP/SDP, successive convexification, recent guidance and the wider literature are addressed by the [27-family research map](BROAD_RESEARCH_MAP.md), [onboard/guidance implementation assessment](ONBOARD_GUIDANCE.md), [direct onboard prior art](ONBOARD_PRIOR_ART.md) and [additional nonlinear/learning alternatives](ONBOARD_LEARNING_NOTE.md). A new18-case point-mass SOCP feasibility screen and four tests are complete; it is not a full TVC or SCvx validation. These additions supplement the original49 overlapping source records rather than relabeling every method as implemented.

**Closest-platform follow-up:** [Linsen, Spannagl and six related papers/theses](ONBOARD_PRIOR_ART.md#closest-electric-tvc-precedents-linsen-and-related-work) now anchor the prior-art comparison. Linsen already combines full-state NMPC and force/torque/actuation-scale estimation in electric TVC flights. The inspected public code copy uses SQP with QP subproblems; its equivalence to the flown revision is unverified. Our reduced QP assays do not reproduce that architecture and cannot establish that published NMPC loses to PID. No new controller simulation or hardware test was performed for this literature follow-up.

**Implemented follow-up:** [Linsen/Spannagl equation-level transfer study](../paper_reproduction/REPORT.md) now compares the full distinct nonlinear architectures with PID,16 U135-derived development branches,45 locked U139 branches and16 post-hoc diagnostics. It preserves real control and records exactly which solver/settings/interface details differ from the papers. The earlier reduced-QP results above are not substituted for this new comparison.

## Decision

**The first physical research investment should be informative command-to-body identification with PID retained.** The most promising controller research direction is uncertainty-aware prediction for delayed, unmeasured actuators. Current simulations do not justify replacing PID or claiming a demonstrated new control contribution.

**ESO is the first conditional controller-test candidate.** It reduces small-event attitude RMS by 17.96% (0.402°) in the new coupled-loop assay, with no added domain exits. Its horizontal-error tradeoff remains: up to 13.2% deterioration in an event/model aggregate. Soft and scenario MPC are lower priorities because their improved numerical feasibility did not produce better recovery. These rankings are for this frozen research baseline, not a qualification of concurrently edited live flight code.

Repeated-task ILC remains a secondary, specialized direction. A matched observer/model-feedforward baseline explains much of the gain previously attributed to advanced methods. The new study finds only a small incremental learning benefit, transfer deterioration, and no benefit from its additional constrained optimizer on the tested solutions. This is a reason to narrow the experimental question, not proof that learning can never help.

The [paper/test plan](PAPER_AND_TEST_PLAN.md) gives falsifiable claims, matched comparisons, prospective splits, ablations and the figure set. It separates worthwhile measurement, a conditional controller experiment and an eventual paper. There has been no physical experiment in this study.

## Research breadth and implementation depth

The two source registers contain **29 convex-method records and 20 learning/data-driven records**, with overlap between them. This is not a count of 49 unique fully reproduced papers. Each entry distinguishes method/equation reading, abstract-only leads, official source inspection and executed implementation. No claim is made that every listed controller has been implemented.

| Family | Mathematical form and practical purpose | Evidence in this study |
|---|---|---|
| Soft-state, offset-compensated linear MPC | Convex QP; avoid infeasibility caused by already-committed delayed motion | New implementation and coupled-loop comparison against previous hard MPC |
| Finite-delay scenario MPC | Convex mean-cost QP with a shared input sequence and separate causal actuator estimates | New implementation; no continuum robust guarantee or minimax claim |
| Tube/output-feedback MPC | Nominal QP plus bounded estimation/disturbance tube and tightened constraints | Primary-source review; no implemented tube theorem |
| Adaptive/LPV MPC | Update/schedule model uncertainty, preserving relevant feasibility assumptions | Review; earlier projected parameter adaptation is not a full adaptive tube controller |
| SLS and time-delay SLS MPC | Convex optimization over causal closed-loop responses and uncertainty bounds | Equations and pinned author MATLAB code inspected; not executed on this vehicle |
| LMI/H-infinity, IQC and robust DOB design | Offline convex sufficient conditions under fixed structures; dynamic uncertainty treatment | Detailed review; bilinear design choices and nonconvex/general IQC-MPC cases identified |
| Reference/command governor | Modify planned references while retaining the inner controller | Reviewed; useful for deliberate motions, not a substitute for surprise-push authority |
| CLF/CBF QP, predictive safety filters | Constrain commands using a valid state/delay/viability model | Reviewed; instantaneous virtual-torque assumptions do not match this hidden actuator loop |
| Exact-priority allocation | Sequential QPs or suitable cone constraints, preserving attitude priority | Reviewed; cannot create independent lateral force/moment authority |
| SOCP/lossless convexification | Convex guidance under the theorem's specific assumptions | Reviewed; not a general convex solution of the servo vehicle |
| Successive convexification | A sequence of convex subproblems for nonlinear trajectory optimization | Original sources and author-linked implementation provenance reviewed; no executed NMPC reproduction |
| Norm-optimal/scenario ILC | Between-trial convex QP in eight reference coefficients | New implementation; 360 synthetic branches with support/query separation |
| Convex experiment allocation | Max-min log-determinant information over a fixed probe library | New implementation; model-conditional validation and out-of-range failure retained |
| Closed-loop SPC/ARX, DeePC, gamma-DDPC/FCE | Identified or behavioral prediction, quadratic uncertainty/regularization costs | Deep paper comparison and two pinned official implementations inspected; no new closed-loop DDPC simulation claim |
| INDI/learned INDI | Incremental acceleration feedback with matched actuation/filter estimates | Earlier implementations re-assessed; no false actuator sensor or teacher signal supplied |
| ESO, L1, composite/integral concurrent learning | Estimate fast disturbance versus persistent parameters | Earlier ESO/adaptation evidence plus new literature; ESO is not relabeled as a complete L1 controller |
| Learned residual/meta-adaptive representation | Learn reusable dynamics features; adapt a small parameter vector online | Earlier matched-feature study retained; better prediction alone did not establish better control |

The detailed [convex review](CONVEX_METHODS.md) and [learning review](LEARNING_METHODS.md) explain assumptions, equations, closest competing work and failure modes. Official-code inspection includes SLS, CL-DeePC and FCE; the successive-convexification notebook was located/pinned but not equation-by-equation reproduced. New study implementations are independent TVC adaptations, not reproductions of all author guarantees.

## Why a published controller can beat PID without doing so here

Predictive control benefits from accurate delayed-state prediction, reference preview and constraints that shape future action. It loses that advantage when actuator phase is wrong, an unreachable state bound causes fallback, or the numerical update misses its deadline. A constant disturbance observer can remove a bias; it cannot generally turn an incorrect delay or resonance into a correct predictor. Softening a model constraint repairs numerical feasibility, not physical authority.

DeePC's original quadcopter result retained a stabilizing inner rate loop and motion capture. Its data captured dynamics omitted by the nominal outer-loop model. Our direct-servo inner loop has a different information and timing problem. A fair next comparison must give nominal identified MPC, SPC and DeePC the same command/body histories and development data. [Original experiment](https://pmc.ncbi.nlm.nih.gov/articles/PMC9291934/), [CL-DeePC source](https://github.com/TUDelft-DataDrivenControl/Automatica2024_CL-DeePC/tree/a68df8afaeb636531794c8daca7665c577b74283).

ILC anticipates error only because a task repeats. It can improve a scheduled motion or repeated disturbance without measuring ring angles, but cannot know the direction and timing of a new hand push. The correct baseline includes the same feedback and nominal feedforward. Four support trials are part of the cost, not free information.

Adaptive and learned controllers are most useful when persistent, observable effects change across conditions and a fixed robust controller must be conservative. Quiet hover data with correlated thrust/voltage and unknown contact forces can make those effects ambiguous. A more flexible feature network does not fix poor excitation. Generic adaptive TVC flight is also already demonstrated: QuadRocket uses a different thrust-vector actuator and measured orientations. Our possible contribution is the measured hidden-actuation uncertainty problem. [QuadRocket](https://arxiv.org/html/2607.02474).

## What information each method actually uses

| Available evidence | Exploited by | Remaining limitation |
|---|---|---|
| Full inertia, lever arm, mass and geometry | Physical prediction, allocation, ring reaction, clearance proxy | Historical/calculated values are uncertain; a fitted gain does not uniquely identify inertia or CG |
| Calibrated servo command mapping and asymmetric travel | Common command bounds and command-driven actuator estimate | No actual ring position/rate measurement or fresh loaded response |
| Bench thrust map and measured flight voltage | Research thrust/effectiveness model; fixed origin voltage and operating-domain selection | Requested/model thrust is not measured in-flight force; no production voltage compensation added |
| Measured U139 attitude, rate, position, velocity and prior commands | Full-loop initial state, controller memory and causal observer warmup | Reconstructed actuator state is a model hypothesis; release timing/contact remain uncertain |
| Completed repeated-trial tracking errors | ILC coefficient updates and support/query evaluation | No future pulse supplied; changed disturbance may defeat the learned correction |
| Prior actuator delay/damping and finite hypotheses | Scenario prediction, identification-probe sensitivities | Finite hypotheses are not calibrated probabilities or an enclosing continuous set |
| Earlier U135/U139 validation failures and strong PID/ESO results | Model hypotheses, stronger baselines and selection restrictions | These flights have already been inspected; no new blind physical validation is claimed |

The full-loop assay closes future position and height control on propagated state rather than replaying future recorded thrust or reconstructed attitude targets. Following the measured origin/prefix, feedback state is exact in the simulator; there is no future IMU/GNSS/barometer noise realization. It tests plant/controller coupling and timing hypotheses, not full estimator robustness.

## Coupled-loop measured-origin comparison

The [verified isolated results and paired diagnostics](../../../out/attitude_learning/research_selection/full_loop/verified/REPORT.md) compare six fixed controllers at eight origins of three U139 push episodes under three previously declared plant hypotheses, plus four origin-onward delay variations: **168 branches**. Multiple origins/models are correlated sensitivities, not independent flights. The strongest two windows are shorter than one second and cannot establish a completed recovery.

All candidates share the same copied baseline command at transfer. They receive past measured commands and current simulated observations; no latent physical ring state or future disturbance is exposed. Original command limits and outer-loop logic are preserved in the recovered source version. A geometric ground/tilt domain exit terminates the forecast and penalizes its unobserved tail; it is not a new flight stop or a contact-dynamics model.

| Fixed method | Small-event pointing RMS | Change versus study PID | Mean XY RMS | Failed QP attempts / all attempts |
|---|---:|---:|---:|---:|
| Study PID baseline | 2.237° | Reference | 1.032 m | No QP |
| Previously selected PID | 2.566° | 14.7% worse | 0.853 m | No QP |
| ESO | **1.835°** | **18.0% better** | 1.093 m | No QP |
| Previous hard MPC | 2.696° | 20.5% worse | 0.907 m | 93 / 2,338 |
| New soft MPC | 2.869° | 28.3% worse | 0.907 m | 2 / 2,338 |
| New scenario MPC | 2.981° | 33.3% worse | 0.920 m | 0 / 2,338 |

Scores average origins within event/model and then weight the two small physical events and three model hypotheses equally. QP counts include all declared branches. The previous tuned PID is an earlier assay's transferred choice, not a globally optimized PID for this assay. No criteria or gains were changed after seeing these results.

ESO clears the predeclared 15% and 0.2-degree numerical improvement screen. Every small event/model average improves in attitude, with the smallest improvement 3.24%. Mean XY RMS increases about 5.9%, and the worst event/model increase is 13.20%, below the declared 20% conditional threshold but still a physical tradeoff to test. There are no small-event domain exits. Every method has the same single strong-event/model 45-degree exit; the censored strong windows do not demonstrate crash prevention.

The MPC variants improve average XY error while sacrificing attitude error, contrary to the team's priority. Worst event/model attitude deterioration is 68.8% for hard MPC, 72.4% for soft MPC and 106.8% for scenario MPC. Some relative height-error regressions exceed 40%, although their absolute average error remains around 4 mm in this optimistic simulator. Do not interpret that simulated height precision as real sensor accuracy.

This aggregate does not mean MPC loses everywhere. Many release/late-origin cases improve by roughly 40–74%; early origins dominate several losses, and one late/model combination also defeats the scenario formulation. Early origins may still include hand constraint/contact in the real episode, while these forecasts apply no future hand force. The result establishes sensitivity to origin/model assumptions, not a measured diagnosis of what MPC would do while a person holds the vehicle.

Softening nearly removes QP fallback, and the finite-scenario formulation removes it in this assay, but neither improves the physical score. This directly separates **solver feasibility from control quality**. The fixed gains, horizon, costs and available actuator information still limit performance; this does not rule out a differently designed MPC after independent identification.

Median per-branch p99 controller-update times are approximately PID 4.19 ms, ESO 4.98 ms, hard MPC 28.97 ms, soft MPC 40.52 ms and scenario MPC 123.85 ms on the concurrently loaded laptop. Maximum branch p99 for scenario MPC is 202.67 ms. The timing includes the candidate inner controller/observer/QP, excluding outer-loop, simulation, logging and ROS transport. This research implementation is unsuitable as evidence of a 100 Hz Pi controller. The entire deployed computation and communication path needs measurement; optimizing it before establishing physical benefit would be premature.

## Constrained learning: a small effect with adverse transfer

The [ILC result](../../../out/attitude_learning/research_selection/robust_ilc/REPORT.md) includes 68 model-sensitivity branches, 40 development branches, 72 final support trials and 180 frozen queries. Two development tasks select the cautious regularization; three distinct final physical hypotheses each have repeat/alternating support and same/opposite/random query disturbances. Those are synthetic model conditions, not new flight records.

| Repeat-support query | Tuned PID + FF | ESO + FF | Projected ILC | Exact constrained ILC | Scenario ILC |
|---|---:|---:|---:|---:|---:|
| Same disturbance | 0.7442° | 0.8166° | 0.7940° | 0.7940° | 0.7990° |
| Opposite disturbance | 0.7701° | 0.8495° | 0.8922° | 0.8922° | 0.8842° |
| Random direction/time | 0.7198° | 0.7297° | 0.7430° | 0.7430° | 0.7402° |

Relative to matched ESO+FF, projected/exact ILC improves the repeated case **2.775%**, but worsens opposite pulses **5.026%** on average. In one physical hypothesis the repeat benefit is 9.42% and reversal loss 17.06%. The scenario objective reduces average reversal harm to 4.085% while reducing repeat benefit to 2.158%. Alternating support produces essentially no learned gain. The stronger PID+FF beats the learned methods overall.

Exact and projected outputs have RMS differences below 3.5e-13 degrees. The extra constraints did not change the selected solutions; this does not prove that every constraint was strictly inactive or that constrained ILC is useless elsewhere. All 48 final QP updates were accepted. The finite-difference command model is fixed around an undisturbed zero-correction trial; it is not a nonlinear ring-state guarantee. A documented solver/runner tolerance mismatch must be harmonized before any future active-bound integration, without rewriting this frozen result.

The attitude-only assay can move 41.3 m horizontally and rise to 30.29 m. It is **not a feasible hovering experiment**. No learning advantage here qualifies a controller for free flight. Four learning trials and nominal-model work must be counted against a 0.023-degree mean incremental benefit.

## Convex experiment allocation: useful, conditional planning

The [implemented design](EXPERIMENT_DESIGN.md) allocates time over twelve fixed small-angle probes to improve information about aggregate gain, delay and damping. It maximizes the worst-design-model log determinant subject to time, axis coverage, weight and energy limits. This is a convex allocation problem; arbitrary bounded waveform design is not generally convex. [Convex experiment design](https://web.stanford.edu/~boyd/cvxbook/), [bounded-input design](https://arxiv.org/abs/1009.5614).

The normalized variance proxy improves by **8.3% and 37.3%** on two separately declared evaluation models, but becomes **88.8% worse** on the 60 ms out-of-range model. Rounded allocation remains within the stated budget. This supports measuring the uncertainty range and designing informative probes, not blindly applying the selected narrow frequency mixture.

All probes reset independently to trim. Noise is an assumed covariance in the information calculation, not noisy feedback. The 96-second active-probe allocation excludes settling/setup and is neither a validated concatenated maneuver nor a hardware command sequence. These scores are not measured identification error, calibrated confidence or flight safety.

## Mathematical distinctions that change the selection

- A finite-model average is not worst-case robust control. Intermediate delays need not lie inside the convex hull of the chosen fractional-delay matrices.
- A soft feasible QP can still predict or produce an unacceptable ring excursion. Report slack, original bound violation and physical modeled excursion separately.
- Two ring inputs cannot independently produce arbitrary two-axis lateral force and two-axis torque. Optimization allocates existing authority; it does not create it.
- In the complete local model, ring inertial reaction gives a command-to-angular-acceleration path after pure delay. Relative degree is not uniformly four. At zero axial torque the inspected local model has imaginary-axis antiresonance zeros around 6.6–7.1 Hz; this is not measured proof of a right-half-plane zero. Hypothetical axial torque coupling can move zeros, but that torque sweep is not flight evidence. See [independent audit](AUDIT.md).
- IQC/LMI analysis may use convex sufficient conditions with fixed choices; simultaneous gain/Lyapunov synthesis can be bilinear. General IQC-MPC and nonlinear TVC are not automatically convex QPs.
- Successive convexification solves a sequence of convex subproblems; its original nonlinear problem remains nonconvex. Lossless-convexification results require their stated controllability, geometry and constraint assumptions.
- CBF/CLF constraints on instantaneous virtual torque do not establish safe behavior of a delayed hidden-servo vehicle. A valid predictor, estimator bounds and remaining recovery space are needed.

## Evidence integrity and limitations

The original full-loop final source guard rejected concurrent edits to unrelated live software. Exact frozen `flight.py`, `position.py` and `flight.yaml` were recovered by SHA-256 from an archived deployment package, copied into an independent explicit-file snapshot, and all 168 branches rerun without changing the protocol's cases or controllers. The rejected output is preserved. All nonruntime trajectory columns match the earlier run exactly; the isolated run's 175-file guard passes. It retains 173 exact dependencies from the original 206-file inventory, excludes 33 explicitly unused modules and adds two package/postprocessing files. This is a rerun, not a waiver of the failed guard.

ILC's numerical branches finished before the observed production-edit timestamps. Its sequential end scan passed, then a standalone audit detected later workspace differences. The original receipt, a missing-helper provenance annex, output checks and concurrent-edit annex are all retained. Filesystem timing supports the chronology but is not an atomic proof of process-loaded bytes. No blanket claim is made that the current workspace still matches either study's original production lock.

The probe design completed its own source guard before these edits. **All 29 focused tests pass against the isolated frozen dependencies.** A combined live-tree run first passed 28 and failed one old-data-loader test because the concurrently updated navigation dataclass removed an archived setting; that compatibility failure is retained in the record. It was not repaired by changing the production code. Mathematical and data-boundary tests are separate from physical validity. No old numerical study, model, dataset or selection has been replaced.

All measured origins come from already-inspected data. Models remain uncertain, some initial states may still include contact influence, and the strong event is censored. Simulation improvements cannot establish that a candidate would prevent the U139 crash. The completed literature/code study provides a better experimental choice and a narrower paper hypothesis; it does not yet establish physical superiority over PID.
