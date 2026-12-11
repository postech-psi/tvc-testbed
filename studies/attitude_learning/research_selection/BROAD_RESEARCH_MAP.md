# Broad research map: beyond optimization labels

Search date:2026-11-10. This is a broad, targeted primary-literature review organized around the testbed's limitations. It is not an exhaustive systematic review and cannot establish a first-in-literature claim. The original49 overlapping source-register entries are extended by the onboard/guidance and learning notes, with explicit reading depth and author-code evidence.

Start with the physical problem: small recovery height, one coupled thrust-vector mechanism, narrow travel, slow uncertain rings, unavailable actuator sensing, limited historical excitation and a working PID baseline. A method earns its place by addressing one of those limitations with the available observations. A new acronym or optimization class is not enough.

## Coverage and selection

| Family | Mechanism that could improve this vehicle | Information/assumption that must be checked | Research priority |
|---|---|---|---|
| Better PID/PI, gain scheduling, anti-windup | Capture the simplest improvement and preserve useful authority | Same tuning budget, current loaded response, joint attitude/XY metrics | Mandatory baseline |
| Geometric/reduced-attitude control | Respect the thrust-axis geometry and avoid wasting control on unimportant twist | Correct frame/sign mapping; finite attitude/rate authority | High-value structural comparison |
| Control-point transformation / integrated guidance and control | Account explicitly for the same force producing translation and rotation | Coupled model and CG/inertia uncertainty; transformed point versus actual clearance | High-value model/formulation comparison |
| ESO/DOB/ADRC | Estimate slowly changing trim and force/moment mismatch from body response | Causal input alignment, delay/phase, noise, saturation and I ownership | First conditional controller experiment |
| L1/composite/concurrent adaptation | Separate persistent parameters and filtered uncertainty; reuse informative data | Excitation, regressor validity, bandwidth and uncertainty bounds | Simulation after identification |
| INDI / learned INDI | Use measured incremental acceleration response to reduce model dependence | Differentiation noise and matched actuator/measurement filtering; unavailable ring truth | Keep as a careful comparator |
| H-infinity / LPV / LMI robust synthesis | Trade nominal performance for controlled sensitivity across a model family | Valid uncertainty family and output-feedback state estimate | Strong inexpensive-online comparator |
| Frequency-response DOB synthesis | Choose rejection bandwidth from measured phase/magnitude rather than a guessed observer gain | Reliable loaded FRF and grid/continuum limitations | High after informative measurements |
| Sliding-mode / super-twisting | Reject bounded matched disturbance with a nonlinear robust law | Relative degree, delay, noise, command bandwidth and saturation | Secondary; matched-budget comparison required |
| Reference/command governor | Slow or reshape requested motion while retaining the proven attitude loop | Predictive tracking envelope and feasible reference set | High for planned2m/4m motion |
| Scheduled linear MPC / QP | Preview and constraints with cheap fixed structure | Accurate local delayed-state predictor | Strong optimization baseline; current tested versions do not win |
| Tube, stochastic, adaptive MPC / SLS | Represent uncertainty and reserve authority explicitly | Calibrated/bounded uncertainty, estimator error and feasible terminal design | Main predictive research branch |
| SOCP uncertainty tightening / D2PC | Directional, input-dependent uncertainty restrictions | Identified covariance/set coverage under feedback and model mismatch | Worth comparing against same-data QPs; established mathematics |
| Nonlinear RTI-SQP / acados | Update nonlinear prediction efficiently in a receding horizon | Derivatives, warm start, integration cost and usable iterate under time cap | Required practical SCvx comparator |
| iLQR/DDP / ALTRO | Exploit temporal structure for nonlinear planning and feedback | Constraint treatment and nonlinear rollout feasibility | Required nonlinear-planning comparator |
| SCvx / GuSTO / CT-SCvx | Solve nonconvex trajectory problems through convex subproblems | Coupled actuator model, virtual-control convergence and intersample checks | Credible guidance project, not yet qualified |
| Flatness / smooth reference shaping | Use geometry/derivatives to generate inexpensive realizable motions | Verify flatness for this augmented actuator model; avoid invalid quadrotor inverse | Cheap planned-motion comparator |
| Reachability / viability / recoverability | Determine which disturbed states can recover before losing clearance | Conservative reduced model, uncertainty coverage and policy realization | High scientific value for the actual push question |
| CBF/CLF and predictive safety filters | Modify an otherwise useful command to preserve a modeled set | Delayed input, hidden state, feasible backup and sensing error | Later, after the recovery model exists |
| ILC / repetitive learning | Anticipate repeatable task error using completed trials | Repeatability, support cost and distribution shift | Narrow secondary task; current added gain small |
| Closed-loop SPC / DeePC / FCE | Learn predictive behavior and uncertainty from the same histories | Feedback-noise bias, excitation rank, memory and same-data comparison | High identification/prediction comparator |
| GP / neural residual / meta-adaptation | Learn systematic effects missed by physical or linear predictors | Whole-condition separation, uncertainty calibration, nontrivial residual structure | Conditional; must first beat constant/physical/ARX features |
| Koopman/latent linear prediction | Make a nonlinear predictive approximation cheap online | Finite lifting error, input structure and sensor-history state sufficiency | Lower priority than small identified models here |
| Safe Bayesian tuning / event-triggered retuning | Improve the existing controller with limited experiment evaluations | Safe starting set, regularity assumptions, battery/load nonstationarity | Useful experiment design, limited novelty alone |
| Active identification / dual control | Choose informative commands while controlling the vehicle | Exploration must fit the recovery/authority budget; uncertainty must be meaningful | Later; fixed probe design is a simpler first step |
| MPPI / sampling-based nonlinear control | Handle complex nonlinear rollout costs without Jacobians | Enough rollouts, constraint treatment and timing on actual hardware | Lower priority than structured methods on this small Pi task |
| Learned warm starts / active-constraint prediction | Reduce repeated optimizer cost | Must preserve feasibility checking and generalize to changed initial states | Only after optimization time is the demonstrated bottleneck |

Reinforcement learning remains outside the implementation scope previously requested by the team. This does not exclude supervised residual learning, meta-adaptation, system identification, Bayesian tuning or learning a solver warm start. A wide review need not implement every family or reopen settled hardware choices.

## Close precedents that change the novelty assessment

- A **gimbal-based coaxial rocket-type UAV** already appears in Chih/Li/Peng's2024 ISA Transactions paper. It combines robust PID/LMI design with Levenberg–Marquardt nonlinear allocation; the inspected publisher evidence is numerical simulation. The vehicle category and “LMI+TVC” are therefore not sufficient novelty. [Primary source](https://doi.org/10.1016/j.isatra.2024.06.029).
- **Adaptive free-flight TVC** is already represented by QuadRocket, though its quadrotor thrust actuator and measured orientations differ from this servo vehicle. Its control-point/reduced-attitude formulation is a useful structural comparison. [Primary source](https://arxiv.org/html/2607.02474).
- **Onboard SOCP and SDP** have small-quadrotor demonstrations; sequential conic rocket guidance has flight-computer HIL. Their exact evidence and code differences are in [ONBOARD_PRIOR_ART.md](ONBOARD_PRIOR_ART.md). A solver-class novelty claim is unavailable.
- **Identified uncertainty with an online SOCP** is already a data-driven predictive-control topic. D2PC also treats output feedback and offline uncertainty design; current work cannot claim these ideas as newly invented. [Additional equations/assumptions](ONBOARD_LEARNING_NOTE.md).
- **Adaptive solver initialization** and **online modeling plus SCP guidance** also have recent precedents. The same learning mechanism must be compared with better physical prediction and efficient nonlearned warm starts before calling it the reason for improved flight.

## Additional primary-source leads and what was actually read

These supplement the detailed agent source registers. They are not all implementation reproductions.

| Primary source | Reading depth in this extension | Implication for selection |
|---|---|---|
| [SafeOpt-MC, Machine Learning2021](https://doi.org/10.1007/s10994-021-06019-1) | Methods/experimental setup and author-code link inspected | Experiments use motion capture and a retained proprietary inner loop. Safety claims rely on the stated model/regularity/initial-set assumptions |
| [Event-Triggered SafeOpt, L4DC2024](https://proceedings.mlr.press/v242/holzapfel24a/holzapfel24a.pdf) | Abstract, mechanism and experimental introduction inspected | Changing hardware/conditions can invalidate a previous tuning model; restart/backup is an existing idea, not an assumption-free guarantee |
| [Active learning of discrete dynamics,2022/2023](https://arxiv.org/abs/2210.12583) | Primary abstract inspected; full proof/code not audited here | Real quadrotor experiments motivate identification/control co-design, but the described uncertainty conditioning is heuristic; not a direct proof for hidden servo state |
| [Dual MPC for nonparametric uncertainty,2025](https://arxiv.org/abs/2511.08542) | Primary abstract inspected | A contingency-plan formulation trades tracking for information; numerical nonlinear-system evidence, not this vehicle's onboard result |
| [Robust MPPI,2021](https://arxiv.org/abs/2102.09027) | Primary abstract and stated validation scope inspected | Tracking-controller capability belongs in the predictive architecture. Hardware evidence is AutoRally; neither conic constraints nor Pi flight timing follow |
| [SMC with DOB, Drones2023](https://doi.org/10.3390/drones7050328) | Method/experimental summary and chattering modification inspected | Real disturbance experiments and a tuned PID comparator exist. Their saturation approximation and bandwidth assumptions matter for our resonant servo |
| [Deep Koopman MPC,2025](https://arxiv.org/abs/2508.13795) | Primary abstract inspected | Numerical quadrotor results only; a lifted linear predictor is not a guarantee that our unmeasured actuator dynamics become known or globally linear |

Survey search results were used to discover terminology, not as the sole evidence for a technical guarantee. Performance claims above are tied to original papers, official repositories or the local experiments. An inaccessible full text is recorded as such rather than described as fully reproduced.

## Search strategy and stopping rule for this round

The search crossed **problem**, **mechanism**, **information** and **implementation** axes:

- Problem: rocket-type/coaxial-gimbal UAV, TVC, powered descent, short translation, low-altitude recovery, constrained multibody flight.
- Mechanism: geometric/control-point, PID/observer/adaptation, robust/tube/SLS, nonlinear MPC, SCvx/GuSTO, data-driven prediction, repeated-task learning, reachability, reference governance, tuning and active identification.
- Information: body/output feedback, hidden actuator, unknown input delay, limited excitation, matched filtering, feedback-correlated noise and uncertainty calibration.
- Implementation: original hardware/SITL/HIL versus simulation, onboard whole-cycle timing, official code and submodule pins, code generation, available sensor/compute path.

Representative additional queries included `rocket-type gimbal coaxial nonlinear attitude`, `onboard SOCP SDP MPC Crazyflie`, `recent continuous-time successive convexification powered descent`, `output feedback unknown input delay data driven control`, `quadrotor active learning predictive control`, `event-triggered safe Bayesian optimization`, and `recoverability reachable set thrust vector control`. Older foundational work is retained when it prevents a false novelty claim; recent2025–2026 guidance and implementations are checked separately.

This round stops at a justified experimental shortlist, not an arbitrary paper count. Remaining tasks are explicit: loaded identification, matched nonlinear guidance implementation, timing and new physical validation. More literature without those measurements cannot establish that a proposed controller will beat the retained baseline.

## Four coherent projects rather than an algorithm contest

1. **Immediate control experiment:** identify loaded dynamics and compare retained PID with the frozen causal ESO. Test the observed attitude/XY tradeoff and noise/delay sensitivity in new independent conditions.
2. **Guidance project:** smooth2m/4m references, a command governor, point-mass SOCP and actuator-aware SCvx/RTI-SQP under the same tracking controller and reserve constraints. Measure achievable motion and full planning latency.
3. **Information/control paper hypothesis:** same-data nominal QP, FCE-QP, fixed-tightening QP and uncertainty-dependent SOCP using validated command-history/output predictors. Quantify uncertainty coverage, available authority and held-out recovery/trajectory performance.
4. **Recovery-limit project:** map clearance versus tilt/rate/velocity and pending actuator motion. Separate states no tested controller can recover from states recoverable only with better modeling/control. No method can undo motion already committed during delay or create thrust/height reserve.

The third and fourth are stronger research hypotheses than simply putting a more expensive optimizer on the Pi. Their originality remains to be established against the identified close precedents, and their value depends on prospective physical evidence rather than a favorable synthetic mean.
