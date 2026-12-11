# Onboard convex optimization and recent guidance: what is already demonstrated

Checked 2026-11-10. Research only; no production or hardware changes. This
addendum answers whether QP, SOCP, LP, SDP, or successive convexification itself
would distinguish this vehicle. It separates hardware evidence, numerical
examples, public implementation inspection, and our proposed adaptation.
The source register is [`onboard_sources.json`](onboard_sources.json).

**Onboard QP, SOCP, and even small structured SDP have already flown on
quadrotors. Convex rocket guidance has flown, and recent sequential conic
guidance has run on flight-computer hardware.** The publishable question cannot
be just which solver class we put on the Pi. A potentially useful distinction is
how guidance accounts for delayed, unmeasured gimbal motion and coupled force
and torque, while preserving the authority of the existing attitude loop.
This exact combination was **not found in the sources reviewed here**; that
is not a first-in-literature claim.

## Closest electric-TVC precedents: Linsen and related work

Follow-up checked 2026-11-10 after the team identified **Raphael Linsen**.
The closest hardware precedents must anchor the comparison, rather than only
generic quadrotor optimization benchmarks.

| Primary source | Method and evidence actually reported | Consequence for this study |
|---|---|---|
| [Linsen, Listov, de Lajarte, Schwan and Jones, ICRA 2022](https://doi.org/10.1109/ICRA46639.2022.9811938), [institutional paper](https://infoscience.epfl.ch/bitstreams/ad287a78-7931-46c9-8028-1e541a1e3a40/download) | Gimbaled coaxial electric TVC; Pi 4 runs point-mass guidance and full rigid-body NMPC directly commanding servo angles and motor commands. EKF estimates external forces/torques and thrust/torque scales. Indoor tracking/wind experiments and outdoor 3 m apogee followed by a landing target 2 m away. | Mandatory nonlinear predictive comparator. Coupled force/moment control, inferred disturbance compensation and onboard optimization are already demonstrated. |
| [Spannagl et al., IROS 2021](https://arxiv.org/abs/2103.04709) | EmboRockETH: Pi 4 optimal guidance and offset-free MPC, Pixhawk attitude/rate loops and allocation. FORCESPRO nonlinear programming; outdoor 10 m ascent then translation/descent, landing within 0.5 m; average guidance/MPC solves 120/30 ms. | Mandatory comparator that retains attitude control. Includes first-order thrust response and estimated offsets; a generic delay model or battery-bias correction is not a new contribution. |
| [Santos, Fonte, Martins and Oliveira, E-Rocket, 2026 author version](https://arxiv.org/html/2512.06535v2) | Two servos and coaxial motors, PX4 plus ROS 2, indoor motion-capture flight with baseline PID trajectory tracking. First preprint December 2025; v2 May 2026 reports IFAC acceptance. | Very close architecture and an independent PID flight baseline. This paper does not demonstrate convex powered-descent optimization. |
| [Sieber, Didier and Zeilinger, Automatica 2025](https://doi.org/10.1016/j.automatica.2025.112466), [extended paper](https://arxiv.org/html/2406.12573v2) | Robust filter-based system-level tube-MPC with asynchronous tube computation. The numerical example is a six-state, two-dimensional VTOL model inspired by RockETH, not a full nonlinear six-DoF flight. | Strong convex robust comparator. Slow tube optimization and faster nominal control are existing ideas. Guarantees depend on the stated linear/polytopic uncertainty assumptions. |
| [Santos et al., QuadRocket, accepted TAES 2026](https://arxiv.org/html/2607.02474v1) | Adaptive backstepping, reduced attitude, control-point transformation and dynamic-surface control; actual indoor flight. The quadrotor is the vectoring actuator. Section VI-A puts the 100 Hz tracking controller in external Simulink, sending commands over RC; VICON supplies body/quadrotor poses. | Useful nonlinear/adaptive comparator, but not evidence of onboard servo-TVC optimization or encoder-free actuation. Do not transfer its sensing and actuator behavior unchanged. |
| [Chih, Li and Peng, ISA Transactions 2024](https://doi.org/10.1016/j.isatra.2024.06.029) | Gimbaled coaxial rotor model, LMI-based robust PID design and Levenberg-Marquardt nonlinear allocation. Publisher abstract explicitly reports numerical simulation validation. | Relevant offline convex/LMI design and nonlinear allocation; not demonstrated onboard SDP or free-flight landing. Full text was not accessible here. |
| [Elke et al., IEEE Aerospace 2021](https://ntrs.nasa.gov/citations/20210000084) | Quadcopter with flexible inverted and hanging pendulums; planar dynamic similarity to a launch vehicle is developed. | Platform/model-validation precedent. The inspected NASA abstract and institutional publication record do not establish onboard convex landing. |
| [Fonte, MSc thesis, 2025](https://scholar.tecnico.ulisboa.pt/records/wbYujRwnOzeMXi5Ps_ehyQkCYrdjMkwJ1J4Q) | E-Rocket nonlinear backstepping and offline smooth trajectory generation; simulation comparison plus early hardware experiments. Institutional abstract says actuator dynamics and aerodynamics are neglected. | Related control design, with an explicitly limited experimental claim; do not merge it with the E-Rocket PID flight or call it validated onboard optimal guidance. Abstract inspected. |

### What the Linsen formulation establishes

The paper's Fig. 3 reports 50 Hz NMPC, approximately 20 Hz guidance and
125 Hz estimation. Section V uses a 2 s tracking horizon, order-six Chebyshev
collocation and reports tracking computation no greater than 18 ms on Pi 4.
This is a reported experiment timing, not our measured worst-case bound.
The full dynamics couple thrust and torque and include measured thrust maps,
servo angle/rate limits and individual motor limits. The nominal state has
13 rigid-body components; the equations do not add measured ring angles,
second-order servo states or a transport-delay queue. A command-rate bound
is not an identified servo dynamic model. Section VII tests a 3.1 m/s fan
disturbance. These experiments demonstrate feasibility; they do not provide
a matched, tuned PID-versus-NMPC comparison on our hardware.

### Convex subproblems versus a convex guidance problem

Linsen's trigonometric, free-time guidance and rigid-body tracking problems
are nonlinear/nonconvex. A publicly accessible code copy uses `SQPBase` for
both `ControlSolver` and `GuidanceSolver`, with `boxADMM` QP defaults and
positive-Hessian regularization. Thus **QP subproblems inside SQP are part of
this implementation**, even though the complete problem is not a globally
convex SOCP and this is not the lossless-convexification G-FOLD algorithm.
Using onboard QPs to solve a nonlinear TVC problem cannot be claimed as new.

The original `EPFLRocketTeam/tvc_drone` URL returned 404 through both web and
GitHub API on this check. The accessible `junwoo091400/tvc_drone` copy retains
the original project URL, Linsen copyright notices and matching model/solver
files, but GitHub labels it `fork: false`. Its equivalence to the exact flown
2022 revision is **unverified**. The author's PolyMPC repository and rocket
application documentation remain accessible. Inspected source is not an
executed reproduction. The copy's motor-difference convention must also be
checked against the paper/documentation before porting.

### Revised comparison and contribution boundary

Keep the existing PID baseline, add the Spannagl-style guidance/offset-free
MPC over attitude control, and separately reproduce the Linsen-style
full-state NMPC plus disturbance estimator. A retained-PID variant must be
labeled an adaptation rather than a faithful reproduction of Linsen's direct
NMPC. Then compare a robust tube/scenario formulation and actuator-augmented
SQP/SCvx using the same measured maps, histories, noise, limits and deadlines.
The earlier reduced QP assays do not reproduce these complete architectures
and cannot establish that their published methods lose to PID.

The defensible research hypothesis is narrower: can a model of hidden servo
states and its calibrated uncertainty improve the usable landing/recovery
envelope across held-out delay, trim and voltage conditions? Include a
nominal actuator-model-only ablation and an offset-estimator-only ablation.
An advantage over an ideal instantaneous actuator strawman is insufficient.
Neither this targeted search nor our existing simulations proves novelty or
physical superiority. These publications have not been newly simulated or
deployed during this follow-up.

## Direct onboard evidence

| Method and primary source | Demonstrated computation and task | What the demonstration does not establish for us |
|---|---|---|
| QP: [Wikner, Arnström, Axehill, 2026](https://arxiv.org/html/2603.09342v1) | DAQP controls a 12-state Crazyflie model at 500 Hz on STM32F405, horizon 15. Compares active-set against TinyMPC. | Runtime depends on problem conditioning and the tested state region; an aggressive input-weight case missed the 500 Hz deadline. Their complexity analysis relaxes processor-state assumptions and omits finite-precision certification. No delayed servo observer is established. |
| SOCP: [Conic-TinyMPC, ICRA 2026](https://arxiv.org/html/2403.18149v2) | Crazyflie hardware uses 50 Hz conic MPC, at most 20 ADMM iterations, with a 1 kHz tracking controller. Tasks include thrust-cone regulation and a conically constrained spiral landing. | The separate rocket landing case is a microcontroller benchmark, not a rocket flight. The fast tracking layer and quadrotor actuation differ from our slow, coupled gimbal. Per-iteration speedups are not universal complete-control-loop speedups. |
| SDP: [TinySDP, RSS 2026](https://arxiv.org/html/2605.13748v1) | Crazyflie runs a planar-position 3×3 PSD lift at 25 Hz, horizon 20, five ADMM iterations; one reported solve is 14.842 ms. A 500 Hz PID tracks the plan. | This is a small geometry relaxation, not an arbitrary large online SDP or 100 Hz attitude replacement. The authors explicitly do not prove recursive feasibility or a formal closed-loop guarantee; the certificate is a per-step geometric check. |
| Rocket convex guidance: [NASA/JPL ADAPT flight report](https://ntrs.nasa.gov/citations/20170008233) | G-FOLD and terrain-relative navigation produced two successful Xombie free-flight demonstrations in December 2014. | It establishes existing onboard convex landing guidance. It does not validate our thrust map, gimbal dynamics, sensing, or low-altitude recovery envelope. |
| Sequential conic guidance: [Kamath et al., 2025, DQG/SeCO](https://arxiv.org/html/2508.10439v1) | Custom PIPG C code runs on the four-ARM-A53 SPLICE computer. The 15-node terrestrial HIL case averages 0.5887 s across 100 divert scenarios and five SCP iterations. | This paper reports HIL for the new solver, not its completed closed-loop flight campaign. Its terrestrial formulation uses independent thrust/torque with allocation outside guidance. Earlier onboard New Shepard computation was open loop: the rocket did not execute its solution. |

The [TinyMPC author repository](https://github.com/TinyMPC/TinyMPC) provides
C++ and code-generation interfaces. The [TinySDP author repository](https://github.com/A2R-Lab/TinySDP)
provides reusable C++ examples. Inspection of the latter's current `types.hpp`
and `admm.cpp` finds dynamic-size Eigen matrices and per-stage matrix
construction in PSD projection. Therefore the public generic implementation
must not be assumed identical to the specialized static-memory firmware
described in its paper. This is a porting/provenance issue, not a refutation of
the reported hardware experiment. Neither codebase was built or timed here.

## LP: mature formulation, weaker onboard evidence in this review

[Bodson's control-allocation study](https://my.eng.utah.edu/~bodson/code/Evaluation%20of%20optimization%20methods.pdf)
already formulates direction-preserving and mixed-error allocation as LPs and
studies implementation cost, including sub-millisecond computations on its
test platform. These are aircraft-model benchmarks, not evidence of a new
TVC flight campaign. [Wang, Zhang, and Li, 2023](https://doi.org/10.1177/09544100231189994)
use polytopal approximations to cast rocket thrust constraints into linear
subproblems; the inspected publisher abstract describes an illustrative ascent
example and potential onboard use, not a measured flight-computer deployment.

Thus this search does **not** establish an onboard LP gap to claim as novelty.
LP allocation and LP trajectory approximations are already prior art. An
application might still be valuable if its affine/polyhedral uncertainty model
is justified and it beats matched QP/SOCP approaches on control authority,
prediction error, and deadline reliability.

## Recent guidance and successive-convexification implementations

| Source | Useful method and inspected implementation | Evidence boundary |
|---|---|---|
| [CT-SCvx, Automatica 2025](https://doi.org/10.1016/j.automatica.2025.112464); [open preprint](https://arxiv.org/html/2404.16826v1) | Augments dynamics with accumulated path-constraint violation, integrates multiple-shooting dynamics, and solves prox-linear convex subproblems. Author code includes 6-DoF and 3-DoF rocket examples. Preprint C benchmark: 42.5 ms mean for its 6-DoF example, 14 outer iterations. | Numerical/code benchmark, not an onboard flight demonstration in this paper. Convergence is to stationary points of the penalized problem; feasible converged points receive the stated KKT result. Finite tolerances and integration accuracy still matter. |
| [CTCS NMPC, IFAC 2024](https://arxiv.org/html/2405.00061v1) | Explicit receding-horizon extension with warm starts and early SCP termination. The inspected author notebook uses CVXPY, ECOS/MOSEK, FOH/ZOH integration and a planar acceleration-input vehicle with quadratic drag. | Numerical reference tracking/obstacle avoidance. It is a useful implementation template, not a servo-TVC model or evidence that prematurely terminated solutions inherit every converged guarantee. |
| [CT-AutoSCvx, SciTech 2026](https://doi.org/10.2514/6.2026-0971) | Combines continuous-time constraints with automatic virtual-buffer penalty tuning and time-interval dilation. | Inspected publisher abstract: numerical conceptual Mars-entry case. No claim of a hardware flight or directly reusable public implementation is made here. |
| [OpenSCvx, August 2026](https://arxiv.org/html/2608.21631) | Modular JAX/Diffrax/CVXPY framework with CTCS, automatic derivatives, parameter caching, optional generated convex solver code and 6-DoF PDG examples. | Public package and interactive/replanning examples do not establish a Pi deadline or an actual TVC flight. Generated convex-subproblem code does not automatically eliminate the outer nonlinear integration/linearization cost. |
| [Online modeling + SCP lunar landing, July 2026](https://arxiv.org/html/2607.02750) | Online RLS/EMA perturbation estimation combined with sequential convex trajectory updates. | Numerical lunar-landing examples. Its lossless-relaxation assumptions include zero minimum thrust, affine direction dependence in velocity dynamics, and magnitude-only control cost. They cannot simply be transferred to our force/moment-coupled gimbal. |
| [GuSTO, 2019](https://arxiv.org/abs/1903.00155); [SCPToolbox](https://github.com/UW-ACL/SCPToolbox.jl) | Established stationary-point convergence framework for control-affine systems with drift. The toolbox contains GuSTO, SCvx, PTR and rocket examples under a common API. | Not a new 2026 onboard result. Merely selecting GuSTO instead of SCvx is not a paper contribution; its assumptions must be checked after actuator augmentation and saturation modeling. |

The [existing convex review](CONVEX_METHODS.md) also covers 6-DoF
continuous-time compound state-triggered constraints and the 2026 space-system
TVC/RCS allocation paper. Those are close prior art for planned motions and
priority allocation; they are not omitted from the novelty assessment.

## What the author rocket example actually assumes

At the pinned CT-SCvx implementation, `rocket-landing-6DoF/ctcs/problem_data.m`
uses 14 physical states (mass, position, velocity, quaternion, angular rate)
plus accumulated constraint states. The decision input is a three-component
body thrust vector and time dilation. It has a thrust moment arm and bounds on
gimbal cone, thrust, body rate, and tilt, but no ring angle/rate states, command
delay queue, encoder observation, or motor-voltage dynamics. We inspected this
file and `sys_cnstr_cost.m`; we did not execute the example or audit every
dependency. The nested `trajopt-util` dependency is also pinned below.

For this vehicle, force and torque must arise from the **same** actual gimbal
state and thrust. A planner that independently chooses lateral force and
attitude torque can request an impossible motion. Likewise, a norm bound on a
virtual thrust vector does not prove a feasible pulse sequence through our
calibration, second-order rings, delay, and motor dynamics. The attitude loop's
correction consumes authority and changes horizontal force; its expected
behavior belongs in the prediction model or a justified uncertainty envelope.

## Beyond trajectory optimization: recovery, invariance, and robust tracking

These sources answer a different question from minimum-fuel landing: which
requested motions and disturbed states can the available actuator authority
actually handle? The distinction matters for a vehicle hovering close to the
floor, where a feasible eventual recovery can still consume too much height.

| Primary source and inspected part | Established result | Adaptation or limitation for this vehicle |
|---|---|---|
| [FaSTrack, Chen et al., 2021](https://arxiv.org/html/2102.07039v2), formulation, hybrid controller, examples and conclusion | Offline Hamilton–Jacobi analysis produces a tracking-error bound and associated feedback; online planning uses the resulting constraint margin. The paper's three examples are numerical and cite separate earlier hardware work. | Its boundary controller must be used when needed; the theorem does not apply to arbitrary unchanged PID. The paper explicitly leaves sensing/model uncertainty as limitations. Full servo/delay augmentation makes gridded HJ expensive; exact decomposition requires suitable dynamics, not an assumed independent roll/pitch split. |
| [Singh et al., SOS model-mismatch tracking, 2019 preprint](https://arxiv.org/html/1808.00649), Sections 3–5 and author code README | Offline SOS/SDP conditions construct a tracking bound and feedback; alternating controller/storage-function optimization is bilinear overall. Author MATLAB code contains PVTOL and aircraft examples. | More scalable than full HJ in the reported examples, but conservative. Our trigonometry, saturation and uncertain actuator history need justified polynomial domains and remainder bounds. An SDP subproblem does not make joint controller synthesis globally convex. |
| [Yin, Seiler, Arcak, 2020](https://arxiv.org/html/2003.05617), Sections II–V | Robust backward-reachable inner approximations use IQCs for uncertainty, including unmodeled actuator dynamics and delays. The actuator case introduces dynamic command states and alternating SOS/SDP steps. A six-state planar quadrotor example takes 1,100/36,000 seconds offline for degree 2/4 storage functions. | Particularly relevant to unmeasured actuators. However, their feedback, disturbance/IQC bounds, initial-state conditions and polynomial model must be respected. This is numerical offline certification, not an onboard SDP flight demonstration or a certificate for our PID/ESO. |
| [Convens et al., ERG, 2021](https://www.frontiersin.org/journals/robotics-and-ai/articles/10.3389/frobt.2021.663809/full), Sections5–8 | A reference governor precedes a pre-stabilized controller. Offline Lyapunov/invariant-set optimization supports explicit runtime margins; control/navigation run on Crazyflie at 500 Hz. No iterative online solver is required. | Closest low-complexity comparator to predictive guidance with retained PID. Their inner/outer loop time-scale separation and quadrotor input model cannot be presumed for slow TVC rings. Recompute the margin for our closed loop and uncertainty rather than copying the published formula. |
| [Hu et al., nonlinear tube MPC, ACC 2018](https://haiminhu.org/wp-content/uploads/2018/11/2018acc_1123_fi.pdf), tube formulation and TableII | Ellipsoidal robust forward-invariant tubes with a faster ancillary feedback law. The complete higher-level RTI step is 81.6 ms, including 77.3 ms integration/sensitivities; the QP itself is 0.6 ms. Lower feedback evaluation is 20 microseconds. | Numerical ten-state quadrotor example, not flight. This clearly shows why solver-only timing is inadequate. Tube evolution and feedback must include our actuator/state-estimation uncertainty; three sampled delays alone are not a tube certificate. |
| [Desaraju et al., robust experience-driven MPC, IJRR 2018](https://publications.ri.cmu.edu/leveraging-experience-for-robust-adaptive-nonlinear-mpc-on-computationally-constrained-systems-with-time-varying-state-uncertainty), author institutional abstract | Gaussian belief propagation and chance-constraint tightening reuse parameterized controllers. Reported experiments include wind/degraded estimates on a quadrotor and vision-based hexarotor localization. | Useful uncertainty-adaptation direction, but this review did not inspect the full derivation/code. A probabilistic bound requires a calibrated distribution; voltage bias, contact and delay mismatch are not automatically Gaussian. This is not selected as an immediate reproduction. |
| [Sun et al., upset recovery, ICRA 2020](https://arxiv.org/html/2002.09425), allocation and experiment sections | A QP suppresses angular-rate components outside available moment authority; outer translation yields to recovery. Controller runs onboard at 500 Hz and demonstrates recovery after a toss with one rotor missing. | Recovery is not defined by attitude alone. Their simulation includes large altitude losses and their flight starts recovery around 2 m, so it cannot justify recovery at 0.6 m on our vehicle. Rotor-force allocation is not our coupled servo allocation. |
| [Li et al., recovery controllable sets, Aerospace 2025](https://doi.org/10.3390/aerospace12030166), dynamics, controllable set and numerical-study sections | Polyhedral approximation plus sequential convex optimization estimates feasible landing initial states; a DNN accelerates later re-planning. | Numerical rocket recovery with assumed-known post-fault thrust range. Its six-dimensional position/velocity set and thrust-aligned-body assumption omit our angular rate and hidden servo state. A learned feasibility classifier is not a worst-case certificate outside its verified domain. |

The first practical object should be an **empirical recovery map**, not a
formal safety claim: measured post-disturbance attitude, angular rate, height
and vertical velocity, crossed with plausible command-history-consistent
actuator states. Plot recovery, minimum clearance and command saturation for
the frozen PID and PID/ESO. Add uncertain thrust gain, delay and trim as
held-out dimensions. A controller can improve attitude error while losing
the low-altitude recovery contest.

For a formal follow-up, distinguish three sets:

- A **controller-specific recovery set** contains states from which the
  retained controller returns to its target while satisfying constraints.
- A **controlled reachable or viable set** allows a chosen policy and a
  specified disturbance class; it is not automatically the same set.
- A **relaxed planning feasible set** comes from a simplified model. It is
  an outer bound on physical feasibility only after proving that every
  admissible physical trajectory is represented by that relaxation.

In particular, our point-mass screen's 8-degree inertial-force cone is a
declared planning constraint, not a proven outer bound on combined body and
gimbal direction. Its infeasible cases reject that planning class; they do
not prove that every physical TVC trajectory with those endpoints is
impossible. Conversely, feasible point-mass plans do not establish tracking.

For command-history-only sensing, set membership should consider all hidden
states consistent with that history and the uncertainty assumptions. A
single best-fit ring trajectory is not enough for a robust certificate.
Start with a planar or local reduction, retain the coupled force and moment,
and identify the neglected-axis bound explicitly. Only then compare an HJ,
SOS/IQC, or local invariant-set result against held-out full-model rollouts.
Keep mathematical certificates conditional on their modeled uncertainty;
the present flight logs do not yet establish a worst-case bound.

## Coherent experimental tracks and decision criteria

| Priority | Question and comparison | Evidence that would justify physical testing or a paper |
|---|---|---|
| 1: achievable references | Fixed PID/ESO with timed target vs a simple reference governor vs local QP/SOCP guidance; use the same 2 m / 4 m task and observation boundary. | Better completion time or tracking at matched clearance, attitude error, saturation and deadline budget. This provides a demanding simple baseline before SCvx complexity. |
| 2: actuator-aware guidance | Add the ring/motor prediction and command-history uncertainty; compare local MPC and SCvx using identical limits and nonlinear plant. | An ablation must show the gain comes from actuator/coupling information, not different limits, oracle state, tuning effort or an easier trajectory. Benchmark the entire replanning loop. |
| 3: recovery envelope | Controller-specific empirical map first; reduced HJ/SOS/IQC or robust invariant-set construction afterward. | Held-out identification of recoverable states, conservative clearance prediction and calibrated uncertainty across voltage/delay/trim. This directly addresses the observed push failures and can be a stronger research contribution than fuel minimization. |
| 4: uncertainty adaptation | Fixed conservative tube vs a justified data-updated tube/constraint margin; later add learned model or warm start. | Wider usable motion envelope without losing coverage on held-out conditions. Report undercoverage and failure, not only average RMSE. Three design scenarios are a finite-grid experiment, not a worst-case proof. |

The physical-test and publication decisions are separate. A simple governor
may be the best next experiment but a weak standalone novelty claim. A
validated hidden-actuator recovery envelope with fair adaptive-guidance
comparisons has stronger research potential, but currently requires new
model-error evidence. RTI-SQP, iLQR/DDP, differential-flatness, geometric and
learning alternatives are assessed in the companion
[`ONBOARD_LEARNING_NOTE.md`](ONBOARD_LEARNING_NOTE.md); they are not excluded
because they are not convex.

## A useful implementation question for this testbed

The simulation work already showed that eliminating QP failures did not
automatically improve disturbance recovery. A better next study asks whether
**planning an achievable reference before the motion** can reduce saturation
and tracking error, with PID/ESO retained as the fast feedback layer.

The concrete candidate is actuator-aware receding-horizon guidance, compared
with a timed trajectory and a reference governor. Use the existing motor and
gimbal mappings; propagate unmeasured states from command history; include
delay uncertainty and force/moment coupling. Begin with fixed-time short
horizontal moves at controlled altitude. After this works in held-out
nonlinear simulations, compare a point-mass SOCP relaxation, local QP,
actuator-aware SCvx, and an uncertainty-tightened version under the **same**
task, observations, limits, tuning budget, and computation deadline.

Necessary qualifications for that comparison:

- A feasible point-mass SOCP is at most a screening result until the coupled
  vehicle and retained inner loop can execute the resulting path.
- SCP subproblems are convex; the whole nonlinear trajectory problem remains
  nonconvex. Report initial guesses, failed solves, virtual-control residuals,
  nonlinear rollout defects, and intersample violations.
- CTCS constrains the chosen prediction model. It does not remove state
  uncertainty, stale measurements, mechanical mismatch, or tracking errors.
  Finite integral tolerance needs an appropriate pointwise bound or explicit
  dense-rollout audit; it is not automatically zero maximum violation.
- Capped iterations control runtime, but do not by themselves make the last
  iterate feasible. Validate a usable previous-plan/PID continuation at the
  application boundary. This research suggestion adds no flight stop rule.
- QP/LP/SOCP/SDP should be selected by the constraint geometry. A small SDP may
  be useful offline for a robustness certificate or uncertainty ellipsoid;
  forcing it into every onboard update without a benefit adds no novelty.

The strongest prospective contribution is a measured tradeoff: how much of the
available TVC motion envelope can be used reliably with command-history-only
actuator estimates, across held-out delay, voltage and trim conditions, at a
real onboard deadline. The reviewed sources leave this specific question open;
the present evidence does not yet show that our proposed implementation works.

## Inspected code pins

| Repository | Exact revision | Inspection |
|---|---|---|
| TinyMPC/TinyMPC | `023f36bd5b27267e1a96ed47a774d120b5707f13` | Author README, code-generation documentation, repository metadata; not executed |
| A2R-Lab/TinySDP | `3acf0f96ddf23f26c51183a64b4ba650a35a4e91` | README, `types.hpp`, PSD projection in `admm.cpp`; not executed |
| UW-ACL/ct-scvx | `a5aba47c6d0f5f13af2bfc01fc470857913442ad` | Wrapper resolves author submodule |
| purnanandelango/ct-scvx | `dbfe7a97ade9277da1416a5a3429736450eb08c5` | Rocket model/constraint setup and solver settings inspected |
| purnanandelango/trajopt-util | `d34b22bf3d6a0fb194054216823bc24a2953310c` | Dependency pin identified; dependency contents not audited |
| UW-ACL/nmpc-ctcs | `758a03951c27571bf146cd6f7fd8ac4a20ed54b4` | Wrapper resolves author notebook |
| sametuzun781/NMPC-CTCS | `236ca6e60ac5ab22c7fd0cc4ab92a31ee4371ed0` | Notebook dynamics, integration and convex subproblem inspected; not run |
| UW-ACL/SCPToolbox.jl | `d5b6691bcbb815cadc268e8c074ca2aa74411920` | README/tree confirm GuSTO/SCvx/PTR and examples; no algorithm reproduction |
| OpenSCvx/OpenSCvx | `07e24ce7ef26eac77736f9b99c69497f1766808c` | Primary package paper and repository metadata; no deployment benchmark |
| HJReachability/fastrack | `ba85024372e3f87f63231a9062bf02c90107ec3d` | Author README and dependency structure; historical ROS 1 Jade implementation, not ROS 2 Jazzy; not executed |
| StanfordASL/Model-Mismatch | `87a8331fd5ea1df58fa805dac3f036065743e81a` | Author README identifies MATLAB/Spotless/MOSEK alternating SOS implementation and PVTOL examples; code internals not audited |
| PREDICT-EPFL/polympc | `1f712f12a96b98e45f2807d79b21683712f811e4` | Author rocket application documentation and solver tree; not built |
| junwoo091400/tvc_drone | `da996af336ad7875bd16970225b32ba2cec84fec` | Non-author copy: `drone_model.hpp`, `control_solver.hpp`, `guidance_solver.hpp`; paper flight-revision equivalence unverified; not executed |
| IntelligentControlSystems/filter-sltmpc | `f688ec4964a5f97391af438a54dbc5c407c23893` | Author README, dependencies and paper linkage; solver implementation not audited or executed |

MIT licenses were displayed for TinyMPC/TinySDP and the CT-SCvx wrapper;
SCPToolbox displays GPL-3.0. Wrapper licensing must not be presumed to cover
every nested dependency. No external implementation was copied into production.

## Search coverage and reading ledger

Search and inspection date: **2026-11-10**. This is a targeted primary-source
review, not a systematic-review claim or an exhaustive novelty proof. The
machine-readable register contains 29 papers/primary records and 14 repository
pins. Repository wrappers and dependencies are counted as separate pins,
not separate reproduced algorithms. No external code was executed here.

| Search family / representative query | Coverage and selection | Reading depth or exclusion |
|---|---|---|
| Linsen, Spannagl, electric TVC onboard guidance, E-Rocket, RockETH robust MPC | Eight closely related papers/theses added; author citation chains and public code checked | Linsen full paper plus architecture/solver page render; Spannagl full relevant sections; E-Rocket, QuadRocket and SLTMPC methods/experiments; Chih/Fonte abstract only; Elke abstract/institutional record. Exact author TVC flight code unavailable; inspected copy explicitly labeled |
| Onboard QP/SOCP/SDP/LP, TinyMPC, TinySDP, DAQP, rocket flight guidance | Direct microcontroller flight, rocket flight report, flight-computer HIL, LP allocation | Main algorithm/experiment sections for DAQP, ConicTinyMPC, TinySDP, DQG; NASA abstract only; LP rocket publisher abstract only |
| Continuous-time successive convexification, CTCS NMPC, OpenSCvx, GuSTO | Recent CT-SCvx/CT-AutoSCvx, warm-started NMPC, author implementations, lossless-relaxation assumptions | CT-AutoSCvx/GuSTO abstract-level claims only; selected CT-SCvx/CTCS code inspected; no author-solver reproduction |
| `Invariant Set Distributed Explicit Reference Governors on-board nano quadrotor` | Onboard explicit governor and offline LMI/invariant-set design | Read architecture, model assumptions, margin construction, tuning and experiments |
| `Real-Time Tube MPC Applied milliseconds`; `Design and flight experiments Tube-Based MPC onboard` | ACC 2018 ellipsoidal tube computation; AR.Drone 2019 flight lead | Full ACC formulation/timing inspected. AR.Drone author PDF timed out and onboard/offboard computation was unresolved, so it is not used for a hardware claim |
| FaSTrack; `Robust tracking with model mismatch SOS optimization approach github` | HJ planning/tracking separation, offline SOS alternative and author code | Read guarantees, controller switching, scalability and examples; historical ROS1/MATLAB code README only |
| `rocket recovery viability kernel thrust vector control 2025 2026`; `recoverability quadrotor reachability actuator dynamics 2024 2025` | IQC actuator uncertainty, QP upset recovery, recent rocket controllable-set planning | Read IQC actuator theorem and example; upset allocator and experiments; rocket model/set assumptions. 2024 fault-tolerant planner publisher access was blocked, so no detailed claim is made |
| Chance-constrained/robust experience-driven predictive control | Degraded-estimate aerial-robot experiments as an uncertainty-adaptation lead | Institutional primary abstract only; retained as a research direction, not a reproduced controller or established fit to our logs |

The older [`CONVEX_METHODS.md`](CONVEX_METHODS.md) owns the broader convex
formulation map (LPV/adaptive/offset-free/scenario MPC, LMI H-infinity,
allocation, CLF/CBF and input-delay barriers). This addendum concentrates on
onboard evidence and guidance/recoverability, while the companion learning
note handles nonconvex numerical and learned alternatives. These are linked
coverage areas, not evidence that all methods were implemented.
