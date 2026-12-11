# Convex control methods: evidence, formulations, and TVC applicability

Date: 2026-11-10. Scope: research selection and simulation only. This study makes
no production PID, vehicle-configuration, Pi, or Pixhawk changes. Concurrent
workspace edits and frozen-run provenance are recorded in [`AUDIT.md`](AUDIT.md).
This review separates a
method worth testing from a claim that could support a paper. Bibliographic
metadata, read scope, implementation provenance, and commit pins are in
[`convex_sources.json`](convex_sources.json). New implementation is
[`predictive.py`](predictive.py); full vehicle comparisons belong to
[`full_loop.py`](full_loop.py), not the earlier attitude-only benchmark.

## Decision

The completed optimization experiment compares **delay-aware MPC with
explicitly relaxed predicted actuator-state constraints** against the same
hard-constrained formulation and PID/ESO controls. The earlier controller could
fail because a ring overshoot was already unavoidable during dead time.
Softening the predicted state bounds repairs that mathematical failure mode;
it does not make the physical excursion acceptable or prove improved recovery.

The verified 168-branch full-loop result does **not** select MPC for an immediate
physical controller change. Hard/soft/scenario MPC worsen the primary
event-weighted pointing RMS by 20.5%/28.3%/33.3% versus the current PID, despite
reducing failed solves from 93 to 2/0 of 2338 attempts. The frozen ESO improves
17.96% (0.402 degrees) and is the leading validation candidate. Favorable
post-release/late MPC origins do not erase adverse early origins or prove the
real hand-release time. See the [verified results](../../../out/attitude_learning/research_selection/full_loop/verified/REPORT.md)
and [independent audit](AUDIT.md). Keep PID as the reference; the literature
priorities below describe future work, not measured superiority of every method.

For a deeper paper, the promising question is **how much constrained control is
possible with delayed, unmeasured actuators, using command history and body
response to quantify the remaining uncertainty**. Generic TVC MPC, a delay
queue, an ESO, or adding a reference governor is already established. The
contribution would need a defensible uncertainty model, an estimator/controller
interface, matched experimental comparisons, and a measured tradeoff between
robustness, available control authority, and computation.

| Candidate | Why test it on this vehicle | Physical-test priority after simulation | Novelty of merely implementing it |
|---|---|---|---|
| Soft predicted-state MPC + causal ESO | Avoids holding the previous command just because delayed ring motion makes the QP infeasible | Remain in simulation: feasibility improves, primary recovery score worsens | Low |
| Common-command finite-delay scenario MPC | Tests sensitivity to the most visible actuator-model error without claiming a continuum guarantee | Remain in simulation: no primary advantage and largest computation burden | Low |
| PID + reference/command governor | Preserves proven inner attitude control; makes planned motion respect predicted reserve | High for deliberate position-test commands; low for surprise-push rescue | Low; TVC governors already exist |
| Offline polytopic LMI/H-infinity controller | Small online computation; independent robustness baseline against MPC | Medium, after observer-error treatment | Low without new uncertainty/estimation result |
| Frequency-response-based DOB filter synthesis | Uses measured command-to-body phase and magnitude to choose disturbance-rejection bandwidth | Medium, after informative identification | Established synthesis; TVC evidence could be useful |
| Output-feedback tube or adaptive tube MPC | Uses uncertainty sets and constraint tightening rather than a single optimistic actuator estimate | Medium-term | Potentially useful with new TVC evidence; theory itself is mature |
| SLS MPC / time-delay SLS MPC | Optimizes feedback responses and uncertainty envelopes; strong modern convex comparator | Simulation first; runtime may be substantial | Strong comparator, not a new method |
| IQC-based robust design/MPC | Represents dynamic uncertainty and delay more faithfully than a constant torque bias | Research direction, not immediate deployment | Requires a new, defensible application/result |
| Exact-priority allocation | Enforces attitude priority when thrust, axial torque, and lateral authority conflict | Useful only in a complete force/moment allocation study | Low |
| CLF/CBF QP or predictive safety filter | Can limit commands according to a verified viability model | Defer until state/delay uncertainty bounds exist | Low for a generic filter; hard estimator/delay problem remains |
| SOCP landing / successive convexification | Plans feasible translation, height, attitude, and thrust trajectories together | Later trajectory task, not an inner-loop replacement | Established rocket guidance literature |

These priorities are engineering judgments from the repository evidence and the
sources below, not claims of measured improvements. No physical test is selected
solely by the old attitude-only mean-error ranking.

## What the TVC model must contain

The study's local state is tilt error, lateral angular rate, two estimated ring
angles, their estimated rates, and past commands. The existing linear helper
contains full-inertia geometric effectiveness and ring inertial reaction. The
actuator observer propagates past commands through transport delay and the
second-order gimbal model; it does not measure rings or RPM. Thrust comes from
the existing command/voltage model. Its uncertainty must therefore accompany
its use in a controller, rather than being called an additional sensor.

Important distinctions for this vehicle:

- A command limit is enforceable in software. A predicted ring-angle/rate limit
  is conditional on the actuator model. Command slew is not measured ring slew.
- Two lateral ring inputs generate both force and moment. They cannot
  independently achieve four arbitrary lateral force/moment requests. Attitude
  priority consumes some of the position-control authority.
- A constant disturbance observer can correct a steady trim bias. It cannot
  generally represent changed delay, resonance, or a frequency-dependent phase
  error as one constant acceleration.
- Approximately 30 ms nominal gimbal dead time plus 13 ms transport is modeled
  in the existing study. During that interval a newly computed command cannot
  undo motion already committed to the actuator queue.
- Three delay models are not an uncertainty proof. Fractional-delay ZOH uses
  matrix exponentials; intermediate delays need not lie inside the convex hull
  of the selected discrete matrices. A continuum claim needs an enclosing
  model set or a validated approximation-error bound.
- Linearized thrust scheduling and a convex QP do not make the original
  nonlinear, saturated vehicle globally convex or globally stable.

## Implemented comparison: what is and is not reproduced

`mpc_soft` keeps the old state cost, input cost, 0.6 s horizon, 10 ms prediction
grid, 20 ms solve period, move blocking, and causal ESO. It replaces only hard
predicted ring/rate constraints with explicit dimensionless slacks. `mpc_scenario`
uses 20, 35, and 50 ms gimbal delays, each plus the same 13 ms transport delay.
Each scenario owns a separate command-driven actuator observer. A single
nominal ESO is shared, so independent biases cannot silently explain away each
model's timing error. All models receive one common future command sequence.

The condensed problem is

\[
\begin{aligned}
\min_{U,s_j\ge0}\quad&\frac1M\sum_j J_j(U)
 +\frac{\lambda_1}{M}\sum_j\mathbf1^Ts_j
 +\frac{\lambda_2}{M}\sum_j\|s_j\|_2^2,\\
\text{s.t.}\quad& U_{\min}\le U\le U_{\max},\\
&\ell_j-D_js_j\le f_j+G_jU\le h_j+D_js_j .
\end{aligned}
\]

Here `D` scales angles by 7 degrees and rates by their configured limits. The
objective is a convex quadratic and every constraint is affine. The first move
equals the previous command at transfer; its allowed change grows over the
existing 0.2 s handoff. This temporary transfer condition is software policy,
not a physical servo limit. Lateral PID integral is not added to the MPC input.

The implementation records solver failures, runtime, numerical residual,
slack size, unrelaxed predicted violations, and physical angle/rate excess.
Eight focused tests cover convexity, unavoidable delayed excursions, first
command continuity, all fractional delays, hard command limits, and poisoning
unused latent simulator fields to check the information boundary. Numerical
success is explicitly separate from a physical constraint guarantee.

This is a **new local TVC adaptation**, not a reproduction of a published
robust MPC controller. The chosen slack weights have not been proved to exceed
an exact-penalty multiplier bound. The finite model average is also not minimax:
an epigraph of several convex quadratic costs generally gives a convex QCQP or
SOCP, rather than an ordinary QP. These distinctions matter when naming results.

## Detailed method audit

### Soft constraints and offset-free control

Kerrigan and Maciejowski show how soft constraints can recover an optimization
solution after a disturbance makes the hard problem infeasible, and when a
penalty is exact on a bounded domain. Arbitrarily choosing a large quadratic
penalty does not supply that equivalence. We use linear-plus-quadratic slack
costs as a documented engineering choice, with actual violations reported.
[Original accepted paper](https://spiral.imperial.ac.uk/bitstreams/eab28a06-a8d9-4c8a-b1d8-16c61b63c105/download)

Offset-free MPC additionally requires an appropriate disturbance model,
detectability/steady-state conditions, and a feasible target. Adding two
integrators or an ESO is not by itself an offset-free theorem. For this vehicle,
the desired equilibrium should solve a constrained target problem using the
estimated disturbance and actual available actuator authority. Clipping an
infeasible trim and logging its residual is honest, but cannot remove that
residual. [Pannocchia and Rawlings](https://doi.org/10.1002/aic.690490213),
[Muske and Badgwell](https://www.sciencedirect.com/science/article/pii/S0959152401000518)

### Tube and output-feedback MPC

For additive bounded uncertainty, tube MPC uses a nominal trajectory plus an
error-feedback law, with tightened sets such as `X minus Z` and `U minus KZ`.
The set `Z` must contain the actual error evolution. The TVC observer has
unmeasured ring states, so a disturbance-only tube around a presumed exact state
is insufficient. Output-feedback MPC explicitly adds observer-error sets;
this is the relevant starting point. Neither a covariance ellipsoid nor the
largest residual in one flight is automatically a deterministic error bound.
[Rakovic and Mayne](https://skoge.folk.ntnu.no/prost/proceedings/ifac2005/Fullpapers/02981.pdf),
[Mayne et al. output-feedback MPC](https://doi.org/10.1016/j.automatica.2006.03.005)

Practical study progression: establish a conservative fixed feedback gain,
construct a command-driven observer error envelope on independent records,
then compare nominal, fixed-tube, and output-feedback tightened MPC with the
same plant/targets. An empty tightened input set is a useful negative finding:
the proposed uncertainty description leaves too little actuator authority.

### Robust adaptive MPC and LPV scheduling

Lorenzen, Cannon, and Allgower separate set-membership parameter updates from
the performance estimate and propagate robust tubes. Persistent excitation
matters for shrinking uncertainty. RLS with a covariance matrix is not the same
as a guaranteed parameter set. In our use, thrust-dependent effectiveness is a
natural schedule, but thrust itself is estimated. A valid model must include
that scheduling error and servo uncertainty. [Author manuscript](https://ora.ox.ac.uk/objects/uuid%3A78236757-fb85-4510-8e17-d75177b667d8/files/mde784f42776700856a572dd6e1c61539)

The low-complexity linear adaptive-tube work is another comparator; it should
be evaluated for lost feasible region as well as mean tracking error. Updating
model matrices while keeping a nominal terminal set unchanged is not a faithful
implementation of its robust guarantees. [Kohler et al., CDC 2019](https://arxiv.org/abs/1909.01813)

### System Level Synthesis MPC

Chen et al. optimize finite-horizon feedback responses and a filtered
uncertainty envelope. Their author code implements SLS plus four tube and two
uncertainty-tightening baselines, providing a much stronger comparison source
than an unrelated tutorial. The pinned MATLAB code uses YALMIP and MOSEK; no
Pi runtime is established. [Automatica 2024](https://doi.org/10.1016/j.automatica.2023.111431),
[pinned implementation](https://github.com/ShaoruChen/Polytopic-SLSMPC/tree/3f6873299ec5d0d2d87630a66486f723788390a4)

The separate time-delay SLS paper gives a convex QP whose decision count does
not grow with delay history. Equations 41 and 45-48 supply uncertainty
containment and tightened constraints. It assumes known state/input history;
estimated ring history needs additional treatment here. The reported desktop
examples take roughly 0.2 s and above for delayed cases, so the paper is not
evidence of 100 Hz operation on our Pi. This is an important existing prior
against claiming novelty for delay-aware MPC alone.
[Chen et al., CDC 2022](https://arxiv.org/html/2209.11841)

### LMI/H-infinity and IQC methods

An inexpensive online comparator can be designed offline with a common
Lyapunov matrix. For a fixed decay rate and continuous-time affine vertices,
`sym(A_i X + B_i Y) + 2 alpha X < 0`, `X > 0` is an LMI, with `K = Y X^-1`.
The guarantee applies to the declared linear convex hull; it does not include
unmodeled saturation, actuator estimation error, or arbitrary nonlinear motion.
Jointly choosing several nonconvex design ingredients is not automatically an
SDP. [Boyd et al.](https://web.stanford.edu/~boyd/lmibook/index.html),
[Kothare et al.](https://doi.org/10.1016/0005-1098(96)00063-5)

IQCs describe dynamic uncertainty including delays. Schwenkel et al. combine
them with tube MPC. A crucial distinction: fixed-feedback/decay-rate tube design
is an SDP, but the general online tube equations and tightening are nonlinear.
Their Remark 4 gives a QCQP reformulation, not an automatic convex QP;
Remark 5 offers a fixed-tube simplification. Thus IQC methods are a promising
robustness direction, but cannot be labeled a drop-in convex controller.
[TAC paper, Remarks 4-7](https://arxiv.org/html/2104.05444)

An especially relevant intermediate option is frequency-response-based DOB
filter design. Wang, Ohnishi, and Koseki optimize a fixed-order Q filter using
iterative convex sufficient constraints; this is not one globally convex
original design problem. Their motion-stage experiment improves on a
single-parameter trial-and-error comparator. Section 5 explicitly warns that
constraints checked at sampled frequencies do not certify the continuous
frequency range. For TVC, a measured command-to-body frequency response could
guide observer bandwidth without measuring servo angle, but MIMO coupling,
closed-loop identification bias, and uncertainty between measured frequencies
must be handled. The paper's observer is not our current ESO.
[IEEJ Journal of Industry Applications 2022](https://www.jstage.jst.go.jp/article/ieejjia/11/2/11_21005770/_pdf)

### Scenario and chance constraints

A common-input model bank is a useful empirical stress controller. Statistical
scenario guarantees require independent samples from a specified distribution
and the theorem's convexity/support assumptions. Eight hand-picked cases or
hundreds of correlated samples from one flight do not yield a chance guarantee.
The standard violation bound involves the binomial tail
`sum(i=0..d-1) binomial(N,i) epsilon^i (1-epsilon)^(N-i)`; the relevant support
dimension and sampling unit must be stated before using it.
[Campi and Garatti](https://marco-campi.unibs.it/pdf-pszip/Campi-Garatti-exact.pdf)

For this project, first retain the accurate name **finite-delay scenario MPC**.
Later compare uncertainty sets fitted on separate flights against random
parameter/delay trials, without treating simulation randomization as a measured
field distribution.

### Reference/command governors

A governor modifies a requested reference for an already stabilized system.
For an affine predictor and admissible polytope, maximizing the admissible
fraction along `v_old + kappa (r-v_old)` is an LP; selecting a nearest vector
command is a QP. A terminal admissible set or equivalent invariant argument is
needed for a genuine constraint claim. Our assessment: this is attractive for
position-test motion while keeping the proven PID, but cannot promise recovery
after an unknown push has already left the viable set. Score the original
requested target, so slowing it does not artificially improve tracking error.
[Garone et al. survey](https://merl.com/publications/docs/TR2016-102.pdf)

There are particularly close priors. A 2021 TVC multibody paper uses cascaded
control and a governor, validated on docked-tiltrotor simulations. A separate
time-delay governor paper includes experimental results and delay-dependent
invariant functionals. Neither should be described as our invention.
[TVC paper](https://doi.org/10.1016/j.automatica.2021.109586),
[time-delay governor](https://dipot.ulb.ac.be/dspace/bitstream/2013/296832/3/TamPaper.pdf)

### CLF/CBF QP and predictive safety filters

A standard CBF constraint is affine in the current control for an appropriate
control-affine model and relative degree; a CLF relaxation trades performance
against feasibility. Forward invariance depends on model/state assumptions and
feasibility, not on calling a QP solver. Here a ring command passes through
delay and servo dynamics before affecting tilt. Applying a relative-degree-one
barrier directly to commanded body moment bypasses that problem.
[Ames et al.](https://ames.caltech.edu/ames2017cbf.pdf),
[high-order CBFs](https://calinbelta.com/wp-content/uploads/2023/12/High-Order_Control_Barrier_Functions.pdf)

Predictive input-delay integral CBFs are already an active research topic; the
2026 preprint addresses predictor errors and compatibility in a vehicle
simulation, not this TVC plant. A predictive safety filter instead checks a
backup trajectory and terminal safe set; its general nonlinear formulation is
not convex. A local affine version can be a QP, but the TVC estimator error and
backup set remain unverified. These are later comparisons, not proof that a
large low-altitude push becomes recoverable.
[Kiss et al., preprint](https://arxiv.org/html/2603.24566),
[Wabersich and Zeilinger](https://doi.org/10.1016/j.automatica.2021.109597)

### Exact-priority and dynamic allocation

Harkegard's sequential least-squares allocation first minimizes virtual-control
error, then optimizes actuator preference without worsening that optimum. A
single weighted sum with a finite large coefficient only approximates this
lexicographic priority. His QCAT implementation is an author-maintained
reference for active-set allocation. [QCAT](https://www.research.harkegard.se/qcat/intro.html),
[original CDC paper](https://doi.org/10.1109/CDC.2002.1184694)

For the present vehicle, a two-by-two lateral allocation has no free actuator
nullspace to exploit. The useful extension is joint thrust/axial/lateral
allocation, with attitude priority and the measured motor/gimbal maps. It must
respect force-moment coupling. A QP after local linearization is only locally
convex; motor-map nonlinearities and sequential relinearization remain outside
that convex subproblem. Dynamic allocation also needs actual-state estimates,
not a claim that command increments equal physical actuator motion.

A close 2026 space-allocation paper directly parameterizes TVC force vectors
and combines them with RCS inputs. Its Eq. 8 replaces the nonconvex minimum
thrust norm by a conservative axial-thrust interval; the positive cone can be
expressed as an SOC. This is a useful alternative to angle linearization, but
its weighted objective is not exact lexicographic priority, and the quadratic
constraint solver is explicitly not yet qualified by processor-in-the-loop
testing. Our asymmetric ring geometry, servo dynamics, and absence of RCS
redundancy remain separate problems.
[Ramirez, Veenman, and Alonso, EuroGNC 2026](https://eurognc.ceas.org/archive/EuroGNC2026/pdf/CEAS-GNC-2026-065.pdf)

### SOCP, lossless convexification, and successive convexification

Lossless convexification relaxes particular nonconvex input constraints under
specific assumptions; it is not a universal convexification of arbitrary rocket
dynamics. Discrete pointing constraints can need extra care even when a
continuous formulation is lossless. [Malyuta and Acikmese](https://arxiv.org/abs/1911.09013),
[discrete pointing-constraint analysis](https://arxiv.org/abs/2501.06931)

Six-degree-of-freedom powered-descent SCvx instead solves successive convex
subproblems using linearization, trust regions, and virtual controls. The
original problem remains nonconvex. It is a good later trajectory-planning
comparison for the TVC architecture, but the rocket demonstrations do not model
our unmeasured slow hobby-servo dynamics or establish a 100 Hz Pi attitude loop.
[Szmuk and Acikmese](https://arxiv.org/abs/1802.03827),
[state-triggered constraints paper](https://arxiv.org/abs/1811.10803)

The 2025 continuous-time compound-constraint extension has an author-linked
implementation. Its outer repository contains a submodule, so both revisions
are recorded below. This matters for reproducibility: citing only an animation
or the outer README does not pin executable code. Its numerical demonstration
does not constitute validation on this vehicle.
[paper](https://arxiv.org/abs/2510.09610),
[pinned executable notebook](https://github.com/sametuzun781/CT-cSTC/blob/1dda313b01c7e9e41665224669f4ed08ac2fec17/CT-cSTC.ipynb)

## What would justify a physical experiment or a paper

1. **Matched full-loop evidence.** Compare fixed PID, fairly tuned PID, PID+ESO,
   hard MPC, soft MPC, and finite-delay MPC with the same initial observations,
   command prefix, outer loops, ground reference, limits, and disturbance
   protocol. Do not replay future measured thrust/attitude targets into the
   candidate while claiming closed-loop recovery.
2. **Separate performance and model validation.** Use measured post-disturbance
   states only as initial conditions. Report mismatch to held-out real response
   separately from method-to-method simulation improvements. Contact/release
   timing uncertainty must be a sensitivity range, not hidden parameter tuning.
3. **Count full recovery costs.** Report attitude error, peak rate, settling,
   altitude/clearance, translation, saturation time, actual ring-model excess,
   slack, fallback/solve failures, and deadline misses. Attitude improvement
   accompanied by ground contact or large drift is not a winning flight result.
4. **Ablate the supposed advantage.** Exact vs mismatched delay; measured-history
   vs zero actuator initialization; nominal vs varying thrust; constrained vs
   unconstrained recovery; weak vs strong pushes; new actuator model vs old.
   Compare with a fixed robust gain before attributing benefit to adaptation.
5. **Keep claim levels distinct.** Unit tests establish implementation facts;
   simulations establish behavior under models; bench identification establishes
   model information; actual flight establishes experimental performance. None
   substitutes for the next level.
6. **Measure runtime on the intended computer.** Include model condensation,
   matrix exponentials, observer banks, solver setup, and scheduling jitter.
   The current Python study rebuilds matrices/solvers and is not flight-ready
   merely because OSQP itself is fast. Optimize only a candidate that wins the
   model-validity and worst-case comparisons first.

An interesting paper could show when learned/estimated actuator uncertainty
allows a less conservative robust controller, and when narrow authority makes
PID preferable. A negative result after a fair comparison is useful. Calling
every advanced method better than PID, or inferring novelty from absent servo
sensors alone, would not be supported by the reviewed literature.

## Reproduction and source boundaries

- SLS author code inspected at commit
  `3f6873299ec5d0d2d87630a66486f723788390a4`: README, `mpc/SLS_MPC.m`, and
  `mpc/Tube_MPC_Homothetic.m`. Readback confirms system-response affine
  constraints and norm-based uncertainty containment; the baseline code is an
  implementation by the SLS authors, not necessarily each baseline's authors.
- CT-cSTC outer commit `a1b5ed03e66389b04ecc24f4dbe78b1e2b121e63`, submodule
  `sametuzun781/CT-cSTC` commit `1dda313b01c7e9e41665224669f4ed08ac2fec17`.
  Repository structure and notebook availability verified; notebook equations
  and reproduction were not audited here.
- `EmbersArc/SCvx` and forks were not treated as the original authors' code.
- Public visibility is not a verified reuse license. No external implementation
  was copied into the production controller. Source licenses must be checked
  before importing code; new `predictive.py` uses the repository's existing
  model helpers and independently expressed QP assembly.
- The source catalog records abstract-only versus equation/code inspection.
  Unread papers are not represented as reproduced methods.
