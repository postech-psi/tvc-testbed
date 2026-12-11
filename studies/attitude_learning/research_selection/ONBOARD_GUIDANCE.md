# Onboard optimization and guidance: what could work here

2026-11-10 follow-up to the user's LP/QP/SOCP/SDP, successive-convexification and broader-literature questions. This is an implementation assessment plus an explicitly optimistic guidance screen, not a deployed planner or a claim of validated SCvx control. Read the [onboard prior-art audit](ONBOARD_PRIOR_ART.md) and [broader method map](BROAD_RESEARCH_MAP.md) alongside it.

## Answer for this vehicle

**Onboard optimization is technically plausible; choosing a cone does not establish novelty or physical benefit.** QP and SOCP are credible online building blocks. Successive convexification is a credible way to generate a short, actuator-aware trajectory, initially offline and then at a slower guidance rate. SDP is relevant for offline robust synthesis/certification and potentially online relaxations, but no current task requires an SDP merely to make this project novel.

The first useful guidance task is a small rest-to-rest transfer or smooth return to a fixed hover point, with attitude priority and explicit thrust/servo reserve. The eventual landing task must include clearance and contact uncertainty. An electric demonstrator should optimize tracking, effort, command smoothness and recovery reserve; copying a variable-mass fuel-optimal lunar descent objective would solve the wrong problem.

The existing negative inner-loop MPC result does not reject trajectory optimization: it addresses a different placement of the optimizer. It does warn that an optimizer built around the wrong actuator dynamics can be worse than PID even when every solve succeeds.

## Problem class versus control algorithm

| Class | What would use it here | Online assessment | What would not count as novelty |
|---|---|---|---|
| LP | L1/L-infinity reference correction, polyhedral reachability and allocation approximations | Small fixed LPs are plausible; nonsmooth/bang-bang commands need separate treatment | Replacing a quadratic cost with an absolute-value cost |
| QP | Scheduled linear MPC, command governor, constrained least-squares allocation, FCE expected-quadratic prediction | Best initial optimization baseline; reuse fixed sparsity and warm starts | QP-MPC onboard or adding known box limits |
| SOCP | Exact circular force/speed cones, ellipsoidal uncertainty tightening, norm-bounded recovery envelopes | Strong candidate if the norm constraint captures information a QP approximation loses | SOCP onboard a small drone; already demonstrated |
| SDP | Offline common-Lyapunov/H-infinity synthesis, uncertainty/covariance design; online lifted rotation relaxation if justified | Prefer offline initially; online is possible in specialized formulations and already demonstrated | “First onboard SDP” or assuming every semidefinite relaxation is tight |
| SCvx/SCP | Iteratively linearize nonlinear coupled translation/attitude/actuator dynamics and solve convex subproblems | Suitable research planner; whole replanning cycle and nonlinear feasibility must be checked | Calling the original nonlinear problem convex, or using a standard rocket example unchanged |
| RTI-SQP / iLQR / DDP | Alternative fast nonlinear prediction with different constraint handling and warm-start behavior | Mandatory comparisons if claiming SCvx's speed or quality advantage | Comparing only against an untuned or inaccurate linear MPC |

SCvx is an **algorithm**, whereas LP/QP/SOCP/SDP describe its possible subproblems. A convex quadratic cost with affine constraints is a QP. Adding Euclidean norm constraints generally makes it conic; rewriting that quadratic cost as a rotated cone is a representational choice, not a new controller. Integer mode choices introduce mixed-integer problems and a different timing burden; they are unnecessary for the first smooth transfer experiment.

For a tiny onboard allocation study, hold total-thrust/axial-torque policy fixed and optimize only the two ring commands. The existing allocator already inverts a2×2 moment map and performs nonlinear refinement; unconstrained optimization has little new authority to exploit. Compare a2-variable box-QP against exact enumeration of its9 active sets and the existing allocator. Then compare a3-variable LP minimax residual and a4-variable residual/uncertainty SOCP only where saturation, uncertainty or reserve changes the decision. Equal measured performance metrics and limits are essential because these different objectives do not constitute a pure solver speed contest.

The laptop has OSQP/Clarabel/SCS/HiGHS through CVXPY; OSQP code generation is available. The checked Pi Dockerfile does not install these conic solvers, and actual Pi availability/timing was not queried. Use fixed-pattern numeric updates, including changing effectiveness matrices, and benchmark estimator→optimizer→mapping→transport. [OSQP code generation](https://osqp.org/docs/codegen/index.html), [CVXPY parameter caching](https://www.cvxpy.org/tutorial/dpp/index.html), [CVXPYgen LP/QP/SOCP support](https://github.com/cvxgrp/cvxpygen).

## A meaningful SOCP difference from QP

Suppose an identified predictor gives a scalar constrained response

    y = nominal_prediction(U) + theta_error' phi(U),
    theta_error = L z, ||z||_2 <= rho,

where the regressor phi is affine in future inputs U and L/rho are fixed for this optimization. Its robust upper bound is

    nominal_prediction(U) + rho ||L' phi(U)||_2 <= y_max.

This is a second-order-cone constraint. It reserves more authority in directions with larger model uncertainty. A constant scalar tightening can remain a QP but discards the input-dependent directionality. An expected quadratic prediction error with fixed covariance can also remain a QP: SOCP is not required just because a covariance matrix exists.

These ideas already occur in data-driven stochastic MPC and D2PC. The novel question cannot be the equation alone. It would need to concern a defensible uncertainty model from command/body histories, the delayed coupled actuator, and a measured improvement over same-data nominal, fixed-tightening and uncertainty-cost QPs. Gaussian asymptotics or an arbitrarily chosen model ensemble do not establish a calibrated finite-data guarantee. Exact primary sources and assumptions are in [the additional learning note](ONBOARD_LEARNING_NOTE.md).

## The dynamics a serious SCvx model must include

Use the measured/reference vehicle parameters and the existing frame convention. At minimum retain position, velocity, quaternion/reduced attitude, angular rate, motor thrust state, both ring angles/rates and past-command transport state. In structural form,

    m v_dot = m g + R(q) F_body(delta, motor_state),
    I omega_dot = r x F_body + axial_torque - omega x I omega
                  + modeled ring inertial reaction,
    ring_ddot = wn^2(delayed_command - ring) - 2 zeta wn ring_dot.

The exact repository equations and signs, not this schematic, own the implementation. The same ring creates force and moment; force and torque cannot be optimized as independent controls and allocated perfectly afterward. The model must retain the measured/reference asymmetric travel, ring-rate limits, motor lag, voltage-dependent thrust hypothesis and the team's attitude priority. Command delay needs a command-history state or equivalent causal discretization, not a fictitious extra measured state.

The model references are mass1.1733kg, lever arm97mm, lateral inertia about0.034kg m², approximately±7° calibrated ring travel, nominal30ms gimbal delay plus13ms transport, ring natural frequencies12.3/10.3Hz, damping0.13/0.40, and nominal0.10s motor lag. These are archived model references; not every quantity has been remeasured on the loaded present vehicle. The actual ring angles remain unobserved.

At each SCvx iteration, linearize a discretized nonlinear rollout:

    x[k+1] = A[k] x[k] + B[k] u[k] + c[k] + virtual_control[k].

Use appropriately scaled trust/proximal regions, an explicit penalty for virtual control, and an acceptance rule based on the nonlinear merit change. Stop only when the relevant dynamics defects, original constraints and terminal tolerances meet declared bounds, or report failure/time limit. A nonzero virtual-control slack is not a physically achievable force. Keep its values in every log.

Then propagate the candidate controls with the original nonlinear plant at a finer grid, including delay, motor/ring dynamics and current actuator-state uncertainty. Check intersample tilt/rate/clearance/command constraints. CT-SCvx provides a principled continuous-time path-constraint formulation under its assumptions; it does not remove model error or guarantee that an unconverged iterate is safe. [CT-SCvx, Automatica2025](https://arxiv.org/abs/2404.16826).

## Recent implementations worth adapting

| Source | Useful part | What must change here |
|---|---|---|
| [OpenSCvx, Aug2026](https://arxiv.org/abs/2608.21631), [official package](https://github.com/OpenSCvx/OpenSCvx) | Modular nonlinear models, continuous-time constraints, nonlinear propagation and rocket/receding-horizon examples | Port the repository's coupled actuator physics to supported symbolic/JAX dynamics; independently check derivative/rollout parity. The existing NumPy/ROS program is not automatically a compatible differentiable plant |
| [CT-SCvx2025](https://arxiv.org/abs/2404.16826) and [compound state-triggered PDG2025](https://arxiv.org/abs/2510.09610) | Sparse-grid path constraints, time dilation, penalized nonlinear defects | Begin with fixed final time and simple transfer constraints; do not add logical landing modes before the basic model works |
| [Onboard dual-quaternion guidance,2025](https://arxiv.org/html/2508.10439) | Coupled pose representation, cone projections and efficient sequential conic implementation | Its tested terrestrial guidance permits independent force/torque with allocation outside guidance; our single gimbaled thrust axis must be modeled explicitly |
| [Online identification plus lunar SCP, July2026](https://arxiv.org/html/2607.02750) | Feed an estimated correction into the affine dynamics of each convex subproblem | Numerical3D lunar example; its zero-minimum-thrust/direction assumptions and variable-mass physics do not validate a servo-coupled electric hopper. Generic RLS+SCvx is already proposed |

The prior-art audit also covers embedded TinyMPC, Conic-TinyMPC and TinySDP. Their small-drone execution makes onboard optimization plausible, but neither their sensor/actuator models nor their reported rates are Pi timing measurements for this application.

## What was tested here, and what was not

The [new SOCP guidance screen](../../../out/attitude_learning/research_selection/guidance_screen/REPORT.md) solves declared2m/4m rest-to-rest transfers under constant-height point-mass dynamics, thrust norm, speed and inertial force-cone constraints. It uses the archived mass and a separately stated delivered-thrust hypothesis. The 8° force-cone assumption is inspired by the archived body-lean limit but is **not the same physical constraint**: body attitude and ring deflection both affect inertial thrust direction.

This is a conditional optimistic planning screen, not SCvx and not a full-vehicle feasibility test. It omits attitude and torque coupling, servo/motor dynamics, estimation noise and actual tracking. It can reject a translation schedule under the declared force/speed bounds; those bounds are not a proved outer description of all physical TVC motions. Therefore neither a feasible result nor an infeasible result certifies the corresponding full-vehicle conclusion. Fine-step replay checks the same point-mass equations, not independent physical validation.

The completed six-controller coupled-loop comparison already tests a stronger physical model, but does not execute the new guidance trajectories. Its ESO and MPC findings must not be relabeled as guidance validation. No SCvx, SDP or data-dependent SOCP controller has been deployed or flight-tested in this work.

All18 declared SOCP cases completed:12 feasible and6 infeasible, with four mathematical/replay tests passing. At the archived0.5m/s return-speed limit,2m transfers are feasible at6/8seconds but not4seconds;4m transfers at4/6/8seconds are infeasible. The optimistic analytic minimum for4m is8.363seconds. Under a separately declared1m/s research limit,4m at6/8seconds becomes feasible. The archive's actual position-test target speed is0.2m/s, so neither set silently changes the existing test schedule.

Complete build/canonicalize/solve calls take16.4–54.5ms on the laptop; solver-only time is3.08–4.18ms. The canonical problem has847 variables and121 SOC blocks. Source hashes and fine-step point-mass replay pass, but these checks cannot establish real tracking accuracy. Force smoothness is a penalty, not a measured ring-rate or body-tilt-slew constraint. The archived3deg/s tilt-slew limit is omitted from this optimistic screen and must enter the next full-vehicle study.

## Implementation and test sequence

1. **Model/derivative parity.** Implement a pure planning model from the archived vehicle equations, verify quaternion conventions, static hover, force/moment coupling, delay FIFO and finite-difference derivatives. Compare its held-input rollouts against the existing simulator before optimizing.
2. **Offline trajectory comparison.** At fixed horizons compare a smooth handcrafted reference, the point-mass SOCP, linear MPC/QP, actuator-aware SCvx and RTI-SQP/iLQR where appropriate. Identical limits, initial command histories and terminal tolerances. Report failed solves, virtual control, intersample violations and nonlinear tracking error.
3. **Closed-loop simulation.** Track each planned trajectory using the retained PID and separately the frozen ESO candidate. Evaluate2m/4m motions, smooth corners, stopping/return, then perturbed initial states. Vary delay, effectiveness, voltage, sensor error and planning latency without fitting on final conditions. Include U139 initial conditions as retrospective diagnostics, not fresh holdout trials.
4. **Asynchronous shadow implementation.** A proposed slower guidance worker (initial design target1–5Hz, unmeasured) generates references while the100Hz attitude/control path continues independently. Benchmark all update/model/solver/verification/communication cost on the intended Pi. A late or rejected planner result must not interrupt the existing actuator-command stream. This does not add a new vehicle stop condition.
5. **Limited authorized physical evaluation.** First identify loaded dynamics and verify independent model predictions. Then start with a gentle reference motion and matched PID/ESO tracking; compare planner benefit using the same speed/height/servo reserve. Existing project authorization and run procedure apply at execution time; no hardware action is part of this study.

Evaluate complete planning cycles, not only the conic solver's reported time. Record cold start, warm start, parameter/model updates, iteration cap, p99/max latency, feasible-iterate availability and optimizer status. Code generation can remove Python canonicalization overhead, but it does not make an uncertain physical prediction accurate.

## Selection

For immediate feasibility work, **small QP/SOCP guidance over a retained stabilizing controller** is more justified than a new inner-loop SDP. For a deeper guidance paper, **actuator-aware SCvx versus matched fast nonlinear and robust predictive baselines** is credible to investigate. The contribution would be measured command-history uncertainty, force/moment coupling, reserve and recoverability—not the first use of SCvx or a cone solver. If identified uncertainty consumes the useful authority or no practical improvement survives strong baselines, preserve PID/ESO and report the limit rather than force a complex solution.
