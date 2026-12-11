# Linsen formulation: source-to-code record

2026-11-10. `linsen.py` is an independent research implementation, not the
authors' flight binary or a production controller. The physical simulation,
event split and outcomes belong to the parent study report.

## Primary material and accessible code

Raphael Linsen, Petr Listov, Alberic de Lajarte, Roland Schwan and Colin N.
Jones, *Optimal Thrust Vector Control of an Electric Small-Scale Rocket
Prototype*, ICRA 2022, pp.1996–2002,
[DOI 10.1109/ICRA46639.2022.9811938](https://doi.org/10.1109/ICRA46639.2022.9811938).
The full [EPFL manuscript](https://infoscience.epfl.ch/bitstreams/ad287a78-7931-46c9-8028-1e541a1e3a40/download)
was read; a preserved copy and extracted text are in the earlier study's
`out/attitude_learning/research_selection/literature/` directory.

The paper's `EPFLRocketTeam/tvc_drone` link was unavailable. The accessible
[non-author repository copy](https://github.com/junwoo091400/tvc_drone/tree/da996af336ad7875bd16970225b32ba2cec84fec)
is pinned to `da996af336ad7875bd16970225b32ba2cec84fec`; that revision is **not
verified to be the paper's flight revision**. Its original C++ files carry
Raphael Linsen's 2021 copyright and MPL2 notices. The implementation here was
written independently from the mathematical formulation and source inspection.

Inspected paths under that pinned copy:

- `drone_optimal_control/include/drone_optimal_control/control/drone_control_ocp.hpp`
- `drone_optimal_control/include/drone_optimal_control/control/drone_mpc.h`
- `drone_optimal_control/include/drone_optimal_control/control/drone_mpc_settings.hpp`
- `drone_optimal_control/src/drone_mpc.cpp`
- `drone_optimal_control/src/mpc_utils.cpp`
- `drone_optimal_control/src/drone_control_node.cpp`
- `drone_optimal_control/config/mpc_config_guidance_tracking.yaml`
- `drone_optimal_control/config/mpc_config.yaml`
- `drone_utils/config/drone_properties.yaml`

## What is reproduced

| Item | Original formulation | Research implementation |
|---|---|---|
| Architecture | Direct NMPC controls two servo angles and mean/differential rotor commands; no attitude PID beneath it | Same direct architecture. It replaces the simulated controller only. The baseline PID and real flight code remain separate |
| State/frame | Position, velocity, quaternion, body rate, 13 rigid-body states | Same 13 states in our world-z-up/body-z-thrust frame, quaternion `wxyz`. Paper outer/inner ordering is converted to our inner/outer ordering |
| Force and moment | Exact trigonometric gimbal direction, lever-arm force moment, differential-rotor axial torque, full Newton–Euler coupling | `common.rigid_rhs`, with measured mass, full inertia, 97mm lever arm and our exact coupled cubic thrust/torque surface |
| Actuator variables | Paper Eq10 rate bounds; source implements 15 states by appending command angles, with angle-rate controls | Same 15-state formulation. The appended angles are **command integrators**, not measured servo state or the physical servo dynamics |
| Tracking objective | Eq11–12 position/velocity, upright tilt residual, three body rates and actuator effort | Same residual structure, scalar-first quaternion conversion. Source's hover-relative motor input objective is used |
| Terminal cost | CARE about hover, uncontrolled axial angle and quaternion scalar excluded | `scipy.linalg.solve_continuous_are`, same reduced 11 coordinates, motor-map Jacobian converts input units |
| Grid | One degree6 Chebyshev–Gauss–Lobatto polynomial, 2s tracking horizon | Seven CGL nodes for both state and input; all nodal dynamics, Clenshaw–Curtis/cardinal-polynomial integral weights |
| Bounds | Angle and angle-rate bounds, individual rotor commands, rotor difference, nonnegative height | Our calibrated asymmetric angle/rate bounds and per-motor `[0,.9]` domain, configured 1.25-weight thrust and .04Nm torque limits. The measured motor surface makes thrust/torque feasibility coupled |
| Update | 50Hz tracking | Scheduled at .02s, sample-and-hold between solves. A first update may run sooner; its angle change is bounded using actual elapsed time |
| Disturbances | Eq16–17 continuous-discrete augmented EKF, scale factors plus external force and moment | 21-state EKF, RK4 state prediction, covariance propagation and discrete full-state measurement update. Constant estimated parameters across each MPC horizon. External force/moment stored in world frame; moment rotated into body frame at every model evaluation |
| Guidance | Eq9 energy objective, free time, terminal horizontal slack, exact terminal height and zero velocity; two degree7 CGL segments | `LinsenGuidance`, 15 shared nodes, literal spherical thrust variables, same free-time structure and constraints. A stationary HOLD comparison uses the fixed HOLD target, not a newly captured target |

The interface supplies state estimates and past commands only. Neither optimizer
nor observer is given simulated true servo angles/rates, true external wrench,
future measured states or future measured actuator commands.

## Explicit adaptations and unavailable information

1. **Solver substitution.** CasADi 3.8.2/IPOPT solves the same finite-dimensional
   nonlinear transcription with analytic derivatives. The paper uses PolyMPC
   SQP; its accessible YAML specifies one SQP iteration, up to25 QP iterations
   and four line-search iterations. This implementation seeks a converged NLP
   (default120 IPOPT iterations,1e-6 tolerance). This is a formulation transfer,
   not a reproduction of its real-time algorithm or reported18ms bound. Every
   solve reports status, constraint residual, iteration count and desktop wall
   time. Failed solves hold the previous command and are counted.
2. **Scheduling.** The copied source predicts the initial state one20ms period
   ahead and then waits until the scheduled output time. The ideal-computation
   counterfactual here does not add that predictor unless the corresponding
   compute-hold latency is simulated. Physical sensor/command/servo/motor delays
   remain properties of the separately simulated plant. Desktop runtime is not
   silently injected as a physical delay and is not Pi deadline evidence.
3. **Weights.** Paper numerical weights are not published. The accessible
   guidance-tracking YAML supplies Q=`[20,20,2,1,1,1,100,100,1e-4,1e-4,1]` and
   R=`[.01,.01,.005,.001]`, the last two in motor-percent units. Those are the
   declared starting values. An `effort_scale` multiplies R for development-only
   selection. The copy also has a different one-second hover YAML; these are
   not mixed silently. Motor-neutral imbalance is calculated from our map,
   unlike the symmetric paper prototype's nominal hover command.
4. **Paper/copy quaternion discrepancy.** The copy subtracts the target
   quaternion componentwise before forming `qw*qx-qy*qz` and
   `qw*qy+qx*qz`; its node sets target `qw=1`. That suppresses the small-angle
   upright penalty. The implementation here follows the paper's stated upright
   residual on the actual quaternion, and a test verifies its nonzero
   small-angle cost and invariance under `q -> -q`.
5. **Estimator details unavailable.** The paper gives no numerical covariance
   matrices. The copied controller fixes both multiplicative scale factors at1
   while consuming external force/moment estimates, despite the broader paper
   model. Here the complete eight-parameter paper state is retained, with
   explicitly declared study covariance and projection bounds. Force-vs-thrust
   scale is poorly identifiable near static hover; an estimate is not a new
   physical calibration. No raw-IMU independence or covariance consistency claim
   follows from treating PX4's already-filtered state as the measurement.
6. **Command rate is not actual servo rate.** The nominal paper model does not
   represent the physical second-order rings, transport delay, ring-reaction
   torque, motor lag or unmeasured load-dependent hysteresis. These remain in
   the truth-plant hypotheses and can cause the method to underperform. Adding
   them inside the controller would be a separately labelled extension.
7. **Limits transferred from our configuration.** Paper ±15deg and its1.7kg
   mass/21.5cm lever arm are not used. The accessible copy's additional
   translational/angular velocity constraints are not in published Eq10; they
   are not imposed on disturbed origins by this tracker. The user's vehicle
   stop logic is unchanged. Nonnegative model height requires the caller to
   shift z into its frozen ground-relative coordinate.
8. **Guidance numerical choices.** Speed and tilt limits, terminal slack penalty,
   and a finite `[.2,15]`second time search interval are explicit study settings,
   because the manuscript gives no numeric values for this vehicle. Terminal
   slack is squared horizontal position error. Guidance feasibility is a
   point-mass numerical result; it is not closed-loop flight validation.

## Checks completed by this module

`python -m pytest studies/attitude_learning/paper_reproduction/test_linsen.py -q`
checks polynomial differentiation/integration through degree6, quaternion
cost/double-cover invariance, nominal hover NLP feasibility, positive CARE,
133 decision variables, stationary observer behavior/covariance, and first-step
actuator rate/bounds. These use a deliberately different toy motor surface to
avoid a test merely copying production calibration. The parent study records
the final test count and simulation evidence after integration.

An initial local timing smoke on our configured geometry gave5–10ms for
stationary hover solves and approximately30ms for one6deg disturbance solve;
these few laptop samples are **not** worst-case timing, Pi execution, or a
validation of disturbed-flight response.
