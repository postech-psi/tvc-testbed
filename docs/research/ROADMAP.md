# Implementation roadmap from basic PID hover

Prepared 19 October 2026 against `main` at `ce3d48d`. This is an implementation specification. Proposed files, commands, datasets, controllers, and milestones below are **future work**, unless explicitly marked existing. It preserves the current successful hover baseline and builds one testable contribution around actuation authority.

Read [FEASIBILITY](FEASIBILITY.md) for the reasoning, [PAPERS](PAPERS.md) for literature IDs, and [LABS](LABS.md) for conditional lab fit. The user's deadline, team capacity, current physical hover evidence, test equipment access, and final assembled hardware calibration remain unspecified. Relative dates below are planning assumptions, not commitments about those resources.

## 1. Outcome and scope

**Primary deliverable:** a reproducible comparison showing when explicit coupled motor/gimbal dynamics improve prediction and constrained tracking, under independently specified plant mismatch and realistic observations.

**Conditional extension:** projected adaptation of a small interpretable parameter set, with an empirically evaluated predictive protection mechanism. A neural residual or formal certificate is added only after its own evidence gate.

**First manuscript question:** does reasoning about the vehicle's uncertain, time-dependent available authority improve task feasibility and tracking beyond a tuned PID/observer/governor and a static-model predictive controller?

Hardware flight is a valuable validation tier, but the repository must first distinguish commands, model predictions, and actual plant response. Do not spend the first month adding a large learning framework.

## 2. Preserve the repository's useful boundaries

Existing pure-control seam: `TvcController.update(EstimatedState, Setpoint, dt, ...) -> ActuatorSetpoint`. Preserve the existing controller as the named `pid` baseline. Keep ROS, plotting, GUI, hardware transport, and data preparation outside optimizer/control math.

| Existing file | Retain | Required research extension |
|---|---|---|
| `src/tvc_control/tvc_control/control/controller.py` | Current cascade and actuator-output contract | Selectable controller factory/interface; baseline remains callable with current defaults |
| `control/types.py` | Explicit state/setpoint/mode/command types | Diagnostic outputs and causal actuator estimate, separate from simulator truth |
| `control/allocation.py` | Coupled allocation and asymmetric stops | Requested versus realizable T/Q/moments, inverse residual and active constraints; no implicit feasibility promise |
| `control/effectiveness.py` | Static motor surface and gimbal maps | Forward evaluation at physical command coordinates; calibration-domain/provenance and uncertainty metadata |
| `physics/actuators.py` | Existing lag/delay/slew as baseline model | Command-driven plant, independently loaded calibration, optional identified servo dynamics and faults |
| `physics/rigidbody.py` | Quaternion 6-DOF and full inertia | Explicit external wrench/scenario input; optional higher-fidelity effects only after evidence |
| `physics/sensors.py` | Perfect estimator as an oracle mode | Causal delayed/noisy observations and actuator-state estimate; truth never accidentally available to deployment controller |
| `simulation.py` | Single controlled simulation clock | Separate controller/plant parameters, time-varying reference, event schedule, selected controller and observation policy |
| `plotting.py` | Current CSV/figure support | Backward-compatible reader and a versioned research log/export path |
| `ros/controller.py` | Thin ROS wrapper | State freshness, controller diagnostics, consistent timestamp/log schema and defined stale-command behavior |
| `ros/gazebo_bridge.py` | Simulator adapter role | Explicit choice of calibrated command-driven actuation or documented alternative plant |
| `settings/vehicle.yaml`, `config.py` | SI conversion and current baseline | Provenance/versioned calibrations, independent plant/controller snapshots; existing legacy values retain their caveats |
| `tests/test_core.py` | Three smoke checks | Add focused physical/interface checks as the corresponding behavior is implemented |

Suggested additions, introduced only when a work package needs them:

```text
src/tvc_control/tvc_control/
  experiments.py                 # scenarios, paired runs, aggregation
  research_log.py                # manifest + versioned log schema
  identification.py              # offline fitting and held-out validation
  control/predictive_model.py     # smooth discrete prediction model
  control/mpc.py                  # one constrained predictive controller
  control/adaptation.py           # projected low-dimensional update
  control/supervisor.py           # empirical predictive protection/fallback
experiments/                     # small versioned scenario configurations
calibration/                     # provenance/manifests and fitted artifacts
```

These names are proposed, not an instruction to create empty modules. Add a dependency on CasADi/acados only when the predictive prototype exists; keep simulation/GUI installation usable without an optimizer. CPU NMPC is the provisional main branch. [acados documentation](https://docs.acados.org/) is a candidate implementation resource, not a guarantee of Pi timing.

## 3. Work packages and exit gates

### R0 — Freeze the baseline and document evidence

**Dependency:** none. **Planning effort:** 2–3 working days.

1. Preserve current source/configuration identifiers and a default hover run. Record whether the reported PID hover is analytic simulation, Gazebo, rotation rig, tethered or free flight; import existing logs if available rather than recreating an undocumented milestone.
2. Add a run manifest containing Git revision/dirty status, complete resolved plant/controller/gain configs, units/frame convention, seed, software versions, task, hardware/session IDs and observation mode. A checksum alone does not replace the actual resolved configuration.
3. Create a parameter-evidence ledger: measured raw data available, measured fit only, design estimate, legacy configuration, or synthetic assumption. Preserve the 3S-versus-planned-6S distinction.

**Files:** current CLI/`simulation.py`, `settings/`, proposed `research_log.py`, experiment configuration.

**Exit gate G0:** one command can reproduce the baseline figure and metadata from a clean checkout. Any physical result has a traceable log/session record. No hardware claim is inferred from a gain-profile name.

**Already performed in this review:** three smoke tests passed; default analytic hover was rerun; numerical model inspection is saved in `model_audit.json`. This is not the future complete research manifest.

### R1 — Make the plant obey the commands being evaluated

**Dependency:** G0. **Planning effort:** 3–5 days.

1. Drive the analytic plant from normalized motor and gimbal commands, using its own forward calibration and actuator states. Keep requested desired thrust/Q as controller diagnostics.
2. Expose the inverse-map achieved residual and actual command-implied wrench. Do not silently replace achieved Q with the allocator's requested Q.
3. Separate `controller_params` from `plant_params`; let a scenario change plant effectiveness/lag without informing the controller. Provide an explicitly named oracle controller case for upper-bound comparisons.
4. Preserve the legacy path for baseline comparison long enough to quantify the correction. After validating it, make the physically coherent path the research default; any changed historical numbers must be documented.

**Files:** `allocation.py`, `effectiveness.py`, `physics/actuators.py`, `simulation.py`.

**Checks worth adding:** command-to-wrench consistency at hover and near saturation; zero-Q feasibility boundary; delayed step response; per-axis asymmetric stops/rates; no truth leakage to the normal controller. At zero thrust/Q the analytic allocation inverse can be singular, so a future takeoff/landing mode needs a separate handling decision rather than relying on the present positive 5 N floor.

**Exit gate G1:** normalized commands produce the reported plant inputs; deliberate calibration/lag mismatch changes the plant while the controller model stays frozen. Recreate the approximately 17.03 N zero-Q boundary and classify higher-thrust requests correctly.

**Literature:** N01, N02.

### R2 — Add one small experiment and logging framework

**Dependency:** G1. **Planning effort:** 3–5 days.

Implement time-varying setpoints, repeatable event schedules, and paired runs without modifying controller internals. Keep scenarios small: nominal hover recovery, slow altitude change, body-axis sinusoid, and one modest thrust-effectiveness shift. Later add feasible circle/figure-eight references with explicit acceleration/frequency limits.

Required per-step research log fields:

| Group | Minimum fields |
|---|---|
| Timing | measurement validity time, receive time, controller start/end, command issue/apply time, state age, actual control interval |
| State and reference | position, velocity, quaternion, body rates, desired task state/derivatives; oracle truth kept in a separate namespace |
| Actuation | normalized motor commands, commanded/estimated/true gimbal angles, requested/predicted/achieved wrench, delay state, active bounds |
| Decision quality | solver status, cost/residual, iterations, solve/total time, feasibility margin, fallback reason, saturation and intervention events |
| Identification | voltage/current/RPM/angle feedback where measured, raw measurement identifiers, parameter estimates, innovations, uncertainty definitions |

Missing hardware channels are marked unavailable. Do not populate missing angle/RPM/wrench feedback with simulator truth or commands under a measurement label.

**Files:** `simulation.py`, `types.py`, proposed `experiments.py`, `research_log.py`, plotting/CLI integration.

**Exit gate G2:** same seeds/configuration reproduce a run; train/tune/test session IDs are disjoint; aggregate reports include failed/aborted cases. Standard metrics include tracking RMS/peak, actual constraint magnitude/duration, control activity, and full timing. Report requested feasibility separately from realized constraint satisfaction.

**Literature:** N07. Inspect historical runners in Git before deciding whether a small component is worth recovering.

### R3 — Identify the smallest adequate actuator model

**Dependency:** G2; calibrated data acquisition for physical conclusions. **Planning effort:** 2–4 weeks plus equipment access.

Compare:

- M0: coupled static motor T/Q map plus current delay/slew model.
- M1: separately identified motor response/delay and per-axis servo first-order-plus-delay dynamics.
- M2: a second-order servo/hysteresis or input-history model only when supported by validation residuals.

Measure command, angle and thrust/torque on a synchronized clock. A sweep should span useful operating thrust levels and both vectoring directions. Use a safe, well-conditioned excitation design; bench and powered rig tests precede expanding the flight envelope. Fit under representative propulsion loads and voltage. Separate motor pair effectiveness from inferred independent rotor thrust if only pair measurements exist.

**Files:** `physics/actuators.py`, `identification.py`, calibration artifacts, `settings/vehicle.yaml` provenance. Keep raw high-rate datasets outside Git with stable manifests/checksums; include a small licensed example for reproducibility.

**Exit gate G3:** held-out multi-step prediction and residual plots determine model order. Candidate dynamics improve relevant prediction over M0 by more than measurement uncertainty, with stable fitted poles and physically meaningful units. If M0 already suffices in the intended envelope, shrink the claim or expand the experiment before adding learning.

**Outputs:** frequency/step-response plots, motor feasible-set surface, model comparison by complete held-out session, uncertainty/identifiability note, model derivatives checked against numerical differences.

**Literature:** N01–N04, P09.

### R4 — Remove baseline and observation advantages

**Dependency:** G2; final tuning after G3. **Planning effort:** 1–2 weeks.

1. Add delayed/noisy observations and realistic state age with a fixed causal estimator or hardware-log replay. Keep perfect state as a labeled oracle.
2. Implement a causal actuator-state predictor; compare it to last-command fallback and the true-angle oracle.
3. Tune a credible PID/observer/reference-governor baseline using the same calibration and available measurements as MPC. Bound task bandwidth and demands using the actuation model.
4. Match nominal analytic/Gazebo tests for the effects they share. Document the remaining articulation/propulsion differences explicitly. Use disagreements to improve models rather than tuning gains separately until plots look similar.

**Files:** `sensors.py`, `controller.py`, `simulation.py`, ROS/Gazebo adapter and model generator as needed.

**Exit gate G4:** all compared controllers receive identical causal information and use the same task limits. Baseline tuning is frozen before final held-out evaluation. No algorithm wins simply because the baseline sees last command while MPC sees true actuator state.

### R5 — Implement one fixed-model predictive controller

**Dependency:** G3/G4. **Planning effort:** 2–4 weeks for a first research implementation, target timing uncertain.

Start with a rigid-body/static-actuation prediction baseline. Then augment with identified actuator state and command-delay history. Both use the same tracking objective, reference, observations, and limits. The dynamic model is the ablation, not a wholesale change in costs and sensors.

An initial optimization uses \(x=(p,v,q,\omega)\), internal actuator states \(z\), and bounded motor/gimbal commands \(u\). Preserve quaternion normalization or use a carefully defined local attitude error for optimization. The prediction model uses the coupled T/Q map, so it never assumes a rectangular independent T/Q input set. Include actuator travel/rate/delay effects in their actual command coordinates; use explicit slack only for designated soft state constraints. Record infeasibility instead of hiding it in a very large penalty.

**Provisional engineering target:** evaluate a 50 Hz predictive loop (20 ms period) in simulation/bench compute tests, with warm starts and a bounded solver budget. Start with a horizon that covers several dominant actuator time constants, then sweep horizon/step size. The target is adjustable after profiling; it is not an achieved rate. Report p50/p95/p99/max, deadline-miss count, and sensor-to-actuator latency under representative CPU/logging load. Fast simulation speed is not real-time control validation.

**Files:** proposed `control/predictive_model.py`, `control/mpc.py`; controller selection at CLI/simulation boundary. Keep numerical solver imports optional.

**Exit gate G5:** both nominal and actuator-aware variants reproduce a fixed benchmark; derivatives and discretization are checked; nominal cases respect hard input limits; failures/overruns invoke a defined, state-consistent fallback. The timing target passes on the actual intended computer before onboard performance is claimed.

**Literature:** N02, P07/P10. Implement a small model first; the published large-network capacity is not a design requirement.

### R6 — Establish the actual core research result

**Dependency:** G5. **Planning effort:** 2–4 weeks with repeated bench/rig validation.

Run a frozen ablation across reference frequency/amplitude, thrust operating level, and independently specified actuator mismatch:

| Variant | What changes | What stays matched |
|---|---|---|
| B0 | Existing cascade/allocation | Task and observation policy |
| B1 | Cascade + actuator predictor/observer/governor | Calibration and measurement access |
| B2 | Static-model MPC | Costs and compute reporting |
| B3 | Dynamic authority-aware MPC | Same costs, reference and held-out plant cases as B2 |
| Oracle | Correct plant parameters/actuator state | Clearly labeled, excluded from deployment comparisons |

Test a small, feasible plant-shift grid first. Example pilot ranges—**not hardware-approved limits**—are 0/5/10% uniform effectiveness loss and 0/10/20 ms additional delay in simulation. Choose physical values from measured reserve and test infrastructure. Payload changes are separate sessions with recomputed inertia/CG, not an unexplained switch to mass alone. Apply combined shifts only after individual feasibility is understood.

**Exit gate G6:** demonstrate a consistent effect size beyond pilot variability and uncertainty, including where B1 or B2 suffices and where B3 matters. Predeclare the primary metric and final sample-size rationale before final testing. A provisional 20% tracking improvement can be a planning ambition, never an acceptance criterion retrofitted to data or a promised result. Negative findings may support a lower-complexity conclusion.

**Core paper is viable here** if the formulation and evidence improve on the closest work. Do not withhold writing until every optional learning/fault branch is finished.

### R7 — Add adaptation only when held-out shifts justify it

**Dependency:** G6 and a demonstrably identifiable shift family. **Planning effort:** 2–4 weeks.

Begin with a projected RLS/gradient update for a small parameter vector: e.g. effective thrust scale, axial-torque bias, and one actuator-response parameter. Do not estimate thrust effectiveness and mass independently from unexcited hover without additional information. Parameters update asynchronously or at a slower rate than the control loop, remain within physical bounds, and can freeze when data are stale/uninformative. Keep a validated fixed-model fallback.

Compare fixed identified, fixed robust, observer-based, and adaptive variants. Record change-detection latency, update time, peak transient, recovery to a predefined error band, end-state bias, and physical margin. Do not evaluate only the eventual last-window tracking error.

**Files:** `adaptation.py`, predictive-model parameter snapshots, innovation logging.

**Exit gate G7:** held-out sessions improve beyond the best non-learning alternative under equal information and runtime. If the residual is largely explained by improved identification, keep the simpler method. Train a small frozen-feature/last-layer model only after this comparison; full differentiable policy adaptation is a separate optional research path.

**Literature:** P04/P09 first, P05 second; P17 if active excitation becomes the main question.

### R8 — Choose one protection/guarantee level and validate deployment

**Dependency:** G4–G6; G7 only for adapting versions. **Planning effort:** integration-dependent, normally several weeks.

**Base branch:** an empirical predictive supervisor estimates whether the reference/control will exhaust available authority, reduces demand, and transfers to the baseline on invalid estimates or overrun. Label it empirical protection unless its invariant-set conditions are proved.

**Theory branch:** restrict to a reduced altitude/lag or lateral-angle/servo subsystem and derive a robust tube/CBF/backup-set argument with explicit uncertainty, sensing, sampling and delay assumptions. Test the theorem's claimed set separately from out-of-assumption stress tests. Choose one route; contraction, covariance steering and full-state HJ reachability are not a mandatory combined stack.

**Hardware boundary decision:**

| Interface | Implication |
|---|---|
| Pi sends body-rate/thrust commands to a validated Pixhawk inner loop | Practical first architecture if that inner loop supports this TVC. Identify closed-loop response; do not claim direct motor/gimbal MPC authority |
| Research controller chooses motor/gimbal commands | Requires a validated command/firmware integration and output ownership/fallback; cannot assume a stock quadrotor configuration implements the nonlinear TVC map |

If PX4 is selected, use its version-matched [control-allocation](https://docs.px4.io/main/en/concept/control_allocation) and [ROS 2 integration](https://docs.px4.io/main/en/ros2/user_guide) documentation. Pin firmware/message/runtime versions. `tvc_msgs/ActuatorCommand` is not a PX4 actuator interface just because ROS transports it. Preserve `rocket_v2` through explicit body/world conversions.

**Exit gate G8:** bench replay and hardware-in-loop timing/command-loss behavior are exercised; only one controller owns outputs; transitions preserve actuator/integrator state; state age and physical feedback are logged. Hardware experiment tier is stated exactly. A rotation rig or tether has its own forces and constraints, so its results are not relabeled free flight.

### R9 — Optional partial-degradation study and manuscript

**Dependency:** G6/G8; stable dataset and resources. **Planning effort:** 3–6 weeks for evidence consolidation; further faults optional.

First solve post-change trim and assess stabilizability/lift/Q balance. Then select one graded change: reduced gimbal travel, additional lag, or modest effectiveness loss. Characterize retained task, initial-state/altitude conditions, detection latency, and recovery success distribution. Impossible hover cases are task-infeasible results, not evidence the optimizer needs more training.

Produce the closest-work comparison, frozen ablations, limitations, reproducible logs/configs, computation table, and a concise video with sensing/compute conditions. Choose a currently open venue after the result is defined. One well-supported paper is the primary outcome; a second theory/fault paper depends on independent novelty and sufficient evidence.

## 4. First thirty days

| Period | Planned work | Reviewable output |
|---|---|---|
| Days 1–3 | R0: preserve PID milestone, identify available physical evidence, freeze configuration | Baseline result + evidence/provenance ledger |
| Days 4–8 | R1: correct command-to-plant path and separate models | Requested/forward/achieved wrench plots, boundary regression checks |
| Days 9–13 | R2: research logging, time-varying tasks and paired scenarios | Reproducible benchmark command + manifest/log sample |
| Days 14–20 | R3 pilot and R4 causal sensing/actuator estimate | Frequency/step-response comparison or clearly labeled synthetic identification pipeline |
| Days 21–30 | Complete model choice and stronger baseline; start small MPC only after gates | Held-out prediction report, frozen B1 baseline, first predictive timing evidence if ready |

If hardware logs and bench instrumentation already exist, bring them into R0/R3 and shorten those steps. If physical evidence is unavailable, finish the software/analysis portions but leave calibration gates open; synthetic data is not a substitute for measured hardware validation.

## 5. Conditional six-to-twelve-month plan

| Phase | Indicative period from start | Completion condition |
|---|---|---|
| Trustworthy benchmark + model | Weeks 1–6 | G0–G4, including measurement evidence where physical claims are intended |
| Predictive baseline + authority result | Weeks 7–12 | G5–G6 and a decision about the actual contribution |
| Deployment and repeated validation | Weeks 13–20 | G8 with a clearly stated experiment tier and reliable data |
| Optional compact adaptation + paper | Weeks 21–26 | G7 only if justified; core manuscript otherwise |
| Additional flight envelope, proof, or fault paper | Months 7–12 | One selected extension with its own hypothesis and resources |

Durations assume sustained part-time research with access to the existing project equipment. They will change with team time, integration readiness and test access. A fixed October-2027 finish is not inferred from the earlier pasted report.

## 6. Scientific completion criteria

The thesis is complete when it can explain, with repeatable evidence:

- Which actuation effect limits tracking in the intended envelope.
- What model is sufficient, with uncertainty and observation limits made explicit.
- Whether predictive control improves on a fair, strong simpler baseline, and at what computation cost.
- What demand/shift levels are feasible and where the controller must reduce or abandon its original task.
- Which conclusions hold in analytic simulation, another simulator, a constrained rig, and free flight, without conflating those tiers.

Learning, formal certification, dramatic recovery, a second publication, and admission to any named lab are not required to turn the current hover demonstrator into a coherent and useful controls thesis.
