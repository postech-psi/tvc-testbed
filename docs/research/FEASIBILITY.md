# Feasibility and scientific scope

Review date: 19 October 2026. Base repository and evidence conventions: [README](README.md). Numerical results below are reproduced by [model_audit.py](model_audit.py), with output in [model_audit.json](model_audit.json).

## 1. What is already valuable

The successful basic PID hover is the baseline to preserve, not discard. The architecture already separates pure control code from simulation/ROS, uses quaternions, carries full inertia, describes asymmetric gimbal stops, and uses a coupled two-motor calibration. That is a better research starting point than a new neural controller with no credible plant.

However, the active checkout is deliberately a small demonstration after a cleanup. Three smoke checks cannot establish a research benchmark. `docs/GUIDE.md` explicitly identifies estimated mass/inertia, older battery data, different Gazebo actuator dynamics, perfect estimation, and missing hardware integration. The historical Monte Carlo/scenario framework was removed. Recover only useful pieces from Git history after inspecting them; do not blindly restore the old architecture or assume the Windows archive path exists on this machine.

## 2. The vehicle's geometry constrains the scientific claim

The existing model uses

\[
 F_b=Tn(\delta),\quad
 M_b=r\times Tn(\delta)+Qn(\delta),\quad
 r=(0,0,-L),
\]

with four independent command coordinates: two motor commands and two gimbal angles. The internal coordinates \((T,Q,\delta_1,\delta_2)\) are locally equivalent where the motor map is invertible; they are not four independent rectangular constraints globally.

At an upright centered hover with \(Q=0\), the static wrench differential is

\[
\begin{bmatrix}dF_x\\dF_y\\dF_z\\dM_x\\dM_y\\dM_z\end{bmatrix}
=
\begin{bmatrix}
0&0&T&0\\
0&0&0&-T\\
1&0&0&0\\
0&0&0&-TL\\
0&0&-TL&0\\
0&1&0&0
\end{bmatrix}
\begin{bmatrix}dT\\dQ\\d\delta_1\\d\delta_2\end{bmatrix}.
\]

Its rank is four, also confirmed numerically. In particular \(dM_x=L\,dF_y\) and \(dM_y=-L\,dF_x\). The vehicle can generate lateral force immediately by tilting the propulsor, but that force also produces attitude acceleration. With the centered ideal geometry, zero angular acceleration and zero rates require zero lateral thrust unless another moment is available. The platform does not inherit arbitrary full-pose tracking or level-body lateral translation from six-axis tiltrotor papers.

This does **not** prove the full dynamic system is uncontrollable: dynamic controllability and instantaneous wrench rank are different questions. Compute the linearized augmented-system controllability around a feasible trim, and validate nonlinear trajectories separately. Likewise a rank-three post-fault input map need not prevent every reduced task, but it does not preserve the original task automatically.

**Research implication:** investigate transient force/moment coupling and time-dependent available authority. Avoid an outreach pitch claiming an enlarged independent six-dimensional wrench space. The closest T-RO coaxial work also explicitly describes its vehicle as underactuated. [Chen et al., 2024](https://faculty.sustech.edu.cn/wp-content/uploads/2024/05/2024050116133964.pdf).

## 3. Quantitative limits of the current configuration

| Quantity | Configured/model-derived result | What it means |
|---|---:|---|
| Mass | 1.328 kg | Legacy design estimate; reweigh final assembly |
| Weight | 13.02768 N | Minimum upright, steady ideal lift requirement |
| Nominal maximum thrust | 17.79 N | Does not mean zero reaction torque is available there |
| Thrust/weight | 1.3656 | Hover consumes 73.23% of nominal thrust magnitude |
| Ideal vertical acceleration reserve | 3.586 m/s² | Ignores torque reserve, tilt, sag, temperature, and uncertainty |
| Max fitted thrust with Q = 0 | approximately 17.025 N | Sixteen-start local constrained solve; not a global certificate or measured flight limit |
| Axial torque interval at hover | [−0.08881, +0.14733] N m | Existing binned map with its 0.98 numerical margin; not an uncertainty bound |
| Symmetric axial torque at hover | 0.08881 N m | Useful conservative *static* two-sided magnitude, without proving dynamic reachability |
| Positive single-ring lateral moment at hover | 0.328–0.334 N m | Isolated-axis centered-geometry estimate, ignoring Q coupling and inertia dynamics |
| Nominal motor time constant | 0.10 s | If first order, cutoff approximately 1.59 Hz; delay versus lag remains an identification question |
| Gimbal transport delay | 30 ms | Delay alone contributes 21.6° at 2 Hz, 54° at 5 Hz, 108° at 10 Hz |

The fit's estimated zero-torque ceiling corresponds to thrust/weight approximately 1.307. Even that ceiling has no two-sided reaction-torque reserve at its limiting point. Use an interior authority margin for control rather than operating precisely on a zero-torque boundary.

A uniform loss factor \(\eta\) permits ideal upright hover only if \(\eta T_{\max}\ge mg\), giving \(\eta\ge0.7323\) for the headline limit. This is only a necessary scalar lift condition. Torque balance and delay can make a fault unrecoverable earlier. It does not describe a failed individual rotor, whose thrust and reaction torque change differently.

For +20% mass, ideal thrust/weight falls to 1.138. Combining +20% mass with −10% thrust leaves 1.024, nearly consuming all lift. The 37% payload increase demonstrated in the UZH adaptation paper would leave this model at approximately unit thrust/weight using its headline ceiling, before any margins. UZH's listed small and large quadrotors have very different headroom. **Do not copy disturbance amplitudes between those platforms.** [Learning on the Fly, Table IV and Section IV-D](https://arxiv.org/html/2508.21065v2).

The gimbal's approximately seven-degree travel is a propulsor angle relative to the body; it is not the allowable body tilt. Conversely, the familiar bound \(T\cos\theta\ge mg\) is only a static lift requirement, not a recoverability certificate for a rotating, delayed system.

## 4. Seven gaps to close before a neural-MPC comparison

### 4.1 Controller command and plant command differ

`control/allocation.py::motor_setpoint` obtains normalized motor commands from the fitted inverse. `simulation.py` then feeds `alloc.T_cmd` and `alloc.tau_p` directly to `ActuatorChain`, instead of applying the actual normalized motor pair through a separate plant map. Achieved thrust is used for diagnostic per-rotor splitting; achieved torque from the inverse is discarded there.

The numerical audit finds a concrete ceiling example: requesting 17.79 N and zero Q yields an allocator Q of about 0.017049 N m while its motor commands imply about 0.017492 N m. The issue is small in that example but systematic, precisely near the boundary a research controller would study. At 17.4 N the map already requires a positive torque bias of about 0.00897 N m. The current architecture cannot convincingly validate authority prediction while bypassing this distinction.

**Required:** plant consumes motor/gimbal commands; the controller has its own model; log requested, predicted, command-implied, and simulated-achieved wrench separately. Independent controller and plant parameters are essential to avoid testing a model against itself.

### 4.2 Recorded servo dynamics are not simulated servo dynamics

The YAML retains inner/outer bandwidth values of 13/9 Hz and resonance peaks of 11/5 dB. `GimbalActuator` implements transport delay and rate limits, not these bandwidth/resonance characteristics. At small amplitudes, the rate limiter may never bind, so it cannot reproduce the small-signal frequency response. A neural residual should not earn credit for rediscovering an omitted known servo effect.

Identify competing first/second-order-plus-delay models with independent validation. Test under propulsion load because servo behavior, bus voltage, and mechanical loading may change. Do not fit order, delay, and damping uniquely from a single bandwidth or step-time figure.

### 4.3 Simulation has privileged state

`PerfectEstimator` returns exact plant state. The analytic controller additionally receives achieved gimbal angles, whereas `TvcController` documents that the planned hardware servos provide no position feedback. The hardware fallback uses the last command. Neither adding a dataclass nor calling it an estimate eliminates this information advantage.

Compare true-angle feedback, commanded-angle fallback, and causal actuator-state prediction. Treat the first as an oracle. Add measurement timestamps, state age, noise/bias, and delayed observations before using trajectory-error gains as hardware predictions.

### 4.4 Gazebo is a different actuator experiment

`ros/gazebo_bridge.py` converts desired thrust/Q to fictitious independent rotor speeds using a constant moment coefficient; normalized calibrated motor commands are not the plant input. The plugin motor time constant is 0.001 s, versus 0.10 s analytically. The two routes share a controller, not a matched propulsion system.

Cross-simulator agreement is useful only after specifying which effects are matched. Disagreement can reveal model errors; agreement between shared approximations does not validate real aerodynamics. Build a command-to-wrench adapter or deliberately document different plants and test transfer between them.

### 4.5 Mass, geometry, and rotating assemblies need evidence

The visual mesh does not establish physical inertia. The analytic model has a fixed inertia tensor and includes the net propeller reaction torque along the thrust axis; it does not model gimbal assembly inertia, rotor angular momentum, or all servo reaction torques. Counterrotation can reduce gyroscopic effects, but differential rotor operation and unequal rotor angular momentum can prevent cancellation.

Start with measured total mass/CG and a defensible inertia estimate with uncertainty. Add articulated/gyroscopic dynamics only if held-out residuals or maneuvers justify them. A 2026 preprint explicitly studies component inertia in a closely related coaxial vectoring model, so this modeling direction also has prior art. [Jokar et al.](https://arxiv.org/abs/2609.21099).

### 4.6 The current logs cannot identify every proposed effect

Current logs omit much of the command history, velocity, state age, raw measurements, estimator covariance, voltage/current, solver status, and actuator timing needed for identification. Logging simulated per-prop thrust shares is not measuring independent thrust. A total thrust/Q fit cannot validate a six-axis dynamic wrench model by itself.

On a bench, use angle measurement and a synchronized force/torque instrument where available. Without a six-axis sensor, describe the measured subset and infer other quantities with stated assumptions. Flight-derived wrench labels require acceleration estimation, inertia, gravity removal, body/inertial transformations, and sensor lever-arm compensation. Prefer finite-horizon prediction/innovation losses to noisy numerical differentiation when appropriate.

Mass and thrust effectiveness are confounded in vertical acceleration near hover. Wind bias, CG shift, and gimbal neutral bias can also resemble each other in limited data. Demonstrate excitation and parameter identifiability; low tracking error does not prove physically correct parameter estimates.

### 4.7 Pi/Pixhawk integration is a real work package

The guide assigns higher-level control/logging to Pi 5 and fast stabilization/outputs to Pixhawk 6C, but firmware integration does not exist in the checkout. A body-rate/thrust controller above Pixhawk and a direct motor/gimbal NMPC are different experiments: the former relies on the inner loop's actuation behavior; the latter must own and validate it.

Choose and freeze that boundary. Benchmark complete sensor-to-command latency on the target device, not just solver time on a desktop. A CUDA library requires a compatible NVIDIA compute path; it is not automatically deployable on the planned Pi. The UZH neural-MPC and MPPI implementations motivate algorithms but do not supply this project's compute budget. [Real-time Neural MPC](https://rpg.ifi.uzh.ch/docs/RAL2023_Salzmann.pdf), [MPPI-Generic](https://arxiv.org/abs/2409.07563).

## 5. A narrower, testable contribution

### Primary hypothesis: authority prediction matters

For a given actuator state, previous input history, and uncertainty set, define the *attainable wrench over a future interval*:

\[
\mathcal W_k(z_0,\Theta)=\{w_k:\ z_{j+1}=f_a(z_j,u_j,\theta),\ u_j\in\mathcal U,\ \theta\in\Theta\}.
\]

This notation describes possible outcomes; a robust controller needs a suitable conservative guaranteed-authority construction, not an arbitrary union over uncertain plants. Distinguish “achievable for some parameter” from “achievable despite every admissible parameter.” Propagate command delay history as part of state. A static torque bound at hover is insufficient.

**H1:** identified dynamic models predict command-to-wrench transients better than static-map or delay/slew-only models on held-out runs.

**H2:** a controller that respects coupled motor authority and actuator dynamics tracks a predeclared feasible reference family better than nominal MPC and a strong PID-based comparator, at matched observation and computation budgets.

**H3, conditional:** projected low-dimensional adaptation improves recovery from feasible, measurable changes in effective thrust, actuator response, or equilibrium bias beyond a fixed robust model. Begin with one shift family, not all possible faults.

Potential novelty lies in uncertain, coupled, time-dependent authority and the controller/validation built around it. The literature review is not proof that this precise contribution is novel; repeat a focused closest-work search once its mathematical formulation is fixed.

### Minimum credible baseline set

1. Existing tuned PID/cascade with current allocation.
2. PID plus improved actuator estimation/reference limiting or disturbance observer. This isolates the value of predictive optimization from correcting baseline engineering.
3. Rigid-body constrained MPC with static motor map.
4. Actuator-aware constrained MPC with the same cost and task.
5. Parameter-adaptive version only after 1–4 are stable.
6. Small residual learner only after showing structured repeatable error remains.

Do not require both MPPI and NMPC initially. Choose CPU-oriented low-dimensional MPC as the provisional Pi-compatible path; switch or add MPPI only with a concrete compute/algorithm question. Frequency-shaped MPPI is already established, so “colored noise is smoother” would be a reproduction, not the new claim. [Vlahov et al.](https://arxiv.org/abs/2404.03094).

## 6. Safety and fault claims need separate levels

| Evidence level | Defensible wording | Missing ingredient before stronger claim |
|---|---|---|
| Commands clipped to stops | Actuator commands obey configured bounds | Rate/delay/achieved behavior and state constraints |
| No violations in repeated runs | Empirical constraint performance on specified trials | Coverage and an explicit statistical interpretation |
| Predictive supervisor with fallback | Tested predictive protection under stated conditions | Verified uncertainty/terminal assumptions and timing |
| Robust CBF/tube certificate | Conditional invariant-set/constraint guarantee | Valid model, bounds, feasibility, observation and sampling assumptions |
| Post-fault recovery trials | Measured success on specified degradation/initial states | Exhaustive or conservative inner approximation for a certified recovery region |

Contraction establishes a relationship between trajectories under specified assumptions; it does not by itself prove avoidance of obstacles, actuator feasibility, or successful landing. Likewise a QP containing a nominal CBF is not a universal safety guarantee for delayed nonlinear motor/gimbal inputs. *Safety on the Fly* explicitly treats bounded disturbances and conditions on finite-horizon approximation; those conditions must be established for this augmented plant. [Full method](https://arxiv.org/html/2410.11157v3).

For the first thesis, choose either (a) an empirical predictive supervisor around a bounded operating envelope, or (b) a small reduced subsystem with a carefully derived robust certificate. Full-state learning, contraction synthesis, CBF filtering, stochastic covariance steering, and reachability should not all be added to one controller.

Use graded response delay, reduced positive/negative gimbal range, or modest uniform thrust loss first. Before a failure test, solve for a feasible post-fault equilibrium, check local stabilizability and available lift/torque, and define the task being retained. A stuck vector axis or complete motor loss can remove essential authority. When equilibrium is impossible, task relaxation, controlled descent, or termination is the relevant outcome, not “better allocation will hover.” Quadrotor rotor-loss work can exploit a spinning reduced-attitude solution and a different remaining actuation geometry. [Nan et al.](https://rpg.ifi.uzh.ch/docs/ICRA22_Nan.pdf).

## 7. Experimental design that can support a paper

Use separate calibration, tuning, and final evaluation runs, splitting by session/battery/configuration and complete trajectory. Randomly splitting adjacent samples leaks the same transient into train and test. Keep identical references, disturbances, state access, fallback rules, and tuning effort across controllers. Include a fixed robust or observer-based alternative to show why online learning is needed.

Start with feasible hover/altitude/body-axis step or sinusoidal tasks, then smooth position trajectories whose acceleration and bandwidth are explicitly bounded. Define aggressiveness through frequency, angular rate, acceleration, and fraction of available authority—not a dramatic visual impression. Model a tether/rotation rig's extra dynamics; it is a different plant from free flight.

For each run record position/rate/attitude error, prediction error, time and amount outside constraints, actuator activity and margins, fallback/abort counts, and complete timing. Report initial adaptation transient separately from eventual steady state. A method trained for 30 seconds should not be compared solely on its last ten seconds while calling the result immediate recovery.

Use paired simulation seeds and randomized hardware controller order with battery/session blocking. Pilot repetitions determine variance and the final sample size. Ten bench/flight repeats can be an initial practical target, not a universal power calculation. Zero failures in ten independent trials still permits a one-sided 95% upper failure probability of roughly 26%; zero observed violations is not proof of safety. Include failed and aborted runs rather than silently excluding them.

## 8. Resource and publication feasibility

From basic hover, a well-executed identification + authority-aware control study is a plausible primary thesis. In a six-month part-time scenario, rigorous simulation plus bench/rig validation is the base case. Free flight depends on available estimation, integration, and test access. A nine-to-twelve-month effort can pursue one convincing hardware paper if the necessary resources exist. These are planning estimates, not a claim about the user's currently unknown deadline/team.

RA-L/JGCD or an appropriate robotics/control conference can fit a specific completed result. Venue fit does not imply likely acceptance. A strong engineering thesis can still be valuable without a top-venue paper. Plan a manuscript/preprint based on completed evidence, then choose an active submission cycle. The original ICRA 2027 warning was correct: the official extended main-paper deadline was **16 September 2026**, already passed at this review date; journal-presentation routes have separate eligibility and should not be inferred from the main call. [Official announcement](https://2027.ieee-icra.org/announcements/).

Defer fault-tolerance and formal-safe-learning papers until the first control/identification contribution stands on its own. This is the main change from the original twelve-month plan.
