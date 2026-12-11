# When adaptation or learning could help this TVC vehicle

Research design review, 2026-11-07. This is an offline hypothesis document, not a flight instruction or a claim that a new controller is better. The earlier `flight_domain` results remain frozen. The experiment protocol and its receipts, rather than the candidate ranges below, determine what was actually run.

The most useful additional experiment is **repeated, bounded attitude tracking**, followed by **structured identification of thrust-proportional trim and effective angular authority**. An isolated, unpredictable hand push offers little information that a learned predictor can anticipate. At a fixed hover operating point, a learned constant residual also competes directly with the existing integral action and a disturbance observer. Their success would leave little room for a neural representation to help.

## 1. What the vehicle evidence permits

The values below come from [vehicle.yaml](../../../src/tvc_control/tvc_control/settings/vehicle.yaml), not from other aircraft. That file explicitly marks mass properties, servo dynamics and motor maps as historical model references after the rebuild. Commanded gimbal angles are obtained through calibration; actual moving-ring angles and motor RPM are unmeasured.

| Quantity | Evidence and interpretation |
|---|---|
| Mass, lateral inertia, axial lever | 1.1733 kg; 0.03395/0.03465 kg m², with nonzero product of inertia; 97 mm. Old measured configuration, not a new measurement of the replacement build. |
| Servo motion | Inner −6.98…6.46°, outer −6.86…6.77°. Historical second-order fits: 12.3/10.3 Hz, damping 0.13/0.40, 30 ms deadtime. Do not replace this with an instantaneous angle command. |
| Calibration uncertainty | Historical maximum hysteresis 0.43°/0.65°. At 13 N and 97 mm these angles correspond to about 0.0095/0.0143 N m of geometric moment. This is a scale for a simulation hypothesis, not evidence of that exact flight disturbance. |
| Motor map | Coupled two-motor thrust/torque map measured at the earlier configuration and nominal 12 V. A fixed-PWM voltage sweep does not identify the whole PWM×voltage surface or current in-flight thrust. |
| Available feedback | PX4 attitude/rate; recorded past motor/gimbal commands and battery voltage. Actuator state can be propagated from the bench model, with uncertainty. No experiment may silently pass true simulated actuator angles or external contact torque to the ordinary controller. |
| U135/U139 | Useful for initial states, operating ranges, command histories, noise and observed response. Neither provides repeated identical tasks with known external force, or a calibrated identification of independent servo gain, thrust gain and inertia. |

The training-window-only excitation audit in `data_evidence.py` measures variation and regressor conditioning. A small regression error alone is not proof that its parameters are identifiable. In particular, constant and thrust-proportional trim cannot be distinguished when thrust barely varies. Estimating an aggregate command-to-body response is more defensible than assigning all error to a physical CG coordinate.

## 2. Candidate setups and what would falsify the hypothesis

These are proposed screening ranges. The implemented protocol may use a subset. No range below is a newly measured hardware limit or authorization for a flight.

| Setup | Physically defensible construction | Expected opportunity | Necessary counterexample/control |
|---|---|---|---|
| **A. Fixed payload / CG mismatch** | Add 10–30 g at a hypothetical radial offset of 40–80 mm, fixed throughout each trial. Update mass, CG and inertia together. At the existing CG height this produces a lateral CG shift of roughly 0.34–2.0 mm and an incremental hover-trim scale of 0.004–0.024 N m. | A three-parameter physical estimator can learn effective lever gain and two thrust-proportional trim coefficients. Changing commanded thrust excites the distinction between fixed torque and thrust-proportional torque. | PID with its integral action, ESO, fixed physical compensation and known-parameter compensation. If PID/ESO already remove the error at constant thrust, that is a valid negative result. |
| **B. Repeat the same small attitude motion** | Smooth periodic tilt references with peak amplitude initially 2–4°, candidate frequencies 0.15–0.5 Hz. Retain the actual servo model, command filter, limits and noise. Introduce only declared physical mismatch: legacy deadtime/damping uncertainty, calibration gain or a specified hysteresis model. | ILC can learn a phase-locked correction for repeatable delay, ringing or hysteresis, using previous-trial attitude error. No encoder is required to measure that error. | Strong nominal reference-rate/acceleration feedforward, PID, ESO; exact-model/no-hysteresis case; new sensor noise on every trial; independent changed-frequency/phase and nonrepeatable-push trials. |
| **C. Effective angular authority mismatch** | Screen a constant 0.8–1.2 multiplicative effectiveness factor and, separately, 25–50 ms actuator deadtime around the 30 ms reference. These are uncertainty hypotheses, not identified ranges. Keep actuator angles and actual thrust within the same physical limits. | Bounded, excitation-aware parameter adaptation can correct multiplicative mismatch that an additive bias does not represent well during motion. | Fixed calibrated model, ESO and parameter oracle. Test zero reference / poor excitation. Separately varying inertia, servo gain and thrust may produce indistinguishable responses; do not claim to identify each one. |
| **D. Repeatable aerodynamic environment** | Only after selecting a physical force/torque model and exposing its measurable input variables. A fixed fan, wall or near-ground effect is a possible later experiment, not an arbitrary nonlinear function added to make a neural method win. | Learned state-dependent prediction can anticipate recurring changes while an observer reacts after them. | A linear/physical drag model, random features with identical architecture/head, known-parameter model and untrained/new-state tests. Current attitude-only features omit position, velocity and height; present logs do not identify a spatial wind field. |

For A, if the original mass is (m), added point mass is (m_p), and its location relative to the old CG is (r), use

\[
 m'=m+m_p,\quad \Delta c=\frac{m_p}{m'}r,\quad
 I'=I+\frac{m m_p}{m'}\big(\|r\|^2I_3-rr^T\big).
\]

Then update the thrust application vector relative to the new CG. **Do not also add (m_p g r\) as an independent body torque**: gravity acts at the combined CG in this rigid-body model; the off-axis thrust moment already represents the required trim. If the payload has substantial own inertia, add that as well. Changing the payload during a run requires internal momentum and motion dynamics; a smooth parameter change alone is only a quasistatic approximation.

At the historical hover weight, the weaker inner endpoint has about (mgL\sin(6.46°)=0.126\) N m of geometric lateral authority. Existing trim, rotor moment and dynamic ring reaction consume part of it. A 4°/0.5 Hz sinusoid alone needs a peak angular acceleration of about 0.69 rad/s², or 0.024 N m with the lateral inertia. This arithmetic is a screening check, not a tracking guarantee: the closed-loop bandwidth and transient allocation matter in addition to the servo natural frequency.

For B, static CG trim at fixed thrust is deliberately left to PID I/ESO. A zero-mean learned waveform should target the remaining repeatable AC error. If the primary improvement comes only from adding ordinary reference acceleration feedforward, report that engineering improvement instead of crediting learning.

## 3. Implementable ILC structure and its boundaries

Let (e_j=r-y_j\) be the measured attitude-error trajectory on completed trial (j\), and (c_j\) the learned feedforward waveform. A small, independently implemented study can use

\[
 c_{j+1}=\Pi_{\mathcal C}\,Q\left(c_j+\gamma\hat G^T W e_j\right),
 \qquad \mathcal C=\{c:\text{zero DC, declared magnitude/rate bounds}\}.
\]

Here \(\hat G\) maps a correction **at its actual insertion point** to measured attitude under the full feedback loop. It must include the allocation sign, servo delay, command filter and sample timing. It is not just the open-loop rigid-body double integrator. (Q\) suppresses poorly modeled high frequencies; zero-phase filtering is legitimate between completed trials. It is not legitimate to use future error from the trial currently being controlled.

The underlying transpose-gradient idea and the importance of finite-horizon boundary treatment are established in Krishnamoorthy–Tsao, Eqs. 14–32. Their convergence theorem relies on a particular padded matrix structure. The proposed zero-DC projection, clipping and nonlinear TVC plant are modifications, so that theorem cannot be imported unchanged. [Primary paper](https://arxiv.org/html/1408.2490).

For an exact, unfiltered, unconstrained linear map, choosing (0<\gamma<2/\sigma_{max}(G)^2\) gives the usual gradient contraction on controllable modes. With model error, finite filtering and projections, check the actual finite-dimensional learning operator on the chosen waveform basis and then evaluate nonlinear trials. Positive PD/P learning gains alone do not establish correct phase. The official implementation documentation gives both PD and transpose-gradient variants, including the sample advance associated with the input/output indexing. [MathWorks ILC implementation](https://www.mathworks.com/help/slcontrol/ug/iterative-learning-control.html).

Recommended separation of roles:

1. PID integral action remains the sole DC owner in this ILC branch. Retain its original anti-windup and limits. Do not introduce a second tracking-error integrator under another name.
2. Learn a bounded zero-DC waveform between trials. Solve/project the zero-mean and amplitude constraints together; independently clipping a zero-mean waveform can create a nonzero mean.
3. Preserve actual insertion timing. A torque correction, rate-reference correction and attitude-reference correction require different (G\). Rate and acceleration feedforward are computed from the declared smooth reference, not noisy measured derivatives.
4. Start all comparisons from equivalent controller/actuator states and include the warmup in the record. Evaluate fresh measurement noise. Resetting hidden actuator states between real trials is impossible; mismatch belongs in the transfer test.
5. Report the full learning curve, including first trial, worst intermediate trial, final trained trial and frozen evaluation. A method that becomes good only after many poor repetitions has a real sample cost.

This is **projected gradient/Q-filter ILC adapted to TVC**, not a reproduction of the optimization-based Kalman ILC in Pereida et al. or the frequency-domain algorithm in Hehn–D'Andrea. If the implementation instead uses a fitted Fourier or lifted least-squares map, give its exact update and scope under its own name.

## 4. Additional primary literature and public implementation audit

The following sources add to the twelve already reviewed in `flight_domain/LITERATURE_IMPLEMENTATIONS.md`. They do not all justify adding another controller. Source metadata, exact inspected files and hashes are in [sources.json](sources.json).

| Source | Mechanism relevant here | What it does **not** establish for our vehicle |
|---|---|---|
| **Hanover et al., Performance, Precision, and Payloads, RA-L 2022** | Model-based MPC plus matched/unmatched uncertainty estimation; filtered adaptive rotor-thrust correction. Real unknown-payload and wind experiments support testing controlled parameter mismatch. | Its large payload advantage partly compares against controllers without integral acceleration action (§V). It does not establish an advantage over our existing PID I or ESO, nor transfer a 60% payload to a TVC with limited gimbal authority. [Paper](https://arxiv.org/html/2109.04210). |
| **Binz & Moormann, Actuator modelling for attitude control using INDI, 2020** | An actuator model, including lag and delay, is part of the incremental feedback loop; modeling error changes its dynamics. | Command equals actuator state is not justified. The paper's particular stability thresholds are not limits for our 100 Hz second-order servos. No official implementation was verified in this review. [Publisher](https://journals.sagepub.com/doi/10.1177/1756829320961925). |
| **Blaha et al., Flying a Quadrotor with Unknown Actuators and Sensor Configuration, IMAV 2024** | Excitation plus recursive identification of effectiveness and motor dynamics, with public firmware and reproduction support. | The inspected firmware uses DShot rotor-speed telemetry when available; the identification scripts regress measured rotor speed. It is not evidence that our unmeasured motor/servo states can all be identified separately. [Paper](https://arxiv.org/html/2409.01080). |
| **Shi et al., Neural Lander, ICRA 2019** | Offline learned force depends on height, velocity, attitude and input; spectral normalization controls network sensitivity. This supplies a clear example of a repeatable physical effect that can reward prediction. | The main target is near-ground translational force, not our attitude residual. Current attitude features and barometric relative height do not reproduce its measurement/learning problem. The public 1-D simulator compares baseline against an oracle that knows its learned force model. [Paper](https://arxiv.org/html/1811.08027). |
| **Spitzer & Michael, Feedback Linearization with a Learned Acceleration Error Model, ICRA 2021** | Incremental random-Fourier regression of acceleration residual as a function of position/velocity; derivatives of that model help predict changing disturbances, and thrust delay is modeled. | It is not a generic neural integral term. Position/velocity features and reference derivatives are essential to the demonstrated mechanism; its high-authority quadrotor and 500 Hz attitude loop differ from this TVC. [Paper, §III-C](https://arxiv.org/html/2105.13527). |
| **Schoellig, Mueller & D'Andrea, Optimization-based iterative learning, Autonomous Robots 2012** | Repeated measured output informs feedforward for the same finite task; model-based filtering and constrained optimization account for repeatable error. | Repetition is part of the data budget. It is not proof of generalization to an unseen motion or a fresh hand push. The publisher/author abstract was verified; the old author PDF URL returned 404. Detailed equations here are attributed to the accessible Pereida paper. [DOI](https://doi.org/10.1007/s10514-012-9283-2). |
| **Hehn & D'Andrea, Frequency-domain iterative learning, Mechatronics 2014** | Fourier-domain correction of periodic maneuvers through a feedback reference; repeatability and statistical disturbance properties determine learning. | Arbitrarily changing the task phase, frequency, starting state or payload invalidates exact waveform reuse. The abstract/introduction were accessible; the historical author PDF link failed. No exact official code release was verified. [Publisher](https://www.sciencedirect.com/science/article/pii/S0957415814001561). |
| **Pereida et al., Transfer Learning through L1 and ILC, 2018 preprint** | Serial robust feedback plus ILC: lifted (y=Fu+d\), iteration-domain Kalman estimate of repetitive disturbance, then constrained quadratic next-input optimization (Eqs. 24–29). | It assumes feasible tasks, approximate local models, and suitable rank/repeatability. Its transfer experiments are not proof that the same learned waveform transfers across our servo configurations. [Full paper](https://arxiv.org/html/1807.05289). |
| **Krishnamoorthy & Tsao, Noncausal zero-phase ILC, 2014 preprint** | P/PD and transpose-gradient learning; padded finite-horizon matrices explain when frequency-domain reasoning is valid. | A low-pass filter alone is not a proof of convergence. Its specialized operator construction is not identical to projected/clipped TVC ILC. [Full paper](https://arxiv.org/html/1408.2490). |
| **Nekoo & Ollero, Experimental ILC with SDRE, Robotica 2025** | Real quadrotor experiments and paper-linked Python/MATLAB code. The code updates a previous-trial feedforward term using a learning factor. | The inspected experimental Python sets translation learning to 0.05 and attitude learning to **0**. The MATLAB example uses 0.25 for both. Therefore this release supports flight translational ILC, not a demonstrated attitude-learning improvement. [Paper and supplement](https://doi.org/10.1017/S0263574725102919). |

### Inspected code, not executed or copied into flight software

| Public implementation | Exact pin and inspected behavior |
|---|---|
| Indiflight paper support | [`motorRLS.py`](https://github.com/tudelft/indiflightSupport/blob/40c1409e6fddc488f30cff1f834ec3db219db221/Documentation/Controllers/estimationPipeline/motorRLS.py) reads `omegaUnfiltered`, filters both regressors and output, and fits command/square-root-command/speed derivative terms. Paper reproduction README pins firmware separately. GPL-3.0-or-later notice inspected. |
| Indiflight firmware | [`indi.c`](https://github.com/tudelft/indiflight/blob/b165ae1271ca37627d607fe550576267207583c3/src/main/flight/indi.c), [`learner.c`](https://github.com/tudelft/indiflight/blob/b165ae1271ca37627d607fe550576267207583c3/src/main/flight/learner.c), [`rls.c`](https://github.com/tudelft/indiflight/blob/b165ae1271ca37627d607fe550576267207583c3/src/main/common/rls.c). `indi.c` lines 563–570 convert DShot telemetry to rad/s, with a fixed-hover-speed fallback. Fallback availability does not turn rotor-state estimation into a measured signal. |
| Neural Lander author release | [`README`](https://github.com/GuanyaShi/neural_lander_sim_1d/blob/30ab04cb5ac3fd4fa55cd2a168ee28aa679f5e9b/README.md) and [`realdata/learning_fa.ipynb`](https://github.com/GuanyaShi/neural_lander_sim_1d/blob/30ab04cb5ac3fd4fa55cd2a168ee28aa679f5e9b/realdata/learning_fa.ipynb). Author's 1-D demonstration and dataset/model-learning notebook, not full original flight software. No LICENSE file was present in the inspected tree; no code was vendored. |
| Public lifted ILC example | [`alspitz/quadrotor-ilc/ilc.py`](https://github.com/alspitz/quadrotor-ilc/blob/892742aff2d1d13024e20d0b1759cb18e812cf32/ilc.py), lines 613–657: stacked regularized least squares/pseudoinverse, update scaling and accumulation. MIT license inspected. Author is Alex Spitzer, but an exact publication-to-this-release link was not verified; treat it as an implementation reference. |
| Robotica official supplement | [Publisher archive](https://static.cambridge.org/content/id/urn%3Acambridge.org%3Aid%3Aarticle%3AS0263574725102919/resource/name/S0263574725102919sup002.rar), SHA-256 `24a2a9a0949e892e982f02a208eb81d7833470911288c30ed384cda766c6ef3d`. Read the named PD simulation `.m` and experimental SDRE `.py` only; no scripts executed. Paths and per-file hashes are recorded in the manifest. Its learning update is not the Q/gradient law proposed above. |

## 5. A comparison that can establish a real benefit

Preserve the deployed PID as one comparator, and also allow a **research-only strong PID/feedforward comparator** a declared training/development tuning budget. A sophisticated method beating an intentionally slow or incomplete baseline is not enough. Keep plant, noise seeds, motor/gimbal limits, sensing, timing and score horizons identical.

Use three distinct claims:

* **Engineering improvement:** better feedforward, allocation or actuator modeling improves tracking, even without adaptation. Compare frozen structured model against unchanged PID and strong PID.
* **Online adaptation benefit:** adaptive structured parameters outperform the same frozen structure and ESO on held-out physical mismatches, with excitation and estimation quality reported. Compare with known-parameter compensation using the same actuator observer and limits. The oracle knows parameters, not future contact or perfect actuator states.
* **Learning benefit:** trial-to-trial ILC improves a repeated task beyond strong PID/feedforward and ESO, or a learned basis improves new-task prediction/control beyond matched constant, linear and random features. Report these separately. ILC success on the identical trajectory is useful learning, but not state-space generalization.

Train/development and final test must separate payload parameters, model variants, waveform families and random seeds, not merely adjacent rows from the same flight. Specify the repetition count before evaluation. In an ILC evaluation episode, learning from its explicitly designated earlier repetitions is allowed; selecting gains after seeing its final scored repetitions is not. Report the first-trial performance as well as post-learning performance.

A reasonable predeclared decision rule uses both relative and absolute improvements, absence of additional stops, and a bound on worst-case degradation. The exact thresholds belong to the executable protocol. Publish per-case paired errors and actuator saturation in addition to means. No benefit, benefit only after repeated identical tasks, or benefit only under a particular unverified servo model are all scientifically distinct outcomes.

Keep the original real hand-push windows as a stress/transfer check. They do not become independent new flight validation because a new method is run against them. Simulated outcomes remain conditional on the physical model; known hand contact, ring angles, thrust and payload geometry would require new measurements to validate that model.

## 6. MPC extension requested during this study

MPC was included in the previous literature/code review, but the earlier completed benchmark did not implement an MPC solver. A new implementation should be called **actuator-aware constrained linear attitude MPC**. This is a useful comparison for small tilt motions and saturation; it is not full nonlinear position/attitude MPC, GP-MPC or Neural MPC.

The most direct TVC reference is Linsen et al., ICRA 2022. Its official PolyMPC documentation describes 13 rigid-body states, a 2 s horizon, two servo-angle controls plus average/differential propeller-command speeds, servo limits of ±15°, input-derivative constraints and an LQR terminal cost. The documentation's states do not include our second-order delayed ring dynamics. The linked original vehicle repository remains inaccessible. Thus these are verified architecture/OCP details, not a complete reproduction of the author's flight stack. [Pinned official application](https://github.com/PREDICT-EPFL/polympc/blob/1f712f12a96b98e45f2807d79b21683712f811e4/docs/source/applications.rst#L178), [paper DOI](https://doi.org/10.1109/ICRA46639.2022.9811938).

For this study, an appropriate local prediction state comprises the two tilt coordinates, body lateral rates, estimated ring angles/rates and delayed commands. The model should include the continuous relationships

\[
 \dot\theta\simeq\omega_{xy},\quad
 \dot\omega_{xy}=B_\delta(\hat T)\delta+B_r\ddot\delta+d,
 \quad \ddot\delta=\Omega_n^2(u_{delayed}-\delta)-2Z\Omega_n\dot\delta.
\]

Here the matrices and signs must come from the repository's thrust geometry, full inertia tensor and ring-reaction model. In particular (B_r\ddot\delta\) is an input-dependent reaction, not a constant drift to be canceled independently of actuator motion. Declared simplifications include small tilt, frozen or scheduled estimated thrust, and treatment of gyroscopic/cross-axis terms. Validate the local step/Jacobian against the nonlinear plant before comparing controllers.

A candidate 50 Hz update, 0.6 s horizon and 30 moves is a computational design choice, not a source-paper setting. A 30 ms delay is not one 20 ms sample: use an exact fractional-delay construction or finer internal propagation with move blocking. Preserve any additional command transport delay and state-estimate delay. Constraint predictions must use modeled actuator states initialized from past commands, never hidden plant truth. A zero actuator history is not a valid initialization after a recorded flight prefix.

Offset-free design has three parts: a disturbance/state observer, a feasible steady-state target calculation and the receding-horizon problem. For the discrete model

\[
 x^+=Ax+Bu+B_d d,\quad d^+=d,\quad y=Cx+D_d d,
\]

check augmented detectability, including rank of \(\begin{bmatrix}I-A&-B_d\\C&D_d\end{bmatrix}\), and solve \((I-A)x_s-Bu_s=B_d\hat d\), \(C_cx_s=r-D_{d,c}\hat d\) within constraints. Penalizing deviations from ((x_s,u_s)\) avoids trading a required constant trim against a raw-input penalty. These requirements, and the role of vanishing prediction error, are explicit in Pannocchia–Bemporad, Eqs. 1–6 and §IV. Simply adding an ESO does not establish their general offset-free property. [Original paper](https://cse.lab.imtlucca.it/~bemporad/publications/papers/ieeetac-distmodel.pdf).

Implementation review should distinguish:

* **True common constraints:** asymmetric ring-angle bounds; predicted actual-ring speed limits; the same motor/total-thrust prescription as other attitude comparisons. Additional command-slew limits are software design choices, not direct measurements of maximum command change.
* **Feasibility:** do not make an already violated, uncontrollable initial state a hard QP constraint. Use explicitly reported soft state bounds where appropriate; physical input limits remain hard. Log slack, solve status and fallback. A terminal Riccati cost alone does not prove recursive feasibility with saturation/model error.
* **Data and computation:** only known reference preview may enter the horizon. Future measured flight attitude or an unknown future push cannot. Record solve time and missed deadlines; a desktop QP result is not proof of Pi real-time performance.
* **Attribution of gains:** compare nominal MPC with disturbance-compensated MPC, strong PID/feedforward and ESO using the same modeled limits. MPC can help by anticipating actuator constraints even without learning. If the benefit appears only under exact actuator knowledge, report that dependence.
