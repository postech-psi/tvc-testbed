# Controller development: evidence, filters and trim

Reviewed 2026-10-07 against the repository, the recorded tests and the primary references below. This is a design review, not a new controller release or permission to run hardware. The next test sequence is in [FLIGHT_TEST.md](FLIGHT_TEST.md); current readiness is in [bringup_log.md](bringup_log.md#current-state).

Updated 2026-10-10 after [reprocessing the hover CSV and ULog](vehicle/first_hover_attempt.md#9-2026-10-10-reproducible-audit-of-the-explanations). Current PID/filter/allocation replay reproduces the recorded ring commands within 0.00133 degrees. The integral was enabled before lift-off and contributed substantially by the stop; both lateral integrators also froze during 0.260 s of saturation. The airborne controller steps remained about 10 ms. These findings distinguish inadequate physical response from an unobserved long computation stall. Rate reversal in one axis did not demonstrate two-axis settling. No gains, filters or flight behavior changed during that replay audit.

Further work on 2026-10-10 added a [reproducible two-axis model and controller comparison](vehicle/hover_controller_comparison.md). The coupled model with the actual baseline controller reaches 25.39 degrees versus the recorded 25.10 degrees, with 0.260 s of allocation saturation. A fixed approximate moment-map inverse, no CG feedforward/level-thrust offset, bounded directional integral action and gains 3/6/4.8 reach 4.43 degrees in that model; 16 independent bias directions/magnitudes give 3.12–6.64 degrees. A different long-delay model that also explains the short record rejects the candidate. Thus the useful next candidate is **cross-axis compensation with measured-response validation**, not a flight-approved gain change or a proven mounting-angle correction. `control/experimental.py` is opt-in and not selected by vehicle launch; operational gains/filters remain unchanged; the later rebuilt-frame update below disables unverified CG offsets. The linked report owns all assumptions, numerical results and limits.

The subsequent [frame and delay validation](vehicle/frame_and_delay_validation.md) checks five single-ring sweeps, original hover attitude/rates, servo commands and recorded PX4 parameters. Internal attitude/rate transforms and command channel assignments agree. This does not exclude the same incorrect physical mounting angle applied to both signals. Frequency- and fixture-dependent cross-axis response rejects a fixed frame rotation as the complete explanation. Blocked hover predictions favor mixing models over diagonal long-delay models within the tested families; neither the fitted direction nor delay is a physical measurement. Confirm mechanical axes independently before changing the frame or adopting a moment-map inverse, then identify the remaining dynamic coupling. Do not apply both corrections to the same effect.

### Rebuilt configuration, 2026-10-10

The team confirmed that hardware was rearranged after the old hover: board/GPS arrows now face between legs 2/3; inner motor travel is toward/away from leg 1 and outer travel is perpendicular. The nominal body x/y directions are 180/270 degrees from leg 1. Project mounting offset changes -150 to 0 degrees, with the physical board reference recorded separately. The [geometry report](vehicle/mass_properties.md#2-frames-and-gimbal-orientation) owns the definitions and historical tensor transform. Old records keep their own configuration.

The allocator now supports one validated static residual moment map, default identity. It converts desired BODY moments through the inverse once and reports bounded-command moment residuals back in BODY coordinates. This allows measured unequal strength or small nonorthogonal ring axes without falsely rotating sensor data. A constant map is only justified where direction and phase are repeatable; servo delay, moving-stack reaction and fixture dynamics remain separate. No old fitted map or stronger gains were installed in the operational defaults.

Both stored-CG feedforward and level-thrust lean are disabled for the rebuilt configuration. Existing PI feedback remains; this alone is not a controller improvement sufficient for lift-off. The opt-in experimental controller uses bounded, directional integral recovery; the vehicle's baseline still freezes both lateral integrators after saturation. Proposed gains/notch/compensation remain offline candidates pending the [new calibration and response tests](FLIGHT_TEST.md#stage-0-propellers-off).

A first full regression with the new untrimmed defaults failed four flight-performance assertions on the historical-reference plant: RMS thrust tilt 3.53 degrees, push peak 12.80 degrees, an unmet pilot-versus-unpiloted drift ratio, and a tip exceeding 51 degrees at 85% thrust scale. The same nominal default run also overturned after its sequence-declared landing/disarm (whole-run peak about 180 degrees); turning known trim back on did not prevent post-landing overturning in one new-frame push case. Complete metrics/events are saved in `out/frame_validation/new_defaults_rehearsal.json`. These failures are evidence against declaring the new defaults flight-ready. The known-geometry software benchmark is specified explicitly in its tests; passing that benchmark does not reverse this result. New mass properties, loaded response and unknown-bias recovery remain unverified.

The historical 156-case direction-error comparison is reported in [the frame analysis](vehicle/frame_and_delay_validation.md). Small static angle errors were tolerated in two coupled model families but every tested long-delay case failed. Gain selection therefore still depends on measuring actual ring motion and separating delay from apparent cross-axis response.

### Hardware continuation and input gate, 2026-10-11

The [new-build report §10–12](vehicle/frame_and_delay_validation.md#10-같은-세션의-실-매달기와-방향-재검사) now includes the bounded props-off direction replay and initial low-thrust hanging records. Command replay agrees within 0.0043 degrees; same-side commands during return motion mostly follow rate braking. This supports the software interpretation, not instantaneous physical ring tracking. The quiet armed 0.5-thrust run reached 1.19 degrees and did not saturate its temporary ring caps, but had no deliberate input. Gains, notch and residual map remain unselected.

When preparing the team's chosen RC input test, source inspection found pilot lean is enabled by `not seq.hold_integrators`. Offline reproduction gives zero target at 0.5 thrust despite 0.2 forward stick, versus a 1-degree target at 0.95 thrust. Thus the planned low-thrust RC test needs an explicit input-enable condition independent of integral permission. Do not lower the integral threshold or raise hanging thrust to work around this. Since 10-11 the setting `pilot_lean_supported` (default false, a launch argument per run) does this: tests cover both stick directions, the return to neutral, held integrators, the reset on disarm and unchanged commands above the threshold. The [procedure](FLIGHT_TEST.md#restrained-rc-target-response) owns the next run plan.

The same day the lateral candidate became selectable on the vehicle as the gain profile `candidate` (3.0 / 6.0 / 4.8, integral contribution bounded to 2 rad/s², the 3.5 Hz filter, identity moment map). Selectable is not validated: it has not run on the vehicle. On the line the integrators stay held, so its integral handling would first act at a free lift-off. In the Python rehearsal, with a 3.7 mm CG offset the controller is not told, both profiles take off and land; the candidate halves the thrust-tilt RMS (1.59 against 2.99 degrees) and the drift (2.3 against 5.2 m). That plant is not validated for this build. `tools/analysis/lean_response.py` is the check against the vehicle: it fits the response matrix and each ring's delay from stick pushes at thrust, which is what separated the model families in which the candidate recovered from the one in which it failed.

## 1. Is the development approach sound?

Measuring the vehicle, recording commands and motion, identifying missing dynamics, and iterating the model and controller is the right general approach. The progression to free flight was not adequately supported by the tests. In particular, a quiet supported vehicle did not establish correct control signs, free-body bias rejection, or behavior through lift-off.

Keep the shared controller code, separate allocation, measured parameters, high-rate records, interface tests and explicit failure reports. Change how evidence permits the next test: verify physical signs independently, validate models on records not used to fit them, and test the operating conditions where the controller changes behavior. NASA's empirical dynamic-model validation framework uses declared allowable prediction errors and sets of model parameters satisfying those requirements. Apply that principle here rather than treating a fitted curve as a validated plant. [NASA, *A Formal Approach to Empirical Dynamic Model Optimization and Validation*](https://ntrs.nasa.gov/citations/20140011905).

| Evidence | What it establishes | What it does not establish |
|---|---|---|
| Props-off sweeps and the 12.7 Hz limit cycle | A serious command-to-body reaction path was missing from the original model | Loaded actuator dynamics or free-flight stability margins |
| Lower gains plus a 3.5 Hz lateral command filter stopped the shake | That combined change worked in the tested conditions | That 3.5 Hz is optimal, or that the filter alone caused the improvement |
| A 5 Hz roll filter removed strapped 30 Hz motion | Filtering suppressed that closed-loop motion | Correct feedback sign: it was still reversed at the time |
| Open-loop motor tests after the spin | Motor A produces positive body-z torque; B produces negative torque | Accuracy of the full torque map over voltage, speed and thrust |
| Hanging at 0.5 and 0.8 weight thrust | Behavior of a supported, thrusting pendulum in those runs | Lift-off stability: the support changes the plant and the rate integrators were frozen |
| Nominal rehearsal and Gazebo agreement | Implementation consistency under shared assumptions | Independent correctness of signs, CG, contact or actuator models |
| PX4 SITL checks | Interfaces, arming and stop logic against PX4 v1.17.0 | Flight dynamics of this vehicle; SITL uses a quadrotor |
| The first hover | Lateral feedback did not reject the initial bias before a large lean; the pilot's kill worked | A unique numerical estimate of the true CG or required gimbal trim |

Measured details belong to the [shake](vehicle/gimbal_shake.md), [thrust](vehicle/first_thrust_tests.md), [filter comparison](vehicle/gimbal_filter_tradeoff.md) and [hover](vehicle/first_hover_attempt.md) reports.

## 2. What the filters actually do

The lateral 3.5 Hz and roll 5 Hz filters are second-order low-pass filters on the **whole rate-controller output**, before allocation. They delay proportional and integral correction alike. They are not gyro notches. PX4 also filters its published rate, and the estimator, sampling, transport and actuators contribute additional dynamics. The implementation is in [attitude.py](../src/tvc_control/tvc_control/control/attitude.py) and [lowpass.py](../src/tvc_control/tvc_control/control/lowpass.py); configured values are in [gains.yaml](../src/tvc_control/tvc_control/settings/gains.yaml).

### Lateral filter: a justified mitigation, an unproven final design

Accelerating the moving motor stack reacts against the body. A simplified single-axis model, with signs chosen so positive gimbal angle produces negative low-frequency body torque, is:

```text
I * body_angular_acceleration = -T * L * gimbal_angle - J * gimbal_angular_acceleration
```

For sinusoidal motion the reaction term opposes the low-frequency thrust contribution. Their magnitudes cross near `sqrt(T*L/J)/(2*pi)`: about 6.4 Hz at weight thrust for the fitted inner-axis J, and 4.5 Hz at half weight thrust. These are model estimates, not measured bandwidth limits. They show why suppressing one narrow servo peak may not solve the whole problem.

The 3.5 Hz filter contributes approximately 50 degrees of phase lag at 2 Hz; its magnitude at 12 Hz is about 0.085. This is a substantial trade: less excitation near the resonance, slower correction below it. A 40 ms pure delay would add another 29 degrees at 2 Hz. When assembling the model, do not count the same fitted end-to-end delay again as a separate servo delay. Filter cutoff, control-loop crossover, and the 100 Hz execution rate are three different quantities.

The earlier study estimated roughly 25 degrees of phase margin at a 0.70 Hz crossover for the full lateral cascade. That result uses a fitted model and an unarchived scratch calculation. It is a reason to reproduce and challenge the analysis, not a measured flight margin. Raising the cutoff also raises gain around the floor/structure modes. Conversely, increasing integral gain to learn trim faster can consume low-frequency phase margin. Tune those choices together.

PX4's filter guide describes the noise-versus-latency trade and the need to distinguish vibration from control oscillation. Its numerical settings and gyro-filter locations cannot be copied directly to this custom command-filter path. [PX4 v1.17 filter tuning](https://docs.px4.io/v1.17/en/config_mc/filter_tuning).

### Roll filter: necessity remains unresolved

The 5 Hz roll filter was introduced while the torque sign was wrong. After correcting the sign, the half-weight hanging runs were quiet both with and without it. The controlled comparison at the higher thrust where the original motion appeared was not completed. Retaining it is a conservative historical setting, not proof it is required; removing it for all operating conditions is also unsupported.

### Compare candidates before choosing

| Candidate | Potential benefit | Required evidence |
|---|---|---|
| Retune gains with the present filter | Changes little in the implementation | Bias recovery, damping and margins across the operating envelope |
| Raise the cutoff | Less low-frequency lag | No re-excitation of floor, stack or loaded-servo modes |
| Notch plus appropriate high-frequency roll-off | Reject a localized mode with less lag elsewhere | Mode frequency and width under load, voltage and geometry changes; stability outside the notch |
| Mechanical change to the moving stack or servo mounting | Change the physical limiting dynamics | New mass properties, actuator response and sign/calibration checks |
| Faster execution on the Pixhawk | Reduce computation/transport delay | A measured timing improvement; it does not remove servo delay or correct a wrong sign |

No candidate is selected by this review. In particular, **a notch is a hypothesis, not the documented fix**. Use the discrete full loop, all relevant crossovers, actuator limits and coupled nonlinear simulations. Compare rate-loop behavior before adding the outer attitude loop, then test the complete cascade. PX4's tuning guide supports staged rate/attitude tuning and logged incremental changes; its multicopter maneuver recommendations are not a test procedure for this TVC vehicle. [PX4 v1.17 PID tuning](https://docs.px4.io/v1.17/en/config_mc/pid_tuning_guide_multicopter).

The 3.5-versus-5 Hz push tests did not isolate filter cutoff: the dominant axes, push rates and saturation differed. The fitted damping ratios describe those records, not a demonstrated twofold improvement from the filter.

## 3. Separate four meanings of trim

| Term | Meaning | How to establish it |
|---|---|---|
| Servo neutral | Pulse corresponding to a defined physical ring angle | Mechanical calibration and angle observation |
| Geometric feedforward | Predicted balancing command from CG and thrust geometry | Measured geometry with independently checked frames and signs |
| Feedback bias correction | Integral or observer state that rejects residual torque | Transient and steady response with uncertain bias and actuator limits |
| Level-thrust attitude | Body attitude that makes the net thrust vertical | Thrust-axis geometry and motion evidence; zero body rate alone is insufficient |

A vehicle with an offset thrust line needs a balancing moment. Removing a value from a file does not remove that physical requirement. In a simplified axis, `torque = T*(d - L*delta) + other_torque`, so the equilibrium angle depends on both geometry and other torque. At L = 97 mm, a 1 mm offset corresponds to about 0.59 degrees. Correct feedforward can reduce a transient; feedback must tolerate its error.

The team's requirement after the hover is sensible: **successful lift-off must not depend on a correct hand-entered CG trim**. Demonstrate zero, wrong-sign and biased controller geometry against an independently varied plant. Optional feedforward should improve performance without being the only mechanism that prevents a tip.

The current rehearsal already exposes `FlightConfig.cg_belief` and separates controller compensation from the plant parameters. That capability does not validate the plant or its predictions. The unarchived one-axis model's peak-angle table, millimetre sensitivity and ramp recommendations are not accepted gain-selection or mechanical-tolerance evidence; the [raw audit](vehicle/first_hover_attempt.md#95-claims-that-the-record-cannot-support) explains the specific limits.

### What the code does now

- [controller.py](../src/tvc_control/tvc_control/control/controller.py) can use configured CG for static gimbal compensation and a level-thrust attitude target. Both are off in the rebuilt defaults; they remain separate assumptions to test.
- [attitude.py](../src/tvc_control/tvc_control/control/attitude.py) already has rate integral action. The issue is not that feedback trim is absent.
- [sequence.py](../src/tvc_control/tvc_control/control/sequence.py) freezes the rate integrators below 0.9 of commanded weight thrust. This is a thrust proxy, not a measured lift-off detector. Therefore the 0.5/0.8 hanging tests did not exercise the flight integral behavior.
- Lateral saturation freezes both lateral integrators based on the previous allocation. That is limited anti-windup, not complete tracking of the torque actually achievable after every actuator clamp. The bridge's motor limit is downstream.

### What must improve

Define an allowable lift-off transient first: tilt, body rate, lateral excursion, recovery time and actuator reserve. No causal feedback starting with zero error and zero bias estimate can cancel an unknown disturbance instantaneously. The controller must identify and reject it soon enough to stay within those declared bounds.

Compare a bounded rate-integral design with explicit anti-windup and a disturbance/bias estimate only if the simpler design cannot meet the requirement. Include initialization, support-to-free transition, thrust dependence, saturation recovery, filter state and landing/reset behavior. Do not simply integrate against the floor or a string: the learned value would include support torque. Do not abruptly enable a stored correction at lift-off.

PX4 v1.17's rate-controller source provides a useful concrete example: it limits integral contribution, blocks integration in the direction of actuator saturation while allowing unwinding, and inhibits integration when landed. These ideas need adaptation to this allocator and contact problem; copying its gains or landed logic is not a solution. [PX4 v1.17.0 rate control source](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/lib/rate_control/rate_control.cpp).

### What the hover record cannot tell us

The commanded trim was inconsistent with the balancing action needed during the observed take-off. However, the record does not uniquely separate CG error, thrust-axis misalignment, servo neutral, foot contact and transient actuator response. The earlier positive-trim estimates vary with the fitted lag and regressors; they are hypotheses, not a calibrated replacement value.

Hanging equilibrium is also unsuitable for reading off free-flight trim. The string supplies torque and changes the relationship between body lean and ring angle. A quiet mean ring command on the string is not a free-body equilibrium measurement. Finally, learning a torque bias does not by itself prevent horizontal drift; moment balance and vertical net force must both be addressed.

## 4. Make each iteration test a claim

For each change, write the expected result, conditions and rejection criteria before the run. Retain unsuccessful runs. Separate the data used to fit a model from the runs used to check its predictions. Record model discrepancies instead of adjusting several parameters until one short trajectory looks right.

For filter comparisons, use the same axis, restraint, thrust, gains, disturbance and measured supply conditions. Prefer small, repeatable excitation without saturation for identification. Repeat the baseline after the candidate to expose drift; at least three repeats per condition is a practical starting point, not statistical proof. Free decay under feedback is not by itself an open-loop frequency response.

Represent uncertainties independently: controller belief versus actual CG/neutral, thrust/torque effectiveness, inertia, servo resonance/damping, stack reaction, voltage, delays and support/contact dynamics. Include combinations and adverse cases, not only one-at-a-time nominal sweeps. A nominal model that substantially underpredicts the failed hover is not ready to select flight gains.

NASA's launch-vehicle stability bulletin calls for both frequency-domain margins and dispersed time-domain evaluation, including relevant coupled dynamics. Its launch-vehicle numerical margins are not certification criteria for this demonstrator. Set and justify this project's targets before comparing candidates, and report where model uncertainty prevents a credible margin claim. [NASA NESC Technical Bulletin 22-05](https://www.nasa.gov/wp-content/uploads/2015/04/tb_22-05_margin_reductions_080122v5.pdf).

The [test plan](FLIGHT_TEST.md#3-test-progression) translates these requirements into gates. A simulation pass, a supported quiet run and a flight pass answer different questions; none substitutes for the others.

## 5. Reproducibility and documentation

The launch saves settings and run arguments, but the deployed `VERSION` identifies an uncommitted tree only as a commit plus a dirty marker. Different source trees can therefore have the same apparent version. Future records need a source snapshot or content manifest/hash and the exact configuration, firmware, geometry, restraint and battery state. This can be archived without committing or pushing.

Use the [run card](FLIGHT_TEST.md#4-run-card) and update the bring-up log after each hardware session. Keep measured results in dated reports; update interpretations in place with the reason for correction. Current readiness belongs only in the bring-up log. Parameter values belong in settings; a report repeats them only to identify the configuration actually tested.

This review changed documentation only. It did not implement a new bias estimator, notch, anti-windup scheme, timeout or test fixture, and it did not revalidate the controller on hardware.
