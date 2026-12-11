# Test plan and run procedure

The [controller comparison protocol](CONTROLLER_EXPERIMENT.md) gives the prospective run matrix, measurements and scoring for braking, disturbances, planned tracking and changing mass. Use the operating stages and run card below for every physical trial.

The [November 3 research card](vehicle/hover_qualification_and_experiment_20261103.md) separates manual hover, automatic height hold and mission completion and proposes a single-axis validation experiment. Its example performance thresholds await prospective selection and the existing stage gates apply.

**Record update:** October 11 R2–R11, including successful short rising/attitude-control intervals and the historical R11 voltage collapse, are documented in the [research archive](vehicle/research_archive_20261011.md). Replacement-motor candidate/fast trials occurred on November 3; use the [current bring-up state](bringup_log.md#current-state). The original R0–R4 table below is a historical fixture-identification proposal, not a matched gain comparison or the actual later run ledger. The new matched pilot card below specifies identical input amplitudes.


This document owns the test progression and operating procedure. Read the [current state](bringup_log.md#current-state) before choosing a test and the [team rules](../AGENTS.md#4-working-rules-set-by-the-team) before touching hardware. The [controller review](CONTROL_DEVELOPMENT.md) explains why the progression was revised after the first hover.

**The proposed tests below are not completed work or authorization to arm.** An armed run with propellers on and any flight require the team's explicit go-ahead in that session after stage 0. The 2026-10-10 revision separates the rebuilt vehicle's physical axes, sensor calibration and residual two-axis response. No hardware commands were run for that revision.

## 1. Intended flight and existing behavior

The intended flight is floor take-off, hover, then landing. The ground-station pilot setup starts with transmitter throttle. After manual takeoff, ALT HOLD can maintain a selected height, independently of GPS horizontal hold and finite horizontal tests. The automatic takeoff/height/landing mission remains a separate vertical mode. The program uses [sequence.py](../src/tvc_control/tvc_control/control/sequence.py) and [flight.yaml](../src/tvc_control/tvc_control/settings/flight.yaml).

| Mode | Behavior | Limitation |
|---|---|---|
| `vertical:=height` | Collect 10 stationary, disarmed seconds of valid fused height, freeze that relative zero at arming, then use height error to request limited climb rate and thrust | The zero is not true ground altitude. Actual clearance and barometer error under thrust remain unqualified; [recorded-data assessment](vehicle/barometer_validation_20261106.md) |
| `vertical:=stick` | Pilot throttle sets thrust: from the bottom to 0.85 of the weight at a quarter of the stick, then one slope to calibrated T_max at full stick. The configured thrust map puts weight thrust near 0.412 stick (`flight.yaml`, `stick_knee`) | Manual height control requires a separate test decision; it does not solve attitude or trim problems. A fresh pack gives about 5 % more thrust than the map and a used one 5 to 7 % less, so the stick position of the hover moves by about 0.1 |
| Runtime ALT HOLD within `vertical:=stick` | After manual takeoff, ON holds 0.6–2.0 m in 0.2 m steps; OFF or throttle movement of at least 0.05 from the ON position returns to manual | Uses the manual ground zero captured in IDLE/SPOOL and frozen for flight. No extra 10-second height gate or timed landing. ON with controlled thrust can request ascent even if still on the floor; it is not a lift-off detector |
| `vertical:=fraction` | Timed thrust ramp, fixed fraction of weight, ramp down | For restrained tests; the fraction is commanded/modelled thrust, not a load-cell measurement |

GPS HOLD captures current usable GNSS-aided local XY on each OFF-to-ON selection, without a stationary 10-second qualification. Repeated ON retains that target. ON/OFF changes horizontal control only; the pilot preset retains its throttle curve. OFF restores right-stick lean, and right-stick deflection beyond the override releases hold. Forward remains body +x at bridge startup. The program damps rotation about body +z (called roll here) without holding its angle; GPS corrections still require trustworthy heading in the navigation frame. See [GPS hold operation](GUIDE.md#gps-horizontal-hold).

Temporarily unusable GPS/navigation or a velocity-only reset suspends correction and path time while retaining ON, target and test progress; 0.5 seconds of continuously valid fresh samples permits recovery. XY/heading resets or source-time reversal cancel selection; a new explicit ON captures a fresh valid target. The experimental body-target tilt cap is 8 degrees with no configured slew cap; these are command bounds, not measured containment limits. Excessive attitude-tracking error or allocation saturation freezes only the outer integral; bounded proportional correction keeps updating. Deployment state is recorded in the bring-up log.

Normal completion uses the sequence's landing/settling logic. In the automatic height mission that logic includes estimated descent motion, low commanded thrust and a timeout; it is not an independent contact sensor. Loss of a usable height estimate can also lead to settling there. Runtime ALT HOLD instead releases to pilot throttle if height becomes unavailable or resets. These behaviors are distinct from the emergency stops below.

In the manual pilot setup, holding low throttle no longer finishes the flight after three seconds. Below the 5 N control floor the motors remain at configured idle (0.08), with gimbal centred and attitude control off; use STOP/kill/disarm for motor-off. Missing RC gives zero motor commands in every manual phase and leaves link-loss disarm to PX4. For the simplified source, stage 0 must check low-stick persistence/recovery, low-thrust ALT selection, GPS pause/resume without target-time catch-up, velocity-only reset versus XY/heading reset, and reported command-refusal reasons. This is additional behavior verification within the existing stage, not another automatic stop condition.

## 2. Three emergency stop situations

| Situation | Existing trigger | Action/evidence limit |
|---|---|---|
| A person stops it | RC kill, ground-station STOP or `px4_command action:=stop` | Motors off, gimbal centered, forced disarm; forced **arming** is never allowed |
| It tips over | Tilt exceeds the configured limit for the configured consecutive samples | Same action; a large spin with little tilt does not trigger this stop |
| A link is lost | Bridge receives no controller command for its timeout; PX4 separately covers RC and Offboard link loss | Same intended end state; each path has its own timer and implementation |

Values are in [flight.yaml](../src/tvc_control/tvc_control/settings/flight.yaml), [px4.yaml](../src/tvc_control/tvc_control/settings/px4.yaml) and the [PX4 parameter record](../config/px4/tvc_pixhawk6c_v1.17.params). No fourth automatic stop or changed threshold is introduced here. A stop ends when PX4 is disarmed; there is no separate latch/reset procedure.

The bridge holds the last command while waiting for its controller timeout. Its continued Offboard heartbeat means PX4's shorter Offboard timeout does not replace this protection. ROS 2 Offboard liveness and actuator setpoints are distinct messages. [PX4 v1.17 Offboard documentation](https://docs.px4.io/v1.17/en/flight_modes/offboard).

The laptop is not required to keep flying. Its STOP button works only while its command path works; the transmitter remains the pilot's independent stop. Agree on human abort criteria before each run, including growing spin or lean well before the automatic tilt limit. Changing automatic stop policy requires the team's decision.

## 3. Test progression

Advance on evidence against a written run card, not the number of successful runs. Any repair or change affecting a checked assumption reopens that check. Quantitative limits must be filled in before running; a blank criterion means the test is not ready.

### Preparation: repair, model and design

1. Inspect and repair damage from the hover and earlier wall contact. Give the rebuilt configuration its own identifier, drawing revision and photographs. Record changed parts, mass, geometry, sensor arrows, servo neutral/travel and propeller condition. Recheck affected measurements; the earlier hover and sweeps describe the earlier build.
2. State requirements: maximum lift-off tilt/rate/excursion, bias recovery time, allowable oscillation, actuator reserve and timing gaps. Choose limits from available space, authority and consequences of failure; the automatic tilt stop is not a tuning target.
3. Reproduce observed failure classes in analysis: stack reaction/resonance, reversed roll effectiveness, unknown torque bias through lift-off, saturation and command gaps. Separate controller beliefs from plant truth. Include combined uncertainties and repeated noise seeds.
4. Compare candidates using [CONTROL_DEVELOPMENT.md](CONTROL_DEVELOPMENT.md). Validate fitted models on independent records. Archive scripts and inputs that produce margins and response metrics.
5. Resolve the Pi power/timing issue before proposing another flight. It was historically deferred; making it a prerequisite is this review's recommendation. Diagnose the rail drop under representative load rather than prescribing unmeasured component changes. Raspberry Pi documents that inadequate power can cause unpredictable behavior and storage corruption. [Official power guidance](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html#power-supply).

### Pre-run briefing: rebuilt vehicle, 2026-10-10

The local code update corrects the nominal frame and permits a measured residual moment map; it does not prove better flight stability. Operational gains remain 1.6/4/4.8 with the 3.5 Hz lateral output filter; the stronger 3/6/4.8-plus-notch candidate is offline only. The new residual map is identity and stored-CG/level-thrust offsets are disabled. Old mass/inertia are historical references expressed in the new frame. Removing stored trim alone has failed reference-model performance/landing checks. Do not use a passing historical software benchmark as new-build acceptance.

Review [gimbal shake](vehicle/gimbal_shake.md), [first thrust](vehicle/first_thrust_tests.md), [filter comparison](vehicle/gimbal_filter_tradeoff.md) and [first hover](vehicle/first_hover_attempt.md) before selecting a run. The failure-to-action mapping for this session is:

| Prior problem | Required change in this procedure |
|---|---|
| Wrong axial torque sign produced rapid spin; straps/filters concealed it | Establish independent actuator signs before feedback; watch all three body rates, including spin about z |
| Two control sources commanded together | Inspect full processes and topic publishers before each run and arm; use one existing ROS container for commands |
| Heavy stack reacted against the body and oscillated near 12 Hz | Begin small with no feedback; measure actual ring movement and command-to-body response separately; do not jump to the historical full sweep/amplitude |
| String stability and low-thrust tests were treated as flight evidence | Record string geometry; acknowledge support moments and the inactive-integral regime; do not infer flight trim or loaded stability from props-off tests |
| Nonmatched push/filter tests changed several conditions | Hold fixture, voltage, amplitude and measurement windows fixed; repeat baseline/candidate/baseline; reserve complete runs before fitting |
| A short successful response hid later divergence or landing failure | Inspect the whole record, including return to neutral, stopping and settling |
| Pi rail dips and launching extra containers interrupted state delivery | Use one helper/run container, record rail/flags and timing under actual logging load |
| Simulator may share DDS with powered hardware | Stop simulation processes before bench work; isolate both PX4 and ROS domains before any parallel simulation starts |

Select the next run from the [current ledger](bringup_log.md#current-state), rather than restarting this original progression. Reuse completed coarse axis/polarity checks and the historical `tvc-data/gimbal` servo records unless the relevant hardware changes. The team selected RC lean/neutral response as the next new measurement; use the procedure below after correcting its input gate. Collect command, available actual ring reference, all three body rates, quaternion, outputs, supply and timestamps. Without synchronized actual ring motion, report combined response delay only. The screening targets below are provisional, and missing precision/loaded-response evidence remains missing even when a limited separately authorized test proceeds.

### Stage 0: propellers off

Obtain the same-session props-off/clear confirmation required by AGENTS.md before actuator motion or arming.

| Check | Evidence required to pass |
|---|---|
| Configuration and single command source | Exact deployed source/settings recorded; one intended command source; no competing controller or bridge |
| Sensors and frames | Independent physical-axis checks in 0A/0B; pilot forward/right requests agree with physical directions |
| Calibration and actual ring motion | Sensor calibrations kept distinct; physical neutral, both command signs and actual travel measured in 0A/0C |
| Remaining two-axis response | Independent excitation and withheld-run prediction in 0D; a fixed coordinate correction is not counted again as actuator compensation |
| Stops | Exercise operator, tilt and link-loss paths separately; record trigger, motor output and disarm timing |
| Power and timing | Representative logging/telemetry load; rail/flags, state age and gaps satisfy declared limits, including launch and command activity. Record actual controller-command interarrival and raw source intervals before dt clipping; whole callback/publish/logging/other-callback blocking must be measured separately from reported compute time. [December 9 observed gaps](vehicle/flight_reanalysis_20261209.md#3-새로-확인한-런타임-문제-상태는-오는데-명령이-멈춘다) |
| Reset and transition | No unwanted command or stored-bias jump on arm, mode changes, stop, restart or simulated contact transitions |
| Corrected six-channel ESO, if selected | Identify the December 9 force-map build; compare physical/map/total residual and raw/applied CSV targets. Qualify final norm/slew and outer-integral unwind, valid-source recovery, ALT/LAND/manual transitions and on-Pi timing. XY-only ablation uses `eso_horizontal_enabled`, retaining angular/vertical ESO. Coupled synthetic regressions are not this hardware gate |
| GPS hold, if selected | Fresh GNSS fusion/heading quality and correct physical XY/frame directions; immediate ON captures current XY; OFF/right-stick override; quality loss or velocity-only reset pauses correction and test time then resumes; XY/heading/time reset cancels selection without an extra stop |
| Runtime ALT HOLD, if selected | Software/interface evidence for manual-takeoff gating, every preset, target changes, OFF/throttle override, stale/reset release and independence from GPS; verify the deployed controller reports the new fields |
| Horizontal tests, if selected | Verify 2/4 m paths in the bridge-start frame, selected/usable GPS prerequisite including prearm START, bounded timed legs and pauses without flight-control authority. A repeated START while running must be refused with control commands continuing. STOP TEST must freeze the target while GPS remains ON |

Do not import WSL timing pauses as allowable vehicle deadlines. Analyze a delay or held command during lift-off and a disturbance, not just calm hover. PX4 SITL verifies interfaces and stops; it does not validate this vehicle's dynamics.

#### 0A. Freeze the physical axis definition and distinguish calibrations

For the team's new top-view drawing, the Pixhawk and GPS-module arrows point away from leg 1 toward the gap between legs 2/3. Define body +x in that direction, body +y toward image-right, and body +z upward. Seen from above, +x/+y are 180/270 degrees counter-clockwise from leg 1. This makes the nominal project mounting offset zero when PX4's reported forward axis follows its board arrow. The drawing's double-headed inner/outer arrows describe movement lines, not the sign of an electrical command. Record the real assembly against this definition before accepting it.

The historical hover used a different build and a project offset of -150 degrees. Do not relabel its raw samples as new measurements. A coordinate rotation can express old CG/inertia in the new basis, but does not remeasure a rebuilt vehicle. Keep historical transformed values identified as references, and do not reinstate unverified CG feedforward or a CG-derived lean target based on them.

| Item | What it changes; what to verify |
|---|---|
| Board orientation and project mounting | `SENS_BOARD_ROT` describes the board relative to PX4's body convention; `forward_to_body_x_deg` maps the reported PX4 body axes into this project's axes. Check their combined effect against physical axes. Do not encode the same rotation twice. A world heading reset does not correct a body-axis error. [PX4 orientation](https://docs.px4.io/v1.17/en/config/flight_controller_orientation) |
| Level/horizon calibration | Removes a small static tilt in the level reference. PX4 v1.17 writes `SENS_BOARD_X_OFF/Y_OFF` and ignores yaw; it cannot find a 30-degree horizontal mounting error. The 2026-10-06 values 2.6064/-1.0175 degrees belong to the old mounting. Read them, establish the new physical level reference, then recalibrate and verify if that reference changed. [Installed-version implementation](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/level_calibration.cpp), [procedure](https://docs.px4.io/v1.17/en/config/level_horizon_calibration) |
| Accelerometer and gyro calibration | Six-orientation accelerometer calibration establishes sensor offsets/scales; a stationary gyro calibration establishes zero-rate bias. Neither establishes the project yaw axis. With a changed board orientation, follow PX4's accelerometer recalibration procedure; preserve sensor IDs and before/after values. The historical log did not establish how the earlier accelerometer scales were calibrated. [Accelerometer](https://docs.px4.io/v1.17/en/config/accelerometer), [gyro](https://docs.px4.io/v1.17/en/config/gyroscope) |
| External compass/GPS module | Record the module's real arrow, compass device ID and `CAL_MAGn_ROT` independently of board orientation. Matching arrows do not prove compass calibration or estimator use. Read the saved configuration and live fusion state: the old indoor-disabled settings are historical, superseded by the team's GPS-hold configuration. A disarmed compass check does not establish its error under motor load. [Compass orientation](https://docs.px4.io/v1.17/en/config/flight_controller_orientation#setting-the-compass-orientation), [current configuration record](bringup_log.md#current-state) |

Check the board's intended orientation first, complete any required sensor calibration, establish level with an independent mechanical reference, then perform 0B. Do not level-calibrate against an uneven repaired leg or use a fitted dynamic-response direction as the level reference. Repeat the check after remounting or any change affecting that reference. The operator supplies the physical placement; the assistant can run the recorded calibration command and readback in an authorized hardware session. No routine here automatically changes estimator fusion settings.

#### 0B. Passive body motion: check directions without servo response

Keep the vehicle disarmed and prevent actuator commands. Use a physical rotation guide or independently tracked reference; uncontrolled hand motion is not a pure-axis calibration. Move about each defined body axis in both directions, with the rings fixed, and record PX4 quaternion/rates plus converted quaternion/rates. Start with small slow tilts about x/y and a separate rotation about z. Record the actual rotation axis, direction and angle with the same clock reference.

Compare the rotation vectors and rates against that physical reference, not only against one another: a shared wrong conversion passes a quaternion-versus-gyro consistency check. Fit a proper three-dimensional rotation if needed; check its signs, orthogonality and prediction on separate motions before changing mounting settings. Repeat from more than one starting heading to distinguish body axes from the bridge-start world reference. Recheck both attitude and rates after a correction, and use the same frame for CG, inertia and allocation.

#### 0C. One ring at a time: measure command, motion and sign

After the same-session props-off/clear confirmation, use one command source and no attitude feedback. Keep the other ring at its verified neutral. Begin with small positive and negative angle commands, return to neutral, then repeat for the other ring. Record a visible angle reference on the actual ring/stack, command timestamps, requested angle, PX4 servo command and output pulse. The test must establish which physical direction a positive command produces; do not infer it from the drawing or body reaction.

Use the current measured travel and PX4 pulse limits from `vehicle.yaml` and `px4.yaml`; read back `PWM_AUX_MIN/CENT/MAX5,6`. Treat the old limits as ceilings until the rebuilt linkage is checked. Identify neutral, both slopes, backlash/hysteresis and any contact before increasing amplitude. For direction checks also respect the AGENTS.md limit of normalized servo magnitude at most 0.7. A nominal angle inside a software limit does not prove mechanical clearance.

Synchronize actual ring angle with body rates, including body-z rate. Estimate command-to-ring delay separately from ring-to-body response; body motion alone cannot distinguish servo delay from support reaction. Record voltage, camera/encoder sample spacing, exposure and timestamp uncertainty. A coarse video can establish sign while remaining inadequate for a delay estimate.

##### Bench card for motors, rings and inner travel

Remove both propellers, secure the vehicle and clear people and tools from the shafts and linkage. With PX4 disarmed, confirm throttle minimum and stop any vehicle launch or other actuator source before starting. Read `pwm_out status` and confirm the function assignments and neutral outputs against the table. Confirm the servo reversal and trim readback before using the predicted PWM directions. Capture the idle readback again after the checks. [PX4 v1.17 actuator testing](https://docs.px4.io/v1.17/en/config/actuators#actuator-testing) · [PWM mapping in v1.17.0](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/lib/mixer_module/mixer_module.cpp#L499-L535)

| Check | Recorded assignment | Pass observation |
|---|---|---|
| Upper motor | `motor1`, AUX 1, function 101, model A | Only the upper shaft turns and returns to idle after release. Record CW or CCW looking down on the upright vehicle |
| Lower motor | `motor2`, AUX 2, function 102, model B | Only the lower shaft turns and returns to idle. Record rotation from the same viewpoint. The two directions must oppose each other and match their intended propeller hands |
| Inner ring | `servo1`, AUX 5, function 201. November 15 configuration min/neutral/max 1352/1524/2000 µs | Only the inner ring moves on either sign and returns to neutral. At about 1472 µs, the motor below the pivot moves toward −x and the upward shaft tips toward +x. At about 1580 µs, the motor moves toward +x and the upward shaft tips toward −x |
| Outer ring | `servo2`, AUX 6, function 202. Min/neutral/max 1413/1525/1639 µs | Only the outer ring moves on either sign and returns to neutral. Raw −0.30 tips the thrust axis toward body −y by about 2.0° in the calibration. Raw +0.30 tips it toward +y by about 2.0° |
| Inner travel at the December 4 limits | Configured flight command bounds −10° (about 1818 µs; PX4 output limit still 2000 µs) to +6.46° | Measure both actual endpoints from the same neutral. The 2000 µs angle estimate comes from the August bench sweep. Keep the outer ring centred and observe clearance |

Start each motor separately at normalized 0.08 for up to 2 seconds. Keep both rings centred for each motor pulse. Allow the shaft to stop and record which one moved before the next command. The table uses the November 15 shaft observations. The November 3 routing belongs to those earlier runs. Record absolute top-view CW/CCW for the tested wiring. [Latest motor routing and deployment](bringup_log.md#current-state)

With both motors idle, check `servo1` and `servo2` separately from neutral. Use raw −0.30 and approximately +0.12 for the inner ring with the 2000 µs cap, and ±0.30 for the outer ring. Check the live cap before choosing a raw value. After verifying motion and clearance, advance only the inner ring in small PWM steps. Stop increasing on binding, contact, wire tension, unexpected motion or sustained servo buzzing. Use an angle gauge or perpendicular camera and a fixed body reference to measure actual degrees. The November 15 extended-travel sweep used 20 µs increments and one-second holds. The calibrated signed angle is opposite the raw command sign. [PX4 v1.17.0 actuator-test trim and release](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/lib/mixer_module/actuator_test.cpp#L43-L114)

The earlier report of about 15° on one inner side is a separate mechanical-travel check. If measuring past the powered range, mark the calibrated neutral first. Isolate actuator power and disconnect the servo linkage if needed to move the ring without forcing the servo gearing. Measure free travel in both directions and record the first clearance limit and what sets it. An expanded operating range would require a calibrated PWM-to-angle map and clearance checks with the full installed geometry, followed by a separate loaded qualification. [Earlier travel observation](vehicle/u139_model_review_20261107.md#4-한쪽만-15이면-제어가-혼란스러워지나)

Record the launch/configuration ID, disarmed readback, test times, requested output and value, observed shaft or ring motion, top-view CW/CCW, angles from neutral, clearance and final neutral/idle readback. A test with an accepted PX4 command and no physical observation remains inconclusive. Use the existing single-output `px4_command` actuator test after clearance confirmation. [Command reference](GUIDE.md#5-on-the-vehicle)

#### 0D. Identify what remains after the axis correction

Run separate inner-only and outer-only excitations with matched fixture, amplitude and voltage, then a joint test with independently varying inputs. Use distinct excitation sequences or frequency content so the two commands are not simply scaled copies. Preserve the independent ring-angle measurements and all three body-rate axes. Repeat each condition and reserve complete runs or excitation sequences before fitting; a random split of adjacent samples is not independent validation.

Estimate the two-input response after applying the independently established frame once. Compare a diagonal model, a small constant residual map and a dynamic coupled model at the same delay assumptions. Report input correlation/conditioning, uncertainty, phase versus frequency, prediction error in both directions, and unexplained body-z motion. Fit a supported model to supported data; props-off reaction and fixture torques do not identify a loaded thrust-moment map.

First test the residual correction offline. Freeze its parameters and predict the reserved records from measured inputs without injecting later measured states. A static inverse is eligible for further testing only where the residual map is repeatable and well conditioned across the intended frequency range; frequency-dependent direction/phase or large z motion requires a richer model or a fixture investigation. Do not invert a large or uncertain fitted map merely because it fits one trace. Re-run controller comparisons with independently varied bias, delay, actuator limits and frame uncertainty, including zero/wrong controller CG and recovery after saturation. This stage does not establish loaded control authority.

The following are **proposed screening targets for designing the next run cards**, not established instrument accuracy, operating limits or flight approval. Confirm that the reference measurement can resolve each target, then accept or revise it before the run; record revisions explicitly.

| Check | Initial proposed target |
|---|---|
| Passive direction check | Three motions per sign/axis; correct sign in every motion and fitted direction error at most 2 degrees on withheld motions; mechanical reference uncertainty at most 0.5 degrees |
| Small ring check | Start with +/-0.5 degrees, then +/-1 degree if clear; three repeats per sign; return-to-neutral error and settled angle-command error at most 0.5 degrees, with measurement uncertainty stated |
| Delay measurement | Combined synchronization/sampling uncertainty at most 5 ms before comparing delays of tens of milliseconds |
| Residual-map validation | On complete withheld runs, each lateral rate RMS prediction error at most 20% of that measured rate's RMS, and improvement in the affected direction without material degradation in the other; report absolute errors and noise floor too |

A weak response near the noise floor, unresolved phase, saturated input, poorly separated commands or an uncertain fixture makes the result inconclusive even if a normalized error looks small. These analysis/bench criteria do not add an automatic stop. Human abort decisions and the three existing emergency situations remain separate.

### Stage 1: controlled thrust and representative response

The restraint, clear space and human roles must be described and confirmed in words. A hand holding the vehicle is not the planned restraint. Follow the propellers-on restrictions in AGENTS.md; ordinary servo/arming permission does not authorize these tests.

| Test | Purpose and pass evidence |
|---|---|
| Independent actuator direction | After relevant hardware changes, confirm body torque direction with the loop off before freeing that axis under closed-loop thrust. Use an approved arrangement that limits excursion; the historical two-second one-motor test produced hundreds of degrees per second and is not a gentle default |
| Restrained thrust increments | Check output, current/voltage, estimator behavior and oscillation. A strap can conceal wrong signs; no flight-stability conclusion follows |
| Loaded two-input response | Repeat the independent-axis and withheld-run checks from 0C/0D under separately authorized thrust conditions; measure actual ring angle and characterize fixture torque. Identify loaded effectiveness and delay before selecting any residual moment-map inverse. Do not transfer a props-off support response unchanged |
| Matched filter comparison | Same axis, restraint, thrust, gains and repeatable disturbance; baseline/candidate/baseline, repeated runs, synchronized actual-angle and rate records where feasible. Compare damping, lag, noise, saturation and margins |
| Bias rejection with integral action active | A reviewed rig/model must represent free rotational response closely enough to test the declared lift-off transient with independent unknown bias. Measure support torque/friction. A top string or strapped full-thrust run alone cannot pass this gate |
| Thrust/height validation | Compare estimated height with an independent measurement over the intended thrust/clearance range; establish transient and steady error |
| GPS heading under load, if selected | Compare heading and compass consistency with an independent physical direction through the intended propulsion load; retain faults, resets and navigation quality |

The fixture and excitation method for the bias-rejection test are still to be designed. Do not raise thrust on a hanging vehicle merely to cross the integrator threshold: that changes support tension and does not establish representative free-body behavior.

Strapped integration can wind up against support torque. Establish contribution bounds and recovery in software before testing. Test rate response first, then the outer tilt loop, then altitude; include their combined behavior before flight. No hand disturbance near turning propellers is prescribed by this plan.

<a id="restrained-rc-target-response"></a>
#### Restrained RC target response

This measures the answer to a commanded lean and the return to neutral, not rejection of an independently applied force. Current profiles accept pilot lean whenever the attitude loop has controlled thrust. The November 28 change sets the integral-thrust threshold to zero. Earlier supported tests used an explicit positive threshold and `pilot_lean_supported:=true` to permit lean while holding integration. The [handoff](SESSION_HANDOFF_20261011.md#3-다음-세션의-첫-코드-작업--조종기-입력이-막히는-조건) records how the blocked input was found; the [ledger](bringup_log.md#2026-10-11-0121-to-0200-records-audit-stick-input-and-candidate-gains-deployed) records the change and its checks.

On a line the body follows a small part of the asked lean. Half the weight hanging about 0.45 m above the CG is roughly ten times stiffer than the baseline loop (an estimate from the geometry, not a measurement), so a push is in effect a known step of the rings: about 0.4 degrees of ring per degree asked with the baseline gains at 0.5 thrust, about 1.1 with `gains:=candidate`. Choose `pilot_lean_deg` so the rings stay well inside their limits.

Fill a run card using the same fixture, gains/filters and model thrust request as the preceding run. Confirm current props/restraint/clearance and same-session armed-thrust go-ahead together. Read sticks while disarmed before deciding physical directions. Preserve calibrated gimbal/PWM limits; a request to remove temporary small test caps does not remove the mechanical limits.

The historical fixture-identification proposal used the right stick at its stop for 2 seconds and released for 3, forward/back/right/left twice, with 10 seconds quiet first. It used `pilot_lean_deg` 5 degrees for baseline and 2 for candidate. Those different amplitudes do not isolate a gain effect; do not use that proposal to rank gains. The matched November 4 card below uses the same amplitude for both settings. The stick is smoothed over 0.15 seconds. Define operator abort criteria on the run card before arming, using the existing stop paths. Do not push the body by hand while propellers turn.

Compare the entire response: target versus angle, peak error and overshoot, settling if it occurs, other-axis motion, axial spin, saturation, voltage and timing. Reject inputs overlapping ramp-down, floor contact or taut leg restraints. Repeat opposite sign and the other axis only after reviewing the first trace. For gain comparisons use matched baseline/candidate/baseline records and reserve complete runs for independent prediction. Keep the integral frozen in this initial supported test; it cannot pass the unknown-CG lift-off requirement.

`python tools/analysis/lean_response.py logs/pi/<run> --predict simulation candidate` prints each push, the response matrix and the delay of each ring fitted over the run, and what the attitude loop does on that fit with each gain profile. It concludes nothing from a run without thrust, a ring that was not moved enough, a fit that explains little or a delay it cannot resolve.

Sequence prepared on 2026-10-11, not yet run. Every run needs its own same-session confirmation and go-ahead. All on the line with `vertical:=fraction thrust_fraction:=0.5 motor_limit:=0.45 motors_enabled:=true`:

| Run | Further launch arguments | What happens | What it decides |
|---|---|---|---|
| R0 | none: disarmed, `px4_status` only | The pilot moves the right stick each way and the kill switch | Stick signs and the kill input, before any thrust |
| R1 | `hold_s:=20` | No input; the pilot ends it with the kill switch at about 10 s | The kill path with the motors running on this build; a quiet baseline on the recharged pack |
| R2 | `hold_s:=55 pilot_lean_supported:=true pilot_lean_deg:=5.0` | 10 s quiet, then eight pushes, baseline gains | Ring direction under thrust, response matrix, delay family |
| R3 | `hold_s:=55 gains:=candidate pilot_lean_supported:=true pilot_lean_deg:=2.0` | 10 s quiet, then eight pushes | Whether the candidate is quiet on the line and whether R2's fit predicted it |
| R4 | as R2 | Baseline again | Whether R2's matrix and delay repeat, before either is used |

As run on 2026-10-11: the team skipped R0 and R1; R2 and R3 ran with `hold_s:=40`, R3 at 3.0 degrees, and the vehicle was pushed by hand in both, so they do not compare the gain sets; in place of the R4 above the team asked for a low hover on the throttle stick (`vertical:=stick motor_limit:=0.9`), which ended in a spin about the thrust axis as it came off the line. Bring-up log, 10-11 02:01 to 02:16. The sequence above is still owed.

Stop the progression when a ring turns the body the wrong way, when the delay falls in the long family (the candidate failed there in every modelled case), or when the candidate shakes. A measured matrix goes into `vehicle.yaml` only after R4 repeats it. At half thrust the rings move twice as far for the same demand as in flight, so a shake through the motor stack's reaction shows here first. None of these runs exercises the integrators or a free lift-off: stage 2 stays a separate decision.

<a id="matched-tx12-20261104"></a>
#### Matched TX12 comparison, proposed 2026-11-04

This card answers small commanded-lean tracking and return to neutral. It does not reproduce the large R6b upset or apply a known external force. It is a proposed next-session card, not a hardware command or an assertion that the preparation gates have passed. No gain or pilot-input scale was deployed while initially preparing it. Later, fast_plus was deployed and tested separately; the common 2° input scale remains unapplied. See the [complete session results](vehicle/flight_session_20261104.md).

**One axis and one common input.** Following the later fast_plus trials, the next pair is A=`fast` 2/8/5 Hz and B=`fast_plus` 2.25/9/5 Hz. The original `candidate` 3/6/3.5 remains available for a separate pair, not a third condition mixed into this card. Rate I=4.8, D=0 and integral bound 2 rad/s² remain identical. Set `pilot_lean_deg:=2.0` in **both** separately identified launches when this card is selected; full stick then requests 2 degrees. Today's actual 5° scale was not changed by data analysis. Do not compare full stick at 5 degrees on one setting with 2 degrees on the other.

Use only the **right stick's forward/back direction**, other lateral input centered. Align the vehicle's arrow with the same marked direction **before each bridge launch**; forward remains that run's startup reference even after axial rotation. The installed bridge uses PX4 `pitch` as forward input; the project maps it to the inner-ring plane. [PX4 v1.17 input definition](https://raw.githubusercontent.com/PX4/PX4-Autopilot/v1.17.0/msg/versioned/ManualControlSetpoint.msg) · [Project stick target](../src/tvc_control/tvc_control/control/flight.py) · [Frame reference](GUIDE.md#axes-and-units).

**One measured pulse:** stabilize near the same operating point, leave the right stick centered for at least 2 seconds, move it straight **forward to its stop for 0.5 seconds**, release to center, and observe **4 seconds** without another lateral input. Then reposition using the transmitter as needed, obtain a new quiet 2-second initial interval, and repeat **backward to its stop for 0.5 seconds**, center for 4 seconds. The physical pulse amplitude is the hard stop; the duration and return are checked in the CSV. A 2 Hz beat can cue the half-second hold. Do not use hand impacts.

Neutral commands attitude, not zero horizontal speed. The short pulse limits sustained leaning but does not guarantee position remains fixed. If line pull, floor contact, or height/position correction interrupts the observation, pilot control takes priority and the pulse is retained as interrupted. Never force a four-second hands-off observation to obtain a number. Reposition between pulses; do not treat repeated pulses from a drifting start as identical trials.

**Minimal balanced sequence:** two blocks, four short runs total. Block 1: A then B, forward then backward in each run. Restore comparable pack charge/state before block 2: B then A, backward then forward in each. This provides two separate runs and four pulses per gain, with each sign twice. Record pack identity and voltage. These are a pilot comparison, not four independent pulses per run or proof of a high success probability.

Keep manual throttle and the overhead line arrangement common. Select and record one hover operating point before the compared runs; during each pulse/return aim to hold it. Predeclare paired pulse acceptance: mean voltage during the 0.5 seconds before input differs by <=0.15 V, requested T/W differs by <=0.05, throttle changes by <=0.02 during the response, dominant stick reaches >=0.95, paired hold durations differ by <=0.05 seconds, and the other stick stays within 0.10. These are proposed comparability tolerances, not hardware operating limits or measured force accuracy. If the required manual correction exceeds them, keep the attempt and mark it unmatched. Same displayed thrust is not proof of same delivered force with replacement motors.

Use a visibly slack safety catch throughout a flight-response comparison; if the vehicle is supported, label it a supported-response trial and keep it separate. Mark line/hand/floor intervention by observation rather than assigning cause from a gyro threshold alone. Initial signed inclination and rate must be reported; do not match or reject based on the release angle/rate, because those are outcomes affected by the gain.

**Predeclare scoring.** Align on recorded input and release times. Report target-error integral over the complete four-second return, first opposite-side peak relative to the pre-input neutral direction, other-axis motion, gimbal saturation, and the first time after release the body returns within 0.5 degrees of its pre-input attitude with lateral rate <=10 degrees/s for a continuous second. This is a local return criterion, not absolute hover qualification. If the entire window is unavailable, report settling as right-censored. If the relative excursion never exceeds 1 degree, mark the pulse under-excited rather than calling zero settling time an improvement. If excitation is inadequate, a longer common pulse must be declared on a new card for both gains before further comparisons.

Show every pulse and the paired differences by direction/block; retain interrupted, unmatched and under-excited attempts in the denominator. Faster settling is useful only with no meaningful worsening of rebound/saturation or other-axis behavior. With this small sample, report the observed tradeoff rather than a statistically established best gain. Save the Pi 100 Hz CSV/rosbag, archived settings and station events; use matched ULog when available. Preserve the same three automatic-stop cases; this card introduces no new automatic stop.

### Stage 2: renewed free-flight decision

Before the team decides, provide completed run cards, the repaired configuration, model discrepancies, bias-response results, timing/power evidence, height-error assessment and proposed flight limits. Record remaining uncertainties.

The first renewed flight should answer one question: can this configuration lift off and land within the declared attitude, excursion and touchdown bounds? Use a short duration chosen from the evidence, then repeat before extending the hold. Add duration and disturbances separately. A longer nominal simulation or quiet string test does not close an unmet gate.

The previous fixed room radius and landing-speed claim were not validated operating limits. Determine clearance and containment from the trajectory and failure consequences. The [landing-gear calculation](vehicle/landing_gear_sizing.md) is a geometric estimate, not a structural qualification or safe impact speed.

## 4. Run card

Copy this block into the dated session entry or a record stored with the run. Reference one detailed report instead of duplicating its tables.

```text
Run ID / local date-time / Pi clock offset:
Question and predicted result:
Baseline and the one change (or declared multi-factor experiment):
Source snapshot/hash / firmware / saved settings / launch arguments:
Vehicle configuration ID / drawing revision / physical axes / battery:
Mass, inertia, CG and sensor calibration: measured vs historical reference:
Board and external-module arrows / frame settings / fusion settings readback:
Horizontal mode / GPS reference-ready time / each ON-captured XY / suspend-resume, ON-OFF and override events:
Vertical mode / relative ground-zero interval / independent height reference:
ALT HOLD target / applied-target changes / captured throttle / release reason:
Horizontal test pattern / size and meaning / start target / leg and stop events:
Restraint and which axes it affects:
Same-session confirmation / operator roles / stop method:
Inputs: axis, thrust, excitation, duration, repetitions:
Measured outputs: actual ring angles, all three body rates, attitude, thrust if measured:
Synchronization / independent axis reference / reference uncertainty:
Fit records and complete withheld records selected before analysis:
Pass limits: tilt, rate, excursion, recovery, oscillation, saturation,
            actuator reserve, voltage, timing gaps:
Human abort criteria:
Observed result / pass, fail or inconclusive:
Raw files / analysis command, version and output:
Confounders, uncertainty and discrepancy from prediction:
Decision for next test / settings restored and read back:
Final disarmed state / processes stopped / Pi shutdown:
```

A command-angle trace is not measured ring angle. A commanded thrust fraction is not measured force. Label inferred quantities and record the method.

## 5. Running a test

These commands describe the existing workflow. Select the test and obtain the required confirmation before any hardware action. Access aliases and port checks are in [AGENTS.md](../AGENTS.md#5-how-to-reach-the-hardware).

For the disarmed level-calibration step in 0A, the existing laptop tool can invoke PX4's shell; the ROS `px4_command` program has no calibration action. Confirm the actual port, close QGroundControl to release it, stop actuator-command sources and establish the independent level reference before the calibration command. These are separate operations so the before values can be reviewed first:

```powershell
python tools/px4/px4_mavlink.py COM5 57600 SENS_BOARD_ROT SENS_BOARD_X_OFF SENS_BOARD_Y_OFF SENS_BOARD_Z_OFF
python tools/px4/px4_mavlink.py COM5 57600 "sh:commander calibrate level"
python tools/px4/px4_mavlink.py COM5 57600 SENS_BOARD_X_OFF SENS_BOARD_Y_OFF
```

In PX4 v1.17.0 this shell command requests `MAV_CMD_PREFLIGHT_CALIBRATION` with parameters `[0, 0, 0, 0, 2, 0, 0]`. PX4 rejects an armed or busy request, then acknowledges an accepted request **before** the calibration worker finishes. Require the final calibration success message, parameter readback and a settled attitude agreeing with the independent reference. The tool captures shell output for seven seconds; no completion message within that capture is inconclusive, not success or permission to resend immediately. Retain completion/failure events and check persistence after the next controlled restart before relying on changed values. [Command and handler](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/Commander.cpp#L223-L252), [completion behavior](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/level_calibration.cpp#L159-L168).

Record calibration changes in the bring-up log and the PX4 parameter record in the same session. No calibration command in this document was executed during the offline review.

Deploy from the laptop after a software change:

```bash
sh tools/pi/deploy.sh ugrp3-wifi
```

On the Pi, list processes by command before starting and again before arming:

```bash
docker ps --no-trunc --format '{{.Names}} {{.Command}}'
vcgencmd get_throttled
```

Use the Docker ROS shell in AGENTS.md; build after deployment and source the environment. Build one image at a time on two cores. A launch starts logging and nodes but does not arm or select Offboard:

```bash
colcon build --symlink-install --packages-select tvc_msgs tvc_control
source install/setup.bash
ros2 launch tvc_control vehicle.launch.py run:=review_check motors_enabled:=false
```

ALT HOLD and horizontal tests change Pi code and `ControlDebug.msg`, so both packages above must be rebuilt. They require no PX4 firmware flash or parameter change. Confirm the deployed build in the [bring-up record](bringup_log.md#current-state).

Motor inhibition does not make every actuator operation inert. Keep the propellers-off rule for servo motion and bench arming.

During a run, issue status and approved commands inside its container. Replace `RUN_CONTAINER` with the name identified from its command:

```bash
docker exec RUN_CONTAINER bash -c 'source install/setup.bash; ros2 run tvc_control px4_status'
docker exec RUN_CONTAINER bash -c 'source install/setup.bash; ros2 run tvc_control px4_command --ros-args -p action:=offboard'
docker exec RUN_CONTAINER bash -c 'source install/setup.bash; ros2 run tvc_control px4_command --ros-args -p action:=arm'
```

Read battery status and check the transmitter before arming. Use one armed run per agreed command. If the team must act during the armed period, give the agreed instruction promptly and yield so they can act; inspect the record afterward. Do not start another `docker compose run` to send commands during a run.

The December 4 sensorless configuration uses the custom PX4 guard with
`COM_TVC_GUARD=1`. Ordinary DISARM is rejected while armed, including on the ground.
Runtime LAND commands descent. After observing touchdown, the operator finishes with
STOP or RC KILL. Read back the guard after reboot and verify ordinary rejection and
the explicit emergency paths during the props-off stage. See the
[activation record](bringup_log.md#2026-12-04-sensorless-disarm-guard-enabled) for verification status.

Battery warnings start no automatic LAND (team, December 4 evening). PX4's warning
level and low-flight-time flag are logged, and the Pixhawk buzzer sounds them. The pilot
lands when the buzzer sounds; do not start another flight on a pack PX4 rated CRITICAL.
Transmitter loss in Offboard still starts automatic LAND. Verify the installed revision against the
[record](bringup_log.md#2026-12-04-battery-warnings-no-longer-start-land).

For repeated operator-authorized trials with the same settings, keep the existing launch and use ARM on the ground station. After a kill, release the switch and bring the throttle below the configured arming limit. The button reports the unmet condition and becomes ready automatically. A person's click sends ordinary ARM. Changes to the controller or gains start a separately identified launch while disarmed. Close a Docker launch with `docker kill --signal=SIGINT CONTAINER` after matching its command, then verify the recorder closed and the container exited. The November 3 session found that a TERM timeout could leave an unfinalized MCAP.

For a GPS-hold run, place the vehicle at its intended launch point, centre the right stick and select **ON** with usable navigation. There is no 10-second qualification. Require the controller's ON feedback; each later OFF → ON captures a new current XY, while repeated ON leaves the target unchanged. GPS correction waits for controlled flight thrust. **SUSPENDED** retains ON, target and test progress; correction and path time resume after 0.5 seconds of continuously fresh valid navigation. Velocity-only reset uses the same recovery. XY/heading reset or backwards source time cancels selection, requiring a new deliberate ON after navigation becomes valid. OFF or the right stick restores manual horizontal control, including while suspended. Actual disarm cancels selection. The existing physical permissions and stage gates still apply.

For runtime **ALT HOLD**, take off manually in the pilot setup first. Choose a height from **0.6 to 2.0 m in 0.2 m steps** (default **0.8 m**) and press **ON**. READY describes current eligibility. While ALT HOLD is on, press another height button to send a new target. Check the Pi's **ON** and **APPLIED TARGET** feedback. Keep the throttle near its position at activation, since movement of at least **0.05** releases altitude hold. **OFF** also returns to pilot throttle without changing GPS HOLD. The displayed manual ground zero is the reference. Press ON after takeoff, since with controlled thrust it can request ascent even on the floor.

For a horizontal test, select GPS HOLD with usable navigation, then choose **↕ 앞뒤**, **↔ 좌우**, **□ 사각형**, **○ 원** or **∞ 8자**, **2 m** or **4 m**, and press **START**. Pre-arm START queues the test. Distance is one-way travel for a return test, one side for a square, diameter for a circle and total forward/back width for a figure eight. Check the [path footprints](GUIDE.md#horizontal-position-tests) against the available space. Axes use the bridge-start frame. The reference follows timed paths at up to 0.20 m/s with a 0.10 m/s² vector acceleration cap while GPS flight-control authority is active. Circles and figure eights run continuously and finish at their starting target with zero reference speed. **COMPLETE** records reference completion; assess measured vehicle arrival separately. STOP TEST freezes the target and requires explicit START to run again. Flight STOP commands motor-off/disarm. Temporary invalid navigation or velocity-only reset pauses correction and path time, then resumes the same path after the 0.5-second valid recovery window, without catching up through the gap. Right-stick override, GPS OFF, actual disarm or frame-invalidating reset cancels both selections. See [interface and timing](GUIDE.md#horizontal-position-tests).

**Programmed outdoor experiments.** Use a qualified pilot run and the FLIGHT TEST menu. The LEAN options command 5° for 0.5 s from active, settled ALT HOLD with GPS HOLD off, then observe 4 s at the neutral attitude target. The ALT STEP option commands a target 0.5 m below the selected ALT HOLD target for 3 s from the command change. It then restores the selected target and observes 4 s. The lower test target must be at or above the minimum ALT HOLD preset and can fall between presets. For example, a 1.4 m baseline commands 0.9 m during the step. Start one experiment at a time with centered lateral stick and a valid transmitter. RC movement, loss of ALT HOLD authority, LAND/protection, and abnormal test timing or tilt cancel the maneuver; the existing manual and failsafe behavior then applies. STOP TEST cancels test references. The aircraft STOP is separate.

**Position FF comparison.** Select either the existing 2 m straight return under GPS PATH or the same 2 m axis with FF. Use the same installed controller, gains, sensor mode, height, heading, pack-voltage block and reference speed. Record the full maneuver, failures, and at least six seconds after path completion. Alternate OFF/ON order by block. Use the independent XY recording for physical accuracy claims. See the [scoring command](GUIDE.md#position-test-analysis).


For operator-assisted landing in the pilot setup, select **LAND** after manual
takeoff and verify the controller reports **DESCENDING** at **0.10 m/s**.
Attitude and selected GPS hold continue while the horizontal test stops at its
last target. Observe the feet meeting the ground and use flight STOP or the
transmitter kill switch to disarm. **MANUAL** or deliberate throttle movement
returns vertical control to the transmitter. LAND has no ground-height
transition or contact-triggered disarm. Before the first powered use, verify
LAND, duplicate LAND, refusal of a new path/ALT HOLD, manual takeover and
STOP/kill with the propellers removed. Apply the existing session permissions
and stage progression. [Command behavior](GUIDE.md#operator-requested-landing)

| Launch argument | Meaning |
|---|---|
| `run`, `logs` | Run name and root log directory |
| `motors_enabled` | Default false; true permits motor output and requires the test's authorization |
| `motor_limit` | Cap on each normalized motor command; not a direct thrust cap |
| `vertical` | `height`, `stick`, `fraction`; omitted uses flight settings |
| `height_m`, `hold_s`, `thrust_fraction` | Override the corresponding flight settings; select them on the run card |
| `gains` | Gain profile of `gains.yaml`; omitted uses the file's default. Station choices are `fast_plus` (2.25/9/5 Hz, deployed/tested November 4) and `sim_tuned` (simulation-selected PI). `retuned` remains loadable. `candidate` and `fast`, used October 11 without matched envelope validation, were removed November 29; archived runs keep their copied settings |
| `attitude_controller` | Station choices `pi` (default), `pi_eso`, `lqr_eso`, `lqr_eso_adaptive`; `lqr`, `lqr_eso_fixed` and `indi` remain research baselines. The November 29 laws (six-channel ESO, full LQR, guarded LQR low-pass) are simulation candidates; deployment and qualification are recorded in the bring-up log. Builds before November 29 carry the unfiltered LQR (12 Hz ring response 7-8 times `fast_plus`): do not fly their `lqr*` modes. Candidate methods default to `sim_tuned` if `gains` is omitted and require a bounded lateral integral. Use the same `gains` when comparing methods |
| `pilot_lean_supported`, `pilot_lean_deg` | `true` lets the right stick lean a supported vehicle below the integral threshold; the lean asked at full stick. Omitted uses flight settings |
| `record` | Default true; records selected ROS topics |

Defaults are in [vehicle.launch.py](../src/tvc_control/launch/vehicle.launch.py) and [flight.yaml](../src/tvc_control/tvc_control/settings/flight.yaml). Save effective values. Stop the intended run by its command, verify disarmed, then shut the Pi down before battery removal.

## 6. Records and analysis

| Record | Location / retrieval |
|---|---|
| Controller CSV, selected-topic rosbag, settings and arguments | Join hotspot `ugrp3`, then run `python3 tools/pi/fetch_flight_logs.py` from the checkout. Uses SSH alias `ugrp3-hotspot`, selects by ARM content rather than dates, and copies missing/changed regular files to a fresh `logs/pi_recovery_*/` with receipts |
| PX4 ULog | Pixhawk SD card; QGC closed: `python tools/px4/px4_log_download.py COM5 57600 --last 1` copies to `logs/px4/`; confirm the actual port |
| Ground-station stream | `logs/ground/`; automatic flight recording includes the pre-arm buffer and ends five seconds after disarm; REC starts a manual recording |
| Source identity | Save an independent source snapshot/hash alongside the run; the dirty-tree version marker is insufficient |

The team's ULog policy is `SDLOG_MODE=0`: record from ARM until DISARM (December 9,
2026). Keep `SDLOG_PROFILE=17` for attitude/rate/actuator analysis. The mode was saved
and the logger restarted; disarmed `Not logging` was verified, without an arming test.
The mode is read when the logger starts, so a parameter write alone does not change an
already-running logger. See the [PX4 v1.17 parameter definition](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/logger/module.yaml)
and [startup script](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/ROMFS/px4fmu_common/init.d/rc.logging).
Older ULogs can include boot/bench activity. Match source clocks and armed intervals
before selecting downloads: card IDs can change and do not identify chronological order.
For repeated Pi collection, reuse prior verified file fingerprints; do not rehash or
rescan unchanged originals on every fetch (team, December 9). New/changed files receive
SHA-256 checks. Incomplete existing run folders must not hide missing bags/settings.
Missing/malformed CSVs remain unclassified and are retained; an ARM record alone does
not establish an unsupported free flight. Use `--verify-all` for an intentional full audit.
Pi folder timestamps may differ from local time; correlate events before combining records.
Fetch before power-down when practical, and retain important runs in the team's data archive.
`logs/` and `out/` are excluded from Git.

```bash
python tools/analysis/flight_report.py logs/pi/RUN/controller.csv --plot out/run.png
python tools/analysis/loop_delay.py logs/px4/RUN.ulg --controller logs/pi/RUN/controller.csv
```

Reports use Pi controller records and PX4 ULogs, not the lower-rate ground-station display. Distinguish sensor age, computation, transport, output hold and physical actuator motion. A mean does not bound rare command gaps.

## 7. Watching a test

```bash
python -m ground_station --pi ugrp3-wifi --radio COM4
```

Close QGroundControl to free the radio. The page offers START RUN without a checklist (team, 2026-11-29; the operating procedure here still applies) and one ARM button that selects Offboard first. SWITCH changes controller and gains between arms. GPS HOLD shows reference progress and XY error; ALT HOLD shows its applied height; POSITION TEST shows the actual pattern, leg and target. All use controller feedback and display unavailable/stale reasons. END RUN closes the identified disarmed controller and its recording. PI POWER OFF performs disarmed run closure and checks, then requests Pi shutdown. Wait for the solid red LED before removing power. The station waits for exactly one running vehicle controller on the Pi and follows the next run automatically. Check the displayed container name before requesting ARM. Its existing SSH stream carries control requests and feedback; SiK independently carries PX4 telemetry. `--demo` needs no hardware; `--replay <telemetry.jsonl>` plays a recording.

![Ground station layout](figures/ground_station.png)

## 8. Evidence and maintenance

The [bring-up log](bringup_log.md#current-state) owns the latest verification status. Its [evidence index](bringup_log.md#evidence-index) links each report. Historical test counts remain in dated entries only; run the commands in [AGENTS.md](../AGENTS.md#7-conventions-in-this-repository) for the current checkout.

After each session, update current state, open work and lessons, then add the dated result with before/after values and raw records. A proposed test stays open until its own pass criteria have been measured.
