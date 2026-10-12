# Test plan and run procedure

This document owns the test progression and operating procedure. Read the [current state](bringup_log.md#current-state) before choosing a test and the [team rules](../AGENTS.md#4-working-rules-set-by-the-team) before touching hardware. The [controller review](CONTROL_DEVELOPMENT.md) explains why the progression was revised after the first hover.

**The proposed tests below are not completed work or authorization to arm.** An armed run with propellers on and any flight require the team's explicit go-ahead in that session after stage 0. The 2026-10-10 revision separates the rebuilt vehicle's physical axes, sensor calibration and residual two-axis response. No hardware commands were run for that revision.

## 1. Intended flight and existing behavior

The intended flight is floor take-off, attitude and height hold, then landing, with a pilot controlling horizontal drift. The program uses [sequence.py](../src/tvc_control/tvc_control/control/sequence.py) and [flight.yaml](../src/tvc_control/tvc_control/settings/flight.yaml).

| Mode | Behavior | Limitation |
|---|---|---|
| `vertical:=height` | Height error produces a limited climb-rate target and a thrust command | Actual climb rate and clearance are not guaranteed by a target limit; barometer error under thrust is unresolved in flight |
| `vertical:=stick` | Pilot throttle sets thrust: from the bottom to 0.85 of the weight at a quarter of the stick, then one slope to the cap, the weight near 0.53 (`flight.yaml`, `stick_knee`) | Manual height control requires a separate test decision; it does not solve attitude or trim problems. A fresh pack gives about 5 % more thrust than the map and a used one 5 to 7 % less, so the stick position of the hover moves by about 0.1 |
| `vertical:=fraction` | Timed thrust ramp, fixed fraction of weight, ramp down | For restrained tests; the fraction is commanded/modelled thrust, not a load-cell measurement |

There is no horizontal position estimate or position hold. Right-stick input requests a lean in the bridge-start frame: body +x at startup defines forward. The program damps rotation about body +z (called roll here); it does not hold compass heading. See [frames and implementation](GUIDE.md#2-the-control-law).

Normal completion uses the sequence's landing/settling logic. In height mode that logic includes estimated descent motion, low commanded thrust and a timeout; it is not an independent contact sensor. Loss of a usable height estimate can also lead to settling. These are existing sequence behaviors, distinct from the emergency stops below.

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
| Power and timing | Representative logging/telemetry load; rail/flags, state age and gaps satisfy declared limits, including launch and command activity |
| Reset and transition | No unwanted command or stored-bias jump on arm, mode changes, stop, restart or simulated contact transitions |

Do not import WSL timing pauses as allowable vehicle deadlines. Analyze a delay or held command during lift-off and a disturbance, not just calm hover. PX4 SITL verifies interfaces and stops; it does not validate this vehicle's dynamics.

#### 0A. Freeze the physical axis definition and distinguish calibrations

For the team's new top-view drawing, the Pixhawk and GPS-module arrows point away from leg 1 toward the gap between legs 2/3. Define body +x in that direction, body +y toward image-right, and body +z upward. Seen from above, +x/+y are 180/270 degrees counter-clockwise from leg 1. This makes the nominal project mounting offset zero when PX4's reported forward axis follows its board arrow. The drawing's double-headed inner/outer arrows describe movement lines, not the sign of an electrical command. Record the real assembly against this definition before accepting it.

The historical hover used a different build and a project offset of -150 degrees. Do not relabel its raw samples as new measurements. A coordinate rotation can express old CG/inertia in the new basis, but does not remeasure a rebuilt vehicle. Keep historical transformed values identified as references, and do not reinstate unverified CG feedforward or a CG-derived lean target based on them.

| Item | What it changes; what to verify |
|---|---|
| Board orientation and project mounting | `SENS_BOARD_ROT` describes the board relative to PX4's body convention; `forward_to_body_x_deg` maps the reported PX4 body axes into this project's axes. Check their combined effect against physical axes. Do not encode the same rotation twice. A world heading reset does not correct a body-axis error. [PX4 orientation](https://docs.px4.io/v1.17/en/config/flight_controller_orientation) |
| Level/horizon calibration | Removes a small static tilt in the level reference. PX4 v1.17 writes `SENS_BOARD_X_OFF/Y_OFF` and ignores yaw; it cannot find a 30-degree horizontal mounting error. The 2026-10-06 values 2.6064/-1.0175 degrees belong to the old mounting. Read them, establish the new physical level reference, then recalibrate and verify if that reference changed. [Installed-version implementation](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/level_calibration.cpp), [procedure](https://docs.px4.io/v1.17/en/config/level_horizon_calibration) |
| Accelerometer and gyro calibration | Six-orientation accelerometer calibration establishes sensor offsets/scales; a stationary gyro calibration establishes zero-rate bias. Neither establishes the project yaw axis. With a changed board orientation, follow PX4's accelerometer recalibration procedure; preserve sensor IDs and before/after values. The historical log did not establish how the earlier accelerometer scales were calibrated. [Accelerometer](https://docs.px4.io/v1.17/en/config/accelerometer), [gyro](https://docs.px4.io/v1.17/en/config/gyroscope) |
| External compass/GPS module | Record the module's real arrow, compass device ID and `CAL_MAGn_ROT` independently of board orientation. Matching arrows do not prove compass calibration or estimator use. PX4 supports compass orientation detection during calibration, but read back the result. The historical indoor configuration disabled magnetometer and GPS fusion (`SYS_HAS_MAG=0`, `EKF2_MAG_TYPE=5`, `EKF2_GPS_CTRL=0`); changing a drawing or axis setting does not authorize enabling them. [Compass orientation](https://docs.px4.io/v1.17/en/config/flight_controller_orientation#setting-the-compass-orientation), [configuration history](bringup_log.md#2026-10-06-evening-deployment-and-setup) |

Check the board's intended orientation first, complete any required sensor calibration, establish level with an independent mechanical reference, then perform 0B. Do not level-calibrate against an uneven repaired leg or use a fitted dynamic-response direction as the level reference. Repeat the check after remounting or any change affecting that reference. The operator supplies the physical placement; the assistant can run the recorded calibration command and readback in an authorized hardware session. No routine here automatically changes estimator fusion settings.

#### 0B. Passive body motion: check directions without servo response

Keep the vehicle disarmed and prevent actuator commands. Use a physical rotation guide or independently tracked reference; uncontrolled hand motion is not a pure-axis calibration. Move about each defined body axis in both directions, with the rings fixed, and record PX4 quaternion/rates plus converted quaternion/rates. Start with small slow tilts about x/y and a separate rotation about z. Record the actual rotation axis, direction and angle with the same clock reference.

Compare the rotation vectors and rates against that physical reference, not only against one another: a shared wrong conversion passes a quaternion-versus-gyro consistency check. Fit a proper three-dimensional rotation if needed; check its signs, orthogonality and prediction on separate motions before changing mounting settings. Repeat from more than one starting heading to distinguish body axes from the bridge-start world reference. Recheck both attitude and rates after a correction, and use the same frame for CG, inertia and allocation.

#### 0C. One ring at a time: measure command, motion and sign

After the same-session props-off/clear confirmation, use one command source and no attitude feedback. Keep the other ring at its verified neutral. Begin with small positive and negative angle commands, return to neutral, then repeat for the other ring. Record a visible angle reference on the actual ring/stack, command timestamps, requested angle, PX4 servo command and output pulse. The test must establish which physical direction a positive command produces; do not infer it from the drawing or body reaction.

Use the current measured travel and PX4 pulse limits from `vehicle.yaml` and `px4.yaml`; read back `PWM_AUX_MIN/CENT/MAX5,6`. Treat the old limits as ceilings until the rebuilt linkage is checked. Identify neutral, both slopes, backlash/hysteresis and any contact before increasing amplitude. For direction checks also respect the AGENTS.md limit of normalized servo magnitude at most 0.7. A nominal angle inside a software limit does not prove mechanical clearance.

Synchronize actual ring angle with body rates, including body-z rate. Estimate command-to-ring delay separately from ring-to-body response; body motion alone cannot distinguish servo delay from support reaction. Record voltage, camera/encoder sample spacing, exposure and timestamp uncertainty. A coarse video can establish sign while remaining inadequate for a delay estimate.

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

The fixture and excitation method for the bias-rejection test are still to be designed. Do not raise thrust on a hanging vehicle merely to cross the integrator threshold: that changes support tension and does not establish representative free-body behavior.

Strapped integration can wind up against support torque. Establish contribution bounds and recovery in software before testing. Test rate response first, then the outer tilt loop, then altitude; include their combined behavior before flight. No hand disturbance near turning propellers is prescribed by this plan.

<a id="restrained-rc-target-response"></a>
#### Restrained RC target response

This measures the answer to a commanded lean and the return to neutral, not rejection of an independently applied force. In flight the stick leans the vehicle only above the 0.9 integral threshold. Since 2026-10-11 the launch argument `pilot_lean_supported:=true` takes the stick at lower thrust too and leaves the integrators held; the default is unchanged. Do not raise thrust or enable support-loaded integration to unlock the sticks. The [handoff](SESSION_HANDOFF_20261011.md#3-다음-세션의-첫-코드-작업--조종기-입력이-막히는-조건) records how the blocked input was found; the [ledger](bringup_log.md#2026-10-11-0121-to-0200-records-audit-stick-input-and-candidate-gains-deployed) records the change and its checks.

On a line the body follows a small part of the asked lean. Half the weight hanging about 0.45 m above the CG is roughly ten times stiffer than the baseline loop (an estimate from the geometry, not a measurement), so a push is in effect a known step of the rings: about 0.4 degrees of ring per degree asked with the baseline gains at 0.5 thrust, about 1.1 with `gains:=candidate`. Choose `pilot_lean_deg` so the rings stay well inside their limits.

Fill a run card using the same fixture, gains/filters and model thrust request as the preceding run. Confirm current props/restraint/clearance and same-session armed-thrust go-ahead together. Read sticks while disarmed before deciding physical directions. Preserve calibrated gimbal/PWM limits; a request to remove temporary small test caps does not remove the mechanical limits.

The input is the right stick pushed to its stop for 2 seconds and released for 3, one direction at a time: forward, back, right, left, then the four again. `pilot_lean_deg` sets what full stick asks, so the amplitude does not depend on the hand: 5 degrees for the baseline, 2 for the candidate. Leave the first 10 seconds at thrust without input and choose a hold that ends after the last release: 55 seconds for the quiet start and eight pushes. Verify the recorded input; the stick is smoothed over 0.15 seconds. Define operator abort criteria on the run card before arming, using the existing stop paths. Do not push the body by hand while propellers turn.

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

Motor inhibition does not make every actuator operation inert. Keep the propellers-off rule for servo motion and bench arming.

During a run, issue status and approved commands inside its container. Replace `RUN_CONTAINER` with the name identified from its command:

```bash
docker exec RUN_CONTAINER bash -c 'source install/setup.bash; ros2 run tvc_control px4_status'
docker exec RUN_CONTAINER bash -c 'source install/setup.bash; ros2 run tvc_control px4_command --ros-args -p action:=offboard'
docker exec RUN_CONTAINER bash -c 'source install/setup.bash; ros2 run tvc_control px4_command --ros-args -p action:=arm'
```

Read battery status and check the transmitter before arming. Use one armed run per agreed command. If the team must act during the armed period, give the agreed instruction promptly and yield so they can act; inspect the record afterward. Do not start another `docker compose run` to send commands during a run.

| Launch argument | Meaning |
|---|---|
| `run`, `logs` | Run name and root log directory |
| `motors_enabled` | Default false; true permits motor output and requires the test's authorization |
| `motor_limit` | Cap on each normalized motor command; not a direct thrust cap |
| `vertical` | `height`, `stick`, `fraction`; omitted uses flight settings |
| `height_m`, `hold_s`, `thrust_fraction` | Override the corresponding flight settings; select them on the run card |
| `gains` | Gain profile of `gains.yaml`; omitted uses the file's default. `candidate` is the unvalidated lateral candidate; `retuned` is that candidate with the angle gain at 2 (2026-10-11), also unvalidated |
| `pilot_lean_supported`, `pilot_lean_deg` | `true` lets the right stick lean a supported vehicle below the integral threshold; the lean asked at full stick. Omitted uses flight settings |
| `record` | Default true; records selected ROS topics |

Defaults are in [vehicle.launch.py](../src/tvc_control/launch/vehicle.launch.py) and [flight.yaml](../src/tvc_control/tvc_control/settings/flight.yaml). Save effective values. Stop the intended run by its command, verify disarmed, then shut the Pi down before battery removal.

## 6. Records and analysis

| Record | Location / retrieval |
|---|---|
| Controller CSV, selected-topic rosbag, settings and arguments | Pi `~/tvc-logs/<date>_<time>_<run>/`; `sh tools/pi/fetch_logs.sh` copies to `logs/pi/` |
| PX4 ULog | Pixhawk SD card; QGC closed: `python tools/px4/px4_log_download.py COM5 57600 --last 1` copies to `logs/px4/`; confirm the actual port |
| Ground-station stream | `logs/ground/`; automatic flight recording includes the pre-arm buffer and ends five seconds after disarm; REC starts a manual recording |
| Source identity | Save an independent source snapshot/hash alongside the run; the dirty-tree version marker is insufficient |

PX4 logging follows its configured logger mode and can include disarmed activity. Pi folder timestamps may differ from local time; correlate events before combining records. Fetch before power-down when practical, and retain important runs in the team's data archive. `logs/` and `out/` are excluded from Git.

```bash
python tools/analysis/flight_report.py logs/pi/RUN/controller.csv --plot out/run.png
python tools/analysis/loop_delay.py logs/px4/RUN.ulg --controller logs/pi/RUN/controller.csv
```

Reports use Pi controller records and PX4 ULogs, not the lower-rate ground-station display. Distinguish sensor age, computation, transport, output hold and physical actuator motion. A mean does not bound rare command gaps.

## 7. Watching a test

```bash
python -m ground_station --pi ugrp3-wifi --radio COM4
```

Close QGroundControl to free the radio. The Pi stream carries controller state and STOP over SSH; the SiK link independently carries PX4 telemetry. `--demo` needs no hardware; `--replay <telemetry.jsonl>` plays a recording.

![Ground station layout](figures/ground_station.png)

## 8. Evidence and maintenance

The [bring-up log](bringup_log.md#current-state) owns the latest verification status. Its [evidence index](bringup_log.md#evidence-index) links each report. Historical test counts remain in dated entries only; run the commands in [AGENTS.md](../AGENTS.md#7-conventions-in-this-repository) for the current checkout.

After each session, update current state, open work and lessons, then add the dated result with before/after values and raw records. A proposed test stays open until its own pass criteria have been measured.
