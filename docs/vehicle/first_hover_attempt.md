# First hover: lift-off divergence, pilot stop and impact

Date: 2026-10-07, 04:21. Raw CSV/ULog reanalysis: 2026-10-10, including a replay of the saved inputs through the repository PID, filters and allocator (section 9). This report owns the flight evidence. [Current readiness](../bringup_log.md#current-state), [design review](../CONTROL_DEVELOPMENT.md) and [future tests](../FLIGHT_TEST.md) are maintained separately.

## 1. Result

The vehicle lifted, reached 25 degrees of tilt within about a second, and traveled sideways. The pilot killed it about 1.1 s after lift-off; it hit the floor 0.38 s later and one leg broke. The controller did not reject the initial lateral torque quickly enough.

The commanded geometric trim was inconsistent with the observed lift-off balance. **The record does not uniquely identify a reversed CG measurement or a replacement trim angle.** CG/pivot alignment, thrust-axis/servo-neutral errors, contact and actuator transients remain confounded. The old +3 to +5-degree fit and later +1 to +2.6-degree “bound” are both model-dependent interpretations, not calibrations.

## 2. The run

| Item | Value |
|---|---|
| Run | `20261006_192053_hover_01c` (Pi clock; laptop 04:20:53), PX4 log `px4_082` |
| Command | `vehicle.launch.py vertical:=height height_m:=0.5 hold_s:=5 motors_enabled:=true` |
| Gains | Lateral 1.6 / 4.0 / 4.8 with a 3.5 Hz low-pass; roll 6.0 with 5 Hz (read back on the Pi before the run) |
| Battery | 12.04 V at rest before arming, 11.65 V at 19.1 A in the air |
| Sticks | Centred throughout (right stick +0.03, 0.00) |
| Go-ahead | The team, in the session: "Floor, 3 m clear", "TX on, SC ready, 0.5 m / 5 s", "go" |

Sources: the controller's record on the Pi (`controller.csv`, about 100 Hz: commands, attitude, rates) and PX4's log. `sensor_combined` and attitude are about 200 Hz during the airborne interval; logged actuator messages have irregular spacing. A whole-log motor-topic average also includes PX4-generated traffic outside this flight and is not the Pi's command rate. Times below are on PX4's clock, seconds after the first nonzero motor command (49.574332 s since boot), 0.030791 s after arming. CSV sensor times are aligned using that command's `timestamp_sample` (49.562552 s), not by equating a sensor sample with its later command transmission.

## 3. What happened

![Timeline of the flight](../figures/first_hover_attempt.png)

This figure is from the earlier analysis. The table below and the generated `out/hover_audit/timeline.png` use the 2026-10-10 timestamp audit.

| Time | Event |
|---|---|
| 0 to 2.0 s | Motors at idle (0.08). Quiet |
| 2.0 to 2.6 s | Thrust command ramps from 5 to 12.3 N. Gimbal at the trim the controller holds: outer -0.2, inner -2.1 to -2.5 degrees. Tilt 0.5 degrees |
| 2.444 s | Rate integral feedback enabled by the previous thrust command exceeding 0.9 weight, about 0.16 s before the estimated lift-off |
| 2.534 s | The commanded thrust passes weight (11.51 N); this is not a force measurement or a contact detector |
| About 2.60 s | Acceleration and growing attitude motion indicate lift-off; no independent foot-contact observation fixes the instant |
| 2.60 to 2.78 s | Rate slopes about +119 to +122 deg/s² about y and +77 to +79 about x, depending on CSV versus PX4 gyro; the slopes subsequently fall |
| 3.143 to 3.393 s | Inner ring command at +6.98 degrees for 26 controller samples (0.260 s); both lateral integrators freeze on the following steps |
| 3.58 s | Largest total tilt, 25.10 degrees. The y-axis rate has reversed, while the other attitude angle is moving through negative values |
| 3.714 s | First neutral actuator command from the stop path; PX4 disarmed at 3.731 s (17 ms later). This is not a measurement of the pilot's physical switch-movement time |
| 3.71 to 4.09 s | Free fall, 0.38 s; the accelerometer reads 0.2 to 0.6 g |
| 4.09 s | First contact with the floor |
| 4.09 to 4.4 s | Accelerometer peaks of 25 g (200 Hz samples; the physical peak may be higher). Rates up to 935, 521 and 1128 deg/s about the autopilot's three axes |
| 4.73 s | PX4's log ends with the vehicle at 81 degrees: on its side |

The following trajectory is an **estimate** obtained by integrating acceleration from the last still moment (2.3 s), using PX4 attitude. It depends on orientation, gravity/bias removal, timing and contact selection; no external position/velocity reference was recorded:

| Quantity | At the kill switch | At the floor |
|---|---|---|
| Height above the start | 0.27 m (largest 0.29 m, 0.1 s later) | 0.02 m (vertical closure only) |
| Vertical speed | 0.25 m/s up | 1.93 m/s down |
| Sideways speed | 2.78 m/s | 3.10 m/s |
| Distance travelled sideways | 0.95 m | 2.04 m |
| Tilt | About 24.4 degrees | 22.2 degrees |

The vehicle leaned mainly about body y in the positive sense, which is toward body +x; by the stick check done before the flight that is away from the pilot, some 20 degrees to the pilot's right. The distance and the direction are from the integration and are not yet confirmed by the team.

## 4. Initial torque and competing explanations

### 4.1 Existing feedforward and feedback

The recorded configuration used CG (-3.7, +0.3, 97.0) mm and geometric compensation, giving an inner-ring command near -2.1 degrees before the response grew. It also used that geometry for the level-thrust attitude target.

Rate integral feedback was already present. It was frozen below 0.9 commanded weight thrust and reset during the off phase. Its performance through the transition had not been demonstrated on a representative free body: the earlier 0.5/0.8 hanging tests never enabled it. Turning integration on against a support is not equivalent to learning free-flight bias.

### 4.2 Equivalent torque near lift-off

Over 2.60–2.78 s, linear fits to the recorded body rates give the estimates below (CSV and independently transformed PX4 gyro). Converting them to torque uses the configured inertia; converting torque to offset assumes 12.3 N thrust and neglects other moments. Actual ring angle was not measured. Moving the fitting window to 2.65–2.85 s gives about 107–108 deg/s² about y and 47–49 about x: these are window-dependent initial net accelerations, not a constant disturbance measured for the entire flight.

| Axis | Angular acceleration | Equivalent torque | Equivalent thrust-line offset |
|---|---|---|---|
| Body y, inner ring | +119 to +122 deg/s² | 0.073–0.074 N m | 5.9–6.0 mm |
| Body x, outer ring | +77 to +79 deg/s² | 0.045–0.047 N m | 3.6–3.8 mm |

A wrong-side correction of a 3.7 mm offset could produce a residual near 7.4 mm, consistent in scale with the inner-axis event. This is one plausible explanation, not a unique diagnosis. The outer-axis response is not explained by the configured 0.3 mm offset. The onset window is short and close to foot separation, and commanded angle is not actual angle.

### 4.3 Why the whole-flight trim fit was withdrawn

The original regression fitted body acceleration against delayed ring command over the airborne second. Ring command, rate and lean were correlated under feedback, and the fitted equilibrium moved strongly with the assumed model. The table below was recomputed on 2026-10-10 with a documented common window, alignment and derivative in `hover_audit.py`; it replaces the earlier scratch values:

| Model fitted to the acceleration about y, 2.70 to 3.68 s | Balance point | Residual |
|---|---|---|
| Ring command only, assumed delay 0.04 s | +3.31 degrees | 38.5 deg/s² rms |
| Ring command only, delay 0.08 s | +2.93 | 30.2 |
| Ring command only, delay 0.16 s | +2.11 | 17.3 |
| Ring command and rate, same three delays | +1.16 to +1.29 | 12.9–13.6 |
| Lean only, no ring at all | not defined | 10.9 |

The lean-only fit has the smallest listed residual despite containing no actuator response. That exposes an identification problem; it does not show that lean causes the entire acceleration. These fits cannot establish a true trim bound or a reliable 73% control-effectiveness factor. The direction of the observed response is consistent with stabilizing lateral feedback and earlier direction checks, but correlation alone is not a new open-loop sign measurement.

![Historical acceleration-versus-command fit; not a calibrated trim measurement](../figures/first_hover_trim.png)

### 4.4 Why hanging equilibrium does not measure flight trim

| Run (2026-10-07) | Thrust | Lean at rest (pitch, yaw) | Lean in the hold | Ring commands outer, inner |
|---|---|---|---|---|
| `hang_080` | 0.8 of the weight | +0.20, +0.50 degrees | +2.74, +3.36 degrees | +0.45, -1.77 degrees |
| `hang_080_push_twist` | 0.8 | +0.18, +0.50 | +2.84, +3.45 | +0.58, -1.71 |
| `hang_050_twist` | 0.5 | +0.25, +0.11 | +1.80, +1.87 | +0.60, -1.41 |
| `hang_050_push` | 0.5 | +0.24, -0.25 | +2.22, +1.85 | +0.74, -1.36 |
| `hang_050_push_lp5` | 0.5 | +0.03, +0.26 | +1.38, +2.00 | +0.37, -1.43 |

These supported means are retained as observations. The string supplies a moment as well as supporting weight. For a small-angle idealization with the body upright, pivot-to-CG distance l = 97 mm and attachment-to-CG distance H = 451 mm:

```text
l * (delta - delta_trim) + H * (delta - delta_alignment) = 0
delta = 0.18 * delta_trim + 0.82 * delta_alignment
```

This illustrates the large influence of support and alignment; it is not a validated correction formula for these swinging runs. Nonzero lean cannot distinguish CG error from thrust alignment and string geometry. The proposal to enable integrators while hanging and read off free-flight trim was withdrawn.

### 4.5 Control implication

The ring command reached its positive limit for about 0.26 s while tilt grew, and both lateral integrators froze for that interval. The occurrence is measured/reconstructable; its effect on the eventual peak cannot be isolated from this one record. The nominal model's roughly 0.70 Hz crossover/25-degree phase-margin estimate was not a measured flight margin. Filter lag, actuator response, uncertain feedforward, integral timing and authority must be assessed together.

Feedback cannot cancel an unknown torque instantaneously from a zero initial bias estimate. It must reject it within declared tilt/rate/excursion bounds, with sufficient actuator reserve. The team required lift-off that does not depend on a correct file trim. A notch, higher integral gain or another fixed angle was not selected or validated by this flight.

## 5. Impact and the broken leg

The accelerometer reconstruction indicates a substantial sideways component at contact. For thrust approximately balancing weight vertically, horizontal acceleration is about g*tan(tilt); at 24 degrees that is 4.4 m/s², close to the reconstructed 4.6. If total thrust merely equals weight, the horizontal component is instead g*sin(tilt).

| Estimated contact quantity | Value | Energy at 1.173 kg |
|---|---|---|
| Downward speed | 1.93 m/s | 2.2 J |
| Sideways speed | 3.10 m/s | 5.6 J |
| Combined speed | 3.65 m/s | 7.8 J |
| Comparison: straight drop from 0.29 m | About 2.4 m/s | 3.3 J |

The speed/energy figures are derived from the same inertial reconstruction, not independent measurements. A 2 cm vertical closure does not validate horizontal integration or all sensor biases. Contact at about 22 degrees of lean with substantial sideways velocity is consistent with severe lateral leg loading, but **the fracture mechanism is not established**: which leg broke, the fracture location, material condition and contact sequence were not recorded.

The [landing-gear calculation](landing_gear_sizing.md) is a geometric estimate, not a strength test. Neither low peak height nor the old design's tipping-speed number established a tolerable impact.

## 6. Other observations and limits

| Observation | Interpretation limit |
|---|---|
| Upward acceleration began around the time commanded thrust crossed weight | Consistent with roughly correct thrust scale near lift-off; not a calibrated force validation |
| Height estimate 0.33 m versus integrated 0.27 m at the stop | Difference about 0.06 m between two estimates, not independent barometer-error truth |
| Integrated climb rate about 0.25 m/s at the stop | One transient sample, not demonstrated altitude hold |
| Body-z rate peaks at 7.73 deg/s in the approximate airborne interval | Axial spin was small during that interval; the earlier thrust ramp reached 18.17 deg/s, so “under 8 throughout the run” is incorrect |
| First neutral output command to disarm 0.017 s | Recorded response with motors running; not total pilot reaction/switch-to-thrust-decay time |
| Pilot sticks centered | This flight did not test pilot drift recovery |

## 7. Follow-up

The immediate outcome was a repair/inspection requirement and a design requirement for unknown-bias rejection through lift-off. The [controller review](../CONTROL_DEVELOPMENT.md) compares possible mechanisms without selecting an untested fix. The [test plan](../FLIGHT_TEST.md#3-test-progression) owns the revised progression. No new controller or filter was implemented by this report.

## 8. Records

| Record | Place |
|---|---|
| Controller CSV, settings and rosbag | `logs/pi/20261006_192053_hover_01c/`, fetched locally |
| PX4 log | `logs/px4/px4_082_20261006_192106.ulg`; `px4_081` is the preceding boot |
| Timeline figure | `docs/figures/first_hover_attempt.png` |
| Historical regression figure | `docs/figures/first_hover_trim.png`; interpreted with section 4.3 |
| Earlier causal illustration | `docs/figures/first_hover_causes.png`; retained as a historical artifact, its definite CG/trim/fracture claims are superseded by this report |
| Hanging comparisons | `logs/pi/20261006_182215_hang_080/`, `..._182444_hang_080_push_twist/`, `..._181037_hang_050_twist/`, `..._175435_hang_050_push/`, `..._175613_hang_050_push_lp5/` |

Sections 2–4 and relevant observations above include the 2026-10-10 raw reprocessing. The post-stop impact/energy reconstruction is retained from the earlier analysis and was not independently revalidated by this audit. There are still no external motion or actual-ring-angle measurements.

## 9. 2026-10-10: reproducible audit of the explanations

Run from the repository root:

```bash
python tools/analysis/hover_audit.py
```

The [analysis script](../../tools/analysis/hover_audit.py) reads the saved CSV, all four saved settings files and `px4_082`. Outputs are `out/hover_audit/summary.json`, `replay.csv` and `timeline.png`. The JSON contains SHA-256 hashes of inputs and relevant current source files, event definitions, fitting windows and limitations. It does not connect to hardware. The four saved settings files matched the then-current files at the initial replay audit. They differ from the later rebuilt configuration; replay continues to use the archived settings. The original deployed source snapshot is missing; current-source output replay is evidence of consistency for this run, not recovery of that snapshot.

### 9.1 What the controller actually calculated

Recorded rate targets, body rates and steps were replayed through the repository `PID`, `LowPass` and `allocate`, starting with zero integral/filter states and reproducing the off-phase resets, previous-thrust threshold and previous-allocation saturation freeze. Maximum absolute discrepancy from either recorded ring command is **0.00133 degrees**, RMS **0.00048 degrees**, with **zero saturation-flag mismatches**. CSV time steps are rounded to five decimal places. This reconstructs the hidden controller contributions without fitting a vehicle model. It uses the measured trajectory as input and therefore cannot predict a different trajectory after a controller change.

The integrators enabled at 2.4445 s, about 0.156 s before the approximate lift-off. On the ground the inner-axis integral contribution reached only about +1.3 deg/s². At 3.00 s it was about -59 deg/s², during saturation it held near -98, and shortly before the stop it was about -143. At that last sample the proportional contribution was about -46. These are **requested angular-acceleration contributions before the command filter**, not independently measured torques. The integral contribution was active and substantial by the stop. Calling it absent, or saying it made almost no correction during the flight, is contradicted by the replay.

The inner command hit its upper limit for 0.260 s, about 23% of the approximate airborne-to-stop interval. The allocator scales both rings together, and both lateral integrators freeze from the previous saturation flag. A one-axis simulation showing little change after removing travel limits does not establish that either mechanism had negligible effect in this two-axis flight.

### 9.2 Execution timing versus physical response

| Quantity, approximate airborne interval | Median | 95th percentile | Maximum |
|---|---|---|---|
| Controller sensor step | 9.98 ms | 9.99 ms | 10.00 ms |
| Logged state age at controller use | 7.39 ms | 10.50 ms | 12.68 ms |
| Controller computation | 0.452 ms | 0.563 ms | 1.551 ms |
| State sample to servo-command send timestamp | 7.89 ms | 11.62 ms | 13.69 ms |
| Between servo messages present in the ULog | 12.53 ms | 21.33 ms | 28.32 ms |

These quantities overlap and must not be added as independent delays. ULog spacing is not actual servo motion or proof of message loss, and the output topic is too sparse to measure each pulse's latency. This flight shows no long controller-input/computation stall during lift-off. It does show that the **combined physical control response did not keep tilt small**. Separating insufficient gain, filter lag, loaded actuator response and the initial imbalance needs more evidence than the phrase “the loop was slow.” Historic Pi power/timing issues remain open, but these samples do not establish them as the cause of this event.

### 9.3 Reversal is not demonstrated settling

The y-axis attitude peaks at **24.64 degrees** near 3.52 s; total tilt peaks later at **25.10 degrees** near 3.58 s. The x-axis attitude first reaches about +7.62 degrees, crosses upright around 3.42 s, and is about -9.30 degrees just before the stop, still moving farther negative. Thus the returning y-axis rate is evidence of corrective action, not proof that both axes were settling or that the vehicle would have recovered. The flight ends before that can be observed. Comparing a one-axis model's 23-degree peak with 24.6 degrees also must not silently treat either as the two-axis total tilt.

### 9.4 Motion reconstruction and its limits

Using `sensor_combined` at its accelerometer sample times, interpolating PX4 attitude and integrating from 2.3 s with a still 1.0–1.8 s bias baseline gives, at the first stop output: sideways speed **2.78 m/s**, sideways travel **0.95 m**, height **0.27 m**, upward speed **0.24 m/s**. This independently reproduces the earlier integration in scale. Those are IMU-derived estimates, not measured external truth or a model-validation target independent of the attitude record.

Changing integration start between 2.2/2.3/2.4 s and the bias baseline between 1.0–1.8/2.0–2.3 s gives sideways speed **2.78–2.92 m/s**, sideways travel **0.94–1.06 m**, height **0.16–0.27 m**, and upward speed **0.12–0.25 m/s**. These are processing-sensitivity ranges only, not confidence bounds. Unknown attitude errors, vibration, contact and the IMU-to-CG lever arm are not covered. In particular, the quoted 0.25 m/s was a target and approximately one reconstructed speed at the stop, not a measured constant ascent throughout the take-off.

### 9.5 Claims that the record cannot support

| Earlier explanation | Supported interpretation |
|---|---|
| “Wrong gimbal command” | The file deliberately contributes about -2.19 degrees of inner trim and +2.19 degrees to the corresponding body-attitude target. Code intent is confirmed. The true physical equilibrium and how much that trim helped or hurt are unresolved |
| “A 0.4 Hz loop proves this peak is inevitable” | `sqrt(1.6*4)/(2*pi) = 0.403 Hz` is a proportional-only, ideal-plant natural-frequency calculation. It is neither the 100 Hz execution rate nor a measured full-loop bandwidth. Integral action, filters, actuators, two-axis motion and limits are omitted |
| “It needs 25–31 degrees to oppose the torque” | That static P-only estimate assumes a 0.7 effectiveness and a persistent disturbance. Neither is established for the whole flight; substantial I action and rate damping were present. It is not a prediction of the measured peak |
| “1 mm causes 3.5–4 degrees; CG must be within 1.2–1.5 mm” | Outputs of an unarchived, fitted one-axis scenario. They do not define a measured construction tolerance or a reliable flight requirement |
| “No travel limit, no filter, doubled gain, or old gains gives the listed peaks” | Counterfactual simulation outcomes, not repeat-flight evidence. The scratch model and independent validation are missing, so this audit does not endorse those numbers or select gains |
| “The 10–12 Hz resonance makes all faster control impossible” | Earlier props-off sweeps support a fitted servo/stack mode and a risk from reaction dynamics. The fitted 6.4 Hz cancellation and 40 ms delay are model estimates, not universal measured limits under thrust. A notch remains an untested candidate |
| “Loop gain above one means it must oscillate” | Phase, every crossover, coupling and uncertainty matter too. A magnitude above one alone does not prove instability |
| “A slower thrust ramp cannot help; use a more decisive take-off” | This record contains one ramp, not a matched comparison. The 96%-weight contact threshold and ramp alternatives depend on assumed contact/force geometry. Pre-lift integration is real; a faster ramp is not established as an improvement |
| “Plant and controller cannot be given different CG values” | The present `flight_sim.py` already has `cg_belief`, separating controller compensation from plant CG. The nominal shared geometry and the model's failure to predict this event remain limitations, but the capability is present |

For the ideal scalar PI cascade without filters, delays or saturation, the characteristic polynomial is `s³ + kr*s² + (kr*ka + ki)*s + ki*ka`; therefore multiplying only the two P gains does not describe the implemented loop. This is a mathematical check, not an alternative flight model. No controller settings were changed in this audit.

PX4 definitions checked against the installed release's source: [attitude quaternion and sample timestamp](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/msg/versioned/VehicleAttitude.msg), [body rates](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/msg/versioned/VehicleAngularVelocity.msg), [combined IMU and accelerometer timing](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/msg/SensorCombined.msg). For general context, [PX4 v1.17 filter tuning](https://docs.px4.io/v1.17/en/config_mc/filter_tuning) explains the filtering/latency trade; it does not validate this TVC plant or its command filter.

The subsequent [controller comparison](hover_controller_comparison.md) replaces the unarchived one-axis gain table with reproducible causal two-axis fits, actual-controller feedback runs, unknown-bias cases and alternative-model failures. It does not change the measured events in this report or establish a unique physical CG.
