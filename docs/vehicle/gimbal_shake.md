# Gimbal shake: measurement, model and tested mitigation

Report of the 2026-10-06 to 2026-10-07 props-off investigation. This file owns the sweep data and before/after comparison; [bring-up history](../bringup_log.md) owns session decisions, and [controller development](../CONTROL_DEVELOPMENT.md) owns the current design assessment.

All runs here were armed runs with the **propellers off and the motors stopped**. Later thrust tests are in [first_thrust_tests.md](first_thrust_tests.md); they do not expand the scope of these sweeps.

Offline follow-up on 2026-10-10 reprocessed both lateral responses and body-z motion in all five sweeps. Their frequency- and fixture-dependent cross-axis response cannot be explained by a constant mounting rotation alone. The [frame and delay validation](frame_and_delay_validation.md) owns that analysis and its limits; the historical single-axis delay fits below do not measure loaded actuator latency.

## 1. Summary

| | |
|---|---|
| Symptom | With the attitude loop on and the vehicle standing still on its legs, both rings swing between their limits at 12.7 Hz; the gyro reads ±50 deg/s |
| Cause | The motor stack on the gimbal is heavy. When a ring accelerates it, the body turns the other way. The rate loop reads that as a rotation and answers it through a servo that resonates near 12 Hz. Around that frequency the loop feeds itself |
| Why the simulations missed it | Their servo was a delay and a speed limit, and their body felt only the thrust. Neither the reaction nor the resonance was in the model |
| Measurement | Each ring swept from 1 to 20 Hz on the armed vehicle, standing and hanging. Hanging, the body turns 4.5 to 5.0 deg/s per degree of inner-ring command between 11 and 14.5 Hz, in phase at 12.8 Hz |
| Combined change | Lower gains (`kp_angle` / `kp_rate` / `ki_rate` 2.2 / 7 / 10 to 1.6 / 4 / 4.8) and a second-order low-pass at 3.5 Hz on the lateral rate loop's output |
| Result on the vehicle | Gimbal still to within 0.03 degrees standing and 0.24 degrees hanging; body rate at the level it has before arming. Still quiet with the rate gains doubled |
| Result in the rehearsal | With the reaction and the measured servo in the plant, the old gains ring at 11.4 Hz and shake at 12 Hz when raised by half; the new gains are quiet up to twice their value |
| Scope | Props-off suppression and a fitted mechanism; loaded dynamics and free-flight margins were not measured here |

## 2. The symptom

Run `20261006_140843_tilt_armed2`, 2026-10-06 23:09. The vehicle stood on a flat floor; one bridge and one controller were running (listed by command before arming); the controller's sequence was idle, 2 s of spool-up, a 3 s ramp, then the hold.

| Item | Value |
|---|---|
| Onset | The first control step of the ramp, when the attitude loop is switched on. Limits reached 0.2 s later |
| Gimbal command | Inner ring -6.46 to +6.98 degrees, outer -6.77 to +6.86: the calibrated limits of both rings |
| Frequency | 12.75 Hz (outer ring, rate about x) and 12.9 Hz (inner ring, rate about y) |
| Body rate | 28 and 27 deg/s rms, ±50 deg/s peak. At rest before arming: 0.1 deg/s rms |
| Phase, ring command to body rate | 1.5 and -1.5 degrees: in phase |
| Tilt | 0.0 to 1.0 degrees: the vehicle was not falling over, it was shaking |

The team's observation: "when it was on the surface it vibrates so much".

![Gimbal command and body rate on the floor, before and after](../figures/gimbal_shake_before_after.png)

*Left: the run of 23:09. Right: the same test at 00:17 with the changed controller (section 6). Six seconds of the hold in each.*

## 3. Explanations considered

| Explanation | How it was checked | Outcome |
|---|---|---|
| Two controllers commanding at once. This had happened earlier the same evening and also shook the gimbal | Processes on the Pi listed by command before the run and before arming: one bridge, one controller, 101 control steps per second | Ruled out |
| Loop delay | A later run had 6.4 ms mean sensor-to-command delay, with separate rare gaps | Not sufficient to rule out delay as a stability contributor; fitted actuator delay is additional |
| Noise or external vibration | Motors stopped and at-rest rate noise about 0.1 deg/s rms; coherent motion appeared with commands | Motor excitation absent; command-driven mechanical motion strongly supported. Noise may still excite a poorly damped loop |
| Only the legs: the vehicle rocking on a springy stance | The sweeps of section 5 were repeated with the vehicle hanging from its top. The response at 11 to 14.5 Hz is still there, 4.5 to 5.0 deg/s per degree. The legs add a peak of their own at 8.5 Hz, in antiphase, which did not oscillate | Not the cause. The floor changes the response; it does not create it |
| The body's reaction to the swinging motor stack, fed back through a resonant servo | Predicted from the gimbal bench data of August and from the team's remark that the moving part weighs over 300 g; then measured (section 5) | Strongly supported mechanism; fitted parameters remain approximate |

The team had the key fact before the analysis did: "the gimabl component that moves including motor is more than at least 300g so there are lots of inertia and vibration is quite big after sudden movement we knew this". The bench sweeps of 2026-08-13 in the sibling folder `tvc-data` (`gimbal/runs/chirp_*_gimbal/session_2026-08-13_053707`, servos at 7.4 V) already showed the servo's resonance: +11 dB at 10.5 Hz on the inner ring and +5.6 dB at 6.5 Hz on the outer. Neither had been carried into the simulation.

## 4. The model

One lateral axis, small angles. δ is the ring's angle, ω the body's rate about the matching axis, I the body's inertia about it, T the thrust, L the distance from the gimbal pivot up to the centre of gravity, J the stack's reaction inertia.

    I · dω/dt = − T · L · δ − J · d²δ/dt²

- The first term is the one every model had: tilting the thrust turns the body.
- The second is the reaction: accelerating the stack one way turns the body the other way. J lumps the stack's own inertia about the pivot with the sideways force of its offset centre of mass.

Both terms have the same sign, and that is the trouble. For a swing at frequency f the second term is J · (2πf)² · δ with the opposite sign of the first, so above

    f = sqrt(T · L / J) / 2π

the gimbal turns the body the wrong way. With the fitted J of 0.0007 kg·m², hover thrust 11.5 N and L = 0.097 m this is 6.4 Hz. The usable loop design must account for this frequency-dependent sign change.

With the motors stopped (T = 0) only the reaction is left, and the response from ring command to body rate is

    ω / δ_command = − (J / I) · s · S(s)

where S(s) is the servo: a delay and a second-order response with natural frequency f_n and damping ζ. This is the function fitted to the sweeps.

The controller closes the loop with a gimbal angle of `kp_rate` · I / (T_ref · L) per unit of rate, where T_ref is the thrust the allocation believes it has. With the old `kp_rate` of 7 this is 0.24 degrees per deg/s at hover thrust and 0.49 at the 5 N floor of the allocation, which applies during spool-up. The loop oscillates where this number times the measured response exceeds one with the phase near zero.

## 5. Measurement

### 5.1 Method

- `bench_command` (written for this, `src/tvc_control/tvc_control/ros/bench_command.py`) drives one ring with a sine whose frequency rises logarithmically from 1 to 20 Hz over 40 s, at ±1.2 degrees, the other ring at neutral, 100 commands per second. It starts one second after PX4 reports armed and records its command and PX4's body rates for every state received. It refuses to start next to a controller.
- The vehicle was armed in Offboard mode with PX4's normal checks, transmitter on, motors stopped. When the sweep ended, the bridge's lost-link stop disarmed PX4 one second later.
- `tools/analysis/gimbal_response.py` computes the response from the ring command to the body rate about that ring's axis (Welch cross-spectrum, with coherence) and fits the function of section 4. Checked on a synthetic sweep: 0.117, 10.9 Hz, 0.15 recovered from 0.12, 11.0 Hz, 0.15.
- Two conditions: standing on the legs, and hanging from the top by strings of slightly unequal length (it hung 1.5 degrees from vertical and swung at 0.7 Hz).

### 5.2 Results

Response in deg/s of body rate per degree of ring command.

| Condition | Ring | Below 5 Hz | Peak | 11 to 14.5 Hz | Phase zero at |
|---|---|---|---|---|---|
| Standing | Inner | under 0.15 | 14.4 at 8.5 Hz, phase -178 degrees | 5.5 to 6.9 | 11 to 13 Hz |
| Standing | Outer | under 0.13 | 4.7 at 8.5 Hz | 1.2 to 2.7 (low coherence) | |
| Hanging | Inner | 0.8 falling to 0.3 (string modes) | none below 11 Hz | 4.5 to 5.0, flat | 12.8 Hz |
| Hanging | Outer, ±2.5 degrees | | 2.6 at 7 Hz | 1.2 to 1.8 | about 12 Hz |

Fits to the hanging sweeps:

| Ring | J / I | J | Servo f_n | Servo ζ | Delay | Fit error (rms, log units) |
|---|---|---|---|---|---|---|
| Inner | 0.020 | 0.00070 kg·m² | 12.3 Hz | 0.13 | 40 ms | 0.41 |
| Outer | 0.021 | 0.00071 kg·m² | 10.3 Hz | 0.40 | 41 ms | 0.42 |

![Inner ring, hanging](../figures/gimbal_sweep_inner_hanging.png)

![Inner ring, standing](../figures/gimbal_sweep_inner_standing.png)

### 5.3 Reading

- **The limit cycle is explained.** Standing, the inner ring's response at 11 to 13 Hz is about 6 with the phase near zero. Times the controller's 0.24 to 0.49 this is a loop gain of 1.4 to 3.4: an oscillation at the frequency where it was seen.
- **There is a plausible flight risk.** Scaling the hanging high-frequency response gives loop gain about 1.2 at hover thrust under the model assumptions. Loaded free-flight response was not measured.
- **The legs are a second effect.** Standing, the body hardly moves below 5 Hz and has a peak at 8.5 Hz on both axes, most likely the vehicle rocking on its legs (inferred, not shown directly). That peak is in antiphase with the command and did not oscillate.
- **J is smaller than first estimated.** A first estimate from "300 g" and the geometry gave 0.002 to 0.006 kg·m². The fitted 0.0007 is smaller; the lumped fit does not independently locate the stack's centre of mass.
- **The servo on the vehicle is faster than on the August bench** (12.3 Hz against 9.4 Hz, inner ring): 8.4 V instead of 7.4 V, and a different mount.
- **The fits are rough.** An error of 0.4 in log units is a factor of 1.5. The first outer-ring sweep at ±1.2 degrees was too weak above 9 Hz (coherence under 0.7) and was repeated at ±2.5 degrees.

## 6. The change

| Setting (`settings/gains.yaml`, attitude) | Before | After |
|---|---|---|
| `kp_angle` | 2.2 | 1.6 |
| `kp_rate` | 7.0 | 4.0 |
| `ki_rate` | 10.0 | 4.8 |
| `command_lowpass_hz` | none | 3.5 |

The low-pass is a second-order Butterworth filter on the angular acceleration the lateral rate loop asks for, before the allocation turns it into ring angles (`control/lowpass.py`, used in `control/attitude.py`). It is computed for the time step each state actually arrives with.

Why these numbers:

- The loop has to be closed below the 6.4 Hz of section 4 and must pass almost nothing at 11 to 14 Hz. A 3.5 Hz second-order filter passes 9 % at 12 Hz.
- With the lower gain, the loop gain through the measured response is at most 0.67 standing (inner ring, the 8.5 Hz leg peak, at the 5 N thrust reference where the allocation's gain is highest), 0.16 at 12 Hz standing and about 0.04 at 12.8 Hz hanging. This estimate is below one over the analyzed measured band, but finite frequency coverage, fit error, coupled dynamics and operating-condition changes prevent a universal stability claim.
- The filter costs phase below its corner, so the attitude gains had to come down with it. The loop is slower than before: this is the price.

## 7. Verification on the vehicle

All armed, propellers off, motors stopped, gains as in section 6 unless stated.

| Run | Condition | Gimbal over the hold | Body rate |
|---|---|---|---|
| `20261006_140843_tilt_armed2` | Standing, old gains | limit to limit, 12.7 Hz | 28 and 27 deg/s rms |
| `20261006_145539_hang_closed_loop` | Hanging, 30 s | inner within 0.12 degrees, outer within 0.24 | 0.39 and 0.20 deg/s rms, strongest at 0.7 Hz (the swing on the strings); nothing from 8 to 13 Hz |
| `20261006_151058_hang_gain_x2` | Hanging, `kp_rate` 8.0 and `ki_rate` 9.6 | inner within 0.29, outer within 0.46 | 0.44 and 0.31 deg/s rms; a small line at 8.9 Hz (0.15 deg/s) |
| `20261006_150750_hang_lean_kill` | Hanging, leaned by hand up to 16 degrees | 0.02 degrees rms between 7 and 16 Hz | no oscillation while it was moved |
| `20261006_151646_floor_quiet_kill` | Standing, 60 s | inner -2.71 to -2.68 degrees, outer -0.18 to -0.15: the configured feedforward command | 0.14 and 0.11 deg/s rms, the level before arming |

In the lean run the commanded direction of the motor stack was within -13 to +8 degrees of "opposite the lean" in seven of seven held leans, and the team confirmed by eye that the stack swung the right way.

## 8. Verification in the rehearsal

### 8.1 The plant

The Python rehearsal's plant now has both effects (2026-10-07):

- `physics/actuators.py`: each ring is a second-order response behind the existing dead time and speed limit, with `natural_hz` and `damping` per ring from `vehicle.yaml`.
- `physics/rigidbody.py`: the torque −J · d²δ/dt² on the body, with `reaction_inertia_kg_m2` per ring.
- The values are the fits of section 5.2.

The model against the measurement it was fitted to, inner ring, free body, no thrust:

| | Model | Measured, hanging |
|---|---|---|
| Response at 12.3 Hz | 6.0 deg/s per degree | 4.5 to 5.0 |
| Response at 14 Hz | 4.3 | 4.5 to 5.0 |
| Response at 2 Hz | 0.26 | string modes; not comparable |
| Phase zero | 13.6 Hz without the transport delay; lower with it | 12.8 Hz |

### 8.2 The flight

`python tools/sim/stack_reaction.py`: the flight of `flight.yaml` (take off, hold 0.5 m, land) with a virtual pilot on the lean stick, 100 Hz noisy and delayed state, battery sag and ground effect. "Shake" is the ring's motion above 6 Hz while airborne.

| Case | `kp_rate` | Inner ring shake | Outer ring shake | Time at a limit | Largest tilt |
|---|---|---|---|---|---|
| Old gains | 7.0 | 0.44 degrees rms at 11.4 Hz | 0.11 | 0 % | 3.1 degrees |
| Old gains × 1.5 | 10.5 | 3.55 at 12.0 Hz | 0.17 | 0 % | 3.2 |
| Old gains × 2 | 14.0 | 3.72 at 12.0 Hz | 0.25 | 0 % | 3.2 |
| Old gains × 1.5, plant without the reaction | 10.5 | 0.32 | 0.14 | 0 % | 3.1 |
| Old gains × 3, plant without the reaction | 21.0 | 0.62 | 0.27 | 0 % | 3.4 |
| New gains | 4.0 | 0.02 | 0.01 | 0 % | 3.2 |
| New gains × 2 | 8.0 | 0.04 | 0.02 | 0 % | 3.1 |
| New gains × 3 | 12.0 | 0.25 at 6.7 Hz | 0.22 | 21 % | 4.1 |
| New gains × 4 | 16.0 | 0.58 at 7.1 Hz | 0.42 | 62 % | 6.4 |
| New gains, reaction × 2 | 4.0 | 0.02 | 0.01 | 0 % | 3.2 |
| New gains, servo damping halved | 4.0 | 0.02 | 0.01 | 0 % | 3.2 |
| New gains, servo resonance 20 % lower | 4.0 | 0.02 | 0.01 | 0 % | 3.2 |
| New gains, 40 ms more delay | 4.0 | 0.02 | 0.01 | 0 % | 3.2 |
| New gains, thrust 15 % low | 4.0 | 0.01 | 0.01 | 0 % | 3.9 |

![Rehearsed flight: old gains raised by half, and the new gains](../figures/gimbal_shake_rehearsal.png)

Reading:

- **The model reproduces the mechanism.** With the reaction, the old gains ring at 11.4 Hz and break into a 12 Hz oscillation of several degrees when raised by half. Without the reaction the same gains are quiet even at three times their value. The frequency matches the vehicle's 12.7 Hz.
- **The model places the old gains near a boundary.** The rehearsal puts them just on the quiet side at hover thrust; the hanging measurement puts them just on the other (loop gain 1.2).
- **The tested model cases have additional gain tolerance.** It is quiet at twice the gain, as on the hanging vehicle. At three times it starts to work the gimbal at 7 Hz, which is the filter's own phase lag, a different limit from the stack's reaction.
- **The one-at-a-time cases in this study stayed quiet**: twice the reaction, half the servo damping, a lower resonance and 40 ms more delay change nothing visible.

The simulated floor is too stiff to rock, so the rehearsal does not reproduce the shake of the standing vehicle; it reproduces the same mechanism in the air.

## 9. Limits of this result

The gain and filter changes were applied together; their separate contributions were not measured. Fits used the same sweeps they were compared against and have substantial error. They need independent validation, particularly with thrust, voltage changes and actual ring-angle measurement. The floor peak remains an inferred support mode. Gazebo's placeholder component masses do not represent the measured stack reaction.

This report demonstrates suppression in its listed conditions. It does not establish free-flight disturbance recovery, bias rejection, or a robust gain margin. See the subsequent [filter comparison](gimbal_filter_tradeoff.md), [hover](first_hover_attempt.md), and [current assessment](../CONTROL_DEVELOPMENT.md).

## 10. Records and how to repeat

| Record | Place (on the laptop; `logs/` and `out/` are not in Git) |
|---|---|
| The run with the shake | `logs/pi/20261006_140843_tilt_armed2/controller.csv` |
| Sweeps, standing | `logs/pi/20261006_2332_gimbal_sweep_standing/sweep_inner.csv`, `sweep_outer.csv` |
| Sweeps, hanging | `logs/pi/20261006_2345_gimbal_sweep_hanging/`, `logs/pi/20261007_0013_gimbal_sweep_hanging_outer25/` |
| Closed loop with the new gains | `logs/pi/20261006_145539_hang_closed_loop/`, `20261006_151058_hang_gain_x2/`, `20261006_150750_hang_lean_kill/`, `20261006_151646_floor_quiet_kill/` |
| PX4's logs of the same runs | `logs/px4/px4_048` to `px4_051` |
| Bench sweeps of the servos, August | `tvc-data/gimbal/runs/chirp_*_gimbal/session_2026-08-13_053707` (outside this repository) |

Run folders named by `vehicle.launch.py` carry the Pi's clock, which is in UTC, nine hours behind local time; the sweep folders were named by hand in local time. The times in this document are local.

```bash
# Analyze a recorded sweep on the laptop
python tools/analysis/gimbal_response.py logs/pi/<run>/sweep_inner.csv --ring inner --plot out/sweep_inner.png

# The rehearsal study of section 8.2
python tools/sim/stack_reaction.py --plot out/stack_reaction.png
```

## 11. Experiment chronology

| Time | Step | Result |
|---|---|---|
| 10-06 23:09 | First clean armed run of the controller, standing | Limit cycle at 12.7 Hz. The tip-over stop worked when the team leaned the vehicle past 45 degrees |
| 23:15 | Log read: onset, frequency, phase; controller gain computed; August bench data found in `tvc-data` | Hypothesis: stack reaction through the servo resonance. A one-axis model with a guessed J says the old gains are unstable in most cases |
| 23:28 | `bench_command` sweep and `gimbal_response.py` written, checked on a synthetic sweep, deployed | |
| 23:32 | Sweeps standing | Response 6 at 11 to 13 Hz, phase zero: loop gain 1.4 to 3.4. Leg peak at 8.5 Hz. Slip: one arm command went unanswered (fixed later: `px4_command` repeats until acknowledged) |
| 23:40 | Gains lowered, 3.5 Hz low-pass added, deployed | 90 laptop tests pass |
| 23:51 | Sweeps hanging | J / I 0.020, servo 12.3 Hz. The reaction is there without the legs |
| 23:56 | Closed loop hanging | Quiet |
| 10-07 00:08 | Hand leans hanging | Stack opposes the lean, no oscillation |
| 00:11 | Rate gains doubled, hanging | Still quiet |
| 00:12 | Outer ring swept again at ±2.5 degrees | Usable fit: J / I 0.021, 10.3 Hz |
| 00:17 | Closed loop standing | Quiet: rates at the pre-arm level |
| 00:40 | Reaction and servo resonance put into the rehearsal's plant; study of section 8.2 | Mechanism reproduced; new gains quiet up to twice their value. 93 laptop tests pass |

Mistakes made along the way and what changed because of them are in the [lessons table](../bringup_log.md#lessons). The one that matters most for method: the servo's resonance had been measured on the bench two months earlier and the moving mass was known to the team, and neither was in the model the gains were tuned on.
