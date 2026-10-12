# The first tests with thrust: trials, errors and what they showed

Report of 2026-10-07, 01:03–02:08 local time. This file owns the run-by-run evidence, including failed trials and corrected explanations. Session decisions are in the [bring-up log](../bringup_log.md); the preceding props-off investigation is in [gimbal_shake.md](gimbal_shake.md).

No flight was made. Every run here was either held down (by a hand, then by straps) or hanging from one string.

## 1. Summary

| Finding | Evidence | State |
|---|---|---|
| The attitude loop is quiet with the propellers turning | Gimbal command above 6 Hz under 0.05 degrees at 0.5, 0.8 and 1.0 of the weight, strapped; under 0.02 degrees hanging | Verified held down and hanging at half the weight |
| The roll torque had the wrong sign in the software | Hanging on a string the vehicle spun up to 741 deg/s and touched a wall. Before the contact the body's torque was -0.83 to -0.98 times what the software expected | Corrected, and verified open-loop and closed-loop on the hanging vehicle |
| A 30 Hz rotation about the thrust axis when strapped down | 21.6 deg/s rms at the full weight; gone with a 5 Hz low-pass on the roll loop | Most likely the wrong sign working against the straps. Not re-tested with the right sign |
| The barometer reads 0.25 to 0.4 m high when the propellers turn | Height estimate of a vehicle standing on the floor, three thrust levels | Measured on the floor only |
| Commanded weight thrust drew about 19.5 A | 19.7 and 19.1 A at the full weight, 11.3 to 11.4 V | Measured strapped |
| The Pi's 5 V supply held with the motors running | `get_throttled` stayed `0x0` through all strapped runs | It was flagged again later, during a launch without thrust |

Mistakes made on the way, each with what changed: section 9.

## 2. The runs in order

All times local. "Pi folder" is the run's folder under `logs/pi/`, named with the Pi's clock (UTC).

| Time | Pi folder | Condition | Outcome |
|---|---|---|---|
| 01:04 | `20261006_160403_held_050` | Held by hand, 0.5 of the weight | **Arming refused**: "Emergency battery level" (section 3). Nothing moved |
| 01:08 | `20261006_160814_held_050` | Held by hand, 0.5 | Ran to its end. First thrust. The hand was learned of afterwards (section 4) |
| 01:17 | `20261006_161736_held_050_strapped` | Strapped, 0.5 | Clean reference |
| 01:19 | `20261006_161849_held_080_strapped` | Strapped, 0.8 | 30 Hz rotation about the thrust axis appears |
| 01:21 | `20261006_162128_held_100_strapped` | Strapped, 1.0, 8 s | 30 Hz rotation strong; gimbal drifts toward its limit |
| 01:28 | `20261006_162826_held_080_roll_lp` | Strapped, 0.8, roll low-pass | 30 Hz gone |
| 01:29 | `20261006_162927_held_100_roll_lp` | Strapped, 1.0, 6 s, roll low-pass | 30 Hz gone |
| 01:45 | `20261006_164500_hang_thrust_050` | Hanging on one string, 0.5 | **Spin to 741 deg/s, wall contact** (section 7) |
| 02:02 | `20261006_170147_roll_direction` | Hanging, disarmed, one motor at a time | Direction check passes with the corrected sign |
| 02:03 | `20261006_170303_hang_thrust_050_fixed` | Hanging, 0.5, corrected sign | Damps body-z rotation |
| 02:04 | `20261006_170404_hang_thrust_050_film` | Hanging, 0.5, 10 s | Holds its heading; filmed by the team |
| 02:07 | `20261006_170651_roll_direction_film` | Hanging, disarmed, one motor at a time | Repeated for the film |

Common to the armed runs: `vehicle.launch.py` with `vertical:=fraction` (a fixed fraction of the weight in thrust, no height loop), `motors_enabled:=true`, a cap on the motor commands (`motor_limit` 0.6 to 0.9); sequence 2 s at idle, 3 s ramp, the hold, 3 s down, disarm. Before each: the processes on the Pi listed (one bridge, one controller), PX4's checks, the transmitter, the kill switch, the battery.

## 3. Trial 1: PX4 refuses to arm with a freshly charged pack

- **What happened.** The first arm command was answered "temporarily rejected". PX4's boot log said "Emergency battery level", with the pack at 12.3 V.
- **Cause.** The Pixhawk stayed powered through its USB cable while the battery was off for charging. PX4 estimates the charge left by counting the charge drawn against `BAT1_CAPACITY` (2200 mAh), and it kept the count of the old pack: about 1900 mAh drawn, so "empty".
- **The same mechanism had caused the beep half an hour earlier**: 1889 mAh counted after 1.4 h of standing powered at 1.3 A, 14 % left, under the 15 % warning line, at 11.27 V.
- **Fix.** Reboot the Pixhawk after a battery change if USB stayed connected. After the reboot: 14 mAh drawn, 84 % left.
- **Kept for later.** `px4_status` does not print PX4's battery warning level; the reason for a refused arming had to be read from the PX4 shell over USB.

## 4. Trial 2: the first thrust, held by a hand

- **What happened.** The run at half the weight went through. Afterwards the team wrote that the vehicle had been held down by hand, not fixed to the floor.
- **Cause.** The assistant had asked for four things in one list ("propellers on, fixed to the floor, transmitter on, everyone clear") and took "all safe" as the answer to all of them.
- **Effect on the data.** The record of that run has bursts of rotation about the thrust axis at about 30 Hz and slow attitude changes of a few tenths of a degree. Strapped at the same thrust the rate about the thrust axis is 0.48 deg/s rms, and 0.10 deg/s before arming against 0.4 with the hand on it. The hand run is not used for any figure below.
- **Since.** Before a run with the propellers on, the question "how is it held" is asked alone and answered in words. Subsequent planned restraints and permission are governed by the [test plan](../FLIGHT_TEST.md), not this historical hand-held run.

## 5. Strapped down at 0.5, 0.8 and 1.0 of the weight

![Strapped runs](../figures/thrust_strapped.png)

| | 0.5 | 0.8 | 1.0 |
|---|---|---|---|
| Thrust asked | 5.75 N | 9.21 N | 11.51 N |
| Motor commands A, B | 0.438, 0.432 | 0.636, 0.616 | 0.752, 0.725 |
| Battery in the hold | 11.85 V, 8.6 A | 11.63 V, 14.1 A | 11.43 V, 19.7 A |
| Height estimate, on the floor, end of the hold | +0.31 m | +0.27 m | +0.28 m (+0.37 m in the repeat) |
| Gimbal command above 6 Hz, inner and outer | 0.014, 0.017 degrees | 0.011, 0.018 | 0.011, 0.041 |
| Lateral body rates, rms | 0.63, 0.41 deg/s | 1.68, 2.29 | 3.48, 2.66 |
| Pi `get_throttled` | `0x0` | `0x0` | `0x0` |

Reading:

- **The gimbal does not shake with thrust.** The change of 2026-10-06 (lower gains and a 3.5 Hz low-pass on the lateral loop) holds with the propellers turning.
- **The drift of the inner ring at the full weight** (-3.1 to -6.0 degrees in 7 s, limit -6.46) is the rate integrator, which runs above 0.9 of the weight, charging against a body the straps will not let move. The support creates an error the body cannot remove. This exposes the need to bound integration and test unwinding/transition; it does not show that the integral behavior will be satisfactory in flight.
- **The barometer.** The estimate climbs by about 0.3 m whenever the propellers turn and is still creeping after 10 s. It is not proportional to the thrust. For the flight: with this error the rehearsal flies at 0.29 m for a target of 0.5 m and at 0.58 m for 0.8 m. What the error does once the vehicle has left the floor is not measured.
- **Current.** 19.7 A at commanded weight thrust. Simple capacity/current arithmetic gives about five minutes to 20% charge, excluding sag, usable capacity, idle consumption and thrust-map error; endurance was not measured.

## 6. A rotation at 30 Hz about the thrust axis, and a wrong explanation

![Spectra of the rate about the thrust axis](../figures/thrust_roll_30hz.png)

*From PX4's own log of the angular velocity at 400 Hz, so the line is not an artefact of the Pi's 100 Hz samples.*

**Observation.** Strapped at 0.8 and 1.0 of the weight the body rotates back and forth about the thrust axis: 7.6 and 23.6 deg/s rms, a line at 29 to 32 Hz, peaks of 57 deg/s. At 32 Hz that is an angle of 0.05 degrees; the team saw nothing ("i didnt see visible movement"). The line does not move with the propellers' speed, whose own lines go from 105 to 148 Hz.

**First explanation (wrong).** The assistant took it for a structural vibration that the roll loop merely passed on to the motors, on this argument: the loop's torque command at 32 Hz, through the model's 0.1 s motor lag, is far too small to turn the body that much.

**Test.** A second-order low-pass at 5 Hz on the roll rate loop's output (`roll.command_lowpass_hz`). Result: 0.9 deg/s rms at both thrust levels, the motor-command jitter down from 0.060 to 0.0007.

**What the test showed.** Suppressing the command response strongly implicates a closed-loop contribution. It does not, by itself, identify the mechanical or motor torque path. The argument against that rested on the model, and the model was wrong about the roll channel in a way nobody had looked for yet (section 7).

**Interpretation after the sign correction.** With the roll torque's sign reversed (section 7) the loop pushes the body the wrong way; strapped, the vehicle cannot spin, and the loop oscillates against the straps' stiffness instead. This fits, but it has not been tested: the strapped run has not been repeated with the corrected sign, with and without the filter. The team retained 5 Hz at that time. Current candidate choices and test gates are in the controller review and test plan.

## 7. Hanging on one string: the spin

**Why the test was made.** The team asked whether the vehicle would rotate about its thrust axis in flight. The strapped runs could not tell, because the straps take any torque. The assistant proposed hanging the vehicle from one string at half the weight, so that the body is free about the thrust axis.

**What happened.** Two seconds after arming the loops came on. Within another two seconds the vehicle was turning at 685 deg/s. It touched the wall, went on spinning in both directions, and the run ended by its own timer after 12 s. Nobody was hurt and the team found no damage.

![The spin](../figures/thrust_roll_spin.png)

**Separating the wall.** The first contact is the jump from 735 to 513 deg/s at 2.1 s after the loops came on, visible in the Pi's record and in PX4's. Everything before it is free rotation: tilt under 4 degrees, lateral rates under 50 deg/s. Only that part is analysed.

**The free part.** "Expected" is the torque the software's model gives for the motor commands PX4 logged; "on the body" is the inertia about the thrust axis (0.00609 kg·m²) times the measured angular acceleration.

| Time after the loops came on | Motor commands A, B | Torque expected | Torque on the body | Rate about +z |
|---|---|---|---|---|
| 0.0 s | 0.390, 0.387 | 0.000 N·m | -0.004 N·m | +2 deg/s |
| 0.2 s | 0.425, 0.363 | -0.009 | +0.009 | +22 |
| 0.3 s | 0.459, 0.333 | -0.018 | +0.023 | +42 |
| 0.4 s | 0.503, 0.287 | -0.031 | +0.028 | +61 |
| 0.5 s | 0.559, 0.209 | -0.050 | +0.047 | +101 |
| 0.6 s | 0.630, 0.045 | -0.075 | +0.073 | +163 |
| 1.0 s | at the limit of the split | -0.077 | +0.055 | +390 |
| 1.5 s | at the limit | -0.077 | +0.043 | +607 |

- Over the first 0.6 s, before the split between the motors saturates: torque on the body = -0.83 × expected + 0.009 N·m with no lag assumed, -0.98 × expected with a lag of 60 ms; R² 0.94 either way.
- The rate grew as exp(5.4 t). A rate loop of gain 6 with its sign reversed grows as exp(6 t).
- After saturation the torque on the body falls from 0.07 to 0.04 N·m as the spin builds: drag of the air on the body and of the string.
- The constant 0.009 N·m is the imbalance of the propeller pair at equal commands.

**Conclusion.** The size of the torque model is right to about 10 to 20 %. Its sign is wrong. The control law did what it should (positive rate, negative torque command); the vehicle answered a negative command by turning positive, and the loop fed the spin.

## 8. Cause, fix and verification

**Cause.** The torque coefficients in `settings/vehicle.yaml` (`thrust_torque_surface.torque_nm`) are a fit to thrust-stand data. The plant model and the controller both read them as the torque on the vehicle's body about body +z. The fit's sign was opposite to observed body torque. The stand's original sign convention was not documented, so the reason for that mismatch is inferred. Because every simulation used the same fit on both sides of the loop, none could show the error. The physical direction of the propellers had been an open item since 2026-10-04.

**Fix.** The coefficients are negated (the stand's values are kept in a comment), so the fit now means the torque on the body about +z: motor A, the upper propeller, running faster turns the body positive about +z, counter-clockwise seen from above. Two tests pin this to the measurement (`tests/test_simulation.py`, `RollDirection`).

**Verification, open-loop.** Hanging, disarmed, PX4's actuator test: one motor at 1200 µs for 2 s.

| Motor | Rate about +z | Turned, seen from above |
|---|---|---|
| A alone | up to +290 deg/s | counter-clockwise |
| B alone | up to -333 deg/s | clockwise |

One motor alone turns the hanging vehicle at almost one turn per second within two seconds.

**Verification, closed-loop.** The hanging run at half the weight, twice.

![After the correction](../figures/thrust_roll_fixed.png)

| | Wrong sign | Corrected, 6 s hold | Corrected, 10 s hold |
|---|---|---|---|
| Rate about the thrust axis in the hold | 300 to 680 deg/s | 1.4 deg/s rms | 1.9 deg/s rms |
| Peak while armed | 741 deg/s | 16.6 deg/s | 15.3 deg/s |
| Motor commands A, B | 0.69, 0.01 | 0.445, 0.427 | 0.442, 0.429 |
| Gimbal at a limit | 44 % of the time | never | never |
| Tilt | up to 8.5 degrees | 2.6 degrees | 2.7 degrees |

**The gimbal in these runs.** This was the first time the attitude loop worked with real thrust on a body free to rotate.

![Hanging closed loop](../figures/thrust_hanging_closed_loop.png)

- The rings moved with a standard deviation of 0.55 degrees (inner) and 0.40 degrees (outer), at 0.7 to 2.2 Hz, the frequencies of the vehicle swinging on its string; above 6 Hz 0.02 degrees.
- 77 % and 69 % of that motion is a fixed multiple of the attitude error and the body rate about the matching axis, which is the controller's law at work; the rest is the low-pass and the roll coupling.
- The swing set off when the thrust came on dies down during the run: the attitude error oscillates by about 1 degree in the first seconds and by about 0.3 degrees at the end.
- The tilt stayed between 2.0 and 3.4 degrees. Its mean of 2.7 degrees reflects the supported equilibrium; it does not verify the configured CG trim or prove zero attitude error. String torque and thrust alignment are not separated in these runs.
- This shows the loop acting in the right direction and staying bounded. It does not show that the vehicle would hold itself up: the string carried half the weight and the pendulum is stable by itself.

## 9. Mistakes, and what changed

| Mistake | Why it happened | Since |
|---|---|---|
| The roll torque's direction was never checked on the vehicle before a loop was closed on it | It was an open item, and the strapped runs "worked" | Every channel's direction is seen in an open-loop test before its loop runs on a free axis. See the independent-direction gate in [stage 1](../FLIGHT_TEST.md#stage-1-controlled-thrust-and-representative-response) |
| A test with a free axis was proposed and started without that check | The question at hand was the imbalance, not the sign; the assistant reasoned from the model | The same rule; and a new kind of test starts with the question "what has never been observed on this axis" |
| The 30 Hz rotation was explained away with the model, then "fixed" with a filter and reported as done | The argument used the model's motor lag as if it were measured | A loop that reacts to a signal is suspected of making it until a test says otherwise. A filter that removes a symptom is reported as that |
| The vehicle was held by a hand in the first run with thrust | One question covering four conditions, one vague answer | The restraint is asked about separately and answered in words |
| The space was too small for a free test | "All clear" was accepted for a vehicle that could turn and swing | A distance is asked for |
| Nothing ends a run when the vehicle spins | The three stops are a person, 45 degrees of tilt, a lost link | Put to the team as a question: a fourth stop on the rate about the thrust axis |
| PX4 refused to arm after the battery change | The charge count survives on USB power | Reboot the Pixhawk after a battery change with USB connected |

## 10. Scope and subsequent work

These runs established the corrected body-torque sign and quiet supported operation in the listed conditions. They did not validate free-flight bias rejection, the support transition, loaded actuator margins or independent airborne height accuracy. The 5 Hz roll filter was added before the sign correction, so suppression of the strapped oscillation did not prove the filter was necessary with the right sign.

Later push/filter comparisons are in [gimbal_filter_tradeoff.md](gimbal_filter_tradeoff.md); the free-flight outcome is in [first_hover_attempt.md](first_hover_attempt.md). Current open work is maintained only in the [bring-up log](../bringup_log.md#open-items).

## 11. Records and analysis

| Record | Place (on the laptop; not in Git) |
|---|---|
| The Pi's run folders (controller log at 100 Hz, rosbag, events) | `logs/pi/`, names in section 2 |
| PX4's logs (angular velocity at 400 Hz, motor commands) | `logs/px4/px4_058` to `px4_067` (`px4_064` the spin, `px4_065` and `px4_066` the two corrected hanging runs, `px4_067` the hanging run without the roll low-pass; the disarmed direction checks have no PX4 log) |
| Summary plots per run | `out/held_*.png` |

```bash
python tools/analysis/flight_report.py logs/pi/RUN/controller.csv --plot out/run.png
```

The historical input levels and conditions above identify the experiment; they are not authorization or a default recipe for another powered run. Use the [test plan and run card](../FLIGHT_TEST.md) and the same-session rules in [AGENTS.md](../../AGENTS.md).
