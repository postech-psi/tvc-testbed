# Gimbal filtering: model estimates and hanging comparisons

Date: 2026-10-07, 02:45 to 03:10. Vehicle hanging on one string, propellers on, half the weight in thrust.
Session history: [bring-up log](../bringup_log.md). Background: [gimbal shake](gimbal_shake.md). This report owns the dated experiment; [controller development](../CONTROL_DEVELOPMENT.md) owns the design recommendations.

## 1. Result and scope

The filter adds phase lag, and the recorded hanging responses were weakly damped. However, **these runs do not isolate the effect of cutoff**: the pushes excited different rings at different amplitudes, with saturation and different supply conditions. Damping ratios of 0.03 and 0.06 describe the two records; they do not prove that raising cutoff doubles damping.

The team retained 3.5 Hz lateral and 5 Hz roll filtering for the subsequent flight. This was a provisional decision, not a demonstrated optimum. The corrected roll loop was quiet with and without its filter at half-weight thrust; higher-thrust necessity remains unresolved.

## 2. The question

The team, after the hanging runs of 02:00 to 02:20: "i think 3.5hz is too strict isn't it i need find middle ground", and: "in the air we can perform better isntit".

## 3. Desk study

**Historical calculation, not independently reproduced in this review.** The scratch scripts were not archived. Recreate the discrete full loop and uncertainty analysis before using these margins to choose gains.

**Method.** The loop is opened at the ring command, with the rate loop and the angle loop together:

    L(s) = F(s) (kp_rate + ki_rate / s) (1 + kp_angle / s) G(s) (1 + J s^2 / (T L)) / s

F is the low-pass, G the servo with its load and 40 ms of delay, J the motor stack's reaction inertia, T the thrust and L the lever arm (values in `vehicle.yaml`, fitted on 2026-10-06). At the resonance the model is replaced by the measured response from ring command to body rate (sweeps `20261006_2332_gimbal_sweep_standing` and `20261006_2345_gimbal_sweep_hanging`, propellers off), scaled by the allocation's gain at the thrust named. The worse ring of the two is given.

| kp_rate, ki_rate, low-pass | Crossover | Phase margin | Loop gain at the resonance: hanging, 5 N | floor, 5 N | floor, half the weight |
|---|---|---|---|---|---|
| 4.0, 4.8, 3.5 Hz (in use) | 0.70 Hz | 25 deg | 0.15 | 0.74 | 0.64 |
| 4.0, 4.8, 4 Hz | 0.70 | 27 | 0.20 | 0.96 | 0.83 |
| 4.0, 4.8, 5 Hz | 0.70 | 30 | 0.29 | 1.44 | 1.26 |
| 4.0, 1.2, 3.5 Hz | 0.67 | 37 | 0.15 | 0.74 | 0.64 |
| 5.0, 1.5, 5 Hz | 0.82 | 41 | 0.37 | 1.81 | 1.57 |
| 6.0, 1.8, 6 Hz (candidate in this model scan) | 0.97 | 41 | 0.59 | 2.94 | 2.55 |
| 7.0, 10, none (until 2026-10-06; it shook) | 1.16 | | 2.6 | 7.4 | 6.4 |

The filter's own lag: 24 degrees at 1 Hz and about 50 at 2 Hz for 3.5 Hz; 16 and 34 for 5 Hz.

**Interpretation of the model scan.**

- In this calculation the floor response was the restrictive condition. With 5 Hz, calculated gain around the floor peak exceeds one at low commanded thrust, indicating a risk that requires phase and uncertainty analysis.
- The candidate crossover rose from 0.70 to 0.97 Hz in the fitted model. This does not establish achievable flight bandwidth. The former disturbance-angle column is removed because its frequency/definition was not recorded; it must not be interpreted as the steady error of an unsaturated integral loop.
- The phase margin at the crossover depends more on the integral gain than on the filter: ki_rate 4.8 to 1.2 gives 12 degrees, the filter from 3.5 to 5 Hz gives 5.
- This table judges the filter at the crossover (0.7 Hz). The filter has more lag at 2 Hz, but the experiment below cannot isolate the resulting change in damping.

**Limits.** The floor columns come from sweeps with the propellers off and ignore the phase: a gain above one is a risk, not a certainty. The model has no string. The integrators are frozen below 0.9 of the weight (`flight.yaml`, `integrate_fraction`), so no hanging run at half the weight shows what ki_rate does.

## 4. Experiment: a push while hanging

Both runs: hanging from the top on one string, at least 1 m clear, `vertical:=fraction thrust_fraction:=0.5 hold_s:=15`, motor cap 0.6, gains 1.6 / 4.0 / 4.8. A team member pushed the vehicle once during the hold.

![Push while hanging](../figures/thrust_push_hanging.png)

| | Low-pass 3.5 Hz | Low-pass 5 Hz |
|---|---|---|
| Run (Pi folder) | `20261006_175435_hang_050_push`, armed 02:54:48 | `20261006_175613_hang_050_push_lp5`, armed 02:56:26 |
| Push: peak body rate, axis | 89 deg/s about y (inner ring) | 67 deg/s about x (outer ring) |
| Tilt, peak | 9.9 deg | 8.3 deg |
| Rocking after the push | 1.92 Hz | 2.00 Hz |
| Decay | 0.37 per second | 0.74 per second |
| Damping ratio | 0.03 | 0.06 |
| Ring of the pushed axis | at both limits for 3 s | at both limits at first |
| Rate about the thrust axis, peak | 18 deg/s | 17 deg/s |
| Battery in the hold | 12.15 V, 9.1 A | 12.04 V, 8.9 A |

Frequency and decay are a least-squares fit of a decaying sine to the body rate over the five seconds after the push's peak (fit error about 9 deg/s rms: the early part, with the ring at its limits, is not a clean decay).

**Interpretation.** The string changes rotational dynamics, and this response is not a free-flight plant measurement. The recorded rate/command ratio of 3.9–5.1 (deg/s)/degree exceeded the simple free-body estimate of 1.3. A free decay under feedback, with hidden string states and no measured ring angle, does not directly identify an open-loop frequency response. The earlier claim of a measured three-to-fourfold plant gain is therefore withdrawn.

Less filter lag could improve damping; this pair of tests does not establish that causal effect. A matched same-axis experiment with repeatable excitation and unsaturated motion is required.

**Limits.** One run per setting. The pushes differ in size and axis, and the two rings have different servos (12.3 Hz with damping 0.13, 10.3 Hz with 0.40). The ring was at its limits at the start of both decays. Run 1 had one gap of 344 ms between states.

**Later the same night, at 0.8 of the weight** (`20261006_182444_hang_080_push_twist`, low-pass 3.5 Hz): a push of 46 deg/s about x left a rocking at 1.52 Hz with a decay of 0.85 per second, a damping ratio of 0.09, The changed thrust changes both control authority and support dynamics; the smaller, different-axis push also confounds comparison. Gimbal saturation was brief (about 0.3% of the hold), rather than absent.

## 5. The roll loop's low-pass

The roll rate loop has its own low-pass at 5 Hz (`roll.command_lowpass_hz`), put in when a 30 Hz oscillation appeared strapped down at 0.8 and 1.0 of the weight with the roll sign still wrong (`first_thrust_tests.md`, section 6). Hanging at half the weight with the corrected sign:

| Run | Roll low-pass | Rate about the thrust axis in the hold (rms) | Motor split A minus B (std) |
|---|---|---|---|
| `170303_hang_thrust_050_fixed` | 5 Hz | 1.4 deg/s | 0.0060 |
| `170404_hang_thrust_050_film` | 5 Hz | 1.9 | 0.0074 |
| `171822_hang_thrust_050_no_roll_lp` | off | 1.6 | 0.0069 |
| `180205_hang_050_twist_roll_nolp` | off | 1.3 | 0.0053 |
| `180303_hang_050_twist_roll_lp5b` | 5 Hz | 1.7 | 0.0068 |

From PX4's 400 Hz gyro (`px4_065` to `px4_067`) there is no line near 30 Hz without the filter. The last two runs were meant to include a twist by hand about the string; the record shows none (largest rate about the thrust axis 9 deg/s), so they are two more quiet holds. Not shown: the same at 0.8 and 1.0 of the weight, and strapped down, where the 30 Hz was seen. The team dropped the strapped test ("i guess wedont need ground test"), so whether the 30 Hz was the wrong sign stays an inference; the low-pass stays in as the cautious choice.

## 6. Historical decision and remaining evidence

The team chose 3.5 Hz lateral and 5 Hz roll for the first flight. No switched floor/air profile was implemented. Lower integral gain and higher cutoff were model candidates, not selected or verified flight settings.

These records leave free-flight damping, matched same-axis cutoff response, loaded resonance, and higher-thrust roll-filter necessity unresolved. The rate integrators were frozen in the half-weight tests. The later roll-twist test did show rate damping at half weight; it is recorded in the [session ledger](../bringup_log.md), so it is no longer an unperformed test.

Current priorities and test gates are maintained in the [bring-up log](../bringup_log.md#open-items) and [test plan](../FLIGHT_TEST.md#3-test-progression).

## 8. Records

| Record | Place (on the laptop; not in Git) |
|---|---|
| Run folders | `logs/pi/20261006_175435_hang_050_push`, `..._175613_hang_050_push_lp5`, `..._180205_hang_050_twist_roll_nolp`, `..._180303_hang_050_twist_roll_lp5b`; `..._180051_hang_050_twist_roll_lp5` is a start that PX4 refused to arm (nothing moved) |
| Sweeps used in the desk study | `logs/pi/20261006_2332_gimbal_sweep_standing`, `20261006_2345_gimbal_sweep_hanging` |
| PX4's logs of these runs | `logs/px4/px4_069` to `px4_072` |
