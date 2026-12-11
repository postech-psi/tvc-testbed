# Flight session 2026-12-04: tests, effect of the lifted limits, PI against PI+ESO

**Recovery update, 2026-12-09:** native ULogs now cover all seven powered attempts, including 17:34. See the [reanalysis](flight_reanalysis_20261209.md) for source coverage, command gaps and the measured crash sequence. The following text preserves the earlier review's evidence and interpretation; the original reason for the missing Pi tail was not independently established.

Offline review, 2026-12-04 evening. It uses the Pi `controller.csv` files (100 Hz) for 11-29, 12-03
and 12-04, with `run.txt` for the settings, and the ground records (`logs/ground/`, 20 Hz). The 17:34
flight is only in the ground record, because the Pi lost power before its CSV reached it. Nothing was
commanded. Scripts were scratch analyses; the metric definitions are below so they can be repeated.

Definitions: airborne means armed, height > 0.25 m and thrust > 5 N. Hover means airborne with
ALT HOLD active and LAND off. Ring activity is the RMS of the commanded ring angle rate in hover,
a measure of gimbal chatter. GPS error is the distance to the GPS HOLD target outside position tests.

## 1. Every run and test of the day

| Ground record | Pi run (controller, gains, preset) | What was done | Result |
|---|---|---|---|
| 17:02:13 | 17:01:46 `pi` `fast_plus`, **Props-off bench preset: `motors_enabled: false`, `motor_limit` 0.2** | ARM, GPS HOLD ON, throttle up | **Motors never ran**: battery current at most 0.6 A over the whole run. The 0.6 m height is estimate drift, not flight. Kill switch |
| 17:03:48 | same | ARM, GPS HOLD ON, throttle 0.94 | Motors held at the disarmed pulse. Kill switch |
| 17:05:30 | same | ARM, GPS HOLD ON twice, throttle pulses to 1.00, right-stick checks | Motors held. Kill switch |
| 17:08:51 | 17:08:28 `pi` `fast_plus`, flight preset, `motor_limit` 1.0 | ALT HOLD 0.8 m selected on the floor; automatic LAND `flight time low` after 5 s; seven ALT HOLD requests refused (throttle at bottom); ALT HOLD 0.8 m again; operator LAND | Lift-off upset 15.2°, thrust 17.8 N, 1.9 m/s climb. LAND drift 0.3 → 1.3 m |
| 17:11:10 | same | ALT HOLD 0.8 m (two refusals first) | Automatic LAND `flight time low` after 2 s. Kill switch |
| 17:11:48 | same | ALT HOLD 0.8 m, then 1.4 m | Automatic LAND (`flight time low`, then `battery critical`) at 0.6 s and 0.7 s. LAND drift 0.1 → 1.7 m |
| 17:28:25 | 17:28:11 `pi_eso` `fast_plus`, `motor_limit` 1.0, new pack 12.29 V | ALT HOLD 0.8 m; `forward_2m_ff`; `right_2m_ff`; targets 1.0, 1.2, 1.4 m; `alt_step` (refused twice, run at 1.4 m); operator LAND; after touchdown throttle 1.00 by mistake | Tests below. LAND drift 0.4 → 8.8 m. Fall from 0.88 m after the mistaken climb |
| 17:32:36 | same | ALT HOLD 0.8 m | Automatic LAND `battery critical` after 9 s. LAND drift 0.9 m |
| 17:33:24 | same | ALT HOLD 0.8 m | Automatic LAND `battery critical` after 4 s. LAND drift 3.9 → 10.2 m |
| 17:34:18 | same (not in the Pi CSV) | ALT HOLD 1.0 m on the floor, target 1.2 m | Lift-off upset 14°, inner ring at −15.13°, automatic LAND, 24 m runaway, tip-over stop at 47°. [Crash review](../bringup_log.md#2026-12-04-afternoon-flights-and-the-1734-runaway-crash) |

Programmed tests (17:28, `pi_eso`):

| Test | Duration | Result |
|---|---|---|
| `forward_2m_ff` (2 m out and back, feedforward) | 24.0 s, completed | Error to the moving target RMS 0.44 m, max 0.74 m; 0.35 m 5 s after the end. Tilt ≤ 3.0° |
| `right_2m_ff` | 24.0 s, completed | RMS 0.35 m, max 0.53 m; 0.05 m 5 s after |
| `alt_step` 0.5 m down and back from 1.4 m | 7.0 s, completed | Reached 0.89 m (target 0.9) and returned to 1.38 m; horizontal error ≤ 0.63 m |
| ALT HOLD target steps 0.8→1.0→1.2→1.4 m | — | Within 5 cm in 0.4–0.5 s, overshoot ≤ 0.01 m, peak climb 0.5–1.2 m/s |
| LEAN 5° | never sent | The station only enables it with GPS HOLD off; GPS HOLD was on in every flight |

Automatic LAND triggered seven times (three `flight time low`, four `battery critical`). It was removed
for battery warnings the same evening ([record](../bringup_log.md#2026-12-04-battery-warnings-no-longer-start-land)).

## 2. What changed since 11-29 ("limits lifted")

The 11-29 flights ran the build deployed 11-29 15:16. The 11-29 evening change, first flown 12-03, removed:

| Item | 11-29 flights | 12-03/12-04 flights |
|---|---|---|
| Motor cap | 0.9 | 1.0 |
| ALT HOLD climb/descent | 0.25 m/s climb limit | none of its own (`vz_max` 2 m/s); thrust slew only in the first 1 s |
| GPS HOLD return speed / tilt-target rate | 0.5 m/s / 3°/s | none / none (tilt target still 8°) |
| ESO limits | angular 3 rad/s², horizontal 0.8 m/s² (≈4.7°) | 5 rad/s², 1.4 m/s² (≈8°) |
| Gains used | `sim_tuned` 3.0/9/7.2 | `fast_plus` 2.25/9/4.8 |

The gains changed together with the limits, so differences in the attitude loop cannot be assigned
to the limits alone.

### Lift-off

| | 11-29 (ALT HOLD lift-offs, n = 8) | 12-03/12-04 (n = 6, plus 17:34) |
|---|---|---|
| Peak climb rate | 0.20–0.29 m/s | 1.4–1.9 m/s |
| Peak motor command | 0.79–0.89 | 0.96–1.00 |
| Peak thrust | 12.4–14.8 N | 16.5–17.8 N (the calibrated maximum) |
| Largest tilt within 2 s | 2.0–8.3°, median about 3.5° | 6.3–15.2°, median about 8°; 17:34 14° |

This is the clearest effect of lifting the limits. Selecting ALT HOLD on the floor now asks for the full
0.8–1.0 m height error at up to 2 m/s, so thrust jumps to the maximum and the vehicle leaves the floor
fast with the rings near 0° instead of at the hover trim. On 11-29 the 0.25 m/s limit made the same
selection a slow climb.

### Hover, GPS HOLD, LAND

| | 11-29 | 12-03 | 12-04 |
|---|---|---|---|
| Hover tilt median / p95 | 1.6–3.9° / 3.1–6.9° | 3.2° / 4.5° | 1.7–1.9° / 3.3–6.8° |
| Height error RMS | 0.02–0.09 m (0.2–0.4 m in short end segments) | 0.06 m | 0.07–0.09 m |
| Hover motor command | 0.74–0.80 | 0.76 | 0.76–0.79 |
| Motor reserve above hover | 0.10–0.16 (cap 0.9) | 0.24 | 0.21–0.24 |
| GPS error median | 0.22–0.43 m | 0.38 m | 0.20–0.44 m |
| Error growth during LAND | none (0.2–0.5 m) | — | 0.3–1.6 m (`pi`), 0–8.4 m (`pi_eso`) |
| Inner ring hover trim | −3.2 to −3.9° | −3.4° | −4.5 to −6.0° |

Steady hover and the GPS median did not change measurably. The extra motor reserve is real but was spent
at every lift-off. LAND drift is new on 12-04 and appears with both controllers, together with a
1.5–2.5° shift of the inner trim between 12-03 and 12-04. That shift is physical (gimbal not following,
CG or battery position), because it appears with both controllers and under the same software as 12-03.

## 3. `pi` against `pi_eso`

Same-day pairs only: 11-29 (`sim_tuned`, limits on) and 12-04 (`fast_plus`, limits off).

| Hover metric | 11-29 `pi` (16:08, 16:46) | 11-29 `pi_eso` (16:13, 16:48) | 12-04 `pi` (17:08) | 12-04 `pi_eso` (17:28) | 11-29 `lqr_eso` |
|---|---|---|---|---|---|
| Ring activity | 20.7, 5.3 °/s | 8.9, 6.1 °/s | 20.8 °/s | 9.7 °/s | 14.0–21.5 °/s |
| Body rate RMS | 7.9, 3.4 °/s | 5.0, 4.1 °/s | 8.1 °/s | 4.1 °/s | 4.3–5.0 °/s |
| Attitude error RMS | 0.84, 0.75° | 0.61, 0.56° | 3.3° (incl. lift-off) | 0.91° | 1.15–1.33° |
| Height error RMS | 0.09, 0.42 m | 0.02, 0.20 m | 0.09 m | 0.07 m | 0.06 m |
| GPS error median / p95 | 0.25/1.05, 0.22/0.79 m | 0.31/1.55, 0.27/1.40 m | 0.44/3.60 m | 0.20/3.45 m | 0.30–0.40 / 1.0–1.7 m |
| LAND drift | none | none | 1.0, 0.3, 1.6 m | 8.4, 0, 6.3 m | none |
| Compute per step | 0.5 ms | 1.8 ms | 0.5 ms | 1.8 ms | 1.9 ms |

- **What the ESO does well, on both days:** it halves gimbal chatter (9–10 against 20–21 °/s in the
  long flights) and lowers body rate, with the same or smaller attitude error. The vertical channel
  holds height better (0.02 against 0.09 m on 11-29).
- **What it does badly:** the horizontal channel treats any model error as a disturbance and adds a tilt
  feedforward on top of GPS HOLD. On 12-04, with the inner trim at −5°, that feedforward averaged
  (−3.9°, +1.8°) in hover and (−4.5°, +3.0°) during the forward test. The GPS integral saturated against
  it, and in LAND the vehicle drifted 6–10 m
  ([evidence](../bringup_log.md#2026-12-04-pi-csv-the-horizontal-eso-caused-the-gps-hold-drifts)). On 11-29
  the horizontal channel was capped at 0.8 m/s² and the trim was −3.5°; no LAND drift was seen there,
  but the feedforward was not logged then, so the two cases cannot be compared directly.
- **`pi` on 12-04:** one ALT HOLD flight with 21 s of hover. It had the largest lift-off upset (15.2°)
  and twice the ring activity, but its LAND drift was at most 1.6 m, against 6–8 m in two of the three `pi_eso` LANDs. The sample is small and
  the flights are not matched (pack, takeoff, duration).

## 4. Conclusions and what they rest on

1. The first three runs (17:02–17:05) used the props-off bench preset. They were not flights; the earlier
   review's "hops to 0.6 m" was estimate drift.
2. Lifting the limits changed the lift-off, not the hover. ALT HOLD from the floor saturates thrust and
   climbs 6–8 times faster, and lift-off upsets roughly doubled. The 17:34 crash began with the largest of them.
3. The ESO is the better attitude loop by every hover measure here. With the present inner trim, its
   horizontal feedforward is harmful to position hold. Follow-up the same evening: the horizontal ESO now
   learns the day's thrust-direction trim in flight instead
   ([record](../bringup_log.md#2026-12-04-horizontal-eso-learns-the-days-thrust-direction-trim)); not yet flown.
4. The inner trim moved by about 2° in one day. Inspect and measure the gimbal before the next flight
   (commanded against actual angle, props off, team confirmation).

Not established: matched comparisons (gains, packs and takeoff method differ between days); real ring
angles; whether the ESO's horizontal channel misbehaved on 11-29. The PX4 ULog for 12-04 has not been fetched.

Suggested next settings, not applied: take off on the stick and select ALT HOLD once airborne, or restore
a climb limit for ALT HOLD engaged near the ground only; keep the motor cap at 1.0.
