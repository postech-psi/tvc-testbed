# Flight review — 28 November 2026

The recovered Pi logs capture four position tests in the 19:38 arm. The forward 2 m, right 2 m and 2 m square references completed. The 4 m square was interrupted during its last leg after an accelerating descent at the configured motor-command limit. PX4 then left Offboard when its low-remaining-flight-time flag asserted. The ground-station STOP command subsequently disarmed the vehicle.

## Onboard evidence recovered November 29

The Pi controller traces match both ground recordings by arm and command transitions on the Pi timebase. Arm starts agree within 28 ms in the shared data. The later wall times below are approximate KST, extrapolated using the median station-to-Pi timestamp offset over the overlap. Both run manifests select the PI attitude controller with the same fast_plus settings (`kp_angle=2.25`, `kp_rate=9.0`, `ki_rate=4.8`, `command_lowpass_hz=5.0`). The copied settings match between runs and record `cap_fraction: null` and `integrate_fraction: 0.0`. Both launches set the bridge's `motor_limit` to 0.9. The 19:28 arm lasted 90.39 s and ended with kill-switch STOP and an external disarm command. The 19:38 arm lasted 415.07 s, including 348.39 s of positive thrust commands while armed in Offboard. Time with positive commands includes takeoff and descent.

### Position tests in the 19:38 arm

XY errors are the controller's GNSS-aided position estimate relative to the moving reference, at approximately 100 Hz. Test duration is elapsed wall time from the first running step to reference completion, or until altitude hold released for the interrupted run. RMS uses the powered tracking samples in that interval. The last column gives error at completion for completed tests and at the last altitude-hold sample for the interrupted test.

| Reference | Result | Duration | Initial error | XY RMS | Peak error | End error |
|---|---|---:|---:|---:|---:|---:|
| Forward 2 m and back | Complete | 24.00 s | 3.77 m | 1.90 m | 3.77 m | 0.91 m |
| Right 2 m and back | Complete | 24.00 s | 0.39 m | 0.48 m | 1.11 m | 1.11 m |
| 2 m square | Complete | 48.02 s | 0.20 m | 0.38 m | 0.67 m | 0.34 m |
| 4 m square | Interrupted on leg 4 | 72.82 s | 0.23 m | 0.41 m | 0.69 m | 0.45 m |

The 2 m square had no logged allocation-saturation flags. In the forward return, the outbound leg began while the estimate was already 3.77 m from the reference, with 2.60 m outbound RMS and 0.69 m return RMS. Right-return error fell to about 0.32 m five seconds after the reference completed. The recorded requests and controller traces cover straight and square references. Circle and figure-eight flight execution remains unverified.

### What ended the 4 m square

The 0.60 m relative-height setpoint held near its target into leg 4. Bus voltage then fell to 8.67 V at about 22 A, while both outgoing motor commands repeatedly reached the 0.90 launch cap. The controller reached its 17.79 N modeled thrust-command ceiling and the estimated descent accelerated. Both the PX4 local vertical-rate estimate and the GNSS receiver velocity reached approximately 1.0 m/s downward while PX4 was still in Offboard. At about 19:45:19 the throttle stick moved down and released ALT HOLD. About 0.42 s later, the `battery_low_remaining_time` flag asserted and PX4 entered failsafe Hold, with Offboard still the requested mode. The bag records valid RC and no Offboard-signal-loss flag through this event. Ground-station STOP followed approximately 3.94 s after the mode change and PX4 confirmed external-command disarm about 0.23 s after STOP. PX4 lists remaining flight time as a failsafe input. [PX4 v1.17 failsafe state machine](https://docs.px4.io/v1.17/config/failsafe/index)

The accelerating descent with a falling voltage and capped motor requests precedes both the failsafe mode change and operator STOP. That sequence shows the run exhausting requested vertical control authority. The estimator and receiver agree on the descent sign and scale. Actual PWM, motor speed, delivered thrust and the exact physical contact time require additional evidence.

### Height-source check

PX4 estimator flags show barometric height aiding throughout both arms, with GNSS, rangefinder and vision height aiding inactive. The vertical position and velocity reset counters remain steady, and the bottom-distance estimate is invalid throughout. From arm to the last idle sample, the raw PX4 local estimate rises 0.45 m and 1.34 m, while the ground-referenced display rises 0.48 m and 1.40 m. GNSS MSL altitude moves -0.33 m and +0.68 m in those same onboard intervals. This establishes that the idle height shift is present upstream of the Pi controller and is unrelated to a logged EKF reset, while available measurements cannot determine how much came from actual motion or pressure error. The 19:28 Pi trace reproduces LAND's median estimated rate of -0.228 m/s over seconds 1–4, with 9.01 V minimum and 15.78 N peak commanded thrust. [PX4 v1.17 estimator flags](https://docs.px4.io/v1.17/en/msg_docs/EstimatorStatusFlags)

The 19:28 MCAP closes with its footer and trailing magic. The 19:38 MCAP is an unfinished copy with a partial final message index and no metadata file. Complete message chunks cover the path, mode change, STOP and disarm, plus roughly 13.5 s after disarm. The companion CSV runs another 8.7 s beyond the parsed bag. A matching PX4 SD ULog could resolve native PWM, barometer and failsafe event details. The existing U151 is the November 24 bench snapshot.

[19:28 controller CSV](../../logs/pi/20261123_155622_station_pi_fast_plus_20261128_192601/controller.csv) · [19:28 MCAP](../../logs/pi/20261123_155622_station_pi_fast_plus_20261128_192601/bag/bag_0.mcap) · [19:38 controller CSV](../../logs/pi/20261123_160408_station_pi_fast_plus_20261128_193750/controller.csv) · [19:38 MCAP](../../logs/pi/20261123_160408_station_pi_fast_plus_20261128_193750/bag/bag_0.mcap)

### Would GNSS height have reduced this?

Not shown by these records (added November 29). Raw GNSS altitude and the barometer-referenced PX4 height, compared where the true height change should be near zero:

| Interval | Duration | PX4 height | GNSS altitude |
|---|---:|---:|---:|
| 19:28 run, armed idle (change) | 17 s | +0.45 m | -0.33 m |
| 19:38 run, armed idle (change) | 32 s | +1.34 m | +0.68 m |
| 19:28 run, 3D fix before arm (range) | 132 s | 1.80 m | 2.66 m |
| 19:38 run, 3D fix before arm (range) | 31 s | 0.31 m | 0.50 m |

GNSS moved less at idle and more before arm, including in every 30 s window (GNSS range 0.50 to 1.61 m, PX4 0.28 to 0.92 m). Receiver-reported median vertical accuracy was 0.28 and 0.41 m, smaller than the wander seen. Stillness is not independently established for any of these intervals; before arm the vehicle may have been handled, and horizontal GNSS spread in the 132 s record reached 3.47 m.

This is a comparison of the two inputs, not a replay of the filter with GNSS height enabled, and has no true height. With `EKF2_HGT_REF=0` (set November 29) PX4 documents that the estimate converges to the barometer, so slow drift is expected to remain. With `=1` it would converge to GNSS, which these records do not show to be steadier. [PX4 v1.17.0 parameter description](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/ekf2/module.yaml). Pre-arm figures: `python3 tools/analysis/bag_height_sources.py RUN...`; output saved in `logs/bench/20261129_gnss_height/nov28_prearm_height_sources.txt`. Idle figures are from the paragraph above.

## Ground-station recording review

The two ground-station recordings capture a roughly 58 s controlled-thrust window with LAND and kill-switch disarm, followed by at least 61 s of controlled thrust with a completed 2 m forward-and-return reference. The first run tracked steady height commands closely in the estimate, then descended faster than the LAND request. The second began the path with 3.76 m of estimated horizontal error and still had 0.91 m of error at reference completion. Both runs showed a substantial change in estimated height at idle before takeoff.

![November 28 flight telemetry](../figures/flight_session_20261128.png)

*November 28 ground recordings 192819 and 193828. Relative height, vertical speed and position are PX4-derived estimates relayed by the Pi. Thrust is the controller command. The shaded intervals identify LAND, the forward-and-return reference, and the second run's armed-idle period.*

## What the recordings captured

Times are KST. Durations use the monotonic differences in the recorded Pi stream. Controlled thrust means armed Offboard, fly or LAND phase, with positive controller-reported thrust. It includes portions of takeoff and descent. At idle the motor command is 0.08 even though the diagnostic thrust field is zero.

| Measurement | 19:28 run | 19:38 run |
|---|---:|---:|
| Armed time visible | 90.35 s, ended by kill switch | 92.95 s through last sample, still armed |
| Controlled thrust visible | 57.85 s | ≥61.20 s |
| Median and peak body tilt during controlled thrust | 3.27° / 5.52° | 3.90° / 8.51° |
| Battery just before arm and minimum under controlled thrust | 11.12 V / 9.01 V | 12.45 V / 11.07 V |
| Peak modeled thrust command | 15.77 N | 12.08 N |
| Gimbal / axial / thrust saturation flags at station rate | 0 / 0 / 13 of 1,158 samples | 70 / 0 / 51 of 1,223 samples |

### 19:28 — Height hold and LAND

GPS HOLD took its reference at 19:28:37.473. With both holds active across 36.55 s, estimated XY error was 0.82 m RMS and 1.97 m peak. In the last 5 s of the original 0.70 m target, XY error was down to 0.28 m RMS. Height error after the first 5 s of each target was 0.015 m RMS at 0.70 m and 0.018 m RMS at 1.00 m. The return command to 0.70 m had about one second before LAND engaged, leaving the estimated vehicle at 0.78 m and descending at 0.21 m/s at entry.

LAND was active from 19:29:28.776 to 19:29:34.027. Its target was −0.10 m/s. From 1 to 4 s after entry the median estimated vertical rate was −0.229 m/s and the relative height trace had a fitted slope of −0.223 m/s. Peak estimated descent rate was 0.417 m/s. Over the same maneuver the thrust command climbed from 13.93 to 15.77 N and the battery reading fell from 9.43 to 9.01 V. The SiK stream independently sampled the battery at a minimum of 9.194 V. Faster estimated descent alongside rising thrust demand and falling voltage makes load-dependent thrust and vertical estimation the two explanations to check against the onboard record. The peak command exceeds the former 1.25-weight ceiling of 14.39 N, direct flight evidence that the earlier ceiling was no longer limiting that command. Delivered thrust remains unknown.

Estimated vertical speed returned near zero at about 19:29:33.18 with relative height −0.317 m. This supports a descent-arrest time in the estimate. Touchdown needs independent confirmation. Throttle movement released LAND at 19:29:34.027, positive controlled thrust ended by 19:29:34.28, and a later right-stick override cleared GPS HOLD. Kill was reported at 19:29:50.027, the Pi reported disarmed at 19:29:50.076, and the radio confirmed disarm at 19:29:50.560.

### 19:38 — Forward 2 m and back

GPS HOLD captured the fixed point at 19:38:42.985 while thrust was still idle. Four early ALT HOLD requests were refused with the throttle at the bottom. The 0.70 m request was accepted at 19:39:04.235 when the height estimate was already 1.95 m, then changed to 1.00 m at 19:39:08.889. The 1.00 m target had 0.023 m estimated height RMS after the first 5 s and before the position path.

The estimate departed the stationary hold point by as much as 4.27 m before the path. At the first running sample, the estimate was 2.25 m behind and 3.01 m right of the start. Raw receiver positions were approximately 3.78 m apart between the hold selection and path start. This corroborates the displacement scale through a second telemetry stream using the same GNSS receiver. Receiver-reported horizontal accuracy during the path had a 0.292 m median.

| Event or interval | Estimated result |
|---|---:|
| Path start at 19:39:36.835 | 3.76 m horizontal error |
| Outbound leg | 2.59 m XY RMS, zero sampled saturation flags |
| Turn of the reference at 19:39:48.839 | 1.50 m forward and 0.25 m left relative to the hold point |
| Peak forward position | 1.91 m, about 1.90 s after the reference turned |
| Return leg | 0.69 m XY RMS |
| Entire 24.00 s reference | 1.90 m XY RMS |
| Completion at 19:40:00.838 | 0.91 m XY error, predominantly right of the hold point |

The outbound RMS includes recovery from a large initial offset. The return leg better shows the response to a moving target with a smaller initial error. Estimated height error was 0.021 m RMS over the first 16 s. The late excursion peaked at +0.299 m. All 21 gimbal flags and 43 thrust flags during the test were on the return leg. For about 1.15 s near the end, thrust held close to the 5.00 N lower control limit while the estimated height was above the target. The thrust flag can also represent the command slew bound. The recorded path shows a mixture of initial position error and late control-limit activity. It cannot isolate position gains, wind, gimbal response or estimator effects.

The final Pi sample at 19:40:01.439 shows armed Offboard, RC valid, kill off, ALT HOLD active, and 5.10 N commanded thrust. The last SiK heartbeat in the recording also reports armed. The recording includes approximately 0.60 s after reference completion. The recovered Pi trace above covers the subsequent tests and disarm.

## Height reference and evidence boundary

At the last sample with throttle at its bottom value and both motor commands at idle, the displayed relative height was +0.475 m in the first run and +1.358 m in the second. The offsets had reached +0.48 m and +1.40 m by entry to positive controlled thrust. The radio's receiver MSL altitude changed by −0.24 m and +0.68 m from arm to the corresponding idle checkpoints. The recordings supply neither a stationary ground observation over those intervals nor an independent clearance measurement. The drift in the displayed reference can explain part of the apparent takeoff height and prevents equating the tight hold errors with true clearance accuracy.

The ground-station capture is approximately 20 Hz and carries controller snapshots. Pi clock epochs lagged the laptop by about 4.77 days and changed offset between runs. Wall timestamps in the report use the laptop clock. For XY, the controller's error is estimate minus moving target. The figure reconstructs XY from that sum, then subtracts the fixed HOLD point. RMS values are computed over the sampled interval. Raw GNSS readings come from deduplicated radio receiver samples. The run metadata records the refreshed 1.546-weight display scale with local geometry provenance. The Pi logs above establish the flown settings, height-aiding flags and disarm sequence. A full deployed-source hash, native output PWM and independent clearance remain unavailable. A synchronized visual record would resolve movement at idle and touchdown.

[19:28 recorder events](../../logs/ground/20261128_192819_flight/events.txt) · [19:28 telemetry](../../logs/ground/20261128_192819_flight/telemetry.jsonl) · [19:38 recorder events](../../logs/ground/20261128_193828_flight/events.txt) · [19:38 telemetry](../../logs/ground/20261128_193828_flight/telemetry.jsonl) · [MAVLink receiver fields](https://mavlink.io/en/messages/common.html#GPS_RAW_INT)
