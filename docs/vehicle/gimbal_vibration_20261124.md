# Inner-ring PWM/IMU investigation, November 24, 2026

**Powered tests completed after excluding the initial unpowered attempt.**
The operator confirmed power connected and observed both sides moving in
`vibration_run2`. The body IMU shows motion-associated vibration. The operator
described the visible vibration as not significant; its 10–20 Hz body-angle
equivalent is only approximately 0.008–0.016° RMS. No flight gain/filter or
actuator limit was changed, and this result is not a flight-margin assessment.

## Powered results

Power was verified with native battery_status.connected=True, 11.4186 V before
the powered repeat and 11.3885 V afterward. Both motors stayed at 1000 µs;
the outer servo stayed at 1525 µs. The inner sweep was
1524→2000→1352→1524 µs with nominal calibrated angular rate 2.25 deg/s,
two-second endpoint holds and the same stationary recordings as below.

`vibration_run2` used nominal 50 ms command refresh. Its measured refresh
rate was 17.1–17.4 Hz. A 16.82 Hz gyro peak was close enough to that cadence
to warrant checking the test input. `vibration_run3_fast` repeated the same
reference with nominal 10 ms refresh; actual refresh was 60.6–62.1 Hz.
Movement-related vibration persisted, with across-range peak 15.26 Hz and
return peak 10.56 Hz. Increasing refresh did not consistently reduce RMS,
so the original 17 Hz command cadence is not a sufficient explanation.

| Phase | Powered run2 gyro RMS 5–80 Hz (deg/s) | Faster run3 gyro RMS 5–80 Hz (deg/s) |
|---|---:|---:|
| Baseline | 0.3726 | 0.2338 |
| Commanded neutral | 0.2336 | 0.2042 |
| Toward 2000 µs | 1.3829 | 1.1248 |
| Hold 2000 µs | 0.2189 | 0.1904 |
| Across range | 0.8834 | 1.0475 |
| Hold 1352 µs | 0.2443 | 0.1815 |
| Return to neutral | 1.4160 | 1.1260 |
| After | 0.1767 | 0.1900 |

These are three-axis body-rate RMS values, not ring angles. Body y dominates
the across-range and return motion, consistent with the inner-ring axis.
Stationary values are much smaller. Some transients occur in run2's baseline;
commanded-neutral values provide an additional stationary comparison.

The gyro PSD was also divided by (2πf)² before integration over 10–20 Hz to
estimate the body-angle equivalent in that band:

| Moving phase | Run2 angle equivalent RMS (deg) | Run3 angle equivalent RMS (deg) |
|---|---:|---:|
| Toward 2000 µs | 0.01067 | 0.01102 |
| Across range | 0.00836 | 0.01069 |
| Return to neutral | 0.01562 | 0.01414 |

This frequency-domain kinematic estimate does not measure actual ring angle,
tracking error, servo current or the servo's internal feedback. The vehicle
was secured, so support can alter transmission from ring to body. A distinct
spectral peak should not be described as a large oscillation solely because
it stands above the noise spectrum. Internal servo dynamics, linkage and
structural response remain candidate contributors. A synchronized ring-angle
record is needed to separate them.

Run2 has 8976 main-window IMU samples and run3 has 8978. Median source
rate is 200.32 Hz, mean received rate approximately 197.8 Hz; 113 intervals
per run are roughly twice the median. Source-time resampling precedes Welch
spectral estimation. There were no nonfinite/backwards source samples or
accelerometer clipping-counter increases. Reported fixed-phase PWM was
constant after the first 0.5 s. Actual shaft angle was not measured.

![Powered inner-ring PWM and body IMU](../../out/gimbal_vibration_20261124_inner/powered/vibration_comparison.png)

*Team, 2026-11-24 `vibration_run2`: reported AUX5 PWM and Pixhawk HIGHRES_IMU,
in vehicle body axes; operator confirmed both sides moved. Shaded intervals
are commanded ramps. The spectral plot uses a logarithmic power scale.*

![Faster-update inner-ring comparison](../../out/gimbal_vibration_20261124_inner/fast/vibration_comparison.png)

*Team, 2026-11-24 `vibration_run3_fast`: same powered setup and slow reference,
actual command refresh 60.6–62.1 Hz. Physical movement was confirmed for
run2; a separate visual description for this repeat was not supplied.*

The November 23 outer-ring record had motion peaks around 12–14 Hz and
5–80 Hz RMS 0.4539 deg/s across range and 0.8826 on return. Differences in
day, support, ring, travel and reference mapping prevent a controlled ranking
of the two assemblies from these single runs.

Powered outputs, data, phases and acknowledgements are retained in
`vibration_run2/` and `vibration_run3_fast/` under the session folder. Their
original acquisition receipts are unchanged. Separate qualification files
retain the operator reports. Analysis/plots are in the `powered/` and `fast/`
subfolders of `out/gimbal_vibration_20261124_inner/`; run each `analyze.py` to
reproduce its figures and metrics. Command cadence and angle-equivalent
calculations are retained beside the powered results.

## Native Pixhawk SD-log verification

At the operator's request, acquired the read-only 100,471,442-byte prefix
snapshot advertised for U151, `/fs/microsd/log/sess118/log100.ulg`, saved as
`logs/px4/px4_151_20000101_015144.ulg`. The source logger remained active;
this is a fixed prefix covering all three completed bench runs, not a claim
to have archived the later growing tail. The filename reflects the source
clock metadata and does not identify the actual bench date. Actual test
date is November 24, 2026 KST, with windows matched by source timestamps.

The snapshot parsed with zero dropout records. It identifies PX4_FMU_V6C
and firmware hash d6f12ad1c4f70ad3230afd7d86e971421e02fef4. Native
sensor_combined gyro, actuator_outputs instance 1, battery_status and
vehicle_status cover every test window. Native battery connected was false
through run1 and true through runs2/3. Arming state remained disarmed in
all three windows. Native PWM confirms unchanged motor/outer outputs and
inner coverage from 1352 to 2000 µs.

| Native sensor_combined result | Run2 | Faster run3 |
|---|---:|---:|
| Across-range gyro 5–80 Hz RMS (deg/s) | 0.9210 | 1.0889 |
| Return gyro 5–80 Hz RMS (deg/s) | 1.4800 | 1.1723 |
| After gyro 5–80 Hz RMS (deg/s) | 0.2366 | 0.2375 |
| Across-range peak (Hz) | 16.824 | 15.259 |
| Return peak (Hz) | 16.824 | 10.564 |
| Across-range 10–20 Hz angle equivalent RMS (deg) | 0.00837 | 0.01069 |
| Return 10–20 Hz angle equivalent RMS (deg) | 0.01561 | 0.01414 |

Small differences in broad-band RMS from the USB table reflect source,
sampling and interpolation. The motion peaks and small angle-equivalent
amplitudes agree. No consistent improvement from faster refresh is established.

![Native Pixhawk gyro and PWM comparison](../../out/gimbal_vibration_20261124_inner/native_comparison.png)

*Team, November 24 powered inner runs 2/3; U151 sess118/log100.ulg snapshot.
Source: native sensor_combined gyro converted to vehicle body axes and
actuator_outputs instance 1 PWM. Body y rate is not ring-angle feedback.*

Reproduce with `python out/gimbal_vibration_20261124_inner/native_verify.py`.
The snapshot SHA-256, source windows, native per-phase results, firmware
identity and power/PWM checks are in `native_ulog_verification.json`.

## Initial unpowered attempt, excluded

The first `vibration_run1` was performed before vehicle power was connected.
The operator later confirmed this and said they had not observed that attempt.
Its quiet trace is excluded from actuator-vibration conclusions. Original
raw recordings and the pre-confirmation qualification/manifest are preserved.

The operator confirmed today's props-off, secured/clear vehicle and clear
inner travel through 1352–2000 µs, then connected Pixhawk USB COM5. Live
readback showed Disarmed/Hold, motors 1000/1000 µs, inner/outer neutral
1524/1525 µs, functions 201/202 and the saved pulse limits. Reversal and
servo trim were zero. The Pi DDS link was disconnected, and saved SSH routes
were unreachable. No vehicle launch or arming command was issued.

### Input and acquisition of the first attempt

After a successful no-motion sensor probe, Servo 1 alone received a bounded
1524→2000→1352→1524 µs sequence. Eight seconds of released neutral and six
seconds of commanded neutral preceded the ramps; each endpoint was held
for two seconds; eight seconds of released neutral followed. Ramp durations
were 6.7261, 9.5832 and 2.8571 s. They use the production inner PWM/angle map,
including its high-PWM extension, to shape a nominal 2.25 deg/s command.
Actual ring angle and speed were not measured. Yesterday's outer input was
approximately 2.24–2.28 deg/s in its nominal calibration, with different
travel, geometry and support conditions; the two runs are not a matched
physical comparison.

MAV_CMD_ACTUATOR_TEST addressed function 33 only, with a 0.3 s timeout,
neutral command and explicit release. The helper required fresh disarmed
heartbeats, fresh IMU/PWM, motor outputs 1000/1000 µs and fixed outer PWM
1525 µs. All actuator-test acknowledgements were accepted. Live reported
inner PWM covered 1352–2000 µs; fixed-phase tails were exactly constant at
1524, 2000, 1352 and finally 1524 µs. This establishes command/output-path
operation, not physical servo response.

Recorded HIGHRES_IMU at requested 200 Hz, attitude at 100 Hz, active
SERVO_OUTPUT_RAW_1 at 50 Hz and VIBRATION at 20 Hz. Original IMU/attitude/
VIBRATION rates of 50/50/0.5 Hz were restored, and the added AUX output
stream disabled; the post-test inventory confirmed this. Motors stayed at
1000/1000 µs, outer PWM at 1525 µs and PX4 stayed disarmed. Limits, controller
settings and Pi source were unchanged. The native logger remained running
at `/fs/microsd/log/sess118/log100.ulg`; no SD file was closed or downloaded.

### Power evidence for excluding the first attempt

All captured MAVLink battery-voltage fields were unavailable (65535 mV),
with current unavailable (-1). A subsequent native `battery_status` read
reported `connected: False`; its approximately 1.22 V/18 A ADC-derived
values are not interpreted as a real connected pack measurement. Native
`system_power` reported USB connected/valid and brick_valid=0. The Pi's
DDS client remained disconnected. These observations do not independently
measure the external servo UBEC output. The `servo_valid` field was 1;
it is retained in the raw readback without treating it as a measured
8.4 V rail or proof of physical ring motion.

The trace lacks yesterday's prominent 12–14 Hz motion-associated peak.
The operator confirmed vehicle power had not been connected. This was
a sensor recording while output commands changed. No inference
that the inner assembly is better damped, free of hunting or flight-ready
is supported.

### Recorded trace of the excluded attempt

There are 8980 main-window IMU samples. Median source rate is 200.32 Hz;
mean received rate is 197.87 Hz. There are 112 intervals over 1.5 times
the median, maximum 9.987 ms; analysis resamples in source time before
Welch PSD estimation. No nonfinite values, backwards source time or
accelerometer clipping-counter increments were found.

| Recorded phase | Gyro RMS 5–80 Hz, three-axis vector (deg/s) | Gyro RMS 10–20 Hz (deg/s) |
|---|---:|---:|
| Baseline | 0.2340 | 0.0627 |
| Across range | 0.1906 | 0.0677 |
| Return PWM toward neutral | 0.1734 | 0.0603 |
| After | 0.1914 | 0.0626 |

The numerical trace is preserved regardless of later qualification.

![Unqualified inner-ring PWM and body IMU](../../out/gimbal_vibration_20261124_inner/vibration_comparison.png)

*Team, November 24 `logs/bench/20261124_inner_range/vibration_run1`: reported
AUX5 PWM and Pixhawk HIGHRES_IMU in vehicle body axes. The operator confirmed
the servo supply was disconnected; excluded from vibration conclusions.*

## Evidence and references

Raw acquisition: `logs/bench/20261124_inner_range/` contains `precheck.txt`,
the session helper `measure_vibration.py`, `probe1/`, `vibration_run1/`,
`postcheck.txt`, `power_readback.txt` and the separate `qualification.json`.
The run folder holds commands, raw USB tlog, decoded sensor/PWM CSVs and
its original receipt. The November 23 helper and its records were preserved.

Derived analysis and figures: `out/gimbal_vibration_20261124_inner/`;
reproduce with `python out/gimbal_vibration_20261124_inner/analyze.py`.
Battery fields decoded from the raw tlog are in `battery_readback.json`.

After power connection the experiment was repeated into new run folders, as
reported above. No armed/motor test was performed.

Methods and firmware definitions: [November 23 acquisition](gimbal_vibration_20261123.md),
[PX4 v1.17.0 PWM output stream](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/mavlink/streams/SERVO_OUTPUT_RAW.hpp),
[IMU stream](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/mavlink/streams/HIGHRES_IMU.hpp),
[system_power publication](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/drivers/adc/board_adc/ADC.cpp).
