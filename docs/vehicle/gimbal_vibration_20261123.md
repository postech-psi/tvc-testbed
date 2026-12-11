# Outer-gimbal vibration, November 23, 2026

The team's full-range disarmed outer-ring test produced visible shaking. A
subsequent USB measurement found a motion-associated body-rate peak around
12–14 Hz, strongest on return from 1413 µs toward neutral. The measured
body-rate spectrum approached its baseline after motion stopped. This is a
body IMU observation, not a measured ring angle or identification of the
servo's internal feedback loop.

## Conditions and input

The team confirmed both propellers removed, vehicle secured and area clear
in this session, then explicitly requested disarmed servo testing without the
transmitter. Pixhawk 6C ran PX4 v1.17.0. No arm or motor command was sent.
The station was stopped to free USB COM5. Pi SSH was unavailable; the
post-test DDS client showed RX payload 0 B/s. No Pi controller was launched.

All reported motor outputs stayed 1000/1000 µs and the inner servo stayed
1524 µs. AUX6 alone traversed its unchanged calibrated 1413–1639 µs range,
with neutral 1525 µs. Each test command had a 0.3 s timeout and the helper
required fresh disarmed heartbeats, fresh IMU/PWM and expected other outputs.

| Phase | Duration | Outer PWM input |
|---|---:|---|
| Baseline | 8 s | Released, 1525 µs |
| Neutral commanded | 6 s | Repeated constant 1525 µs |
| Positive ramp | 3 s | 1525 → 1639 µs |
| Positive hold | 2 s | 1639 µs |
| Across range | 6 s | 1639 → 1413 µs |
| Negative hold | 2 s | 1413 µs |
| Return | 3 s | 1413 → 1525 µs |
| After | 8 s | Released, 1525 µs |

Motion commands were refreshed nominally every 50 ms. Thus the ramp is a
sequence of approximately 2 µs increments, not an analog continuously
varying signal. This input can itself excite servo/structure dynamics.
All 310-command acknowledgements were accepted. Fixed-phase PWM readback
was exactly constant after the first 0.5 s. Heartbeats stayed disarmed.

## Acquisition and analysis

Source: `logs/bench/20261123_outer_range/vibration_run1/`. It contains the raw
USB `usb.tlog`, command CSV, decoded HIGHRES_IMU, ATTITUDE_QUATERNION,
SERVO_OUTPUT_RAW and VIBRATION CSVs, and a receipt with phase boundaries,
original stream rates and acknowledgements. `measure_vibration.py` in the
parent session folder reproduces the input and acquisition. No sensor,
controller or actuator parameter was changed.

The temporary USB requests were IMU 200 Hz, attitude 100 Hz, active AUX PWM
50 Hz and VIBRATION 20 Hz. Original IMU/attitude/VIBRATION intervals of
20000/20000/2000000 µs were restored, and the temporarily added
SERVO_OUTPUT_RAW_1 stream was disabled. The post-test stream inventory
confirmed that restoration. Radio stream settings were unchanged.

There are 7558 main-window IMU samples over approximately 38 s. Median
source interval is 4.993 ms (200.28 Hz), while mean received source rate is
197.78 Hz. Ninety-six intervals exceed 1.5 times the median; the maximum
is 9.989 ms. No nonfinite values or backwards source times were found.
The analysis interpolates onto a uniform source-time grid before computing
spectra. It does not claim a lossless 200 Hz stream.

Body axes use the saved mount offset and production `px4_convert.frame_matrix`.
Gyro values are converted from rad/s to deg/s. The Welch spectra use a Hann
window, up to 512 samples and constant detrending. The RMS values below
are the square root of integrated PSD, summed across three axes. The
10–20 Hz band is exploratory, selected around the observed spectral peak.

| Phase | Gyro RMS, 5–80 Hz (deg/s) | Gyro RMS, 10–20 Hz (deg/s) | Peak in 5–80 Hz |
|---|---:|---:|---|
| Baseline | 0.2465 | 0.0677 | Broad noise, 70.41 Hz maximum |
| Neutral commanded | 0.2857 | 0.0687 | Broad noise, 64.15 Hz maximum |
| Positive ramp | 0.4106 | 0.3039 | 12.13 Hz |
| Positive hold | 0.2507 | 0.1319 | 12.52 Hz |
| Across range | 0.4539 | 0.3717 | 12.13 Hz |
| Negative hold | 0.2768 | 0.1875 | 10.99 Hz |
| Return | 0.8826 | 0.7570 | 13.69 Hz |
| After | 0.1888 | 0.0652 | Broad/low-frequency noise, 5.09 Hz maximum |

The across-range broad-band RMS is 1.84 times baseline; return is 3.58 times
baseline. The return's exploratory 10–20 Hz RMS is 11.2 times baseline.
The strongest component is body x, the expected axis associated with the
outer ring. The two endpoint holds retain some residual motion: after
excluding their first 0.5 s and last 0.1 s, their 10–20 Hz RMS is
0.1001/0.1404 deg/s. This brief test does not prove absolutely motionless
holding at either endpoint.

Acceleration 5–80 Hz vector RMS was 0.0596 m/s² before, 0.0685 during the
across-range ramp, 0.1295 during return and 0.0249 after. Isolated acceleration
transients are also present before the ramps; these are not assigned a cause.
The attitude estimate stayed between 3.107° and 3.170° tilt across the recorded
setup/test/cleanup interval. All three reported accelerometer-clipping
counter increments were zero. The native logger reported zero dropouts in
the final status interval. Its active SD file was not closed or downloaded
for this measurement; raw USB data is the acquired evidence.

![PWM, body rate, acceleration and gyro spectrum](../../out/gimbal_vibration_20261123/vibration_comparison.png)

*Team, 2026-11-23 `vibration_run1`; reported AUX6 PWM and Pixhawk HIGHRES_IMU,
converted to vehicle body axes. Source CSVs and receipt are in the run folder
above. Shaded time intervals are ramps. The plot does not measure ring angle.*

![Return detail](../../out/gimbal_vibration_20261123/return_detail.png)

*Same run, return toward neutral: reported AUX6 PWM and Pixhawk body-x gyro.
The periodic rate motion decreases once the command reaches neutral.*

Reproduce: `python out/gimbal_vibration_20261123/analyze.py`. Numeric results
are in `summary.json` and `phase_metrics.csv` beside the figures.
An independent Lomb–Scargle calculation on original irregular body-x gyro
samples found peaks at 12.26/12.99/13.46 Hz in the three ramps, consistent
with the broad 12–14 Hz observation. It is retained in `independent_peaks.json`.
`source_manifest.json` records hashes of the seven native run files and the
two acquisition/analysis scripts.

## Interpretation and next measurement

The slow ramp's PWM readback is monotonic and the fixed commands do not
alternate. Motion-associated vibration exists during a disarmed direct
actuator test, without a Pi attitude-control run started by this session.
Thus this observation is not evidence that the PI/ESO/LQR flight law itself
generated an oscillating demand. Servo tracking dynamics, internal hunting,
linkage play/elasticity and the fixture/body response remain possible
contributors. The current data does not separate them.

The historical [gimbal shake study](gimbal_shake.md) found approximately
12.7 Hz with an active attitude loop and a different configuration. Similar
frequency is a reason to investigate related mechanics, not proof of an
identical cause or amplitude. Current secured-body gyro measurements also
do not measure the moving ring's own excursion or loaded flight margins.

Next, synchronize a perpendicular high-frame-rate view or ring-angle sensor
with the same PWM/IMU records. Compare small steps/ramp rates and a longer
constant interior target, retaining support conditions. Check linkage play,
shaft/servo mounting and power measurements before attributing the peak
to internal servo gains. Internal loop tuning requires information or
measurements from the servo itself. No gain/filter, PWM cap, deployment or
flight-readiness change follows from this single observation.

## Acquisition lesson and primary references

The first passive probe stopped before any servo command because requesting
MAVLink message ID 36 selected SERVO_OUTPUT_RAW_0. Its underlying I/O
actuator_outputs instance was stale from boot. A direct listener showed
active FMU/AUX outputs on instance 1. Enabling SERVO_OUTPUT_RAW_1 by name
resolved this, and a second passive probe passed before motion. Preserve
both probes; do not substitute an accepted stream request for evidence of
fresh output data.

- [PX4 v1.17.0 HIGHRES_IMU](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/mavlink/streams/HIGHRES_IMU.hpp): selected IMU integrated increments and estimated bias handling.
- [PX4 v1.17.0 SERVO_OUTPUT_RAW](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/mavlink/streams/SERVO_OUTPUT_RAW.hpp): port N is actuator_outputs instance N; values are output PWM, not measured shaft position.
- [PX4 v1.17.0 VIBRATION](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/mavlink/streams/VIBRATION.hpp): coning, gyro and accelerometer metrics; its x/y/z fields are not three directional acceleration RMS values.
- [PX4 v1.17.0 actuator test](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/lib/mixer_module/actuator_test.cpp): timeout, trim and output release.
