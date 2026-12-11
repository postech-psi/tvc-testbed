# GPS HOLD field diagnosis and coupled-model check — 2026-11-06

This report separates observed flight records, model-based interpretation and the proposed controller revision. The analysis reads archived ground-station and Pi records; hardware actions and deployment status belong to the [bring-up log](../bringup_log.md#current-state).

## Records and operating context

The team reports that the vehicle was not carried during these flights. A person sometimes restrained its movement by hand and manually rotated the body to redirect the persistent drift. Those contact intervals have no independently synchronized labels. They must not be treated as unconstrained free-flight system-identification data.

| Station record | Corresponding Pi record | Armed interval, station clock |
|---|---|---|
| `logs/ground/20261106_192722_flight` | `logs/pi/20261106_102406_station_fast_plus_20261106_192630` | 19:27:22.528–19:29:23.328 |
| `logs/ground/20261106_193504_flight` | `logs/pi/20261106_102424_station_fast_plus_20261106_193252` | 19:35:04.731–19:35:49.329 |

The native CSVs contain 12,084 and 4,466 armed control samples respectively. Both runs use the deployed current-location ON target behavior. The earlier `20261106_102127_station_fast_plus_20261106_192124` startup CSV contains only disarmed samples and is excluded from flight conclusions.

The Pi and station clocks differ. Station receipt times provide the chronology above; the Pi source timestamps align its CSV and MCAP records. Subtracting clocks across hosts would incorrectly suggest minute-scale state delay. Maximum native controller state age during the armed intervals was 20.80 ms and 20.46 ms.

Reproducible numerical results, source SHA-256 hashes and decoded-array field definitions are in [`out/gps_diagnosis_20261106/summary.json`](../../out/gps_diagnosis_20261106/summary.json). The offline `extract_bag.py` beside it deserializes the archived MCAP files without creating a ROS node or contacting hardware. Its `*_navigation.npz` files retain estimated world velocity, PX4 local position, receiver GPS and estimator flags.

## What the records establish

### Target selection and navigation

The first run's native OFF-to-ON transition has an XY error below 0.8 mm. The final ON selection before the second flight has zero reported error. The selected targets then remain constant throughout each armed interval: `(-1.313272, 0.367143)` m and `(-1.001976, 5.615455)` m in their respective bridge frames. These coordinates belong to different run frames and must not be compared as a shared geographic position.

Neither armed interval contains a suspended GPS HOLD state or an automatic GPS OFF transition. The first run receives an explicit OFF request at 19:29:17.925; the controller reports OFF at 19:29:17.978. The second run remains selected until disarm.

Both native bags retain valid local XY and horizontal velocity throughout the armed intervals, unchanged position/velocity/heading reset counters, yaw alignment, consistent compass heading and GNSS position fusion. The recorded estimator flags show no magnetic fault, disturbed-field flag, bad-heading fault, yaw rejection, GNSS fault, horizontal-position rejection or horizontal-velocity rejection. Heading standard deviation ranges were 0.89–7.17° and 1.80–2.30°.

`heading_good_for_control` remained false. This is distinct from the existing low-altitude qualification in `heading_usable_from_px4`: it accepts healthy initial compass aiding with aligned yaw, bounded heading variance and no faults before PX4's final in-flight magnetic alignment. This observation does not establish absolute compass accuracy under thrust.

### Movement and actual correction

| Quantity | 19:27 run | 19:35 run |
|---|---:|---:|
| GS samples reporting `holding GPS ON location` | 2,017 | 173 |
| Approximate correction time at 20 Hz | 100.85 s | 8.65 s |
| Active position error, first / maximum / last | 0.363 / 52.177 / 52.177 m | 0.051 / 0.807 / 0.793 m |
| Native armed horizontal speed, median / maximum | 1.017 / 3.247 m/s | 0.031 / 0.707 m/s |
| Native armed samples with horizontal test ready | 0 | 175, approximately 1.75 s |

The ground stream has no separate position-active boolean. Correction above is identified by the controller's explicit reason, rather than inferring it from selected ON alone.

In the first run, 140 fresh radio GPS samples over 19:27:27.428–19:29:08.575 show displacement of north −5.159 m and east +50.926 m: 51.187 m net. Local position changes by 51.541 m over the matched samples. One fixed NED-to-controller-world transformation, including the expected handedness reversal, fits the entire path with 0.400 m RMS disagreement. The large movement is therefore also present in raw receiver GPS; a moving HOLD target or local-coordinate rotation does not explain it.

In the second run, actual GPS correction occurs in three short intervals:

- 19:35:27.679–31.131
- 19:35:33.531–36.283
- 19:35:43.732–46.032

The remaining selected-ON intervals report waiting for flight thrust. This is the old 0.9-weight integration/authority gate, not a GPS quality outage. The native receiver shows a maximum 0.900 m displacement from the arming position, with reported horizontal accuracy 0.372–0.419 m. These are estimated positions, not independent surveyed truth.

The second run's **radio GPS display data are stale**, repeating a sample from 19:32:06.322. The onboard GPS and local estimate continue updating. A frozen radio map must not be interpreted as frozen onboard navigation.

### Why the horizontal test buttons were unavailable

The then-current test gate requires active GPS correction, position error within 0.35 m, and horizontal speed within 0.15 m/s. The first flight never settles. In the second, the gate is only briefly satisfied; later error near 0.8 m fails the position condition even when speed becomes small. The team subsequently explicitly requested removing these settling and tracking-error gates for experimental timed reference motion. That software change does not establish that the vehicle can follow the reference; initial HOLD navigation availability and cancellation on navigation loss remain separate interface requirements.

## Direction and attitude tracking

For the first run, a native subset of 9,050 samples uses: armed, Offboard, GPS selected, commanded thrust above 10.36 N, estimated height above 0.5 m and position error above 2 m. This numerical selection approximates sustained authority; it is not an additional flight gate.

| Measured or reconstructed quantity | Result |
|---|---:|
| Desired inward tilt along position error, median | 2.999° |
| Estimated body inward tilt along position error, median | 0.946° |
| Body-y attitude error, median | 2.461° |
| Requested / measured body-y rate, median | 5.537 / 0.082°/s |
| Inner gimbal **command**, median | −4.415° |
| Gimbal / thrust saturation fraction | 6.1% / 9.9% |
| Battery voltage, median | 10.134 V |

The desired axis is reconstructed from the recorded quaternion-equivalent Euler attitude and body tilt error using the production rotation convention. The body axis comes directly from estimated attitude. Applying the **commanded** gimbal angles to that body produces a modeled thrust axis pointing outward in 77.94% of this subset, with median outward radial tilt 2.200°.

This reconstruction is not actual servo-angle feedback or a measurement of thrust. It indicates a sustained disagreement between desired body attitude, estimated body attitude and nominal commanded thrust direction. It cannot uniquely identify CG displacement, mechanical alignment, actuator tracking, thrust-model error, environmental force or hand restraint as the cause.

Large recorded axial rotation begins around 19:29:08.979, when GPS correction has already entered waiting-for-thrust. Most of the preceding active interval has nearly unchanged heading. The terminal rotation is therefore not, by itself, evidence that the active position controller rotates its desired correction incorrectly.

## Controller revision and research basis

The proposed revision retains position/velocity feedback and the existing attitude controller. A bounded velocity reference, velocity PI bias correction, direction-aware anti-windup and a larger bounded body-tilt envelope are evaluated together. There is no assumption that a servo command is a measured angle, and no commanded-gimbal feedforward cancellation is added.

The closely related E-Rocket uses the same broad coaxial-propeller/gimbal/Pixhawk/Pi architecture and a position/velocity/integral outer loop followed by attitude control. Its controller does not require an external gimbal-angle measurement as a feedback input. However, its preliminary controller neglects force–torque coupling under a small-gimbal-angle assumption; its indoor motion-capture result does not qualify this vehicle's GPS performance. [E-Rocket, §4.2](https://arxiv.org/html/2512.06535v1#S4.SS2)

DLR EAGLE explicitly identifies TVC position dynamics as non-minimum-phase and couples outer-loop tuning to working inner-loop attitude control. This motivates retaining direct gimbal lateral force and actuator dynamics in the check below. [DLR EAGLE, §5.3](https://elib.dlr.de/116426/1/135Dumke.pdf)

PX4 v1.17 supplies a concrete P-position/PID-velocity and horizontal tracking anti-windup implementation, although its multicopter dynamics differ from TVC. [PX4 v1.17 source](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/mc_pos_control/PositionControl/PositionControl.cpp#L114-L183)

INDI remains a possible later approach. Its input history must come from measured actuator output or an actuator model, and the launcher study identifies sensitivity to noise and delay. It is not evidence that treating the last command as exact physical gimbal position provides a robust immediate correction. [Launcher INDI, §2.2](https://arxiv.org/html/2307.00372v1#S2.SS2)

## Coupled-model validation scope

The offline `coupled_rehearsal.py` beside the summary uses production `PositionHold`, `TvcController`, allocation, actuator-chain and rigid-body equations. The plant includes direct gimbal lateral force, full inertia, servo delay and resonance, motor lag, and motor-stack reaction. The controller receives estimated body state only, not achieved gimbal angles.

These are midair controller/plant cases at a 1 m altitude target, initial horizontal speed 0.25 m/s, 100 Hz control, 10 Hz navigation, 8 ms state delay, 10 ms command delay and 2 ms plant steps. The injected 6–7 mm lateral CG offsets are hypotheses, not measurements. Altitude PID maintains height to isolate lateral behavior. Ground/contact, navigation noise, wind and battery derating are omitted. The result cannot qualify takeoff, a pilot's throttle behavior, outdoor GPS accuracy or physical flight stability.

All integrators start at zero while the full hypothetical CG offset is present from the first step. This deliberately stresses an untrimmed airborne start; it is not equivalent to a pilot already holding a fully trimmed hover before selecting GPS HOLD. In particular, the first few seconds include inner-loop trim learning as well as outer-loop response.

The old comparison uses the previous 3° position PD output limit and 2 rad/s² lateral rate-integral contribution limit. The initial candidate uses a 0.5 m/s velocity-reference limit, velocity proportional gain 0.05, velocity integral gain 0.005, 5° integral-tilt limit, 8° body-target limit, 3°/s target slew and 3 rad/s² lateral rate-integral contribution limit. Position-to-velocity gain remains 0.5/s. The candidate holds its prior attitude target and freezes outer integration while previous lateral attitude error exceeds 2° or previous gimbal/thrust allocation is saturated. Outer integration is additionally frozen below the existing inner-loop integration authority threshold.

| Case, 60 s | Maximum body tilt | Maximum XY error | XY error at 60 s | Final speed |
|---|---:|---:|---:|---:|
| Old PD, 6 mm CG, heading 0° | 4.69° | 302.20 m | 302.20 m | 7.885 m/s, drifting |
| Candidate PI, 6 mm CG, heading 0° | 7.87° | 26.99 m | 8.07 m | 0.499 m/s, returning |
| Candidate PI, 7 mm CG, heading +90° | 7.96° | 42.93 m | 26.18 m | 0.498 m/s, returning |
| Candidate PI, 6 mm CG, heading −90°, low-thrust pulse | 7.84° | 25.10 m | 7.05 m | 0.498 m/s, returning |

The pulse caps total commanded thrust at 0.85 weight for 0.5 s at simulated time 12 s. Altitude falls to 0.716 m, then recovers. In the other cases altitude remains between 0.997 and 1.002 m. No case reaches the simulation's 45° tilt cutoff. Final ten-second candidate attitude-tracking RMS is below 0.00023° in this ideal-state model; this exceptionally small number must not be interpreted as achievable sensor/vehicle accuracy.

The old case ultimately tracks its 3° body target accurately yet cannot counter the approximately 3.54° thrust-line trim implied by the 6 mm offset and 97 mm lever arm. With no aerodynamic drag in this model, the remaining acceleration accumulates into a very large excursion. The candidate eventually learns the necessary body trim, approximately 3.54° or 4.13°, and begins returning. However, the initial excursion peaks after roughly 14–19 s and is much too large to establish stationary hover. The 0.5 m/s return-speed limit then makes recovery slow.

**Outcome:** this bounded check finds no attitude divergence in these four cases, and demonstrates improvement over the old capped PD in the stipulated plant. It does **not** validate the candidate as a successful hover fix. The large initial excursion requires further analysis of initialization, bias-learning speed and coupled-loop robustness before claiming useful position retention. Actual hand contact, thrust effectiveness, gimbal tracking and the age of several plant estimates remain material limits on translating these simulations to hardware.

Per-case traces and scalar metrics are saved as `out/gps_diagnosis_20261106/*_coupled.npz` and `*_coupled.json`. Reproduce with `python out/gps_diagnosis_20261106/coupled_rehearsal.py <case>` using the case names defined in that file. This output-folder helper is an experiment artifact, not a new vehicle entry point or a flight command.


### Bounded tuning comparison and pretrimmed-start limit

A further bounded comparison used `coupled_tuning.py` with the same coupled plant and retained all unsuccessful cases. The pretrimmed cases first run the inner controller and actuator dynamics for 10 s while constraining translation to a fixed 1 m height; angular dynamics are free. The translational constraint is then released at 0.4 m/s horizontal speed. Inner-loop integrators and actuator states are retained, the outer integral remains zero, and the target is the release location. This is an artificial initialization fixture approximating prior inner-loop trim, not a simulated takeoff or evidence that the real pilot reaches this state.

All cases keep position-to-velocity gain 0.5/s, requested velocity limit 0.5 m/s, body-target limit 8°, integral-tilt limit 5°, target slew 3°/s and the 2° attitude-priority condition. The table uses the production parameter names; `kp_pos / kd_pos` is the position-to-velocity gain.

| Start and hypothesis | `kp_pos` / `kd_pos` / `ki_velocity` | Peak XY error | XY error at 60 s | Maximum body tilt |
|---|---|---:|---:|---:|
| Untrimmed, 6 mm CG, heading 0° | 0.025 / 0.05 / 0.005 | 26.993 m | 8.075 m | 7.875° |
| Untrimmed, 6 mm CG, heading 0° | 0.05 / 0.10 / 0.005 | 26.298 m | 12.213 m | 7.956° |
| Untrimmed, 6 mm CG, heading 0° | 0.075 / 0.15 / 0.005 | 26.246 m | 11.664 m | 7.968° |
| Pretrimmed, 6 mm CG, heading 0° | 0.025 / 0.05 / 0.005 | 4.736 m | 0.0146 m | 4.284° |
| Pretrimmed, 6 mm CG, heading 0° | 0.05 / 0.10 / 0.005 | 2.252 m | 0.0783 m | 6.635° |
| Pretrimmed, 6 mm CG, heading 0° | 0.075 / 0.15 / 0.005 | 2.516 m | 0.1466 m | 7.764° |
| Pretrimmed, 6 mm CG, heading 0° | **0.05 / 0.10 / 0.01** | **2.167 m** | **0.00551 m** | **6.654°** |
| Pretrimmed, 6 mm CG, heading 0° | 0.05 / 0.10 / 0.02 | 2.136 m | 0.000053 m | 6.706° |
| Pretrimmed, 7 mm CG, heading +90° | 0.05 / 0.10 / 0.005 | 3.447 m | 0.0887 m | 7.212° |
| Pretrimmed, 6 mm CG, heading −90°, low-thrust pulse | 0.05 / 0.10 / 0.005 | 2.275 m | 0.0830 m | 6.363° |

The bounded numerical recommendation is `kp_pos=0.05`, `kd_pos=0.10`, `ki_velocity=0.01`: doubling the velocity proportional gain reduced the modeled initial excursion compared with the initial candidate; increasing the integral gain from 0.005 to 0.01 improved the late residual without a significant additional peak-tilt penalty in this fixture. Doubling it again to 0.02 added little initial-excursion benefit, so that more aggressive value was not selected. The chosen case's last-10-second maximum error is 0.01465 m and maximum speed 0.001431 m/s, with no gimbal saturation or attitude divergence. These very small tail errors reflect ideal state feedback and a deterministic plant, not achievable outdoor GPS accuracy.

This choice still permits a modeled initial excursion exceeding 2 m. The untrimmed-start cases still perform poorly, and heading/pulse variants here were run at integral gain 0.005, not the final 0.01. The bounded comparison supports an experimental feedback revision, not a claim of fixed-position hover or a physical operating clearance. No further sweep, hardware movement, arm or mode command was performed by this analysis.

Reproduce each named case with `python out/gps_diagnosis_20261106/coupled_tuning.py <case>`; names and exact per-case overrides are in that helper. `coupled_tuning_manifest.json` records its hash and all ten scalar results. Existing original traces and the earlier untrimmed comparisons remain intact.
