# How the software works

One control law, written once in plain Python, runs in four places: a quick simulation, a rehearsal of the whole flight, Gazebo, and the vehicle. This guide explains the law, the four places, and where every file is. The test procedure is in [FLIGHT_TEST.md](FLIGHT_TEST.md); current readiness is in [bringup_log.md](bringup_log.md#current-state). This guide describes the code as it exists, not a validated flight envelope.

## 1. The picture

```mermaid
flowchart LR
    S[State: attitude, rates, height,<br/>optional GPS position] --> C[Control law<br/>control/]
    P[Pilot's sticks] --> C
    C --> A[Commands: two gimbal angles,<br/>two motor commands]
    A --> V[The vehicle,<br/>or a model of it]
    V --> S
```

Everything in `src/tvc_control/tvc_control/control/` is the control law: no clock, no files, no ROS. What changes between the four places is only what supplies the state and what receives the commands.

| Where | State comes from | Commands go to | Started with |
|---|---|---|---|
| Quick simulation | The exact state of an ideal plant | That plant, at 100 Hz | `python tvc.py sim`, `python tvc.py gui` |
| Flight rehearsal | A plant with a floor, seen through a model of PX4's sensors | That plant, through modelled delays, 1 ms steps | `python tvc.py fly` |
| Gazebo | Gazebo's physics, through the same sensor model | Gazebo, through ROS | `bash tools/sim/run_gazebo_linux.sh` |
| The vehicle | PX4's estimator on the Pixhawk | PX4's outputs, through ROS on the Pi | `ros2 launch tvc_control vehicle.launch.py` |

A fifth arrangement tests the last row without the hardware: the real PX4 v1.17.0 firmware running on the laptop (section 4.4).

## 2. The control law

| Stage | In | Out | File |
|---|---|---|---|
| Position (optional GPS HOLD on the vehicle) | Horizontal position and velocity error from the held target | A bounded lean | `control/position.py` |
| Altitude | Height and climb-rate error | Total thrust | `control/altitude.py` |
| Attitude | Attitude and body-rate error | Three moments | `control/attitude.py` |
| Allocation | Thrust and moments | Two gimbal angles, two motor commands | `control/allocation.py` |

`control/controller.py` provides the four stages in that order. In flight, `control/flight.py` supplies the optional GPS-hold lean target before the altitude/attitude/allocation stages; the original position controller remains available to the quick simulation. Around it:

For six-channel ESO, `control/translation.py` matches the physical gimbal-force residual
to the outer lean/vertical-force input before forming the horizontal force correction.
The final GPS norm/slew bound includes ESO; the applied target feeds outer anti-windup
and manual handover. `attitude_candidates.eso_horizontal_enabled: false` withholds only
XY compensation. Physical residual, matched model term and raw/applied targets are
distinct CSV fields. [Equations, validation and unverified hardware](CONTROL_DEVELOPMENT.md#2026-12-09-local-force-consistent-eso-correction).

| File | What it adds |
|---|---|
| `control/sequence.py` | The phases of one flight; manual ground-zero capture, optional stationary height-reference sampling and runtime altitude settings |
| `control/flight.py` | One flight as one object: the sequence, pilot sticks, independent GPS/altitude hold and the law above. The vehicle and the rehearsal both call its `step` |
| `control/motion.py` | Finite forward/right return, square, circle and figure-eight target paths, with bounded reference speed/acceleration and control-authority pauses |
| `control/stops.py` | The three situations that end a flight early |
| `control/lateral_response.py` | Validated static 2x2 map from nominal geometric moments to estimated body moments; the allocator applies its inverse once |
| `control/experimental.py` | Bounded lateral integral and directional saturation recovery, selected by profiles with `i_accel_limit` (retuned/fast_plus/sim_tuned). Optional notch remains an offline facility |
| `control/residual_model.py` | Six-output recorded-flight model, command-history actuator reconstruction and bounded online coefficient estimation |
| `control/residual.py` | Residual-aware ESO connection and constrained correction of the two rings and two motors |
| `control/translation.py` | Matched nominal-map filter, force-to-lean conversion and final horizontal target norm/slew boundary |

Things about the law that matter on the vehicle:

- **Tilt and twist are separated.** The attitude error is split into a tilt (what the gimbal corrects) and a twist about the thrust axis (what the propellers correct). Leveling does not require held compass heading. A nonzero world-referenced GPS correction does require correctly aligned heading (`control/mathx.py`, `attitude_error`).
- **The heading is not held.** In flight the roll channel only damps the rate about the thrust axis, with integral action so that unequal propellers do not spin the vehicle. GPS hold checks heading quality separately; it does not enable roll-angle hold.
- **CG compensation is a model belief.** The allocator can apply geometric feedforward from the configured CG; the level-thrust option can also change the attitude target using that belief. Both are disabled for the rebuilt, unmeasured configuration. The hover did not validate this geometry. Feedback must tolerate errors in both uses; see [the trim review](CONTROL_DEVELOPMENT.md#3-separate-four-meanings-of-trim).
- **Height control limits the climb-rate target.** This is a requested rate, not a guaranteed bound on actual motion. Take-off, hold and descent use one altitude loop with different targets.
- **Support changes the plant.** The rate integrators are frozen below the configured commanded-thrust threshold, not by a measured contact state. Both lateral integrators also freeze after lateral allocation saturation. The landing sequence disables attitude control when it enters settling. These mechanisms need transition and saturation testing.
- **The rate outputs are filtered.** Second-order low-pass filters act before allocation, on proportional and integral correction alike. Their tradeoffs and the unresolved need for the roll filter are in [the filter review](CONTROL_DEVELOPMENT.md#2-what-the-filters-actually-do).
- **The two motors are one measured surface.** Each propeller's command changes both the total thrust and the roll torque; the allocation inverts that surface.

### Axes and units

| Quantity | Convention |
|---|---|
| Body +z | The thrust axis, up through the vehicle. Rotation about it is **roll** |
| Body +x | Rotation about it is **pitch**. Nominal outer hinge; points between legs 2/3 in the 2026-10-10 build |
| Body +y | Rotation about it is **yaw**. Nominal inner hinge; image-right in the new top view |
| World | z up. x is the direction body +x pointed when the bridge started: "forward" |
| Quaternion | `(w, x, y, z)`, rotates body coordinates into world coordinates. ROS messages store `x, y, z, w`; the nodes convert |
| Motor command | 0 to 1 within the calibrated pulse range |
| Gimbal command | Radians inside the code; degrees in logs and plots |

These names are a rocket's, not an aircraft's. PX4's own frames are converted in one file, `ros/px4_convert.py`. New configuration `post_hover_20261010` uses a zero horizontal mounting offset: board arrow and body +x both face away from leg 1. `forward_azimuth_from_leg1_deg: 180` records the physical leg reference separately; it is not a second sensor rotation. PX4 FRD to project x-forward/y-left/z-up conversion still applies. See the [current and historical frame definitions](vehicle/mass_properties.md#2-frames-and-gimbal-orientation).

`vehicle.yaml: allocation.lateral_moment_response` maps nominal geometric Mx/My into estimated BODY Mx/My, in N m, with rows x/y and columns outer/inner moment. Default identity leaves allocation unchanged. The inverse follows optional BODY CG compensation and precedes the geometric solver; achieved/residual moments are returned in BODY coordinates after command limits. These are model estimates, not measured torque. Singular, nonfinite or excessively ill-conditioned maps are rejected. This map does not correct sensors, identify parameters online, or replace a delay/resonance model. Do not copy a fitted acceleration matrix without accounting for inertia. Historical analyses load each run's saved settings.

New ground-station recordings save `metadata.json` with startup shape, limits and frame identity. It identifies laptop settings, not verified deployed hardware. Replay uses that snapshot; older recordings without it retain numeric traces but show unknown geometry rather than draw the current frame.

## 3. One flight

The recorded PX4 navigation configuration uses the documented single-EKF mode
(`SENS_IMU_MODE=1`, `SENS_MAG_MODE=1`, `EKF2_MULTI_IMU=0`, `EKF2_MULTI_MAG=0`).
Stock v1.17 DDS exports estimator flags from instance 0; multiple EKFs can otherwise
select a different instance for vehicle state. Sensor-module selection/failover remains,
but multi-EKF comparison is disabled. Re-read these parameters before GPS HOLD after
any firmware/configuration change. [PX4 single-EKF configuration](https://docs.px4.io/v1.17/en/advanced_config/tuning_the_ecl_ekf#running-a-single-ekf-instance).

Controller CSV remains numeric: `position_hold_state` is 0=off, 1=calibrating,
2=ready, 3=on, 4=unavailable; `altitude_hold_state` is 0=off, 1=ready, 2=on,
3=unavailable; `position_test_state` is 0=idle, 1=running, 2=settling, 3=complete,
4=stopped. `position_test_pattern` is the index in `control/motion.py:MOTION_PATTERNS`
or -1 before selection. Human-readable states/reasons, selected height and XY targets
are in `/tvc/debug`, rosbag and station JSONL. The rosbag also records mode/test requests,
the full GPS receiver message, local position and estimator flags with source timestamps.

`settings/flight.yaml` describes the vertical mode, timing, GPS-reference conditions and stops. The station's pilot setup starts with transmitter throttle; **ALT HOLD** can take over height after manual takeoff. **GPS HOLD** independently controls lateral lean. [FLIGHT_TEST.md](FLIGHT_TEST.md) owns the operating procedure and acceptance gates.

The separate `vertical:=height` mission first collects 10 stationary, disarmed seconds of valid PX4 fused height. It freezes that relative zero at arming so motor-spool pressure changes do not move the ground reference. During disarmed collection, duplicate samples add no time; gaps, motion and estimator resets restart the window. A vertical reset after arming invalidates the reference and uses the existing height-unavailable sequence behavior. Runtime **ALT HOLD** in `vertical:=stick` uses the existing displayed manual ground zero captured in IDLE/SPOOL and frozen for flight; it adds no 10-second height gate. Neither reference measures true ground clearance or removes thrust-dependent pressure error. The [barometer assessment](vehicle/barometer_validation_20261106.md) explains why no additional altitude filter or fitted propwash correction was enabled.

## 4. The four places, one by one

### 4.1 Quick simulation

```bash
python tvc.py gui
python tvc.py sim --duration 10 --altitude 2.5 --output out/climb
python tvc.py sim --no-position-hold --yaw 5
python tvc.py plot out/climb.csv out/climb.png
```

`simulation.py` starts airborne with the exact state and holds attitude, altitude and position: an experiment on the control law, not a flight. `gui` is the same run with sliders and a CAD view (`gui.py`, `view3d.py`); its edits last for the session. Both write a CSV and a four-panel PNG.

### 4.2 Flight rehearsal

```bash
python tvc.py fly --pilot
python tvc.py fly --pilot --push 0.3@12@30        # 0.3 N at 12 s toward 30 degrees
python tvc.py fly --stop-at 10                    # situation 1
python tvc.py fly --controller-dies-at 10         # situation 3
python tvc.py fly --height-error 0.5              # the barometer reads 0.5 m too high under thrust
python tvc.py fly --vertical stick --pilot        # the pilot holds the height
python tvc.py fly --pilot --gains sim_tuned       # another gain profile of gains.yaml
```

`flight_sim.py` runs the vehicle's own flight logic against a plant that has what the quick simulation leaves out: the floor under three feet, PX4's state (100 Hz, noisy, biased, late, with a barometer's idea of height), the delay to the outputs, battery sag, ground effect, and an autopilot that arms and disarms. `--pilot` adds a simulated person on the right stick; without one the vehicle drifts away, as the real one will. It prints the events and the figures of the run and writes `out/flight.csv` and `out/flight.png`.

### 4.3 Gazebo

```bash
bash tools/sim/run_gazebo_linux.sh gazebo_flight.csv 60
bash tools/sim/run_gazebo_linux.sh gazebo_stop.csv 40 stop_after_s:=10
python tools/analysis/flight_report.py out/gazebo_flight.csv
```

Needs Linux with ROS 2 Jazzy and Gazebo Harmonic: WSL Ubuntu, or the dev container (`docker/dev/Dockerfile`; in VS Code, **Dev Containers: Reopen in Container**; `tools/sim/run_gazebo_docker.sh`). From Windows: `wsl -d Ubuntu-24.04 -- bash /mnt/c/.../tools/sim/run_gazebo_linux.sh ...`, with `MSYS_NO_PATHCONV=1` in front from Git Bash.

```mermaid
flowchart LR
    G[Gazebo physics] -->|exact odometry| A[gazebo_bridge_node]
    A -->|/tvc/state, /tvc/autopilot| C[controller_node]
    C -->|/tvc/command| A
    A -->|joint angles, rotor speeds| G
    C --> CSV[CSV log]
```

`gazebo_bridge_node` stands where `px4_bridge_node` stands on the vehicle. It hands the controller the state as the vehicle would get it (the sensor model of `vehicle.yaml`), delays the commands by the measured gimbal dead time and motor lag, plays the autopilot (arms once, disarms when a flight ends), and ends a flight in the same three situations. The controller node is the same program as on the vehicle.

| Launch argument | Meaning |
|---|---|
| `scenario:=flight` (default) | From the floor: climb, hold, land, as on the vehicle |
| `scenario:=recover` | Airborne at 2 m and tilted, altitude and position hold: the comparison with the quick simulation (`tools/sim/compare_gazebo_python.py`) |
| `vehicle_sensors:=false` | The exact state instead of the sensor model |
| `match_python_actuators:=false` | Gazebo's own near-instant actuators |
| `height_m`, `hold_s` | As in `flight.yaml` |
| `stop_after_s`, `freeze_state_after_s` | Someone stops it; the state stops arriving |
| `gui:=false` | No window |

The launch builds the Gazebo model from the settings each time (`gazebo/generate_model.py`): the configured mass, CG and inertia spread over the body, two rings, two propellers and three legs. It does not read the CAD; the mesh is only the picture. `tests/test_gazebo_model.py` checks that the built model has the configured mass properties.

### 4.4 PX4 in software

```bash
bash tools/sim/px4_sitl.sh start
bash tools/sim/px4_sitl_tests.sh
bash tools/sim/px4_sitl.sh stop
```

The PX4 v1.17.0 firmware, built for the laptop, with the DDS agent and the vehicle's own programs. PX4 simulates a quadrotor there, so its results cover the controller/autopilot interface and stops, not this vehicle's flight dynamics. The stop suite runs a whole flight, the stop command, the simulated transmitter's kill switch, a tip-over, a dead controller and a dead Pi. `tools/sim/sitl_navigation.py` separately checks reference readiness, ON/OFF and GNSS-loss release while disarmed, temporarily disabling and restoring GNSS fusion in the simulator. What SITL needs is at the top of `tools/sim/px4_sitl.sh`; on the team's laptop it is installed in WSL.

The helper requires the official `px4_sitl_nolockstep` build so that simulator source time and the ROS wall clock remain compatible. `TVC_SITL_BUILD` can select another verified no-lockstep build; `TVC_WS` selects the rebuilt ROS workspace. The GPS positive test uses simulator startup `EKF2_HEAD_NOISE=0.15` to supply a heading estimate below the production uncertainty gate. This is a declared test input, not a physical Pixhawk tuning change; production freshness and heading limits remain in force. The navigation test restores the prior simulator GNSS fusion setting after the loss/recovery check.

SITL uses `TVC_SITL_DOMAIN_ID=28` by default and localhost-only DDS on both PX4's Agent participant and ROS. Domain 0 is rejected because the physical Pi uses it. Keep the same nonzero override (1..232) for all helpers. The helper checks that PX4's startup script applies the domain and `UXRCE_DDS_PTCFG=1` before DDS starts, refuses an already-running local PX4/Agent, and verifies isolation before shell commands or the test suite. A namespace alone is not this separation. `bash tools/sim/px4_sitl.sh check` reports verified isolation; failed or missing checks must not be bypassed. See [PX4 v1.17 startup](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/ROMFS/px4fmu_common/init.d-posix/rcS) and [DDS participant configuration](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/uxrce_dds_client/module.yaml).

## 5. On the vehicle

The Pi runs ROS 2 in Docker (`docker/pi/`); the DDS agent that talks to the Pixhawk starts at boot. How to reach the Pi and the Pixhawk is in [AGENTS.md](../AGENTS.md), section 5; the run procedure is in [FLIGHT_TEST.md](FLIGHT_TEST.md#5-running-a-test).

```mermaid
flowchart LR
    PX[PX4 on the Pixhawk] -->|uXRCE-DDS, 921600 baud| B[px4_bridge_node]
    B -->|/tvc/state, /tvc/autopilot| C[controller_node]
    C -->|/tvc/command| B
    B --> PX
    C -->|/tvc/debug| T[telemetry_stream]
    T -->|SSH| GS[ground station]
    PX -->|SiK radio| GS
```

| Program (ROS nodes: `ros2 run tvc_control ...`) | What it does |
|---|---|
| `python3 tools/analysis/eso_force_validation.py` (laptop) | Offline 6-DOF/actuator regression, five synthetic conditions and PI/ESO/LQR XY off/on. Writes metrics, source hashes and sampled traces to `out/eso_fix_20261209/coupled/`. `--velocity-noise 0.01` adds a paired velocity-noise sensitivity; no vehicle commands |
| `python3 tools/analysis/eso_log_bandwidth.py` (laptop) | Offline fixed-flight-trajectory ESO bandwidth replay, test-window scoring and five PNG/SVG figures. Preserves archived models/commands; conditional estimation metrics do not establish a changed flight. `--plots-only` re-scores tests and plots stored estimates |
| `python3 tools/analysis/eso_combination_screen.py` (laptop) | Ranks 10,000 joint observer-bandwidth vectors from the stored real-test replay, preserving ARM pairing and worst test-type/horizon median error. Leave-one-ARM/date sensitivity; `--simulate --workers 2` compares selected/configured/mean-only vectors in the coupled model |
| `python3 tools/analysis/flight_reanalysis_20261209.py` (laptop) | Offline recovered-flight analysis: pinned Pi/native source snapshots, 107-run census, MCAP prefix/schema audit, 32-record source reconciliation and 24 PNG/SVG figures. Reuses the baseline figure methods; NumPy/SciPy/Matplotlib/PyYAML/pyulog and `mcap-ros2-support` required. No vehicle commands |
| `python3 tools/pi/fetch_flight_logs.py` (Mac/laptop) | Through SSH alias `ugrp3-hotspot`, selects Pi runs from recorded ARM evidence, retains unclassified incomplete runs, and fetches only missing/changed files into `logs/pi_recovery_*/`. Ignores folder dates; reuses verified size/mtime fingerprints so unchanged CSVs/bags are not rescanned or rehashed. New/changed files receive SHA-256 verification. `--verify-all` requests a full audit; no source deletion or vehicle commands |
| `px4_bridge_node` | Translates PX4 state and navigation validity into the topics below, and ends a flight in the three stop situations. Never arms, never selects a mode. `motors_enabled:=false` (the default) keeps the motors stopped whatever is commanded |
| `controller_node` | One control step for every state that arrives; writes the run's CSV |
| `px4_status` | Prints armed, mode, arming checks, failsafe flags, battery, sticks and aux channels, and whether PX4 has a height estimate. Read-only |
| `python tools/analysis/gps_report.py` (laptop) | Plots a ground-station GPS demonstration and measures reception after the outdoor marker. See the [stationary test](#stationary-gps-reception-check) |
| `python3 tools/analysis/bag_height_sources.py RUN...` (WSL) | Prints PX4 height and raw GNSS altitude changes before arm from Pi bags; [November 28 comparison](vehicle/flight_session_20261128.md#would-gnss-height-have-reduced-this) |
| `python tools/analysis/barometer_report.py` (laptop) | Replays the archived floor and November height records, compares a 10-second zero and causal filter candidates, and writes `out/barometer_20261106/`; [method and limits](vehicle/barometer_validation_20261106.md) |
| `tools/sim/sitl_navigation.py` (WSL) | Exercises GPS-reference readiness, ON/OFF and invalid-navigation handling while disarmed in isolated PX4 SITL; no vehicle-dynamics qualification |
| `px4_command -p action:=...` | `offboard`, `arm`, `disarm`, `stop`, `reboot`, and `actuator_test` (one output while disarmed: `-p output:=servo1 -p value:=0.5 -p duration_s:=2.0`). Refuses to arm without the transmitter or with the kill switch engaged |
| `bench_command` | A fixed gimbal angle, a sine, a frequency sweep of one ring or a motor command instead of the controller, for bench tests of the outputs; can record the body rates next to the command |
| `tilt_check` | The hand-tilt check: says which way the vehicle leans and which way the gimbal answers |
| `telemetry_stream` | Prints live state as JSON lines at 20 Hz. Input accepts `arm`, `stop`, `position_hold_on`, `position_hold_off`, `altitude_hold_on <height_m>`, `altitude_hold_target <height_m>`, `altitude_hold_off`, `position_test_start <pattern>` and `position_test_stop`. The station uses the existing run's SSH stream |
| `python tools/analysis/hover_audit.py` (laptop) | Reprocesses the first hover's saved CSV/settings and PX4 ULog, replays PID/filter/allocation outputs and writes a figure, JSON and replay CSV under `out/hover_audit/`; no hardware connection |
| `python tools/analysis/hover_identification.py` (laptop) | Fits direct, coupled and alternative-delay lateral models to saved hover commands; checks held-out segments and independent ring sweeps; writes `out/hover_compare/identification.json` |
| `python tools/analysis/hover_compare.py` (laptop) | With `--mount-stress`, also runs 156 cases of common-frame and independent-ring direction error, using archived hover settings. Runs the baseline and opt-in experimental controller on those fitted models, with unknown plant bias, limits and delay/noise stresses; writes comparison CSVs, JSON and a Korean figure to `out/hover_compare/`. See [scope and limitations](vehicle/hover_controller_comparison.md); this does not select vehicle gains |
| `python tools/analysis/hover_verify.py` (laptop) | Independently checks future-state exclusion, the defined initial-snapshot boundary, integration-step sensitivity and identification/replay agreement; writes `out/hover_compare/verification.json` |
| `python tools/analysis/frame_audit.py` (laptop) | Checks original/converted attitude-rate consistency, archived PX4 board settings and hover servo command/output assignments; writes `out/frame_audit.json`; no hardware contact |
| `python tools/analysis/gimbal_frame_validation.py` (laptop) | Checks a fixed frame rotation against five single-ring sweeps across frequency and fixture conditions; compares delay assumptions; writes `out/frame_validation/sweeps.json` and `.png`. `--segment-s 2` or `6` checks spectral-window sensitivity |
| `python tools/analysis/hover_hypotheses.py` (laptop) | Compares fixed-frame, general coupling and long-delay hypotheses using recorded hover commands and held-out tails; obtains the fixed test angle independently from standing sweeps; writes JSON, CSV and PNG under `out/frame_validation/`; see [interpretation limits](vehicle/frame_and_delay_validation.md) |
| `python tools/analysis/session_onboard_20261104.py` (laptop) | Inventories complete U109–119, associates Pi/ground-station records and measures whole powered intervals; writes `out/todays_tests_20261104/` |
| `python tools/analysis/archive_audit.py --preserve-recent` (laptop) | Verifies every received November 3–4 original against its acquisition hash and any existing preservation receipt. Writes `docs/vehicle/data_catalog/session_preservation_20261104.json`; a missing or changed original stops the check without replacing the receipt. Includes short/failed/handling records regardless of website selection; no hardware access or original edits |
| `python tools/analysis/session_returns_20261104.py` (laptop) | Reuses the all-return detector on November trials; audits causal crossing features, compares whole-flight-held-out predictors and retains hand/line disturbances and censored outcomes |
| `python tools/analysis/session_model_20261104.py all` (laptop) | Replays the actual controller in full physical rollouts, compares 13 load models on whole-flight holdouts, restores all historical gain settings and checks 31 gain sets with paired stresses and numerical-step sensitivity |
| `python tools/analysis/session_video_20261104.py publish` (laptop) | Connects preserved new/old videos, frozen manual contact annotations and existing forecasts; writes a synchronized local viewer, context-labeled predictions/returns and a thrust-axis spin census. `web_media` creates full-length VP8/Opus browser copies with baked display rotation and source/output hashes (`--video NAME` limits it to one included file). `viewer` rebuilds the full-duration player for the two selected latest videos and four core historical runs, and integrates it into the existing experiment atlas. It exports whole-video CSV/PNG using verified browser copies. `prepare`, `match`, `features`, `plots`, `old_frames` reproduce source preparation |
| `python tools/analysis/session_20261106.py --historical` (laptop) | Builds all eight November 6 flight exports plus recovered U113/U119 native-Pi exports in `out/session_20261106/`: JSON, native-rate clipped CSV, full-channel PNG and XY plots. Uses archived run settings and aligned Pi/PX4/GS evidence; clips only the derived view to ARM plus three seconds on each side. Interactive records preserve extrema in 25-sample blocks and mode edges; raw originals and native-rate exports remain unchanged |
| `python tools/analysis/session_video_20261106.py prepare <source-folder>` (laptop) | Preserves the five supplied November 6 MP4s with hashes and prepares metadata/contact sheets. Follow with `web` for full-length VP8/Opus browser copies, `match` for audio candidates, and `publish` for the reviewed mapping catalogue and alignment figures. Confirmed, probable and unassigned clips remain distinct; no capture time is inferred from forwarded filenames |
| `python tools/analysis/u139_hold_review.py` (laptop) | Separates U139's moving target capture, settled GPS HOLD and final hand-push upset. Checks prepared values against the native Pi CSV and writes phase/terminal plots plus a source-hash receipt in `out/u139_hold_review/`; [interpretation and video timing](vehicle/u139_hold_review_20261106.md) |
| `python tools/analysis/u139_model_review.py` (laptop) | Starts U139 push branches from measured 13-state initial conditions and reconstructed past controller/actuator memory. Compares nominal, voltage-corrected and pre-push load-residual plants, with closed-loop and short recorded-input diagnostics, start/end sensitivity and no future state feedback; [results and required preserved inputs](vehicle/u139_model_review_20261107.md) |
| `python tools/analysis/u139_cap_review.py` (laptop) | Offline U139 thrust-cap comparison across the two smaller pushes and final strong push. Preserves downstream motor clipping, separates observed-window comparisons from hypothetical recovery continuation, and leaves production voltage compensation disabled; [interpretation](vehicle/u139_thrust_cap_review_20261107.md) |
| `python tools/analysis/u139_model_refinement.py --stage replay` (laptop) | Replays the frozen single-parameter model candidate against withheld episode segments and a quiet negative control. The original `fit` selected zero added damping, so no improved model was accepted; [protocol, outcome and matched PWM comparison](vehicle/u139_model_refinement_20261107.md). Requires the preserved protocol, initialization cache and frozen JSON in `out/u139_model_refinement/` |
| `python tools/analysis/u135_model_review.py --stage run` (laptop) | Replays the frozen U135 cross-flight evaluation using its archived PD controller, native Pi/PX4 navigation and the unchanged U139 physical model/load residual. All seven reviewed hand episodes are included or explicitly contact-censored; [results and preserved dependencies](vehicle/u135_u139_disturbance_comparison_20261107.md). Requires the existing protocol and source manifests in `out/u135_review/`; `--stage protocol` refuses to replace an existing protocol |
| `python tools/analysis/disturbance_attitude_model.py --stage evaluate` (laptop) | Replays three frozen attitude-only torque-model candidates on withheld U135/U139 responses. Requires preserved protocol, historical sources and frozen models in `out/disturbance_attitude_review/`; the fitted family failed acceptance, so do not refit on evaluation episodes. [Method and results](vehicle/disturbance_attitude_improvement_20261107.md) |
| `python tools/analysis/disturbance_attitude_control.py` (laptop) | Compares gain and transient-integral candidates with common measured initial states and past controller/actuator memory. Scores attitude/rate/command responses with prescribed thrust/reference. Supplemental delay and summary commands are in the linked report; no hardware access or production changes |
| `python studies/attitude_learning/gain_sweep.py` (laptop) | Separate research folder: 100-combination train-only PID search followed by fixed shortlist evaluation. Current baseline retained; [results](../studies/attitude_learning/REPORT.md) |
| `python -m studies.attitude_learning.full_state_residual.simulation` (laptop) | Compare lateral and four-actuator residual compensation in simulation after fitting on archived Pi recordings. [Replay, fitting and plotting commands](../studies/attitude_learning/full_state_residual/README.md) |
| `python tools/analysis/tune_controllers.py PLAN.json --output OUTPUT --workers 4` | Screen finite controller settings on common development cases. `--evaluate` uses the frozen selections on reserved cases. Rankings include the measured-resonance guard (12 Hz ring and 30 Hz axial response limits). [November 29 full-LQR/ESO results](../out/controller_tuning_20261129_full/RESULTS.md) |
| `python studies/attitude_learning/benchmark.py --stage training` then `python studies/attitude_learning/train.py` (laptop) | Generate declared synthetic training tasks with causal observation labels and fit a task-level residual representation. Refuses to replace the frozen representation; [full sequence and dependencies](../studies/attitude_learning/README.md) |
| `python studies/attitude_learning/benchmark.py --stage evaluate` and `python studies/attitude_learning/measured.py` (laptop) | Evaluate fixed research controllers on separate synthetic tasks and recorded U135/U139 initial states; no actual ring/RPM or future-state feedback |
| `python studies/attitude_learning/representation_check.py` (laptop) | Compare frozen learned, random and linear feature maps with equal support/query heads on heldout causal proxy labels; no encoder refit |
| `python studies/attitude_learning/innovation_ablation.py` (laptop) | Separately labelled post-hoc normalized-linear predictor with the same innovation filter; preserves the original seven-method results |
| `python studies/attitude_learning/plots.py` (laptop) | Plot all original fixed methods, failures and actual-response comparisons; `--innovation-ablation` writes only the supplementary structural comparison |
| `python studies/attitude_learning/compensation_review.py` then `python studies/attitude_learning/shared_bias_review.py` (laptop) | Preserve v1 and compare fixed-trim and shared-integral compensation on the same nine measured origins/three models; the second study is explicitly post-hoc. [Equations, outcomes and limits](../studies/attitude_learning/COMPENSATION_REVIEW.md) |
| `python studies/attitude_learning/data_use_review.py` (laptop) | Audit synthetic feature coverage and real-log prediction using a past-only fitted head, frozen on the subsequent query; this diagnostic is separate from simulated control. [Method fidelity and information use](../studies/attitude_learning/METHOD_AUDIT.md) |
| `python studies/attitude_learning/compensation_actual_plot.py` (laptop) | Plot actual attitude/rates/commanded rings against frozen shared-bias predictions at the three primary measured origins; no simulation rerun or interpolation |
| `python studies/attitude_learning/publish.py` (laptop) | Check named artifact/upstream hashes, generate the local study gallery and link it from the existing U135/U139 atlas; requires the existing localhost review server, never restarts or deploys vehicle software |
| `python -m studies.attitude_learning.flight_domain.experiment --stage training --workers 4`, then `python -m studies.attitude_learning.flight_domain.train --epochs 100` (laptop) | Flight-domain research: declared actual training intervals, matched-filter residuals and independent DAIML implementation. Existing artifacts are protected; see the [exact reproduction sequence](../studies/attitude_learning/flight_domain/README.md) before running |
| `python -m studies.attitude_learning.flight_domain.refinement --stage development --workers 4`, then `--stage final` (laptop) | Select 32 research configurations on development only, freeze hashes, then compare eight methods on separate synthetic tasks and measured initial conditions. No production controller entry point |
| `python -m studies.attitude_learning.flight_domain.matched_basis --stage run --workers 4` (laptop) | Additional constant-feature comparator with the selected learned controller's identical gains; requires its pre-result declaration and completed primary evaluation |
| `python -m studies.attitude_learning.flight_domain.prediction_audit --selection out/attitude_learning/flight_domain/refinement/selection.json --representation out/attitude_learning/flight_domain/learning/representation_100.json` (laptop) | Freeze a head fitted to three seconds of real past data and diagnose subsequent residual prediction and training-support coverage; no controller retuning |
| `python -m studies.attitude_learning.flight_domain.summarize`, `python -m studies.attitude_learning.flight_domain.final_audit --write-receipt`, then `python -m studies.attitude_learning.flight_domain.plots` (laptop) | Read-only event-weighted summaries, independent integrity checks and all-method figures; require complete final receipts. [Scope and results](../studies/attitude_learning/flight_domain/REPORT.md) |
| `python -m studies.attitude_learning.adaptive_setups.parameter_mpc_study --stage development --workers 2`, then `python -m studies.attitude_learning.adaptive_setups.parameter_mpc_guarded_final --workers 2` (laptop) | Research-only projected parameter adaptation and constrained linear attitude MPC. First create its protocol; exact sequence and non-overwrite rules are in the [README](../studies/attitude_learning/adaptive_setups/README.md) |
| `python -m studies.attitude_learning.adaptive_setups.ilc_study --stage development --workers 2`, then `python -m studies.attitude_learning.adaptive_setups.ilc_guarded_final --workers 2` (laptop) | Select feedback/ILC settings on development tasks; final conditions learn only from four designated support trials before frozen queries. Reuse/negative controls remain separate |
| `python -m studies.attitude_learning.adaptive_setups.parameter_mpc_plots`, `python -m studies.attitude_learning.adaptive_setups.ilc_study --stage plots`, then `python -m studies.attitude_learning.adaptive_setups.publish` (laptop) | Read-only summaries and local gallery after completed guarded evaluation and independent audit; then the existing study publisher updates atlas links |
| `python -m studies.attitude_learning.sequential_campaign.publish` (laptop) | Publish the completed A–E authority/PID, observer, predictive, repeated-motion and guidance comparisons. Sequential commands, corrections, source versions and follow-ups are in the [README](../studies/attitude_learning/sequential_campaign/README.md); no hardware/deployment |
| `python -m studies.attitude_learning.sequential_campaign.angle_p_only` (laptop) | Compare angle P 2.25 and 2.50 from measured U139 disturbance states, holding rate gains fixed. Writes paired responses, rebound/limit metrics and plots to `out/attitude_learning/angle_p_only_20261114/` |
| `python -m studies.attitude_learning.paper_reproduction.publish` (laptop) | Publish the completed Linsen/Spannagl nonlinear-MPC comparison, measured-origin plots and source/data split. Reproduction stages and limitations are in the [README](../studies/attitude_learning/paper_reproduction/README.md) |
| `python -m studies.attitude_learning.research_selection.publish` (laptop) | Publish the verified coupled-loop, constrained ILC and convex experiment-design results without importing production code. Source boundaries and frozen-version reproduction are in the [README](../studies/attitude_learning/research_selection/README.md) |
| `python -m studies.attitude_learning.research_selection.evaluate_full_loop run --workers 2` (isolated frozen research tree only) | Verify/resume168 fixed U139 forecasts with future height/position feedback. The live tree changed concurrently; use the exact archived-source snapshot and commands in the [verified report](../out/attitude_learning/research_selection/full_loop/verified/REPORT.md), not incompatible current settings |
| `python -m studies.attitude_learning.research_selection.robust_ilc_plots` (laptop) | Independently recompute recorded learning scores, frozen query corrections and provenance without importing vehicle/simulator modules; does not rerun learning |
| `python -m studies.attitude_learning.research_selection.guidance_screen run` (laptop) | Frozen18-case point-mass SOCP screen for2m/4m guidance. Conditional force/speed assumptions, no attitude/servo/PID tracking. [Scope, results and recent guidance implementation plan](../studies/attitude_learning/research_selection/ONBOARD_GUIDANCE.md) |
| `python -m studies.attitude_learning.newton_end_to_end.return_training all`, then `python -m studies.attitude_learning.newton_end_to_end.return_evaluate` (laptop) | Train direct actuator and attitude-target PPO at 100 Hz in Newton. Compare braking and return with fixed braking PD, PID and ESO on frozen pushes. [Runtime and reproduction](../studies/attitude_learning/newton_end_to_end/README.md#braking-and-return-at-100-hz) |

| Topic | Type | Carries |
|---|---|---|
| `/tvc/state` | `nav_msgs/Odometry` | The state the controller uses, in this project's frames |
| `/tvc/autopilot` | `tvc_msgs/AutopilotState` | Armed, Offboard, height validity/reset, navigation sample/quality/reset metadata, sticks, kill switch, battery, last flight end and loop timing |
| `/tvc/command` | `tvc_msgs/ActuatorCommand` | Gimbal angles and motor commands |
| `/tvc/debug` | `tvc_msgs/ControlDebug` | The inside of each control step, for logs and the ground station |
| `/tvc/position_hold` | `std_msgs/String` | Operator `on`/`off` request; the controller reports the accepted state and reason on `/tvc/debug` |
| `/tvc/altitude_hold` | `std_msgs/String` | Enable with `{"enabled":true,"target_m":0.7}`, retarget an existing hold with `{"target_m":1.0}`, or release with `{"enabled":false}`. Configured presets only. Actual state on `/tvc/debug` |
| `/tvc/position_test` | `std_msgs/String` | JSON `{"pattern":"forward_2m"}` or `{"stop":true}`; pattern names come from `MOTION_PATTERNS`; STOP freezes the target while GPS HOLD continues |
| `/tvc/operator_result` | `std_msgs/String` | Actual HOLD/ALT/TEST request acceptance or refusal and reason; recorded in rosbag and forwarded into ground-station events. Current mode still comes from `/tvc/debug` |
| `/tvc/stop` | `std_msgs/String` | A text ends the flight, with that text as the reason. `landed` is how the controller ends a normal one |

Follow [AGENTS.md, rule 4](../AGENTS.md#4-working-rules-set-by-the-team) for actuator motion, arming and the narrowly defined propellers-on exceptions. Switch the transmitter on before arming. During a run, use its existing container for commands.

For field use, join the Pi's `ugrp3` hotspot on the laptop. The Pi's AP address is fixed at `10.42.0.1`, reached through SSH alias `ugrp3-hotspot`; it does not depend on a school network or its DHCP address. The Pi is configured to start this hotspot by default. The campus profile is a manually selected backup (`ugrp3-wifi`), whose current address must be verified if DHCP changes it. A manually connected Pi network remains selected while connected. The station runs locally, including its display, map assets, commands and recordings, so internet is not required. If the laptop has only the Pi hotspot connection, internet and the cloud assistant are unavailable; keep a separate internet link for cloud-assisted work. The team selects the laptop Wi-Fi network; assistants do not change Windows network settings. Verify laptop association and SSH access before a run; see [the bring-up log](bringup_log.md#current-state) for what was actually checked.

Start the laptop station with `python -m ground_station --pi ugrp3-hotspot --radio COM4`. It looks for a running `vehicle.launch.py` on the Pi and starts telemetry inside that container with `docker exec`. You can open the station before a vehicle run starts. When the run ends, the station looks for the next run automatically. With zero or multiple vehicle runs it waits and keeps ARM disabled. The radio can still show PX4 state during this wait.

If SSH becomes unreachable and no telemetry stream remains, the station keeps retrying known addresses in bounded rounds. Candidates come from `connection.candidate_aliases` in `settings/station.yaml`, the Pi's reported Wi-Fi addresses, previously verified endpoints in `out/ground_station/pi_addresses.json`, and mDNS through `connection.discovery_hostname`. It tries the selected SSH route first, allows up to five seconds for interface enumeration and mDNS, then checks at most four candidate addresses per round with a 30-second cooldown. Larger candidate lists rotate between rounds. Cached and discovered addresses must still pass strict SSH verification against the original Pi identity before use; the cache never establishes trust. The verified route is shared by telemetry and operator commands. An existing stream keeps its STOP path during an inventory failure. Reconnection only attaches to an existing run: START RUN and ARM remain separate operator actions. Campus Wi-Fi may block mDNS, so an unknown new DHCP address can still require a hotspot or Ethernet connection before the station can learn it. The fixed hotspot address avoids that dependency for field use.

The station's **학교 Wi-Fi** and **Pi 핫스폿** buttons request a change on the Pi only. The laptop's network settings remain unchanged. Campus mode can preserve laptop internet when both devices use the school network; hotspot mode uses `ugrp3` at `10.42.0.1`, and the team joins it on the laptop when needed. The server requires a current Pi connection token, fresh network status and verified DISARM status. If fresh radio or bridge evidence is unavailable, the button remains clickable and the server performs an on-demand, read-only DDS check of PX4 through the Pi before switching. A known armed state or a failed disarm check refuses the request. Cached bridge data without explicit receive-age metadata does not qualify. The helper acknowledges first and switches after a short delay; the displayed mode changes only after Pi status confirms it. ARM and run management wait while a transition is pending, including when its acknowledgment is lost; STOP remains available on any surviving stream. If campus connection fails, the helper attempts to restore the hotspot. These requests do not start a vehicle run, arm it or change the Pi's boot network preference.

From the page, click **START RUN**, choose **Setup**, **Controller** and **Gains**, and confirm the current physical setup. **Props-off bench** inhibits motors and uses a 20% cap. **Pilot throttle, overhead safety line** enables motors and requires the team's stage 0 verification and authorization in the same session. Both use pilot throttle. The station's gain list is in `settings/station.yaml`. `fast_plus` is the flown PI baseline, `sim_tuned` identifies the November 29 profile, and `pi_eso_delay` is the December 2 offline-selected profile for PI+ESO. Starting checks the live DDS arming state before launching the bridge, creates one persistent run with its CSV/rosbag, and attaches telemetry automatically. The controller and gains are in `run.txt`. The `pilot_lean_deg` launch argument sets the lean scale for a matched-pulse test.

The station offers PI (`pi`, default), PI + six-channel ESO (`pi_eso`), full LQR + six-channel ESO (`lqr_eso`) and the same with the adaptive four-actuator residual (`lqr_eso_adaptive`). `lqr` (no ESO), `lqr_eso_fixed` and actuator-aware INDI (`indi`) remain implemented research baselines selectable by launch argument. ESO scope (`eso_channels`) and LQR scope (`lqr_scope`) are settings in `flight.yaml` `attitude_candidates`, so the two-channel ESO and gimbal-only LQR remain reproducible for comparison. The direct vehicle launch defaults to `fast_plus` for plain PI and `sim_tuned` for the other controllers. Residual modes require the fitted `residual.yaml` beside `flight.yaml`. The CSV records six residual predictions, four command changes, adaptive updates, `eso_accel_z_rad_s2` and the three translational ESO estimates `eso_trans_a{x,y,z}_mps2`. [Selected settings and evaluation](../out/controller_tuning_20261129_full/RESULTS.md). The equivalent launch argument is `attitude_controller:=lqr_eso`. Keep the gain profile fixed when comparing methods. For LQR, the gains menu sets the PI used during the low-thrust transfer and the axis PIDs the gimbal-only scope keeps. See [controller development](CONTROL_DEVELOPMENT.md#2026-11-29-simulation-selected-candidates).

When live controller data arrives, click **ARM**: it selects Offboard and arms once PX4 confirms the mode (2026-11-29). **SWITCH** changes the controller and gain profile of the running launch while disarmed; each CSV row records the controller and gains in use. Transmitter loss and PX4 battery warnings at CRITICAL or higher start an automatic LAND in place. Since December 4, low remaining flight time is recorded as a warning and leaves ALT HOLD selected. **END RUN** requests SIGINT and recorder closure for the identified disarmed run. **PI POWER OFF** asks for confirmation, closes a connected disarmed run and waits for it to exit, checks PX4 is disarmed, closes the station recording and requests Pi shutdown. Wait for the Pi's solid red LED before disconnecting power. STOP ends flight while the persistent controller remains available for rearming. A failed start leaves a `station_*_start.log` in the Pi's `~/tvc-logs` folder. [PX4 v1.17 Offboard requirements](https://docs.px4.io/v1.17/en/flight_modes/offboard).

To follow only one named run, add `--container RUN_CONTAINER`. Omit `--radio` to leave the serial port free for a separate readback. Reuse the station on port 8770. The right stick leans the vehicle only above the sequence's integral threshold; a response test on a line at lower thrust asks for it with `pilot_lean_supported:=true` ([FLIGHT_TEST](FLIGHT_TEST.md#restrained-rc-target-response)). `gains:=candidate` selects the unvalidated lateral candidate of `gains.yaml` for one run.

The station's ARM button uses the same ordinary command builder as `px4_command` in the existing telemetry process. PX4 still decides whether arming passes. The Pi rechecks fresh bridge/command data, Offboard, preflight checks, RC, kill and zero idle commands immediately before sending. The throttle and freshness limits are in `settings/px4.yaml`, `arming`. After a kill, release the kill switch and lower the throttle, then ARM becomes available again. A persistent vehicle launch supports repeated arming with one CSV/rosbag; station flight recordings split automatically at each armed interval. The station and radio rates are display rates; the controller CSV/rosbag and Pixhawk ULog retain their own rates.

### Operator conditions

2026-11-10 소스 기준. 배포 여부는 [현재 상태](bringup_log.md#current-state), 실제 출력·복귀 동작 변경은 [제어 변경표](CONTROL_DEVELOPMENT.md#2026-11-10-운용-조건-단순화와-실제-제어-동작-변경)를 확인한다.

| 조작/제어 | 남은 조건과 만족하지 않을 때의 동작 |
|---|---|
| STOP | 송신 가능한 기존 연결로 즉시 시도. 화면 자료 나이·READY·준비 작업 때문에 잠그지 않음. 실제 연결이 없으면 전달 실패를 표시. 스페이스 단축키는 입력창·선택창·버튼·편집 요소 밖에서만 작동 |
| GPS/ALT ON, TEST START | 같은 실행에 연결된 writable stream, 유효한 요청 값. 지상국의 오래된 READY 복제 검사는 제거하고 Pi가 아래 조건으로 수락/거절. `sent`는 수락/작동 확인이 아님 |
| GPS/ALT OFF, STOP TEST | 같은 실행의 살아 있는 송신 경로만 필요. 오래된 센서/화면 자료나 다른 작업의 busy 상태로 차단하지 않음. 취소 뒤 늦게 도착한 같은 페이지의 ON/START는 순번으로 폐기 |
| 연결 교체/재연결 | 실행 식별자와 연결 세대가 다르면 이전 명령 거절. 이전 ON/ARM 등을 새 실행에 재전송하지 않음. 종료 중인 실행에는 새 선택 명령을 보내지 않음 |
| ARM | 현재 유일한 실행 확인, Pi의 최신 bridge/command ≤0.5초, disarmed·Offboard·preflight 통과·RC 수신·kill 채널 확인 및 해제·스로틀 0–0.05·양쪽 모터 명령 정확히 0. PX4가 최종 승인. 실제 거절 후 임의의 3초 재시도 금지는 제거하고 미확정 중복 요청만 억제 |
| START RUN | 허용 preset/gain·현재 물리 배치 확인, 기존 vehicle launch 없음, 실제 DDS disarmed 확인. bench는 props-off, powered pilot은 해당 세션 stage 0 통과 및 시험 허가 필요 |
| OFFBOARD / END RUN | 대상 실행 일치·유일성, 실행 직전 그 컨테이너에서 실제 DDS disarmed 확인. 오래된 화면이면 클릭 후 확인하며, 확인 불가/armed이면 사유를 표시하고 거절 |
| PI POWER OFF | 명시적 확인, 실행 종료 및 recorder 닫힘 대기, 남은 실행 없음, 실제 disarmed 확인. 종료 코드가 0이 아니어도 실제 종료·무장해제·잔여 실행 없음이 확인되면 경고를 기록하고 진행. 종료 대기 실패는 계속 거절 |
| Pi 네트워크 변경 | 현재 대상·허용 모드·네트워크 상태 확인 및 실제 disarmed 증거. 최신 radio heartbeat로 확인되지 않으면 passive DDS 조회. cached bridge의 `armed=false`는 증거로 쓰지 않음 |
| 준비 폼 CLOSE/CANCEL | 항상 로컬 폼을 닫을 수 있음. 이미 제출한 원격 작업의 취소를 뜻하지 않음 |
| REC / MARK / 표시 선택 | REC는 기록 가능한 자료원 필요. MARK는 수동 기록 중 한 번, GPS fix 조건 없음. 화면·주제·그래프 선택은 비행 준비 상태와 무관 |
| GPS ON | 유한한 XY/속도, 실제 GNSS 융합·heading 정렬, local/GPS 표본 ≤0.5초, estimator flags ≤2초, 위치 정확도 ≤1.5m, heading 표준편차 ≤10°, 스틱 중립(각 축 ≤0.10). 정지·10초 수집·비무장 조건 제거. ON 순간 XY 포착 |
| GPS 보정 | armed 제어 추력과 최신 유효 항법 필요. 일시적인 품질 저하·속도 reset은 보정과 경로 시계 일시정지, 연속 유효 표본 0.5초 후 재개. OFF·스틱 override·disarm·XY/heading reset·시간 역행은 선택 취소 |
| GPS 적분/출력 | 자세 추종 오차 >2°·이전 출력 포화·명령 추력 <0.9mg이면 적분 동결. 비례 보정은 계속 갱신. 요청 속도 0.5m/s, 적분 기울기 5°, 총 기울기 8°, slew 3°/s 및 anti-windup 유지 |
| ALT ON / 목표 변경 | stick 모드의 armed Offboard FLY, 사용 가능한 제어 추력, 현재 ground reference와 유효·신선한 높이/state/RC, 스로틀 >0.05, 허용 높이 0.6–2.0m, 0.2m 간격. ON 후 숫자 버튼을 누르면 Pi에 새 목표를 보낸다. Pi는 ALT HOLD가 켜져 있을 때만 목표 변경을 적용한다 |
| ALT 해제 | OFF, 스로틀 하단 또는 ON 때 대비 ≥0.05 이동, 높이 무효/오래됨, 수직 reset, RC 소실, armed Offboard 이탈. 자동 ON 복귀 없음. 수직 reset/비행 중 Offboard 이탈 후 새 ground reference는 실제 disarm 뒤에만 확보 |
| TEST START/진행 | GPS 선택·유효 항법·RC·중립 스틱·허용 경로, 현재 진행 시험 없음. pre-arm START 가능. 비행 authority 없으면 대기. 거리·도착·실제 속도 조건으로 중단하지 않음. 완료는 목표 경로의 완료이며 실제 도착 보장이 아님 |
| 수동 저추력 | 5N 미만이면 idle_motor=0.08, 짐벌 중립·자세 제어 OFF와 이유 표시. 저스로틀 지속시간에 따른 자동 disarm 제거. RC가 없으면 manual 모든 단계에서 모터 0; RC-loss disarm은 PX4 소유 |
| 별도 자동 임무 | `vertical: height`의 정지·비무장 10초 지상 기준, 높이/시간에 따른 climb·land·settle와 `fraction`의 ramp·hold·종료는 명시적으로 선택한 임무 동작. 기본 pilot stick에는 이 임무 타이머 없음 |
| 긴급 종료 | 사람의 STOP/kill/disarm, 45° 전복 판정(3 표본), controller 명령 1초 단절 및 기존 PX4 RC/Offboard 링크 failsafe. 모터 OFF·짐벌 중립·disarm. 별도 latch/reset 없음 |

Pi의 각 ON/OFF/START/STOP 수락·거절은 `/tvc/operator_result` → telemetry 이벤트 → 지상국 최근 응답·이벤트 기록으로 전달된다. 센서·제어 상태 자체는 ControlDebug에서 확인한다. 노트북 연결 상실은 선택된 온보드 제어를 취소하지 않는다.

### GPS horizontal hold

GPS HOLD has no stationary 10-second preparation window. Each new **OFF → ON** request captures the latest usable local XY when the controller accepts it. This uses PX4's fused local position and velocity on the Pi; the laptop's raw GPS map is only a display. Fresh source samples, trustworthy heading and actual GNSS fusion remain required. A fix alone is insufficient.

Centre the right stick and select **ON** to hold the current location; **OFF** returns to the existing right-stick lean. READY describes current Pi eligibility; the station lets the Pi evaluate a request even if the cached display is stale. Status changes from vehicle feedback, not merely from a sent request. A repeated ON request preserves the target. ON can be selected before arming, but applies no GPS lean until controlled flight thrust is available. Moving the disarmed vehicle does not silently recapture a selected target; OFF → ON deliberately captures a new location. Right-stick deflection beyond `navigation.manual_override` releases GPS hold, including during a quality interruption. Vertical control remains independent. Actual disarm cancels the selection; the next ON needs fresh valid navigation, without a new timed collection.

A temporary loss of navigation quality or fresh samples shows **SUSPENDED**: ON, target and any running path progress remain selected, while correction and path time pause. They resume after `navigation.resume_valid_s` (0.5 seconds) of continuously fresh valid local and GPS samples, with flight-thrust and slew limits. A velocity-only reset uses the same pause/recovery. Stale or invalid measurements never drive the position loop. XY or heading resets, or source timestamps moving backwards, cancel selection because the old target frame is no longer reliable. A later explicit ON can capture a fresh valid target; no timed recollection is required. Explicit OFF, stick override and disarm do not automatically turn HOLD back on. Losing the laptop connection leaves the onboard selection running. The experimental cascade uses position P to request bounded horizontal velocity, then velocity PI to request body tilt. The target-speed cap is 0.5 m/s, learned-bias cap 5 degrees, total body-tilt cap 8 degrees and tilt slew 3 degrees/second. These bound requests, not actual speed or containment. Inner attitude error above 2 degrees or prior allocation saturation freezes only the outer integral; bounded proportional correction still updates. With the current zero integral-thrust threshold, bias learning is available whenever controlled thrust is active and the attitude/allocation checks permit integration. Calibrated servo limits and outer gains kp_pos=0.05, kd_pos=0.10, ki_velocity=0.01 remain unchanged. The bring-up log records actual deployment; physical hover remains unqualified.

The bridge checks source time and receipt age independently. It uses `SensorGps.timestamp`, as EKF2 does in v1.17, rather than `timestamp_sample`: the GPS driver can leave the latter at native zero, and DDS applies a clock offset even to that zero. Unchanged estimator flags publish at about 1 Hz, so their timeout is 2 seconds; the local-position and GPS limits remain 0.5 seconds. [GPS input time](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/ekf2/EKF2.cpp#L2262), [DDS timestamp conversion](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/Tools/msg/templates/ucdr/msg.h.em#L127), [flag publication](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/ekf2/EKF2.cpp#L1734).

Heading must be tilt/yaw-aligned, have at most the configured 10-degree standard deviation, and pass fault/rejection checks. The bridge accepts PX4's `heading_good_for_control` or healthy, consistent magnetometer heading/3D aiding. The latter permits the stationary and 0.5–1 m case: PX4's final in-flight magnetometer alignment waits until above 1.5 m, so its final heading flag alone would prevent preparation here. This gate does not establish compass accuracy under propulsion load. [Final heading condition](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/ekf2/EKF/ekf.h#L223), [magnetometer alignment height](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/ekf2/EKF/aid_sources/magnetometer/mag_control.cpp#L329).

### Runtime altitude hold

Use the pilot setup (`vertical:=stick`) and take off manually. When **ALT HOLD READY** appears, select a height from **0.6 to 2.0 m in 0.2 m steps** and press **ON**. The default selection is **0.8 m**. While ALT HOLD is on, pressing a height button sends that target immediately. Check **APPLIED TARGET** for the value confirmed by the Pi. A target change requires ALT HOLD to still be enabled when the request reaches the controller. The target uses the captured manual `ground_z` from the station's HEIGHT display.

ON requires armed Offboard in the FLY phase, usable controlled thrust, a valid captured ground zero and fresh height/state/RC data, with throttle above 0.05. The duplicate 0.9-weight entry checks are removed. ON does not arm or skip spool, but it can request ascent if deliberately selected while still on the floor with controlled thrust; use it after manual takeoff. **OFF**, or throttle movement of at least **0.05** from its position when ON was accepted, returns to manual thrust; changing the height target does not recapture that throttle position. Low throttle also releases hold. Keeping the throttle low no longer causes timed disarm: the motors remain at configured idle until an explicit stop or existing failsafe. Height invalidation, a vertical-estimator reset or leaving armed Offboard releases ALT HOLD without automatic re-enabling. A vertical reset or armed Offboard interruption requires disarming before a new ground zero can be used. ALT HOLD ON/OFF does not select or cancel GPS HOLD. Losing the laptop connection does not cancel an onboard selection, and runtime height hold has no mission `hold_s` expiry.

The core API is `FlightController.request_altitude_hold(enabled, target_m=None)`, returning acceptance and reason, and `altitude_hold_status()`. Debug fields `altitude_hold_state/reason/enabled/active/target_m` and `altitude_reference_ready` distinguish the selected mode from actual correction. Here reference-ready means the captured manual ground zero is usable, not that the separate automatic-height sampling window completed.

### Operator-requested landing

In the pilot setup, **LAND** requests a constant downward velocity from the first
control step. The setting `landing.descend_mps` in `settings/flight.yaml` defaults
to **0.10 m/s**. The altitude controller's existing vertical-velocity PI, tilt
projection, allocator and thrust slew limit produce the motor commands. The
target has no dependence on the frozen ground zero or an estimated contact
height. The operator observes contact and uses flight STOP or the transmitter
kill switch to disarm.

LAND requires fresh state and valid vertical estimates, armed Offboard flight
after spool, controlled thrust and a valid transmitter above minimum throttle.
Selecting LAND releases ALT HOLD and stops the horizontal test at its last
commanded target. Selected GPS HOLD continues with its existing navigation
checks and stick override. Repeated LAND preserves the original throttle
override anchor. ALT HOLD ON and a new horizontal-test START are refused while
LAND is selected.

**MANUAL**, throttle movement of at least `landing.throttle_override_delta`
(default **0.05**), minimum throttle, unavailable/stale vertical estimates or a
vertical-estimator reset release descent to manual. Actual disarm or leaving
Offboard cancels it. A new explicit LAND is required to select it again.
Loss of the station connection leaves selected onboard descent running.
The operator confirms touchdown and disarms. RC loss, controller loss, tip
and the existing STOP/kill paths retain their recorded stop behavior.

The core API is `FlightController.request_landing(enabled)` and
`landing_status()`. The station sends `landing_on` or `landing_off` through
the existing bound Pi stream. ROS requests use `/tvc/landing` with JSON
`{"enabled":true}` or `{"enabled":false}`. The bag records that topic.
`ControlDebug` and station telemetry report `landing_state`,
`landing_reason`, `landing_enabled`, `landing_active` and
`landing_descend_mps`. The CSV appends the three numeric fields.
Both `tvc_msgs` and `tvc_control` require rebuilding after installation.

### Horizontal position tests

With GPS HOLD selected and navigation usable, select **↕ 앞뒤**, **↔ 좌우**, **□ 사각형**, **○ 원** or **∞ 8자**, then **2 m** or **4 m**, and press **START**. Choices alone stage a request. Pre-arm START queues the selected path. Forward is world +x at bridge startup and right is world -y. The path keeps that frame when the vehicle rotates.

| Pattern | Meaning of 2 m / 4 m | Path from the currently held target |
|---|---|---|
| Forward/right return | One-way distance | Out and back on the selected axis |
| Square | Each side | Four sides, with zero reference speed at each corner |
| Circle | Diameter | One clockwise circuit viewed from above, initially moving forward and curving right. The centre is half a diameter to the right of the start. Forward/back extent is ± half a diameter, rightward extent is zero to one diameter |
| Figure eight | Total forward/back width | One continuous circuit through both lobes, starting at the central crossing toward forward-right. Forward/back extent is ± half the width and sideways extent is ± one quarter of the width |

The circle and figure eight return to the starting target with zero reference speed. Each is reported as one continuous leg, including the figure-eight crossing. Their analytic curves have a triangular/trapezoidal phase-speed profile. The phase speed and acceleration are bounded using both first and second spatial derivatives, so tangential and turning acceleration together respect the configured acceleration cap.

Paths start from the currently held target. The reference follows timed legs at up to **0.20 m/s**, with **0.10 m/s²** acceleration/deceleration, and advances only while GPS flight-control authority is active. Zero commanded thrust or disengaged control pauses the path clock and target until authority returns. There is no position-error or speed-settling requirement for START, waypoint dwell, or tracking-error abort. **COMPLETE means the reference path finished; it does not establish that the vehicle arrived.** Record actual motion separately. **STOP TEST** freezes the last commanded target and does not restart automatically; it does not stop motors or command a return. Temporary invalid/stale navigation or a velocity-only reset pauses both correction and path time. After the 0.5-second valid recovery window, the same test continues without advancing through the missing time. GPS OFF, right-stick override, actual disarm or a frame-invalidating reset cancels selection and test. A later OFF → ON captures the then-current location.

`PositionHold.request_motion(pattern)`, `stop_motion()` and `motion_status()` own these requests. Patterns are `forward_2m`, `right_2m`, `forward_4m`, `right_4m`, `square_2m`, `square_4m`, `circle_2m`, `circle_4m`, `figure_eight_2m`, `figure_eight_4m`. New patterns are appended to preserve the earlier CSV pattern indices. Debug exposes `position_test_state/reason/pattern/active/ready/leg/legs` and `position_target_x_m/y_m`. START requires selected GPS HOLD, a usable reference and fresh navigation, with no current test or quality suspension. Armed Offboard flight control remains necessary for the target to move; STOP remains accepted if sensor status becomes stale.

These interfaces change Pi software and `ControlDebug.msg`. Deploy the source and rebuild **both `tvc_msgs` and `tvc_control`** before starting the new run; no PX4 firmware flash or parameter change is required for these toggles/tests. The [bring-up log](bringup_log.md#current-state) records which build is actually deployed.


### Programmed hover tests

The FLIGHT TEST menu includes single-axis 5° lean pulses and ALT STEP. These paths use the Pi's sampled control clock and the existing attitude and altitude controllers. The transmitter remains active for takeover. See the [run procedure](FLIGHT_TEST.md#5-running-a-test) for gating and expected feedback.

### Position-test analysis

Run `python tools/analysis/position_test_score.py RUN/controller.csv` from the repository. The program uses the run’s saved flight settings and 2 m path origin to reconstruct the planned time reference. It retains incomplete attempts, reports time-based and applied-reference XY RMS, cross-track RMS, P95, peak, saturation and the six-second observation window. An optional `--external pose.csv` reads independent `t_s,x_m,y_m` in the same aligned clock and world frame. With Pi CSV alone the output is explicitly PX4-estimated XY. Hold still after the finish through the scored window; an early operator intervention is recorded as a shortened observation.

### Stationary GPS reception check

The GPS and Map readout includes **GPS ALT MSL** (receiver altitude above mean sea level) and **VERTICAL ACCURACY (REPORTED)**. These require a fresh 3D-or-better fix and valid numbers. They are distinct from the mission bar's **HEIGHT**, which is the Pi controller's fused height relative to its ground reference and becomes unavailable when Pi telemetry is stale. Map view hides the larger height panel, while the mission bar remains. Neither number alone establishes measured ground clearance.

Keep the vehicle disarmed and the flight battery disconnected. Plug the laptop into the Pixhawk USB port. On the team laptop this is COM5. With QGroundControl closed, run `python -m ground_station --radio COM5` and open `http://127.0.0.1:8770/`. This station only listens. It does not need the Pi, Wi-Fi or a running controller.

1. Start **REC** indoors. The **GPS** toolbar shows the receiver's fix type, used satellites and estimated horizontal accuracy. `NO FIX` with a satellite count means the receiver is reporting. `NO DATA` or `STALE` calls for a link or receiver check. The **GPS** plot view shows recent samples as they arrive.
2. Take the laptop and disarmed vehicle outside. Set the antenna facing open sky and press **MARK OUTDOORS** once on arrival. The button records the laptop time even while the receiver is searching. If USB was unplugged for the move, reconnect it to the same port. Keep the vehicle stationary for at least a minute after a 3D fix appears. The report measures elapsed time from the operator's mark. A receiver power cycle or a delay before marking affects interpretation.
3. For a movement demonstration, mark two spots about 15–20 m apart with a tape measure. Carry the vehicle between them with propulsion power disconnected, pause at each, and return to the starting mark. Record the measured separation, dwell times and route direction alongside the recording. A static-only demonstration can end after the stationary segment. The receiver's horizontal accuracy is an estimate. A relative track shows movement and stationary scatter. Absolute error requires an independently known reference position.
4. End with **STOP REC**. Substitute the recording folder shown by the station for `RUN` below. The report plots fix type, satellite count, estimated horizontal accuracy and 3D coordinates in metres east and north of the first valid point. It reports time to first observed 3D fix after the marker and when a continuous ten-second interval was confirmed. If the button was missed and the actual time is known, supply `--outdoor-at HH:MM:SS` in KST. A recording without a marker or a supplied time has no measured outdoor acquisition time.

```bash
python tools/analysis/gps_report.py logs/ground/RUN/telemetry.jsonl --plot out/gps_demo/RUN.png \
  --basemap ground_station/web/local_map/site.json
```

Map is the station's opening view when the Pi is a source (2026-12-03): GPS HOLD, ALT HOLD, LAND and POSITION TEST stand in a column on the left, the map fills the rest and is cropped to fill its panel, and the events, status chips and STOP stay along the bottom. **Flight** returns to the attitude, tilt, actuator and height panels and the strip charts. Open the station's **Map** tab at `http://localhost:8770/#map`. It displays the most recent 30 seconds of valid 3D coordinates on an offline, north-up satellite image. **Full site** uses the prepared image's extent, currently about 300 m around the POSTECH stadium; **60 m detail** shows a short walking route. The fixed landmark comes from the site's metadata. A receiver without a valid position has no vehicle marker. The report command above also produces `RUN_map.png` from the whole recording when the local basemap is available.

The browser reads `ground_station/web/local_map/site.json` and `site.jpg`. Prepare them from a local Avionics mosaic PNG and its matching JSON covering the selected field. The JSON describes the mosaic actually supplied; the offline view retains its imagery source and download date. The current stadium centre is 36.0134° N, 129.3197° E, labelled `포스텍 대운동장`. To choose another field, change `--lat`, `--lon`, `--label` and `--size-m`, while keeping `--name site` for the files the browser loads. The local image and bounds are excluded from Git. [Avionics basemap format](https://github.com/postech-psi/Avionics/blob/7cfb5be044e539c2e3c6d79a6538416a2741cd67/ground-station/fetch_basemap.py)

```bash
python tools/analysis/prepare_gps_map.py ~/Downloads/ground-station/basemaps/site2.json \
  --name site --lat 36.0134 --lon 129.3197 --label "포스텍 대운동장" --size-m 300
```

This check uses raw receiver data and requires no estimator configuration change. The [November 3 readback](bringup_log.md#2026-11-03-stationary-gps-reception-check) records the receiver port and estimator settings. [PX4 v1.17 GPS stream](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/mavlink/streams/GPS_RAW_INT.hpp)

### Visual experiment review

Start with [the illustrated experiment review](vehicle/visual_experiment_review_20261028.md) for the actual footage, 20-page PDF, annotated film and interactive replay atlas. `python tools/analysis/visual_review_server.py --open` opens the local viewer with video seeking support. Camera clocks are event estimates with published uncertainty; the original clips remain intact.

Use **[날짜별 전체 영상](http://127.0.0.1:8874/out/visual_review_20261028/index.html#all-videos)** for the complete experiment-video library. Date buttons, run/filename search, previous/next playback and original downloads cover the received flight/test clips independently of the selected analysis examples below. The selected video's recorded log plots appear immediately to its right. Playback, pause, seeking and clicks on a plot share the camera clock; `log seconds after ARM = video seconds + reviewed offset`. Each camera retains its own offset and uncertainty even when two cameras show the same trial. Plot groups can be changed to inspect the available attitude, rate, actuator-command, height, position, RC and battery signals. No values are extrapolated beyond recorded coverage. Narrow screens retain the side-by-side comparison in a horizontally scrollable area.

The server's `/api/videos` scans regular files in `logs/video/` on refresh, skipping links and junctions; only explicitly reviewed preparation fragments are omitted, never genuine trials merely because they are short. Dates use matched flight records in KST, including the November 3/4 midnight split. Unmatched dates and clocks stay unresolved instead of using camera export times. `python tools/analysis/video_catalog.py library` prepares missing full-length browser copies, source-frame thumbnails and the shared run traces in `out/video_library/traces/`; it does not edit originals or synchronization decisions. `python tools/analysis/video_trace.py` rebuilds only the traces and their source manifest. These are recorded observations/commands, with native/ground reconstruction labeled when an original Pi trace is unavailable; model predictions are not substituted. Rebuilding the atlas retains this library through the canonical template.

The [November 6 section of the same website](http://127.0.0.1:8874/out/visual_review_20261028/index.html#nov6-review) contains all eight identified flights, their GPS/height/control histories and all five supplied videos. Select a run, move the ARM-relative cursor, or select a recorded control event; the panels and XY marker follow the same time. Full-channel PNGs, clipped native-rate CSVs and original logs are linked per run. Two recovered historical flights, U113 and U119, have additional exports and feed the existing historical player. No second review website is maintained.

Video time follows `log seconds after ARM = original video PTS + offset`. Approximate and probable alignments show their working tolerance; unassigned videos play independently. Manual alignment is an explicitly labelled temporary browser comparison and does not rewrite the reviewed catalogue or source data. Full alignment evidence, archived settings and source limitations are available in the expandable details. The integrated `session_20261106.js` and `.css` are loaded by the canonical `visual_review.html` template, so rebuilding the existing atlas retains this section.

### Offline research archive tools

`python3 tools/analysis/eso_combination_screen.py` consumes the bandwidth report's
`summary.json` and selects a joint four-group vector using worst test-kind/horizon
median ratio first, then geometric mean. It writes all 10,000 combinations, internal
leave-one-ARM/date sensitivity and a figure under `out/eso_combination_20261209/`.
`--simulate --workers 2` adds matched coupled-model configured/selected/mean-only
comparisons, including axial torque, the production forward path and descent references.
These are offline selection and synthetic validation; production settings remain untouched.
[Selection method and limits](vehicle/eso_combination_20261209.md).

`python3 tools/analysis/eso_log_bandwidth.py` reproduces the
[actual-flight bandwidth comparison](vehicle/eso_bandwidth_replay_20261209.md).
It requires the pinned source index and decoded ROS topic arrays from the recovered-flight
analysis below, plus NumPy/SciPy/Matplotlib/PyYAML. It writes to
`out/eso_bandwidth_real_20261209/`: source/model checks, ARM/test CSVs, rejection reasons,
conditional prediction scores, quiet-window spectra and five PNG/SVG pairs.
`--plots-only` uses saved estimates for test-window scoring and figure generation.
It neither connects to hardware nor changes production bandwidths. Test-conditioned
and whole-record rankings can differ; use the report's limitations when presenting.

`python3 tools/analysis/flight_reanalysis_20261209.py` reproduces the completed
[December 9 recovered-flight analysis](vehicle/flight_reanalysis_20261209.md).
It pins the acquired file index/native list under `out/flight_reanalysis_20261209/`,
reuses the baseline 16 figure methods and adds recovered PI flights, native crash/Hold
evidence, event-conditioned comparisons and controller-command-gap/odometry recovery.
The source manifest covers 654 files. `--bags`, `--census`, `--plots`, `--native` and
`--coverage` run individual stages. Existing bag extracts are reused only with their
recorded source hash and extraction revision. Original CSV/MCAP/ULog files remain intact.

`python tools/analysis/labmeeting_flights_20261209.py` reproduces the actual-flight
controller comparisons after November 18. The primary views are equal height inputs,
individual square legs, fixed-three-second LAND and the applied ALT STEP reference;
spectra and per-ARM statistics are context. It uses NumPy, SciPy and Matplotlib, writes
16 PNG/SVG pairs, `test_episodes.csv` and a source-hash/metric JSON to
`out/labmeeting_flights_20261209/`, and accesses no
hardware. Methods, exclusions and the presentation plan are in the
[controller flight comparison](vehicle/controller_flight_comparison_20261208.md).

The [learned disturbance compensation study](../studies/attitude_learning/adaptive_residual/README.md) fits on 6 November recorder data and evaluates forecasts on 15 November. It also compares frozen and adaptive residuals with the existing delay-aware LQR and ESO in matched GPS-hold simulations. The study README lists the experiment, plotting and test commands.

The [Figure 1D GNC comparison](../studies/attitude_learning/gnc_comparison/README.md) runs six published controller structures and the vehicle PI references on the current calibrated plant. It reports common-path hover, 2 m transfer and approach tracking, plus closed-loop tracking of the Linsen and Spannagl optimal plans. The commands and source adaptations are in the study README.

The same [study's lateral comparison](../studies/attitude_learning/gnc_comparison/README.md#기존-제어기와의-추가-비교) runs the current PI+ESO, LQR+ESO and INDI, the research linear MPC+ESO, and the two nonlinear trackers. It uses common test paths both from startup and after a 30-second hover.

The [TVC hover-recovery RL study](../studies/attitude_learning/rl_recovery/README.md) trains bounded residual PPO policies and compares them with archived PID and ESO on the same scenarios. Its Newton adapter runs the TVC rigid body on CUDA. The guide in the study folder includes the Isaac Lab smoke test and reproduction commands.

The [end-to-end TVC study](../studies/attitude_learning/newton_end_to_end/README.md) trains a policy that directly commands both motors and both gimbal rings in batched Newton simulation. It reruns PID and ESO on the same frozen recovery tests.

The same study includes a continuation from the strongest earlier policy and a GPU batch-throughput comparison. Run settings and the output folders are listed in the study README.

The [100 Hz continuation](../studies/attitude_learning/newton_end_to_end/README.md#100-hz-training-and-validation) uses the same four actuator outputs, a stronger synthetic push distribution, and distinct validation and test sets alongside the original scenarios.

The [100 Hz SAC run](../studies/attitude_learning/newton_end_to_end/README.md#soft-actor-critic-at-100-hz) reuses that Newton task and compares the selected SAC actor with PPO, PID and ESO.

For the [complete November flight session](vehicle/flight_session_20261104.md), run `python tools/analysis/session_onboard_20261104.py` then `python tools/analysis/session_returns_20261104.py`. The first checks and associates U109–119 with Pi/GS records; the second measures every eligible neutral-stick return, checks pre-crossing feature prefixes and holds out whole flights when comparing speed/command/ring predictors. Hand and line contacts remain unmeasured inputs, not discarded events. Both write to `out/todays_tests_20261104/` and access no hardware.

The later [physical forecast/gain review](vehicle/session_model_and_gain_review_20261104.md) is reproduced by `python tools/analysis/session_model_20261104.py all`, writing `out/session_model_20261104/`. `python tools/analysis/session_video_20261104.py publish` then applies the versioned [video-only annotations](vehicle/data_catalog/video_contact_review_20261104.json) to these frozen forecasts, without fitting their errors. [Video methods and stage commands](vehicle/video_session_20261104.md) document source preservation, audio competitors, provisional clock offsets and broad hand/tether labels. Open `out/visual_review_20261028/index.html#explore` through the loopback review server; the former session index redirects to this consolidated site. The forecast model, annotations and original media are separate research inputs; no stage deploys gains or accesses the vehicle.

`r6b_r9_voltage.py` runs paired 11.50 V and 10.83 V simulations from the same archived pre-crossing states and controls. [Voltage-only results](vehicle/r6b_r9_validation_20261103.md#전압만-1083-v와-1150-v로-바꾼-모의-실험)

For the [braking and flown-gain comparison](vehicle/r6b_r9_braking_20261103.md), `r6b_r9_braking_replay.py` replays the gain/filter matrix on recorded MCAP states; `r6b_r9_braking.py` branches before crossing in two plants; `r6b_r9_braking_sensitivity.py` checks delay, effectiveness and quiet-window behavior; `r6b_r9_braking_challenge.py` tests common external torques and generates the focal figure. `flown_gain_census.py` identifies actual archived gain selections and comparable events; `r6b_r9_flown_forecast.py` tests predictions on actual fast/retuned flights. `r6b_r9_lean_steps.py` evaluates the timing of small pilot lean commands separately from disturbance recovery.

`r6b_r9_returns.py` builds the all-return census, `r6b_r9_return_models.py` compares opposite-run speed fits and matched instantaneous/dynamic ring predictions, and `r6b_r9_return_checks.py` checks every qualifying crossing against the SD logs and generates the comparison figure. See the [all-return results and reproduction commands](vehicle/r6b_r9_all_returns_20261103.md).

For the November 3 Pi/SD comparison, `r6b_r9_recovery.py` reads the original MCAP and reconstructs the controller commands (ROS 2 Jazzy); `px4_card_coverage.py` audits the recovered card files and tests run identity; `r6b_r9_onboard.py` independently extracts the selected excursions, gyro and PWM samples from ULogs 098/102; `r6b_r9_prediction.py` evaluates predictions on whole runs held out of model fitting. These are laptop analysis programs in `tools/analysis/`. See the [reproduction procedure and results](vehicle/r6b_r9_validation_20261103.md).

These tools do not contact the vehicle. `python tools/analysis/archive_audit.py` scans preserved `logs/` and `out/` plus named external experiment folders, writing `docs/vehicle/data_catalog/`. Its `--preserve-recent` mode checks all received November 3–4 originals independently of presentation selection; [the preservation receipt](vehicle/data_catalog/session_preservation_20261104.json) also feeds the atlas's recent-records panel. `video_catalog.py` makes media contact sheets from `logs/video/20261011/`; `session_20261011.py` reproduces the report's windows and figure. `ulog_coverage.py` screens run-to-ULog associations without using filename dates. `flight_evidence.py` compares Pi target tracking, censored recovery and diagonal/full coupling models on withheld blocks; `verify_cleanup.py` rechecks retained hashes, partial-file prefixes and the preserved archive contents without deleting anything. Run the inventory last. Dependencies and scope are in the [research archive](vehicle/research_archive_20261011.md#9-reproduction-and-future-archiving). Raw files are retained; file equality is not sensor calibration or global completeness.

## 6. Settings

All in `src/tvc_control/tvc_control/settings/`. Restart the program after editing; on the Pi, deploy and rebuild.

| File, section | What it holds |
|---|---|
| `vehicle.yaml: mass_properties`, `geometry` | Pre-repair measurements and assumptions, lever arm and CG compensation switch; see the measurement reports for uncertainty |
| `vehicle.yaml: gimbal` | Each ring's travel, neutral, calibration, speed and dead time |
| `vehicle.yaml: thrust_torque_surface`, `motor_dynamics`, `rotors` | The measured two-motor map, motor lag, the battery fit, Gazebo's rotor constants |
| `vehicle.yaml: sensors` | What PX4 gives the controller, for the simulations: rate, noise, bias, delays, and the barometer's errors. Measured at rest; assumptions otherwise |
| `vehicle.yaml: ground`, `aero`, `gazebo_model`, `env` | The rehearsal's floor, optional drag and ground effect, the Gazebo stand-in parts, gravity |
| `gains.yaml` | Gains and command filters, as named profiles. Tested envelopes remain limited. `fast_plus` is 2.25/9/5 Hz, deployed and tested November 4. `sim_tuned` is the simulation-selected PI. `retuned` is 2/6/3.5. The flown `fast` (2/8/5) and `candidate` (3/6/3.5) profiles were removed November 29; archived runs keep their copied settings. Profile selection does not alter stick scaling |
| `flight.yaml: stops` | The three situations: tilt limit, link timeout |
| `flight.yaml: flight` | One flight: vertical mode, height/rate/time targets and the disarmed height-reference window |
| `flight.yaml: altitude_hold` | Runtime height presets/default and throttle movement that returns control to the pilot |
| `flight.yaml: control` | Roll hold, level thrust, how far the pilot's stick leans the vehicle |
| `flight.yaml: attitude_candidates` | Servo observer timing, ESO and INDI settings, and hover LQR design weights |
| `residual.yaml` | Fitted six-output head, source-model hash, adaptation settings and per-mode correction budgets. Loaded by `flight.yaml: residual_model_file` |
| `flight.yaml: navigation` | GPS-reference sampling, validity gates, override, position gains/tilt limits and horizontal-test reference speed and acceleration |
| `flight.yaml: setup` | The simulated room: optional safety lines |
| `station.yaml` | Laptop station run setups, controller and gain choices, per-run motor limits and optional Pi discovery hostname |
| `px4.yaml` | Project mounting/physical reference and configuration ID, plus outputs, servo pulse limits and kill channel. PX4-backed fields must match `config/px4/tvc_pixhawk6c_v1.17.params`; project-only mounting metadata is not a PX4 parameter |

## 7. Every file

| Path | What it is |
|---|---|
| `tools/analysis/flight_reanalysis_20261209.py` | Complete recovered-flight census, source reconciliation, native/ROS runtime diagnostics and 24 scientific figures; [reproduction](#offline-research-archive-tools) |
| `tools/analysis/eso_force_validation.py` | Deterministic coupled regression for the corrected ESO force interface; explicit synthetic plant changes, XY-only ablation, optional velocity noise, metrics and source hashes |
| `tools/analysis/eso_log_bandwidth.py` | Archived-model ESO bandwidth replay on recorded issued commands and body/world-corrected state; conditional future increments, input-defined tests, ARM pairing, spectra, five scientific figures and provenance |
| `tools/analysis/eso_combination_screen.py` | Worst-test-first ranking of joint ESO bandwidths from stored actual-flight replay; ARM/date omission sensitivity, full grid export, coupled-model vector comparisons and source hashes |
| `tvc.py` | Runs the simulations from a checkout: `sim`, `gui`, `fly`, `gazebo`, `plot` |
| `src/tvc_control/tvc_control/control/` | The control law (section 2). Also `mathx.py` quaternions, `pid.py`, `params.py` the vehicle and gain data, `lateral_response.py` the configured static moment map, `effectiveness.py` the motor map's inverse, `types.py` what goes in and out; `experimental.py` holds the selectable bounded-integral controller and offline notch experiments |
| `.../control/motion.py` | Shared horizontal-test pattern names, path offsets, timed bounded reference legs and control-authority pauses |
| `.../control/attitude_candidates.py`, `actuator_observer.py`, `hover_lqr.py` | Selectable lateral laws, causal estimates using calibrated actuator models, the multi-channel ESO, and fixed hover LQR design with its optional design-aware ring-command low-pass |
| `.../control/full_lqr.py` | Vertical (height, climb rate, motor lag and delay) and thrust-axis LQR used when `lqr_scope: full`; horizontal position stays in PositionHold |
| `.../physics/` | The plant models: `rigidbody.py` the equations of motion, `actuators.py` servo dead time and motor lag, `environment.py` floor, safety line, pushes, `sensors.py` the state as PX4 gives it, `battery.py`, `aero.py` |
| `.../simulation.py`, `flight_sim.py` | The quick simulation and the flight rehearsal |
| `.../gui.py`, `view3d.py`, `plotting.py` | The GUI, its CAD view, and the plots and CSV files |
| `.../config.py` | Reads the settings files |
| `.../settings/` | Section 6 |
| `.../ros/` | The programs of section 5, plus `gazebo_bridge.py` (section 4.3), `px4_convert.py` (frames, navigation quality and pulse values, no ROS imports), `sim_start.py` (unpauses Gazebo when the nodes are connected), `lifecycle.py` |
| `src/tvc_control/launch/` | `vehicle.launch.py`: one run on the Pi with its log folder. `gazebo.launch.py`: one Gazebo simulation |
| `src/tvc_control/gazebo/` | `generate_model.py`, the world, the mesh |
| `src/tvc_msgs/msg/` | `ActuatorCommand`, `AutopilotState`, `ControlDebug` |
| `ground_station/` | `runs.py` handles deliberate run creation, mode selection and disarmed closure. `__main__.py` the command line, `sources.py` the Pi, the radio, a replay or a demo, `discovery.py` bounded mDNS address discovery, `station.py` serves the page and records (one folder per flight, and the REC button), `web/` the page |
| `tests/` | `test_control.py` the flight logic, `test_simulation.py` the simulations and every way a flight ends, `test_px4_interface.py` frames, pulses and the hand-tilt geometry, `test_gazebo_model.py`, `test_ground_station.py`, `test_lean_response.py` the push analysis against a vehicle whose answer is known |
| `tests/test_altitude_hold.py`, `test_motion_test.py`, `test_altitude_hold_interface.py` | Runtime altitude/core transitions, finite horizontal paths, and command/debug/CSV integration through ROS stubs and the real flight core |
| `tests/test_station_altitude_hold.py`, `test_station_position_test.py` | Ground-station selections, readiness, command routing and controller-confirmed browser state |
| `tools/pi/` | `deploy.sh` copies the code to the Pi; `fetch_flight_logs.py` incrementally recovers flight/attempt originals using ARM evidence and verified receipts; `fetch_logs.sh` is the general whole-run-folder copier and skips existing folders |
| `tools/pi/network_mode.py` | Installed on the Pi as `/usr/local/sbin/tvc-network-mode`: read-only `status`, or privileged `request campus` / `request hotspot`. Returns nonsecret JSON, schedules a delayed bounded transition and restores the hotspot after a failed campus attempt |
| `tools/px4/` | Over the Pixhawk's USB port or the radio, QGroundControl closed: `px4_mavlink.py` parameters and shell, `px4_log_download.py`, `sik_listen.py`. From QGroundControl's own files: `qgc_log_events.py` (why PX4 refuses to arm), `qgc_params.py`. `apply_contact_patch.py CHECKOUT` applies the [TVC contact guard candidate](../config/px4/patches/README.md) to the pinned PX4 v1.17.0 source tree |
| `tools/sim/` | `run_gazebo_linux.sh`, `run_gazebo_docker.sh`, `px4_sitl.sh`, `px4_sitl_tests.sh`, `sitl_rc.py` (a simulated transmitter), `compare_gazebo_python.py`, and the studies `gain_sweep.py`, `delay_sweep.py`, `products_sweep.py`, `stack_reaction.py` (does the gimbal shake with the motor stack's reaction; `docs/vehicle/gimbal_shake.md`) |
| `tools/sim/sitl_navigation.py` | GPS-reference and ON/OFF/invalid-navigation integration checks in the isolated PX4 SITL environment |
| `tools/analysis/` | `video_sync.py` measures camera audio/motion features; `finalize_video_sync.py` publishes reviewed event anchors; `visual_review.py` prepares the atlas and camera proxies; `visual_report_pdf.py` and `visual_movie.py` build the visual report and chaptered film; `r6b_r9_review.py` reproduces the focused same-gain return comparison and `r6b_r9_movie.py` edits its actual-footage follow-up; `narrate_review.py` adds timed synthesized English narration and caption/audio exports; `visual_review_server.py` serves local replay with byte-range seeking. `archive_audit.py` rebuilds file/run/hash/integrity and telemetry-source catalogues; `ulog_coverage.py` associates controller and onboard logs by armed duration and trace agreement; `video_catalog.py` inventories preserved media and makes contact sheets; `session_20261011.py` reproduces selected-window metrics and complete-run plots; `flight_evidence.py` computes gain/recovery and blocked coupling comparisons; `verify_cleanup.py` proves preservation of the completed cleanup. `flight_report.py` summarises a controller log, `loop_delay.py` reads the loop's delay from PX4's log, `gimbal_response.py` turns a `bench_command` sweep into the response from a gimbal ring to the body rate, `lean_response.py` fits the response matrix and each ring's delay from right-stick pushes on a line at thrust and runs the attitude loop on that fit; `hover_audit.py` replays recorded controller outputs; `hover_identification.py` fits empirical lateral plants, `hover_compare.py` compares feedback controller candidates and `hover_verify.py` independently checks initialization, numerical accuracy and future-state exclusion. `frame_audit.py` checks coordinate/command consistency, `gimbal_frame_validation.py` tests fixed frame direction against independent sweeps, and `hover_hypotheses.py` compares frame/coupling/delay explanations with held-out hover predictions |
| `tools/measure/` | `pendulum_period.py`, `inertia_from_periods.py`: the inertia measurement of `docs/vehicle/inertia_measurement.md` |
| `tools/analysis/` (November 3) | `px4_card_coverage.py`, `r6b_r9_onboard.py`, `r6b_r9_recovery.py` and `r6b_r9_prediction.py` reproduce the card associations, onboard motion/output, Pi replay and model transfer described in [section 5](#offline-research-archive-tools) |
| `tools/analysis/` (voltage) | `r6b_r9_voltage.py` compares voltage-only counterfactuals and records crossing speed, rebound and source hashes |
| `tools/analysis/gps_report.py` | Reads the ground-station JSONL and plots fix, used satellites, receiver accuracy and a local east/north track |
| `tools/analysis/labmeeting_flights_20261209.py` | Actual-flight controller census, paths, spectra, per-ARM comparisons, altitude-step and LAND consistency figures, with input hashes and explicit source/selection limits |
| `tools/analysis/bag_height_sources.py` | Compares PX4 local height and raw GNSS altitude before arm from Pi run bags; needs ROS 2 and `px4_msgs` (WSL) |
| `tools/analysis/barometer_report.py` | Reproduces stationary-zero, filter-delay and barometer/fused-height comparisons from archived records; [barometer assessment](vehicle/barometer_validation_20261106.md) |
| `tools/analysis/pilot_trial_compare.py` | Compares CSV pilot trials with frozen earlier-run forecasts; `--censor abrupt` uses a common rate-change mark, retains full-record metrics, enumerates neutral releases and plots the complete fast record |
| `tools/analysis/replacement_model_validation.py` | Tests replacement-motor effective fits with entire-run holdouts and physics with past-only residual-moment initialization; includes future-state poisoning audit and 1/3 s scores |
| `tools/analysis/next_gain_screen.py` | Offline local P-gain grid at 5 Hz, old return/lever/delay stresses, actual-state command replay, and `--refined-current` 3 s branches using the validated past-only residual initialization |
| `tools/analysis/session_onboard_20261104.py`, `session_returns_20261104.py` | Complete November session inventory/association, neutral-stick return census, command/ring/net-deceleration comparisons, prefix audits and entire-flight holdouts; [results](vehicle/flight_session_20261104.md) |
| `tools/analysis/session_model_20261104.py` | Full controller/actuator/6DOF forecasts, 13-model held-out validation, historical gain census, shared-condition gain comparisons and integration-step checks; [results](vehicle/session_model_and_gain_review_20261104.md) |
| `tools/analysis/session_video_20261104.py`, `session_video_review.html` | Raw video preservation, rotation-aware review sheets, audio/motion evidence, reviewed clock mappings, frozen context labels, axial spin census and full-duration video/log player embedded in the existing experiment atlas, with curated source selection and recorded-input/command exports; [results](vehicle/video_session_20261104.md) |
| `tools/analysis/session_20261106.py` | Eight November 6 flights and two recovered historical Pi/PX4 exports, archived-setting provenance, motor-based clock alignment, complete telemetry panels and XY tracks; generated records live in `out/session_20261106/` |
| `tools/analysis/session_video_20261106.py` | Preserves November 6 media, creates browser copies and contact sheets, records audio candidates and publishes reviewed/probable/unassigned video mappings; generated media evidence lives in `out/session_video_20261106/` |
| `tools/analysis/u139_hold_review.py` | Reproduces U139 phase metrics and the final disturbance/actuator/height/stop sequence from preserved records; no hardware access or controller changes |
| `tools/analysis/u139_model_review.py` | U139 measured-state response comparisons using preserved logs, bench voltage data and pre-push residuals; generated CSV/PNG/JSON and independent verification live in `out/u139_model_review/` |
| `tools/analysis/historical_control.py` | Shared read-only importer for U139/U135 replay: verifies deployment-archive sources against SHA-256 manifests in a private in-memory namespace and maps old prepared-pickle classes to the corresponding historical controller. Current runtime changes do not silently change the past experiment |
| `tools/analysis/u139_cap_review.py` | U139 cap/PWM-limit sensitivity; generated traces and evidence live in `out/u139_cap_review/`; no hardware interface or production setting edits |
| `tools/analysis/u139_model_refinement.py` | Offline reusable velocity-dependent load candidate, train-only selection, frozen JSON and separate evaluation; no production physics/controller or vehicle configuration changes |
| `tools/analysis/u135_model_review.py` | Offline U135 historical-controller replay and fixed-model transfer evaluation against U139; 7 episode inventory, 44 branches, same-horizon comparisons, no U135 fitting or vehicle changes |
| `tools/analysis/disturbance_attitude_model.py` | Train-only effective-torque identification and separate recorded-command/feedback validation for U135/U139 attitude; preserves frozen hypotheses and rejection evidence |
| `tools/analysis/disturbance_attitude_control.py` | Offline conditional attitude-control comparison, memory-preserving gain switches, same-horizon metrics and plots; position and altitude recovery are excluded |
| `studies/attitude_learning/` | Self-contained offline research code, literature audit, sweep configuration, report and README. Includes original wrappers, fixed-trim/shared-bias follow-ups, real-data coverage and method-fidelity audit. Reuses existing plant/allocation APIs; no vehicle entry point. Generated weights, traces and verification go only to `out/attitude_learning/` |
| `studies/attitude_learning/flight_domain/` | Follow-up with actual-domain training, aligned filters, DAIML/ESO/INDI equations, actuator integration corrections, frozen development/final splits and matched-gain basis comparison. Original negative development results and prior studies remain preserved; generated artifacts stay in `out/attitude_learning/flight_domain/` |
| `studies/attitude_learning/adaptive_residual/` | Archived gyro-increment forecasts and matched LQR/ESO recovery trials with frozen and adaptive learned residuals. Roster, run and plot commands are in the [study README](../studies/attitude_learning/adaptive_residual/README.md) |
| `studies/attitude_learning/full_state_residual/` | Six-axis predictions from joined Pi recorder and ROS data, effective-parameter and residual adaptation, and paired comparisons across both rings and motors. [Study README](../studies/attitude_learning/full_state_residual/README.md) |
| `studies/attitude_learning/adaptive_setups/` | Separate setup investigation: consistent payload parameters, matched-filter RLS, actuator-aware linear MPC, nominal feedforward/ILC, strong baselines and explicitly labeled posthoc diagnostics. Outputs in `out/attitude_learning/adaptive_setups/`; no vehicle entry point |
| `studies/attitude_learning/sequential_campaign/` | A–E calibrated-plant campaign; authority/local gain experiments, causal observers,19state actuator-aware SQP, bounded ILC, original-equation guidance tracking, matched planned-reference FF and numerical/source audits. Outputs in `out/attitude_learning/sequential_campaign_20261114/` |
| `studies/attitude_learning/rl_recovery/` | Offline Gymnasium recovery task, matched PPO/PID/ESO benchmark, CUDA Newton adapter and plots. Outputs in `out/attitude_learning/rl_recovery_20261114/` |
| `studies/attitude_learning/newton_end_to_end/` | Batched CUDA Newton plant, direct four-actuator PPO and SAC, learned braking targets with the archived attitude loop, and matched PID/ESO comparisons. Output paths in the [study README](../studies/attitude_learning/newton_end_to_end/README.md) |
| `studies/attitude_learning/sequential_campaign/angle_p_only.py` | Paired U139 replay of a single angle P change using the archived campaign plant and controller |
| `studies/attitude_learning/paper_reproduction/` | Separate Linsen direct NMPC and Spannagl outer NMPC/PID equation-level ports, causal observers, free-time guidance, frozen U135/U139 split, diagnostic interventions and plots. Uses hash-verified archived plant; no vehicle entry point |
| `studies/attitude_learning/gnc_comparison/` | Offline comparison of the six Figure 1D architectures against fast_plus PI, with the current calibrated plant, shared disturbance cases and optimized guidance tracking. `candidate_comparison.py` includes current selectable lateral controllers and linear MPC with a common hover interval |
| `studies/attitude_learning/research_selection/` | Expanded primary-source/code review; soft/scenario QP, coupled-loop measured-origin forecasts, constrained ILC, convex information allocation, independent audit and physical-test/paper plan. Explicit archived-source recovery preserves concurrent live changes. Outputs in `out/attitude_learning/research_selection/`; no vehicle entry point |
| `tools/analysis/session_20261106.js`, `session_20261106.css` | November 6 run/video selection, shared time cursor, telemetry/XY panels, explicit manual alignment and export links inside the existing `visual_review.html` atlas; no hardware access |
| `tools/analysis/video_catalog.py`, `video_trace.py`, `video_library.js`, `video_library.css` | Complete experiment-video inventory, reviewed setup exclusions and KST dates; full-length video and synchronized recorded plots side by side, date/run search and original download inside the existing atlas. `visual_review_server.py` serves the live catalogue at `/api/videos`; `video_catalog.py library` prepares browser media, thumbnails and per-run traces with source provenance |
| `tools/analysis/prepare_gps_map.py` | Prepares `local_map/site.json` and `site.jpg` from a local Avionics mosaic, matching georeferencing metadata and explicit site centre, label and size |
| `tools/analysis/` (all returns) | `r6b_r9_returns.py`, `r6b_r9_return_models.py`, `r6b_r9_return_checks.py` produce the [event inventory, model scores and independent record checks](vehicle/r6b_r9_all_returns_20261103.md) |
| `tools/analysis/` (braking) | `r6b_r9_braking_replay.py`, `r6b_r9_braking.py`, `r6b_r9_braking_sensitivity.py`, `r6b_r9_braking_challenge.py`, `flown_gain_census.py`, `r6b_r9_flown_forecast.py`, and `r6b_r9_lean_steps.py` run the offline analyses in [section 5](#offline-research-archive-tools) |
| `config/px4/` | `tvc_pixhawk6c_v1.17.params`: what was written to the Pixhawk |
| `docker/pi/`, `docker/dev/` | The vehicle's two images (DDS agent; ROS 2 with PX4's messages), and the laptop's ROS and Gazebo image |
| `docs/` | [Documentation owners](../README.md#documentation), `vehicle/` the measurement reports, `figures/` their figures |

Not in Git: `out/` (what the simulations write) and `logs/` (`pi/`, `px4/`, `ground/`: records of the real vehicle).

## 8. What the models leave out

| Model or assumption | Limit of the evidence |
|---|---|
| Quick simulation | Exact state, initially airborne; no lift-off/contact validation |
| Flight rehearsal | Includes floor, sensor errors and fitted stack/servo reaction. Contact stiffness/friction and several sensor/delay parameters remain assumptions |
| Gazebo | Shared settings and controller can share an error. Ring masses are placeholders; matching total inertia does not validate moving-stack dynamics |
| PX4 SITL | Quadrotor dynamics; interface and stop evidence only. Its clock behavior is not the Pi's timing |
| Mass, CG and thrust geometry | Pre-impact measurements; lateral CG is relative to the foot triangle with assumed pivot alignment. Controller and plant beliefs must be varied independently |
| Actuators | Props-off command-to-body fits are approximate. Actual loaded ring angle was not logged in the hover; motor transient torque is incompletely identified |
| Battery and thrust map | Older bench pack about 3S 4200 mAh; the installed pack was reported as 3S 2200 mAh. Voltage-dependent force and torque need validation |
| Height and noise | A stationary relative zero and archived filter comparisons are implemented; restrained thrust still changes the estimate. Independent airborne clearance accuracy remains unmeasured; see the [barometer assessment](vehicle/barometer_validation_20261106.md) |
| GPS horizontal hold | Fresh navigation and bounded commands do not qualify position accuracy or loaded compass behavior. Immediate ON capture does not remove slowly varying GNSS error |
| Pilot, drag and safety lines | Chosen simulation models, not proven containment or pilot performance |

The failed hover was substantially worse than the nominal rehearsal. Do not use shared-model agreement or a passing test count as evidence that this gap has closed. [Controller development](CONTROL_DEVELOPMENT.md) defines independent validation and uncertainty testing.

## 9. What was taken out, and where it is

| When | What | Where |
|---|---|---|
| 2026-09-20 | CAD mass extraction, scenario runners, old gain profiles, the large test suite | `C:\Users\tae06\CODE\tvc-testbed-cleanup-20260920` |
| 2026-10-06 | The literature study (`research_outputs/`, its decks), presentation videos, the documents and settings of the hanging hover test | `C:\Users\tae06\CODE\tvc-testbed-archive-20261005` (its `README.txt` lists the contents). The literature study is also in this repository's Git history |
| 2026-10-06 | Build products and old simulation outputs (`build/`, `install/`, `log/`, `out/`) | Deleted: all can be made again |
