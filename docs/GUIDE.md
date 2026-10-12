# How the software works

One control law, written once in plain Python, runs in four places: a quick simulation, a rehearsal of the whole flight, Gazebo, and the vehicle. This guide explains the law, the four places, and where every file is. The test procedure is in [FLIGHT_TEST.md](FLIGHT_TEST.md); current readiness is in [bringup_log.md](bringup_log.md#current-state). This guide describes the code as it exists, not a validated flight envelope.

## 1. The picture

```mermaid
flowchart LR
    S[State: attitude, rates, height] --> C[Control law<br/>control/]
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
| Position (off on the vehicle) | Horizontal position and velocity error | A lean | `control/position.py` |
| Altitude | Height and climb-rate error | Total thrust | `control/altitude.py` |
| Attitude | Attitude and body-rate error | Three moments | `control/attitude.py` |
| Allocation | Thrust and moments | Two gimbal angles, two motor commands | `control/allocation.py` |

`control/controller.py` runs the four in that order. Around it:

| File | What it adds |
|---|---|
| `control/sequence.py` | The phases of one flight: spool, climb, fly, land |
| `control/flight.py` | One flight as one object: the sequence, the pilot's stick, and the law above. The vehicle and the rehearsal both call its `step` |
| `control/stops.py` | The three situations that end a flight early |
| `control/lateral_response.py` | Validated static 2x2 map from nominal geometric moments to estimated body moments; the allocator applies its inverse once |
| `control/experimental.py` | Opt-in offline comparison controller: bounded lateral integral, directional saturation recovery, optional moment-response inverse and notch. Vehicle launch does not select it |

Things about the law that matter on the vehicle:

- **Tilt and twist are separated.** The attitude error is split into a tilt (what the gimbal corrects) and a twist about the thrust axis (what the propellers correct). The tilt part does not depend on the heading, so a wrong or drifting heading cannot send a tilt correction to the wrong ring (`control/mathx.py`, `attitude_error`).
- **The heading is not held.** In flight the roll channel only damps the rate about the thrust axis, with integral action so that unequal propellers do not spin the vehicle. PX4 has no usable compass here.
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

`settings/flight.yaml` describes it: the height, the times, what ends it. [FLIGHT_TEST.md](FLIGHT_TEST.md) explains each number, what the rehearsals predict, and what the vehicle cannot hold (its position; and its height only as well as the barometer allows).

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
python tvc.py fly --pilot --gains candidate       # another gain profile of gains.yaml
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

The PX4 v1.17.0 firmware, built for the laptop, with the DDS agent and the vehicle's own programs. PX4 simulates a quadrotor there, so its results cover the controller/autopilot interface and stops, not this vehicle's flight dynamics. Six cases, each a `vehicle.launch.py` run: a whole flight, the stop command, the kill switch of a simulated transmitter, a tip-over, a dead controller, a dead Pi. What it needs is at the top of `tools/sim/px4_sitl.sh`; on the team's laptop it is installed in WSL.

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
| `px4_bridge_node` | Translates between PX4's messages and the four topics below, and ends a flight in the three stop situations. Never arms, never selects a mode. `motors_enabled:=false` (the default) keeps the motors stopped whatever is commanded |
| `controller_node` | One control step for every state that arrives; writes the run's CSV |
| `px4_status` | Prints armed, mode, arming checks, failsafe flags, battery, sticks and aux channels, and whether PX4 has a height estimate. Read-only |
| `px4_command -p action:=...` | `offboard`, `arm`, `disarm`, `stop`, `reboot`, and `actuator_test` (one output while disarmed: `-p output:=servo1 -p value:=0.5 -p duration_s:=2.0`). Refuses to arm without the transmitter or with the kill switch engaged |
| `bench_command` | A fixed gimbal angle, a sine, a frequency sweep of one ring or a motor command instead of the controller, for bench tests of the outputs; can record the body rates next to the command |
| `tilt_check` | The hand-tilt check: says which way the vehicle leans and which way the gimbal answers |
| `telemetry_stream` | Prints the live state as JSON lines and takes `stop` on its input. The ground station runs it through SSH |
| `python tools/analysis/hover_audit.py` (laptop) | Reprocesses the first hover's saved CSV/settings and PX4 ULog, replays PID/filter/allocation outputs and writes a figure, JSON and replay CSV under `out/hover_audit/`; no hardware connection |
| `python tools/analysis/hover_identification.py` (laptop) | Fits direct, coupled and alternative-delay lateral models to saved hover commands; checks held-out segments and independent ring sweeps; writes `out/hover_compare/identification.json` |
| `python tools/analysis/hover_compare.py` (laptop) | With `--mount-stress`, also runs 156 cases of common-frame and independent-ring direction error, using archived hover settings. Runs the baseline and opt-in experimental controller on those fitted models, with unknown plant bias, limits and delay/noise stresses; writes comparison CSVs, JSON and a Korean figure to `out/hover_compare/`. See [scope and limitations](vehicle/hover_controller_comparison.md); this does not select vehicle gains |
| `python tools/analysis/hover_verify.py` (laptop) | Independently checks future-state exclusion, the defined initial-snapshot boundary, integration-step sensitivity and identification/replay agreement; writes `out/hover_compare/verification.json` |
| `python tools/analysis/frame_audit.py` (laptop) | Checks original/converted attitude-rate consistency, archived PX4 board settings and hover servo command/output assignments; writes `out/frame_audit.json`; no hardware contact |
| `python tools/analysis/gimbal_frame_validation.py` (laptop) | Checks a fixed frame rotation against five single-ring sweeps across frequency and fixture conditions; compares delay assumptions; writes `out/frame_validation/sweeps.json` and `.png`. `--segment-s 2` or `6` checks spectral-window sensitivity |
| `python tools/analysis/hover_hypotheses.py` (laptop) | Compares fixed-frame, general coupling and long-delay hypotheses using recorded hover commands and held-out tails; obtains the fixed test angle independently from standing sweeps; writes JSON, CSV and PNG under `out/frame_validation/`; see [interpretation limits](vehicle/frame_and_delay_validation.md) |

| Topic | Type | Carries |
|---|---|---|
| `/tvc/state` | `nav_msgs/Odometry` | The state the controller uses, in this project's frames |
| `/tvc/autopilot` | `tvc_msgs/AutopilotState` | Armed, Offboard, height valid, sticks, kill switch, battery, how the last flight ended, loop timing |
| `/tvc/command` | `tvc_msgs/ActuatorCommand` | Gimbal angles and motor commands |
| `/tvc/debug` | `tvc_msgs/ControlDebug` | The inside of each control step, for logs and the ground station |
| `/tvc/stop` | `std_msgs/String` | A text ends the flight, with that text as the reason. `landed` is how the controller ends a normal one |

Follow [AGENTS.md, rule 4](../AGENTS.md#4-working-rules-set-by-the-team) for actuator motion, arming and the narrowly defined propellers-on exceptions. Switch the transmitter on before arming. During a run, use its existing container for commands.

The ground station can share that container: `python -m ground_station --pi ugrp3-wifi --container RUN_CONTAINER --no-browser`. `--container` requires `--pi` and runs telemetry with `docker exec` instead of starting another Compose container. Omitting `--radio` leaves the serial port free for a separate readback. Reuse an existing GUI instance on port 8770 instead of starting duplicates. The right stick leans the vehicle only above the sequence's integral threshold; a response test on a line at lower thrust asks for it with `pilot_lean_supported:=true` ([FLIGHT_TEST](FLIGHT_TEST.md#restrained-rc-target-response)). `gains:=candidate` selects the unvalidated lateral candidate of `gains.yaml` for one run.

## 6. Settings

All in `src/tvc_control/tvc_control/settings/`. Restart the program after editing; on the Pi, deploy and rebuild.

| File, section | What it holds |
|---|---|
| `vehicle.yaml: mass_properties`, `geometry` | Pre-repair measurements and assumptions, lever arm and CG compensation switch; see the measurement reports for uncertainty |
| `vehicle.yaml: gimbal` | Each ring's travel, neutral, calibration, speed and dead time |
| `vehicle.yaml: thrust_torque_surface`, `motor_dynamics`, `rotors` | The measured two-motor map, motor lag, the battery fit, Gazebo's rotor constants |
| `vehicle.yaml: sensors` | What PX4 gives the controller, for the simulations: rate, noise, bias, delays, and the barometer's errors. Measured at rest; assumptions otherwise |
| `vehicle.yaml: ground`, `aero`, `gazebo_model`, `env` | The rehearsal's floor, optional drag and ground effect, the Gazebo stand-in parts, gravity |
| `gains.yaml` | Gains and command filters, as named profiles. Tested in specific floor/hanging conditions; flight tuning remains unvalidated. `retuned` is the set of 2026-10-11 (candidate with the angle gain at 2). `candidate` is the lateral candidate of the hover comparison, asked for per run |
| `flight.yaml: stops` | The three situations: tilt limit, link timeout |
| `flight.yaml: flight` | One flight: who holds the height, the height, the rates, the times |
| `flight.yaml: control` | Roll hold, level thrust, how far the pilot's stick leans the vehicle |
| `flight.yaml: setup` | The simulated room: optional safety lines |
| `px4.yaml` | Project mounting/physical reference and configuration ID, plus outputs, servo pulse limits and kill channel. PX4-backed fields must match `config/px4/tvc_pixhawk6c_v1.17.params`; project-only mounting metadata is not a PX4 parameter |

## 7. Every file

| Path | What it is |
|---|---|
| `tvc.py` | Runs the simulations from a checkout: `sim`, `gui`, `fly`, `gazebo`, `plot` |
| `src/tvc_control/tvc_control/control/` | The control law (section 2). Also `mathx.py` quaternions, `pid.py`, `params.py` the vehicle and gain data, `lateral_response.py` the configured static moment map, `effectiveness.py` the motor map's inverse, `types.py` what goes in and out; `experimental.py` holds opt-in offline controller candidates |
| `.../physics/` | The plant models: `rigidbody.py` the equations of motion, `actuators.py` servo dead time and motor lag, `environment.py` floor, safety line, pushes, `sensors.py` the state as PX4 gives it, `battery.py`, `aero.py` |
| `.../simulation.py`, `flight_sim.py` | The quick simulation and the flight rehearsal |
| `.../gui.py`, `view3d.py`, `plotting.py` | The GUI, its CAD view, and the plots and CSV files |
| `.../config.py` | Reads the settings files |
| `.../settings/` | Section 6 |
| `.../ros/` | The programs of section 5, plus `gazebo_bridge.py` (section 4.3), `px4_convert.py` (frames and pulse values, no ROS in it), `sim_start.py` (unpauses Gazebo when the nodes are connected), `lifecycle.py` |
| `src/tvc_control/launch/` | `vehicle.launch.py`: one run on the Pi with its log folder. `gazebo.launch.py`: one Gazebo simulation |
| `src/tvc_control/gazebo/` | `generate_model.py`, the world, the mesh |
| `src/tvc_msgs/msg/` | `ActuatorCommand`, `AutopilotState`, `ControlDebug` |
| `ground_station/` | `__main__.py` the command line, `sources.py` the Pi, the radio, a replay or a demo, `station.py` serves the page and records (one folder per flight, and the REC button), `web/` the page |
| `tests/` | `test_control.py` the flight logic, `test_simulation.py` the simulations and every way a flight ends, `test_px4_interface.py` frames, pulses and the hand-tilt geometry, `test_gazebo_model.py`, `test_ground_station.py`, `test_lean_response.py` the push analysis against a vehicle whose answer is known |
| `tools/pi/` | `deploy.sh` copies the code to the Pi, `fetch_logs.sh` brings run folders back |
| `tools/px4/` | Over the Pixhawk's USB port or the radio, QGroundControl closed: `px4_mavlink.py` parameters and shell, `px4_log_download.py`, `sik_listen.py`. From QGroundControl's own files: `qgc_log_events.py` (why PX4 refuses to arm), `qgc_params.py` |
| `tools/sim/` | `run_gazebo_linux.sh`, `run_gazebo_docker.sh`, `px4_sitl.sh`, `px4_sitl_tests.sh`, `sitl_rc.py` (a simulated transmitter), `compare_gazebo_python.py`, and the studies `gain_sweep.py`, `delay_sweep.py`, `products_sweep.py`, `stack_reaction.py` (does the gimbal shake with the motor stack's reaction; `docs/vehicle/gimbal_shake.md`) |
| `tools/analysis/` | `flight_report.py` summarises a controller log, `loop_delay.py` reads the loop's delay from PX4's log, `gimbal_response.py` turns a `bench_command` sweep into the response from a gimbal ring to the body rate, `lean_response.py` fits the response matrix and each ring's delay from right-stick pushes on a line at thrust and runs the attitude loop on that fit; `hover_audit.py` replays recorded controller outputs; `hover_identification.py` fits empirical lateral plants, `hover_compare.py` compares feedback controller candidates and `hover_verify.py` independently checks initialization, numerical accuracy and future-state exclusion. `frame_audit.py` checks coordinate/command consistency, `gimbal_frame_validation.py` tests fixed frame direction against independent sweeps, and `hover_hypotheses.py` compares frame/coupling/delay explanations with held-out hover predictions |
| `tools/measure/` | `pendulum_period.py`, `inertia_from_periods.py`: the inertia measurement of `docs/vehicle/inertia_measurement.md` |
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
| Height and noise | At-rest noise and restrained propwash height bias were measured. In-air height error and estimator behavior are not validated |
| Pilot, drag and safety lines | Chosen simulation models, not proven containment or pilot performance |

The failed hover was substantially worse than the nominal rehearsal. Do not use shared-model agreement or a passing test count as evidence that this gap has closed. [Controller development](CONTROL_DEVELOPMENT.md) defines independent validation and uncertainty testing.

## 9. What was taken out, and where it is

| When | What | Where |
|---|---|---|
| 2026-09-20 | CAD mass extraction, scenario runners, old gain profiles, the large test suite | `C:\Users\tae06\CODE\tvc-testbed-cleanup-20260920` |
| 2026-10-06 | The literature study (`research_outputs/`, its decks), presentation videos, the documents and settings of the hanging hover test | `C:\Users\tae06\CODE\tvc-testbed-archive-20261005` (its `README.txt` lists the contents). The literature study is also in this repository's Git history |
| 2026-10-06 | Build products and old simulation outputs (`build/`, `install/`, `log/`, `out/`) | Deleted: all can be made again |
