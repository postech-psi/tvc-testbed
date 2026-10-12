# Notes for AI assistants and new team members

This file is the handoff for anyone, human or AI, who picks up work on this repository without the earlier conversations. Everything needed to continue is in the repository; nothing depends on a particular assistant's private notes or memory.

## 1. Read in this order

| File | What it gives you |
|---|---|
| `AGENTS.md` (this file) | Project in brief, decisions already made, the team's working rules, how to reach the hardware |
| `docs/bringup_log.md` | As-built state of the vehicle, "Start here next session", open items in priority order, and the full dated history of what was done and measured |
| `docs/CONTROL_DEVELOPMENT.md` | Evidence-based assessment of controller refinement, filters, trim and model validation |
| `docs/FLIGHT_TEST.md` | Test gates, run card, operating procedure, stops and records |
| `docs/GUIDE.md` | How the software works, where every file is, how to run the simulations and the vehicle's programs |
| `README.md` | The repository at a glance and the everyday commands |
| `config/px4/tvc_pixhawk6c_v1.17.params` | Recorded PX4 configuration, updated during bring-up; read back before relying on it |

The Raspberry Pi's network manual is outside this repository, in the sibling folder `tvc-data` (`raspberry pi manual.md`). It contains shared default credentials in plain text. Never copy them into this repository, a log or a reply.

## 2. The project in brief

- POSTECH UGRP 2026, team 3: a small electric vertical-takeoff, vertical-landing demonstrator with thrust-vector control, as a research platform for reusable-launch-vehicle guidance and control. Two counter-rotating propellers on one axis give the thrust; a two-axis servo gimbal points it.
- It is a platform to be reused and extended, not a one-off prototype.
- Team contact in the logs: Lee Taeho. The logs call the people "the team".

Hardware as built (2026-10-03):

| Part | Detail |
|---|---|
| Flight controller | Holybro Pixhawk 6C, PX4 v1.17.0 release, on a PM07 power board |
| Onboard computer | Raspberry Pi 5, Raspberry Pi OS (Debian 13), powered from an XL4015 buck regulator on the PM07 battery pads |
| Motors and ESCs | Two motors on Hobbywing XRotor 40A ESCs (signal and ground only) |
| Gimbal servos | Two PTK 8515 MG-D digital servos on a Hobbywing UBEC set to 8.4 V |
| RC | RadioMaster TX12 with an RP4TD receiver in SBUS mode |
| Telemetry | SiK 433 MHz radio pair |
| Battery | 3S LiPo, 2200 mAh (team, 2026-10-07). Idle draw 1.3 A: PX4's low-battery beep (15 % by its charge count) comes after about 1.4 h powered. The battery fit in `vehicle.yaml` is from an older bench pack of about 3S, 4200 mAh |

Measured vehicle values (mass, inertia, gimbal travel and calibration, thrust data) are in `src/tvc_control/tvc_control/settings/vehicle.yaml`. Use that file, not figures from old proposals.

## 3. Decisions already made

Do not reopen these without a reason; the reasoning is in the bring-up log.

| Decision | Detail |
|---|---|
| Where the control loops run | Now: all loops in Python as ROS 2 nodes on the Pi, about 100 Hz, driving stock PX4 in Offboard mode with direct actuator setpoints. Later, as a stated goal: the team's own controller inside a custom PX4 build pinned to one version, at 1 kHz on the Pixhawk (decided 2026-07-16). Keep the control law and the allocation separate behind the ROS topic boundary so they can be ported, and keep `px4_msgs` at the firmware's version |
| What PX4 does | State estimate, arming, failsafes, PWM output. PX4's own flight modes cannot fly this vehicle |
| ROS 2 on the Pi | ROS 2 Jazzy in Docker on Raspberry Pi OS (not a reflash to Ubuntu). Images `tvc-agent:px4-1.17` and `tvc-ros:jazzy-px4-1.17` |
| Links | Pi ↔ Pixhawk: uXRCE-DDS on TELEM2 ↔ `/dev/ttyAMA0`, 921600 baud. Telemetry radio: TELEM1, 57600. RC: SBUS on the `PPM/SBUS RC` port. TELEM2 does not speak MAVLink any more |
| Outputs | `FMU PWM OUT` (PX4 "AUX"): AUX 1, 2 = Motor 1, 2 (motor A, B), 1000–2000 µs, 400 Hz. AUX 5, 6 = Servo 1, 2 (inner, outer ring), 333 Hz, limits from the gimbal calibration. `I/O PWM OUT` unused |
| PX4's own failsafes | RC loss: disarm. Offboard setpoints lost for 0.5 s: disarm. Kill switch is on RC channel 6. Channel 7 is configured for Offboard but the TX12 does not transmit it; mode is selected by command |
| Frames | Quaternions throughout. PX4's frames are converted in `ros/px4_convert.py`. The heading at bridge start is the yaw reference (`heading_reference: start`), so magnetic north is not needed |
| The test (2026-10-06) | One free flight: take off from the floor, hold attitude and height, land. Not a hanging hover. The team's words: "i will just do alomost like free flight ... so taht i holds attiduea dn altitudde" |
| What ends a flight (2026-10-06) | Three situations and no others: someone stops it (kill switch, STOP on the ground station, the stop command), it has tipped over (45 degrees), a link is lost (no command from the controller for 1.0 s, loosened from 0.3 s on 2026-10-06 because pauses on the link would have fired it; PX4's own failsafes for the Pi and the transmitter). No stop depends on the laptop or the ground station: the vehicle flies without them. Each means motors off, gimbal centred, forced disarm. No latch, no reset: a stop is over when PX4 is disarmed. The team's words: "i want only 3 clear situations. abundance just also produce another failrue mode". Do not add a fourth without asking |
| Height (2026-10-06) | Altitude hold on PX4's barometer height. Its error under the propellers is not measured and decides whether it is usable; `vertical: stick` (the pilot's throttle) is the fallback |
| Position | No GPS: PX4 has no horizontal position estimate. Position hold stays off; the pilot's right stick leans the vehicle |
| Attitude error (2026-10-05) | Tilt and twist are separated, so the lateral loops do not depend on the heading estimate; in flight the roll channel only damps the rate about the thrust axis (`flight.yaml`, `control.roll_hold: false`) |
| Control step timing | The controller runs one step for every state that arrives, on the vehicle and in Gazebo; it has no timer of its own |
| The bridge | `px4_bridge_node` never arms and never selects a mode. Arming is always a person's command |
| The repository (2026-10-06) | Only the vehicle's software. Literature studies, decks and videos do not go in; simulation results go to `out/`, records of the vehicle to `logs/`, neither in Git |

## 4. Working rules set by the team

These came from the team during the work and apply to every session.

1. **Look it up before answering.** For hardware, wiring, electronics and PX4 questions, read the manufacturer's documentation or the PX4 source for the installed version (v1.17.0) and cite it. Do not answer from memory. The team's words on 2026-10-03: "search document and online always!!!!!!!". Wrong wiring advice can destroy hardware.
2. **Keep the bring-up log.** At the end of any session that touches hardware, the Pixhawk, the Pi or telemetry, update `docs/bringup_log.md` without being asked: the "Current state" table, the open items, and a dated section with decisions, measurements, before and after values of anything changed, what was not verified, and sources. The team's words: "keep document what we are doing for later research note archiving!!!". The log is raw material for research notes, so separate what was verified from what was only planned or inferred. Mistakes and surprises also go, in the same session, into the "Lessons" table near the top of the log: what happened, why, what is done differently since. The team's words on 2026-10-06: "documents what we are doing and lessons docs consistently for research report".
3. **Do the configuration yourself.** The team does not want lists of steps to click through in QGroundControl ("i dont want to manually configure qgc. maybe do it yourself", 2026-10-03). Write parameters and run tests directly, then report and log what changed. Hand a step to the team only when it needs hands or eyes: confirming props off, switching the transmitter on, moving cables, closing QGroundControl to free a serial port.
4. **Moving actuators and arming.**
   - Before any command that moves a servo, spins a motor or arms, get a confirmation in that same session that the propellers are off and the vehicle is clear. A confirmation from an earlier session does not count.
   - Switch the transmitter on before arming. PX4 lets Offboard arm with it off and then ignores RC loss.
   - Never use forced arming. Keep motor commands low on the bench (`motor_limit`).
   - You cannot see the hardware. Say exactly when a test starts and ask what moved.
   - Motor tests with the propellers on (the team allowed these on 2026-10-04) only under all of these: disarmed `actuator_test`, motor command at most 1200 µs (value 0.20 with the 1000–2000 µs range), the gimbal rings at their calibrated neutral (never a servo command in the same run; read `pwm_out status` first and expect AUX 5, 6 at 1524, 1525 µs), vehicle restrained, hands and faces out of the propeller plane. Arming and armed runs still need the propellers off.
   - Armed thrust tests and free flight are exceptions requiring separate permission: stage 1 of `docs/FLIGHT_TEST.md` (held down, armed, propellers on) and the flight itself need the team's explicit go-ahead in that same session, after stage 0 has passed. Do not start either on the strength of this file.
   - Gimbal servo tests stay inside the calibrated pulse limits (PX4's `PWM_AUX_MIN/MAX5, 6`); servo values of ±0.7 or less for direction checks.
5. **Secrets.** No passwords or account names in this repository. Passwords are typed by a team member, never by an assistant (on the Pi: `sudo postech-login` for the campus Wi-Fi).
6. **Git.** Commit or push only when asked. Inspect and preserve the existing working changes; the bring-up work includes a large uncommitted tree. A commit ID alone cannot identify a deployed dirty tree.
7. **Be careful with the Pi's power.** Four busy cores pull its 5 V supply below the undervoltage threshold. Build one Docker image at a time on two cores. Do not connect the Pi's USB-C port to a computer while the XL4015 powers it.
8. **Network.** If the laptop joins the Pi's own hotspot it loses internet, which also cuts off a cloud assistant. Prefer campus Wi-Fi or the Ethernet cable. Do not change Windows network settings.
9. **Never let a script follow links out of the repository.** On 2026-10-05 a clean-up script that rewrote line endings in "every changed file" followed a tracked symlink (`research_outputs/curated/artifact_build/node_modules`, removed since) into another tool's files under `C:\Users\tae06\.cache` and damaged 480 files there, 68 of them binaries. Any script that edits, moves or deletes files in bulk must take an explicit list of files inside the repository, skip symlinks and junctions, and never touch a file it cannot name. Colcon's `build/` folder is full of symlinks: delete it link by link, never by following them.
10. **Keep the repository readable.** The team's words on 2026-10-06: "the repo is too scattered ... make it very intuitive and easy to understand the repo like as humans would do". One place for each kind of thing (section 7). Delete what a change makes obsolete in the same change: the old module, its tests, its paragraph in the documents. Do not leave a second way to do the same thing.
11. **One run at a time, and know what is running.** On 2026-10-06 two controllers drove the armed vehicle together because the assistant stopped the wrong container. Before starting a run and again before arming, list what runs on the Pi by its command (`docker ps --no-trunc --format '{{.Names}} {{.Command}}'`) and see exactly one `vehicle.launch.py` or none. Stop a run by matching its command, never by guessing from container names or ages. Before arming also read the battery voltage and `vcgencmd get_throttled`. While a run is going, give its commands inside its container (`docker exec <container> bash -c "source install/setup.bash; ros2 run tvc_control px4_command ..."`): a new `docker compose run` costs the control loop states and pulls the Pi's 5 V down (2026-10-07). Before the battery is disconnected, stop the run and shut the Pi down (`sudo poweroff`, solid red LED); the team must say so before pulling it.

## 5. How to reach the hardware

Everything below runs from the team's Windows 11 laptop (Git Bash or PowerShell, Python with `pyserial`).

### Raspberry Pi

| Route | Command | Notes |
|---|---|---|
| Campus Wi-Fi | `ssh ugrp3-wifi` | Address is in `~/.ssh/config`; it comes from DHCP and can change. Reachable about 30 s after power-up |
| Ethernet cable | `ssh ugrp3` | Not re-tested since the Pi's Ethernet settings changed |
| Pi hotspot `ugrp3` | `ssh ugrp3-hotspot` | Laptop loses internet |

The aliases carry the user name and a key, so no password is asked. `sudo` on the Pi needs no password. Power off with `ssh ugrp3-wifi sudo poweroff` and wait for the solid red LED before removing power.

On the Pi:

| Path | Content |
|---|---|
| `~/tvc-testbed` | Copy of `src`, `docker`, `tests` from this repository. Not a Git checkout. Update it with `sh tools/pi/deploy.sh ugrp3-wifi` |
| `~/tvc-testbed/docker/pi` | Docker Compose project. The `agent` service (Micro XRCE-DDS Agent) starts at boot and owns `/dev/ttyAMA0` |
| `~/tvc-logs` | Mounted as `/logs` in the ROS container. One folder per run. Files written there are owned by root |

ROS shell: `cd ~/tvc-testbed/docker/pi && docker compose run --rm ros`, then `source install/setup.bash`. For one command without a terminal: `docker compose run --rm -T ros bash -c "..."`. After a deploy that adds a node or changes a message, run `colcon build --symlink-install --packages-select tvc_msgs tvc_control` in the container.

Pi health: `vcgencmd get_throttled` (`0x0` is good), `vcgencmd pmic_read_adc EXT5V_V`, `vcgencmd measure_temp`.

### Pixhawk

| Need | How |
|---|---|
| State: armed, mode, arming checks, battery, RC, height estimate | In the ROS shell: `ros2 run tvc_control px4_status` |
| Actuator test, select Offboard, arm, disarm, stop, reboot | In the ROS shell: `ros2 run tvc_control px4_command --ros-args -p action:=...` (`docs/GUIDE.md`, section 5) |
| Why PX4 refuses to arm | On the laptop, with QGroundControl connected: `python tools/px4/qgc_log_events.py --since HH:MM:SS` |
| Telemetry link check; arming reasons without QGroundControl | On the laptop, QGroundControl closed, radio on COM4: `python tools/px4/sik_listen.py COM4 57600 20 --save radio.tlog`, then `python tools/px4/qgc_log_events.py --log radio.tlog`. The radio is the FTDI "USB Serial Port"; the Pixhawk's USB port is the other COM port |
| Read parameters without a serial port | On the laptop: `python tools/px4/qgc_params.py PWM_AUX EKF2` reads QGroundControl's cache, as fresh as its last connection |
| Write parameters, run PX4 shell commands | On the laptop: `python tools/px4/px4_mavlink.py COM5 57600 ...` over the Pixhawk's USB port. QGroundControl must be closed first, because it holds the USB port and the radio port while it runs |

Parameters and the PX4 shell cannot be reached from the Pi: its serial link is DDS only.

### A flight, its records and the ground station

| Need | How |
|---|---|
| Start a run | In the ROS shell: `ros2 launch tvc_control vehicle.launch.py run:=NAME`. It starts the bridge, the controller and a rosbag and writes `~/tvc-logs/<date>_<time>_NAME/`. The motors stay stopped unless `motors_enabled:=true`. Arming stays a separate, human command (`px4_command`). Arguments: `docs/FLIGHT_TEST.md`, section 5 |
| Stop a flight | The transmitter's kill switch; or `px4_command action:=stop`; or STOP on the ground station |
| Watch a flight | On the laptop: `python -m ground_station --pi ugrp3-wifi --radio COM4` (QGroundControl closed for the radio). `--demo` needs no vehicle |
| Get the Pi's logs | On the laptop: `sh tools/pi/fetch_logs.sh` copies new run folders to `logs/pi/` |
| Get PX4's logs | On the laptop, QGroundControl closed: `python tools/px4/px4_log_download.py COM5 57600 --last 1` writes to `logs/px4/` |
| Summarise a run | `python tools/analysis/flight_report.py <controller.csv> --plot out/run.png`; delays: `python tools/analysis/loop_delay.py <PX4 log> --controller <controller.csv>` |

### Without the hardware

| Need | How |
|---|---|
| Rehearse the flight | On the laptop: `python tvc.py fly --pilot` (`docs/GUIDE.md`, 4.2) |
| Gazebo | WSL Ubuntu-24.04 on the laptop has ROS 2 Jazzy and Gazebo Harmonic: `wsl -d Ubuntu-24.04 -- bash /mnt/c/Users/tae06/CODE/tvc-testbed/tools/sim/run_gazebo_linux.sh gazebo_flight.csv 60`. From Git Bash put `MSYS_NO_PATHCONV=1` in front |
| The PX4 firmware in software | Same WSL: `~/px4-v1.17.0` holds PX4 v1.17.0 built for software, `~/tvc_ws` holds `px4_msgs` release/1.17. `bash tools/sim/px4_sitl.sh start`, then `bash tools/sim/px4_sitl_tests.sh`. It simulates a quadrotor, not this vehicle: it tests the interface and the stops |

QGroundControl's files on the laptop:

| File | Content |
|---|---|
| `%TEMP%\FlightData*.mavlink` | Live telemetry log: 8-byte big-endian timestamp in microseconds, then a MAVLink frame. Also holds the ground radio's status (message 109 from system 51: `rssi`, `remrssi`) |
| `%USERPROFILE%\OneDrive\Documentos\QGroundControl Daily\Telemetry\*.tlog` | Saved telemetry logs, same format |
| `%APPDATA%\QGroundControl\QGroundControl Daily\ParamCache\` | Parameter cache |
| `%LOCALAPPDATA%\QGroundControl\QGroundControl Daily\cache\QGCCompInfoCache\` | Event and parameter definitions downloaded from the vehicle |

## 6. Where things stand

Read the [Current state](docs/bringup_log.md#current-state) and [Open items](docs/bringup_log.md#open-items) before choosing work. They are the sole current-status record; dated entries and reports are evidence, not standing permission for another test.

The [controller review](docs/CONTROL_DEVELOPMENT.md) evaluates the filters, trim and test progression. The [test plan](docs/FLIGHT_TEST.md) owns future gates, acceptance criteria, the run card and operating procedure. Do not copy their status or open lists into this file.

## 7. Conventions in this repository

One place for each kind of thing:

| Kind | Place |
|---|---|
| The control law, the flight sequence, the stops: anything that decides what the vehicle does | `src/tvc_control/tvc_control/control/`. No ROS, no clock, no files, so it runs in the rehearsal and is tested on the laptop |
| Plant and sensor models | `.../physics/` |
| Programs that run on the vehicle | `.../ros/`, with an entry point in `src/tvc_control/setup.py` |
| Numbers a person may change | `.../settings/*.yaml`, never in the code |
| Scripts run from the laptop | `tools/pi`, `tools/px4`, `tools/sim`, `tools/analysis`, `tools/measure` |
| The laptop's live view | `ground_station/` |
| Tests | `tests/`, one file per subject |
| Documents | `docs/`; measurement reports in `docs/vehicle/` |
| What programs write | `out/` (simulations), `logs/` (the real vehicle). Not in Git |

- Tests: `python -m pytest tests -q` on the laptop. Keep test counts only in dated results. `tests/test_simulation.py` and `tests/test_ground_station.py` do not import in the Pi's container because the vehicle image has no Matplotlib. After a change to the vehicle's programs also run `bash tools/sim/px4_sitl_tests.sh` in WSL.
- Code style: follow the surrounding file. ROS nodes are small classes with ROS parameters; conversions and maths stay free of ROS imports so they can be tested on the laptop.
- Documentation ownership: current status and session history in `docs/bringup_log.md`; methods and design rationale in `docs/CONTROL_DEVELOPMENT.md`; test procedure in `docs/FLIGHT_TEST.md`; software reference in `docs/GUIDE.md`; raw measurements and experimental results in the relevant `docs/vehicle/` report. Link to an owner instead of repeating its tables or open list.
- A new program or tool goes in the file tables of `docs/GUIDE.md`, sections 5 and 7.
- `settings/px4.yaml` must match the Pixhawk's parameters (output numbers, servo pulse limits, which aux channel carries the kill switch). Change both together and update `config/px4/tvc_pixhawk6c_v1.17.params`.
- Line endings are LF (`.gitattributes`). Python on Windows writes CRLF in text mode: write files as bytes, or with `newline="\n"`.
