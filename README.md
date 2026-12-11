# TVC testbed

A reusable electric thrust-vector-control demonstrator for POSTECH UGRP 2026, team 3. Two counter-rotating propellers provide thrust; a two-axis gimbal steers it. Python control loops run on a Raspberry Pi through stock PX4 v1.17.0 on a Pixhawk 6C.

**Start with the [current state and next actions](docs/bringup_log.md#current-state).** Hardware test permission never carries from an earlier session. Working rules are in [AGENTS.md](AGENTS.md).

## Documentation

| Need | Read |
|---|---|
| Current readiness, open work, lessons and dated session history | [Bring-up log](docs/bringup_log.md) |
| Watch the actual experiments, identify each clip and replay synchronized traces | [Visual experiment review: film, illustrated report and atlas](docs/vehicle/visual_experiment_review_20261028.md) |
| Assessment of our iteration process, low-pass filters and trim | [Controller development](docs/CONTROL_DEVELOPMENT.md) |
| Test progression, acceptance criteria, run card and records | [Flight test plan](docs/FLIGHT_TEST.md) |
| Architecture, frames, simulations, commands and file map | [Software guide](docs/GUIDE.md) |
| Hardware access and team rules | [AGENTS.md](AGENTS.md) |
| Full data inventory, successful October 11 flight intervals, videos and missing records | [Research archive](docs/vehicle/research_archive_20261011.md) |
| Measurement and experiment evidence | [Vehicle reports](docs/bringup_log.md#evidence-index) |

Each subject has one owner above. Reports describe the configuration actually tested; settings files describe what the software currently loads. A dated success on a restraint is not a flight qualification.

## Without hardware

From the repository root:

```bash
python -m pip install -r requirements.txt
python -m pytest tests -q
python tvc.py fly --pilot
python tvc.py gui
python -m ground_station --demo
```

The rehearsal models a vehicle and a pilot. Its output is a prediction, not a validated flight envelope. See the [model limitations](docs/GUIDE.md#8-what-the-models-leave-out) before interpreting a successful run.

## Connect to the vehicle

For field use, join the Pi's **`ugrp3`** Wi-Fi hotspot on the laptop. The Pi uses fixed address **`10.42.0.1`**, independent of school Wi-Fi or its changing DHCP address. Then start the local station, with QGroundControl closed for the radio:

```bash
python -m ground_station --pi ugrp3-hotspot --radio COM4
```

The station's display, controls and recordings do not need internet. If the Pi hotspot is the laptop's only network link, internet and the cloud assistant are unavailable until a separate internet link is provided. Campus Wi-Fi remains a manually selected backup through `ugrp3-wifi`. Check the connection and follow the [hardware access and run rules](AGENTS.md#5-how-to-reach-the-hardware) before starting a run; connecting does not start or arm the vehicle.

## Repository layout

| Path | Purpose |
|---|---|
| `src/tvc_control/tvc_control/control/` | Control law, allocation, flight sequence and stops; independent of ROS |
| `src/tvc_control/tvc_control/physics/` | Plant and sensor models |
| `src/tvc_control/tvc_control/ros/` | Vehicle and simulation ROS programs |
| `src/tvc_control/tvc_control/settings/` | Vehicle data, gains, flight and PX4 interface settings |
| `ground_station/` | Laptop display and recordings |
| `tools/`, `tests/`, `config/`, `docker/` | Tools, checks, firmware parameter record and runtimes |
| `docs/` | Maintained documentation and dated reports |
| `out/`, `logs/` | Generated studies and vehicle records; excluded from Git |

The Pi deployment is a copy, not a Git checkout. Deployment and hardware commands are documented in [AGENTS.md](AGENTS.md#5-how-to-reach-the-hardware) and the [run procedure](docs/FLIGHT_TEST.md#5-running-a-test). Commit or push only when the team asks.
