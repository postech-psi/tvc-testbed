"""Start the vehicle's programs for one run on the Raspberry Pi, with its logs.

    ros2 launch tvc_control vehicle.launch.py run:=first_flight motors_enabled:=true

Starts px4_bridge_node, controller_node and a rosbag recording, and writes everything of
the run into one folder, <logs>/<date>_<time>_<run>/:

    controller.csv    one row per control step (docs/FLIGHT_TEST.md, section 6)
    bag/              rosbag of the controller's topics and PX4's state, for Foxglove or replay
    settings/         the settings files the run used
    run.txt           the launch arguments and the software version on the Pi

Nothing here arms the vehicle. With the programs running: `px4_command action:=offboard`, then
`action:=arm`. A flight ends by landing or by a stop; the programs run until Ctrl+C.
"""
import datetime
import os
from pathlib import Path
import shutil

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

RECORDED = [
    "/tvc/state", "/tvc/command", "/tvc/debug", "/tvc/autopilot", "/tvc/stop", "/tvc/position_hold", "/tvc/altitude_hold", "/tvc/position_test", "/tvc/landing", "/tvc/operator_result",
    "/fmu/out/vehicle_status_v1", "/fmu/out/failsafe_flags", "/fmu/out/battery_status_v1",
    "/fmu/out/manual_control_setpoint", "/fmu/out/vehicle_attitude", "/fmu/out/sensor_combined",
    "/fmu/out/vehicle_local_position_v1",
    "/fmu/out/vehicle_gps_position",
    "/fmu/out/timesync_status", "/fmu/out/vehicle_command_ack", "/fmu/out/estimator_status_flags",
    "/fmu/in/actuator_motors", "/fmu/in/actuator_servos", "/fmu/in/offboard_control_mode",
    "/fmu/in/vehicle_command", "/rosout",
]
ARGUMENTS = {
    "run": ("test", "short name of this run; part of the log folder's name"),
    "logs": ("/logs", "folder the run folders are created in (~/tvc-logs on the Pi)"),
    "motors_enabled": ("false", "true lets motor commands through; false keeps the motors stopped"),
    "motor_limit": ("1.0", "cap on each motor command, 0 to 1"),
    "vertical": ("", "height, stick or fraction; empty: settings/flight.yaml"),
    "height_m": ("-1.0", "height above the floor; negative: settings/flight.yaml"),
    "hold_s": ("-1.0", "seconds at height before landing; negative: settings/flight.yaml"),
    "thrust_fraction": ("-1.0", "fraction: thrust as a fraction of weight; negative: settings/flight.yaml"),
    "gains": ("", "gain profile from settings/gains.yaml (default: fast_plus for PI, sim_tuned otherwise)"),
    "attitude_controller": ("pi", "pi, pi_eso, lqr, lqr_eso, lqr_eso_fixed, lqr_eso_adaptive, or indi"),
    "pilot_lean_supported": ("", "true: the right stick leans the vehicle at low thrust too; empty: settings/flight.yaml"),
    "pilot_lean_deg": ("-1.0", "lean at full right stick; negative: settings/flight.yaml"),
    "record": ("true", "false skips the rosbag"),
}


def setup(context):
    value = {name: LaunchConfiguration(name).perform(context) for name in ARGUMENTS}
    from tvc_control.control.attitude_candidates import CONTROLLER_NAMES
    from tvc_control.config import load_gains

    method = value['attitude_controller']
    if method not in CONTROLLER_NAMES:
        raise ValueError('Unknown attitude controller %r' % method)
    value['gains'] = value['gains'] or ('fast_plus' if method == 'pi' else 'sim_tuned')
    if method != 'pi' and load_gains(value['gains']).i_accel_limit is None:
        raise ValueError('Selected attitude controller requires a bounded lateral gain profile')
    motors_enabled = value["motors_enabled"].lower() == "true"
    motor_limit = float(value["motor_limit"])
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    folder = Path(value["logs"]) / ("%s_%s" % (stamp, value["run"]))
    folder.mkdir(parents=True, exist_ok=True)

    # The settings the nodes will load, and what software this is.
    import tvc_control
    package = Path(tvc_control.__file__).resolve().parent
    shutil.copytree(package / "settings", folder / "settings", dirs_exist_ok=True)
    version = "unknown (no VERSION file: deploy with tools/pi/deploy.sh)"
    for candidate in (Path("/workspace/VERSION"), Path(get_package_prefix("tvc_control")).parent / "VERSION"):
        if candidate.is_file():
            version = candidate.read_text(encoding="utf-8").strip()
            break
    (folder / "run.txt").write_text(
        "run: %s\nstarted: %s (this computer's clock; the Pi has no clock battery)\nversion: %s\n%s\n" % (
            value["run"], stamp, version,
            "\n".join("%s: %s" % (name, value[name]) for name in ARGUMENTS if name != "run")),
        encoding="utf-8")

    bridge = Node(package="tvc_control", executable="px4_bridge_node", output="screen",
                  parameters=[{"motors_enabled": motors_enabled, "motor_limit": motor_limit}])
    controller = Node(package="tvc_control", executable="controller_node", output="screen",
                      parameters=[{"task": "flight",
                                   "vertical": value["vertical"],
                                   "height_m": float(value["height_m"]),
                                   "hold_s": float(value["hold_s"]),
                                   "thrust_fraction": float(value["thrust_fraction"]),
                                   "gain_profile": value["gains"],
                                   "attitude_controller": method,
                                   "motors_enabled": motors_enabled,
                                   "motor_limit": motor_limit,
                                   "pilot_lean_supported": value["pilot_lean_supported"],
                                   "pilot_lean_deg": float(value["pilot_lean_deg"]),
                                   "log_path": str(folder / "controller.csv")}])
    actions = [bridge, controller]
    if value["record"].lower() == "true":
        actions.append(ExecuteProcess(
            cmd=["ros2", "bag", "record", "--output", str(folder / "bag")] + RECORDED,
            output="log", sigterm_timeout="10"))
    print("run folder: %s" % folder)
    return actions


def generate_launch_description():
    os.environ.setdefault("RCUTILS_COLORIZED_OUTPUT", "0")
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default, description=text)
         for name, (default, text) in ARGUMENTS.items()] + [OpaqueFunction(function=setup)])
