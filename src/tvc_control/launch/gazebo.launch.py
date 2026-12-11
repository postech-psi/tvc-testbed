"""Start one Gazebo/ROS simulation, using the current settings and final CAD visual.

    scenario:=flight    one flight as on the vehicle: from the floor, climb, hold the attitude
                        and the height, land (settings/flight.yaml). The default
    scenario:=recover   airborne at 2 m and tilted, with altitude and position hold on the
                        exact state: the comparison with the quick Python simulation
"""
import os
from pathlib import Path
import runpy
import shutil
import sys
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def as_bool(text):
    return str(text).lower() in ("true", "1", "yes")


def setup(context):
    """Build the model and world for the chosen scenario and return the processes to start."""
    value = {name: LaunchConfiguration(name).perform(context) for name in (
        "gui", "scenario", "z_des", "log_path", "rate_hz", "match_python_actuators",
        "vehicle_sensors", "battery_sag", "height_m", "hold_s", "freeze_state_after_s", "stop_after_s")}
    scenario = value["scenario"]

    assets = Path(get_package_share_directory("tvc_control")) / "gazebo"
    runtime = tempfile.TemporaryDirectory(prefix="tvc-gazebo-")
    model_dir = Path(runtime.name) / "tvc_vehicle"
    model_dir.mkdir()
    mesh = assets / "models/tvc_vehicle/meshes/tvc_vehicle.stl"
    generator = runpy.run_path(str(assets / "generate_model.py"))
    (model_dir / "model.sdf").write_text(generator["model_xml"](mesh.as_uri()), encoding="utf-8")
    shutil.copyfile(assets / "models/tvc_vehicle/model.config", model_dir / "model.config")
    world = Path(runtime.name) / "tvc_flight.sdf"
    world.write_text(generator["world_xml"](
        (assets / "worlds/tvc_flight.sdf").read_text(encoding="utf-8"), scenario), encoding="utf-8")

    resource_path = runtime.name
    if os.environ.get("GZ_SIM_RESOURCE_PATH"):
        resource_path += os.pathsep + os.environ["GZ_SIM_RESOURCE_PATH"]

    gz = ["gz", "sim", str(world)] if as_bool(value["gui"]) else [
        "gz", "sim", "-s", "--headless-rendering", str(world)]
    bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge", name="gz_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/model/tvc_vehicle/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            "/tvc_vehicle/gimbal_inner_cmd@std_msgs/msg/Float64]gz.msgs.Double",
            "/tvc_vehicle/gimbal_outer_cmd@std_msgs/msg/Float64]gz.msgs.Double",
            "/tvc_vehicle/command/motor_speed@actuator_msgs/msg/Actuators]gz.msgs.Actuators",
        ],
        # Gazebo's exact odometry goes to the adapter, which hands the controller the state
        # the vehicle's controller would be given.
        remappings=[("/model/tvc_vehicle/odometry", "/gz/odometry")],
        parameters=[{"use_sim_time": True}], output="screen")
    adapter = Node(
        package="tvc_control", executable="gazebo_bridge_node", output="screen",
        parameters=[{"use_sim_time": True,
                     "match_python_actuators": as_bool(value["match_python_actuators"]),
                     "vehicle_sensors": as_bool(value["vehicle_sensors"]),
                     "battery_sag": as_bool(value["battery_sag"]),
                     "freeze_state_after_s": float(value["freeze_state_after_s"]),
                     "stop_after_s": float(value["stop_after_s"]),
                     "height_reference_preflight": scenario == "flight",
                     "arm_after_s": 1.0 if scenario == "flight" else 0.0}])
    controller_settings = {"use_sim_time": True, "rate_hz": float(value["rate_hz"]),
                           "log_path": value["log_path"]}
    if scenario == "flight":
        controller_settings.update(task="flight", vertical="height",
                                   height_m=float(value["height_m"]), hold_s=float(value["hold_s"]))
    else:
        controller_settings.update(task="hold", altitude_hold=True, position_hold=True,
                                   z_des=float(value["z_des"]))
    controller = Node(package="tvc_control", executable="controller_node", output="screen",
                      parameters=[controller_settings])
    # The world starts paused; this unpauses it once the nodes above are connected.
    start = Node(package="tvc_control", executable="sim_start", output="screen",
                 parameters=[{"world": "tvc_flight"}])
    return [
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", resource_path),
        RegisterEventHandler(OnShutdown(on_shutdown=lambda event, ctx: runtime.cleanup())),
        ExecuteProcess(cmd=gz, output="screen"), bridge, adapter, controller, start,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("scenario", default_value="flight"),
        DeclareLaunchArgument("z_des", default_value="2.0"),
        DeclareLaunchArgument("log_path", default_value=str(Path.cwd() / "out/gazebo.csv")),
        # 100 Hz is the Python simulation's step and the vehicle's loop rate.
        DeclareLaunchArgument("rate_hz", default_value="100.0"),
        # true: transport delay, gimbal dead time and motor lag as in the Python simulation.
        # false: Gazebo's own near-instant actuators, the plain software-pipeline test.
        DeclareLaunchArgument("match_python_actuators", default_value="true"),
        # true: the state as PX4 delivers it (100 Hz, noise, bias, a barometer's height, late).
        # false: exact.
        DeclareLaunchArgument("vehicle_sensors", default_value="true"),
        DeclareLaunchArgument("battery_sag", default_value="false"),
        # flight scenario: height above the floor and seconds held; -1 = flight.yaml.
        DeclareLaunchArgument("height_m", default_value="-1.0"),
        DeclareLaunchArgument("hold_s", default_value="-1.0"),
        # Test hooks, seconds after the first state; -1 = never. The state stops reaching the
        # controller (a lost link), or someone stops the flight.
        DeclareLaunchArgument("freeze_state_after_s", default_value="-1.0"),
        DeclareLaunchArgument("stop_after_s", default_value="-1.0"),
        OpaqueFunction(function=setup),
    ])
