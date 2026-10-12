"""Commands for running and inspecting the TVC simulations."""
import argparse
import shutil
import subprocess
import sys
from pathlib import Path


def main(argv=None):
    parser = argparse.ArgumentParser(prog="tvc.py", description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    sim = commands.add_parser("sim", help="run the Python simulation; save CSV and PNG")
    sim.add_argument("--duration", type=float, default=5.0, help="simulated seconds")
    sim.add_argument("--dt", type=float, default=0.01, help="control period, seconds")
    sim.add_argument("--altitude", type=float, default=2.0, help="target altitude, metres")
    sim.add_argument("--initial-altitude", type=float, default=2.0)
    sim.add_argument("--pitch", type=float, default=0.0, help="target pitch, degrees (requires --no-position-hold)")
    sim.add_argument("--yaw", type=float, default=0.0, help="target yaw, degrees (requires --no-position-hold)")
    sim.add_argument("--roll", type=float, default=0.0, help="target roll, degrees")
    sim.add_argument("--initial-pitch", type=float, default=3.0)
    sim.add_argument("--initial-yaw", type=float, default=-4.0)
    sim.add_argument("--altitude-hold", action=argparse.BooleanOptionalAction, default=True)
    sim.add_argument("--position-hold", action=argparse.BooleanOptionalAction, default=True)
    sim.add_argument("--battery-sag", action="store_true", help="enable the older bench battery fit")
    sim.add_argument("--output", type=Path, default=Path("out/simulation"), help="output prefix")
    commands.add_parser("gui", help="open settings, plots and CAD playback")
    fly = commands.add_parser(
        "fly", help="rehearse the flight test: floor, PX4's state, delays, battery, every stop")
    fly.add_argument("--vertical", choices=("height", "stick", "fraction"),
                     help="how the height is handled (default: flight.yaml)")
    fly.add_argument("--height", type=float, help="height above the floor, metres")
    fly.add_argument("--hold", type=float, help="seconds at height before landing")
    fly.add_argument("--fraction", type=float, help="fraction mode: thrust as a fraction of weight")
    fly.add_argument("--gains", help="gain profile of settings/gains.yaml (default: the file's own)")
    fly.add_argument("--duration", type=float, default=40.0, help="simulated seconds")
    fly.add_argument("--pilot", action="store_true",
                     help="a virtual pilot on the right stick holds the vehicle over its start")
    fly.add_argument("--push", action="append", default=[], metavar="N@T[@DEG]",
                     help="push of N newtons for 0.3 s at T seconds toward DEG degrees, 0.3 m above the CG")
    fly.add_argument("--stop-at", type=float, help="someone stops it at this time")
    fly.add_argument("--controller-dies-at", type=float, help="the controller's commands stop at this time")
    fly.add_argument("--pi-dies-at", type=float, help="the whole onboard computer stops at this time")
    fly.add_argument("--thrust-scale", type=float, default=1.0,
                     help="real thrust as a multiple of the thrust map's")
    fly.add_argument("--height-error", type=float, help="barometer error at hover thrust, metres")
    fly.add_argument("--extra-delay-ms", type=float, default=0.0, help="added to the state's transport delay")
    fly.add_argument("--battery-v", type=float, help="pack voltage at the start")
    fly.add_argument("--ideal-sensors", action="store_true")
    fly.add_argument("--seed", type=int, default=0, help="seed of the sensor noise")
    fly.add_argument("--output", type=Path, default=Path("out/flight"), help="output prefix")
    gazebo = commands.add_parser("gazebo", help="run Gazebo through ROS 2 (Linux/container)")
    gazebo.add_argument("--headless", action="store_true", help="run without the Gazebo window")
    gazebo.add_argument("--scenario", choices=("flight", "recover"), default="flight",
                        help="flight: from the floor, as on the vehicle; recover: airborne and tilted")
    gazebo.add_argument("--altitude", type=float, default=2.0, help="recover: the altitude held")
    gazebo.add_argument("--log", type=Path, default=Path("out/gazebo.csv"))
    gazebo.add_argument("--ideal-actuators", action="store_true",
                        help="skip the Python gimbal delay and motor lag (plain pipeline test)")
    plot = commands.add_parser("plot", help="plot a saved simulation CSV")
    plot.add_argument("log", type=Path)
    plot.add_argument("output", nargs="?", type=Path, default=Path("out/flight.png"))
    argv = list(sys.argv[1:] if argv is None else argv)
    if not argv:
        parser.print_help()
        return 0
    args = parser.parse_args(argv)

    if args.command == "gui":
        from .gui import main as gui_main
        return gui_main()
    if args.command == "fly":
        return fly_command(args)
    if args.command == "plot":
        from .plotting import main as plot_main
        return plot_main([str(args.log), str(args.output)])
    if args.command == "gazebo":
        if shutil.which("ros2") is None:
            parser.error("ROS 2 is unavailable. Use the Linux devcontainer and source install/setup.bash; see README.md.")
        return subprocess.call([
            "ros2", "launch", "tvc_control", "gazebo.launch.py",
            f"gui:={'false' if args.headless else 'true'}", f"scenario:={args.scenario}",
            f"z_des:={args.altitude}", f"log_path:={args.log.resolve()}",
            f"match_python_actuators:={'false' if args.ideal_actuators else 'true'}",
        ])

    from .config import load_gains, load_vehicle_params
    from .simulation import SimConfig, simulate
    from .plotting import four_panel, save_run, series_from_run
    cfg = SimConfig(
        t_final=args.duration, dt_ctrl=args.dt, z_des=args.altitude,
        init_z=args.initial_altitude, att_pitch_des_deg=args.pitch,
        att_yaw_des_deg=args.yaw, att_roll_des_deg=args.roll,
        init_att_pitch_deg=args.initial_pitch, init_att_yaw_deg=args.initial_yaw,
        altitude_hold=args.altitude_hold, position_hold=args.position_hold,
        battery_sag=args.battery_sag,
    )
    if cfg.t_final <= 0 or cfg.dt_ctrl <= 0:
        parser.error("duration and dt must be positive")
    result = simulate(load_vehicle_params(), load_gains(), cfg)
    save_run(result, str(args.output) + ".csv")
    four_panel(series_from_run(result), str(args.output) + ".png",
               target_m=cfg.z_des if cfg.altitude_hold else None)
    m = result["metrics"]
    print(f"Final altitude {m['final_z_m']:.3f} m; "
          f"pitch {m['final_pitch_deg']:.2f}, yaw {m['final_yaw_deg']:.2f}, "
          f"roll {m['final_roll_deg']:.2f} degrees")
    print(f"CSV: {args.output}.csv")
    return 0


def fly_command(args):
    """Run one rehearsal of the flight test, save it and print what happened."""
    from .config import load_gains
    from .flight_sim import FlightConfig, push, simulate_flight
    from .plotting import flight_figure, save_table

    pushes = []
    for text in args.push:
        parts = [float(v) for v in text.split("@")]
        pushes.append(push(parts[1], 0.3, parts[0], parts[2] if len(parts) > 2 else 0.0))
    result = simulate_flight(FlightConfig(
        t_final=args.duration, vertical=args.vertical, height_m=args.height, hold_s=args.hold,
        thrust_fraction=args.fraction, pilot_holds_position=args.pilot, pushes=tuple(pushes),
        stop_at_s=args.stop_at, controller_dies_at_s=args.controller_dies_at,
        pi_dies_at_s=args.pi_dies_at, thrust_scale=args.thrust_scale,
        height_thrust_error_m=args.height_error, extra_state_delay_s=args.extra_delay_ms / 1000.0,
        battery_start_v=args.battery_v, ideal_sensors=args.ideal_sensors, seed=args.seed),
        gains=load_gains(args.gains))
    series = {k: v for k, v in result.items() if k not in ("events", "metrics", "profile")}
    save_table(series, str(args.output) + ".csv")
    flight_figure(result, str(args.output) + ".png")
    for at, text in result["events"]:
        print("%7.2f s  %s" % (at, text))
    for key, value in result["metrics"].items():
        if value is not None and value != "":
            print("  %-26s %s" % (key, "%.3f" % value if isinstance(value, float) else value))
    print("CSV: %s.csv   plot: %s.png" % (args.output, args.output))
    return 0


if __name__ == "__main__":
    sys.exit(main())
