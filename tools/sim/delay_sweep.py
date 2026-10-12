"""How much delay can the control loop take? Rehearse the flight with more and more of it.

    python tools/sim/delay_sweep.py
    python tools/sim/delay_sweep.py --delays 0 10 20 30 40 60 80

Each run is the flight of settings/flight.yaml in the Python rehearsal
(tvc_control/flight_sim.py), a virtual pilot holding it over its start, with extra
milliseconds added to the delay between PX4's sensor sample and the controller. The loop
already contains what vehicle.yaml states: the 10 ms sample period, the state and command
transport delays (assumptions until measured), the servo dead time (30 ms) and the motor lag
(0.10 s).

Compare the delay the vehicle really has (px4_bridge_node prints it every ten seconds;
tools/analysis/loop_delay.py reads it from the logs) with the row where the figures start to
grow. A rehearsal, not a measurement: the margin on the vehicle will differ.
"""
import argparse
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src" / "tvc_control"))
from tvc_control.config import load  # noqa: E402
from tvc_control.flight_sim import FlightConfig, push, simulate_flight  # noqa: E402


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--delays", type=float, nargs="+", default=[0, 10, 20, 30, 40, 50, 60, 80, 100],
                        help="extra milliseconds to try")
    args = parser.parse_args(argv)
    sensors = load().raw["sensors"]
    base = 1e3 * (sensors["state_delay_s"] + sensors["command_delay_s"])
    print("a push of 0.3 N for 0.3 s at 12 s; transport delay in vehicle.yaml: %.0f ms" % base)
    print("%9s %12s %12s %12s %12s  %s" % ("extra ms", "thrust tilt", "at a limit", "max tilt",
                                           "height std", "ended by"))
    for extra in args.delays:
        r = simulate_flight(FlightConfig(hold_s=15.0, t_final=30.0, pilot_holds_position=True,
                                         extra_state_delay_s=extra / 1000.0,
                                         pushes=(push(12.0, 0.3, 0.3, 45.0),)))
        m = r["metrics"]
        print("%9.0f %10.2f d %10.1f %% %10.1f d %10.3f m  %s" % (
            extra, m.get("fly_thrust_tilt_rms_deg", float("nan")),
            100.0 * m.get("gimbal_sat_frac", float("nan")), m["max_tilt_deg"],
            m.get("fly_feet_std_m", float("nan")), m["end"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
