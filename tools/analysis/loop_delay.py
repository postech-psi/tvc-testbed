"""The delay budget of the control loop, from PX4's own log (and the controller's).

    python tools/analysis/loop_delay.py logs/px4/px4_014_....ulg
    python tools/analysis/loop_delay.py logs/px4/px4_014_....ulg --controller logs/pi/<run>/controller.csv

Needs pyulog (pip install pyulog). What it reads:

  PX4's log (ULog). Every motor setpoint the Pi sends carries two times: when the state it was
  computed from was sampled by PX4 (timestamp_sample) and when the Pi sent it (timestamp). The
  DDS link converts both to PX4's clock, so their difference is the time from PX4's sensor
  sample to the Pi's answer leaving the Pi: estimator, serial link up, the Pi's computing.
  PX4's output stage stamps actuator_outputs when it writes the pulses, which gives the last
  leg: serial link down and PX4's mixer.

  The controller's CSV (optional): the step period, the state's age when it was used and the
  computing time, on the Pi's clock.

PX4 logs these topics a few times a second by default; SDLOG_PROFILE with the "high rate" bit
(17, written to the Pixhawk on 2026-10-06) logs every sample. The figures do not include the
ESCs, the motors and the servos: those are in vehicle.yaml (motor lag 0.10 s, servo dead time
30 ms) and come from bench tests.
"""
import argparse
import sys

import numpy as np


def stats(name, values_s):
    values = np.asarray(values_s, dtype=float)
    values = values[np.isfinite(values)]
    if not len(values):
        return "  %-46s no data" % name
    return "  %-46s mean %6.2f  median %6.2f  95 %% %6.2f  max %6.2f ms  (%d samples)" % (
        name, 1e3 * values.mean(), 1e3 * np.median(values), 1e3 * np.percentile(values, 95),
        1e3 * values.max(), len(values))


def topic(log, name):
    for data in log.data_list:
        if data.name == name and data.multi_id == 0:
            return data.data
    return None


def from_ulog(path):
    from pyulog import ULog

    log = ULog(path, ["actuator_motors", "actuator_servos", "actuator_outputs", "vehicle_status",
                      "offboard_control_mode", "vehicle_angular_velocity"])
    lines = ["PX4 log %s" % path]
    motors, outputs = topic(log, "actuator_motors"), topic(log, "actuator_outputs")
    status, offboard = topic(log, "vehicle_status"), topic(log, "offboard_control_mode")
    if status is not None:
        armed = status["arming_state"] == 2
        lines.append("  armed for %.1f s of %.1f s logged" % (
            armed.mean() * (status["timestamp"][-1] - status["timestamp"][0]) * 1e-6,
            (status["timestamp"][-1] - status["timestamp"][0]) * 1e-6))
    if motors is None:
        return lines + ["  no actuator_motors in this log: nothing was commanded from the Pi"]
    sent, sampled = motors["timestamp"].astype(float), motors["timestamp_sample"].astype(float)
    answered = (sent - sampled) * 1e-6
    real = (answered > 0) & (answered < 0.5)            # the Pi's commands; PX4's own carry equal stamps
    lines.append(stats("sensor sample -> command leaves the Pi", answered[real]))
    if real.sum() > 2:
        lines.append(stats("time between logged commands", np.diff(sent[real]) * 1e-6))
    if outputs is not None and real.any():
        out_t = outputs["timestamp"].astype(float)
        index = np.searchsorted(out_t, sent[real])
        valid = index < len(out_t)
        lines.append(stats("command leaves the Pi -> PX4 writes the pulses",
                           (out_t[index[valid]] - sent[real][valid]) * 1e-6))
        lines.append("    (the outputs are logged at their own rate: with the default profile this"
                     " figure is an upper bound)")
    if offboard is not None and len(offboard["timestamp"]) > 2:
        lines.append(stats("time between offboard heartbeats", np.diff(offboard["timestamp"].astype(float)) * 1e-6))
    return lines


def from_controller(path):
    sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parent))
    from flight_report import read

    d = read(path)
    return ["controller log %s" % path,
            stats("step period", d["dt_s"]),
            stats("state age when used (needs synchronised clocks)", d["state_age_s"]),
            stats("computing time", d["compute_s"])]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("ulog", nargs="?", help="PX4 log (.ulg)")
    parser.add_argument("--controller", help="controller.csv of the same run")
    args = parser.parse_args(argv)
    if not args.ulog and not args.controller:
        parser.error("give a PX4 log, a controller log, or both")
    if args.ulog:
        print("\n".join(from_ulog(args.ulog)))
    if args.controller:
        print("\n".join(from_controller(args.controller)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
