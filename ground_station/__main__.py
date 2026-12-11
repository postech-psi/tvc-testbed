"""Ground station for the TVC vehicle's flight tests (laptop).

    python -m ground_station --pi ugrp3-hotspot --radio COM4  both links, the normal case
    python -m ground_station --pi ugrp3-hotspot               Pi only
    python -m ground_station --radio COM4                     radio only (QGroundControl closed)
    python -m ground_station --radio COM5                     Pixhawk USB, stationary GPS test
    python -m ground_station --demo                           a rehearsed flight, no vehicle needed
    python -m ground_station --replay logs/ground/<run>/telemetry.jsonl

It opens the station page in the browser (Chrome or Edge). --pi finds the running vehicle
launch through `ssh HOST` and attaches telemetry_stream inside that container. It waits
if there is no launch or several launches. --container pins the link to one named run.
--radio listens on a MAVLink serial port (SiK or Pixhawk USB) and sends nothing.
Join the Pi's ugrp3 hotspot first (Pi address 10.42.0.1). The station needs no internet.
ugrp3-wifi is the manually selected campus-network backup; its DHCP address can change.

Recordings go to logs/ground/, one short folder each: a flight records itself from arming
until a few seconds after the disarm, and the REC button on the page starts and stops one by
hand. --no-auto-record leaves it to the button.

STOP on the page (or the space bar) ends the flight through the Pi. It works only while the
Pi link does: the transmitter's kill switch is the stop that does not depend on Wi-Fi.
ARM requests ordinary PX4 arming through the existing Pi stream. It is enabled when the
bridge reports Offboard, passing checks, a live transmitter, low throttle and kill released.
"""
import argparse
import queue
import sys
import webbrowser
from pathlib import Path

from . import sources as src
from .station import serve


def main(argv=None):
    parser = argparse.ArgumentParser(prog="python -m ground_station", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--pi", metavar="HOST", help="ssh host of the Raspberry Pi, e.g. ugrp3-hotspot")
    parser.add_argument("--container", help="attach only if the single vehicle launch is in this container")
    parser.add_argument("--radio", metavar="PORT", help="MAVLink serial port, e.g. SiK COM4 or Pixhawk USB COM5")
    parser.add_argument("--baud", type=int, default=57600)
    parser.add_argument("--demo", action="store_true", help="play a rehearsed flight")
    parser.add_argument("--replay", metavar="FILE", help="play a telemetry.jsonl recorded earlier")
    parser.add_argument("--speed", type=float, default=1.0, help="replay speed")
    parser.add_argument("--record-dir", default=str(src.ROOT / "logs" / "ground"), help="where recordings go")
    parser.add_argument("--no-auto-record", action="store_true", help="record only when REC is pressed")
    parser.add_argument("--port", type=int, default=8770, help="port of the page on this computer")
    parser.add_argument("--no-browser", action="store_true", help="do not open the browser")
    args = parser.parse_args(argv)
    if args.container and not args.pi:
        parser.error("--container requires --pi")
    if not (args.pi or args.radio or args.demo or args.replay):
        parser.error("give --pi HOST, --radio PORT, --demo or --replay FILE")

    if sys.platform != "darwin":
        return run_station(args)

    import fcntl

    lock_path = Path.home() / "Library" / "Caches" / "tvc-ground-station.lock"
    try:
        with lock_path.open("a") as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                parser.exit(1, "TVC Ground Station is already running. Use the existing browser page.\n")
            return run_station(args)
    except OSError as exc:
        parser.exit(1, f"TVC Ground Station: {exc}\n")


def run_station(args):
    frames = queue.Queue()
    sources, record = [], True
    if args.replay:
        sources.append(src.ReplaySource(frames, args.replay, args.speed))
        title, record = "replay of %s" % args.replay, False
    elif args.demo:
        sources.append(src.DemoSource(frames))
        title, record = "demo: a rehearsed flight, not the vehicle", False
    else:
        if args.pi:
            sources.append(src.PiSource(frames, args.pi, container=args.container))
        if args.radio:
            sources.append(src.RadioSource(frames, args.radio, args.baud))
        title = "live: " + ", ".join(
            part for part in ("Pi %s" % args.pi if args.pi else "", "MAVLink %s" % args.radio if args.radio else "") if part)

    server, url = serve(frames, sources, title, args.port, args.record_dir if record else None,
                        auto_record=not args.no_auto_record)
    for source in sources:
        source.start()
    print("Station page: %s    (Ctrl+C to stop)" % url)
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        for source in sources:
            source.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
