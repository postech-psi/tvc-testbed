"""Ground station for the TVC vehicle's flight tests (laptop).

    python -m ground_station --pi ugrp3-wifi --radio COM4     both links, the normal case
    python -m ground_station --pi ugrp3-wifi                  Pi only
    python -m ground_station --radio COM4                     radio only (QGroundControl closed)
    python -m ground_station --demo                           a rehearsed flight, no vehicle needed
    python -m ground_station --replay logs/ground/<run>/telemetry.jsonl

It opens the station page in the browser (Chrome or Edge). --pi runs telemetry_stream on the
Pi through `ssh HOST` (the aliases of ~/.ssh/config), so nothing has to be opened or
configured on the laptop's network. --radio listens on the SiK ground radio's serial port and
sends nothing.

Recordings go to logs/ground/, one short folder each: a flight records itself from arming
until a few seconds after the disarm, and the REC button on the page starts and stops one by
hand. --no-auto-record leaves it to the button.

STOP on the page (or the space bar) ends the flight through the Pi. It works only while the
Pi link does: the transmitter's kill switch is the stop that does not depend on Wi-Fi.
"""
import argparse
import queue
import shlex
import sys
import webbrowser

from . import sources as src
from .station import serve


def main(argv=None):
    parser = argparse.ArgumentParser(prog="python -m ground_station", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--pi", metavar="HOST", help="ssh host of the Raspberry Pi, e.g. ugrp3-wifi")
    parser.add_argument("--container", help="reuse this running ROS container for Pi telemetry")
    parser.add_argument("--radio", metavar="PORT", help="serial port of the SiK ground radio, e.g. COM4")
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
            command = src.PI_COMMAND
            if args.container:
                command = ("docker exec -i " + shlex.quote(args.container) +
                           " bash -c 'source /workspace/install/setup.bash; "
                           "exec ros2 run tvc_control telemetry_stream'")
            sources.append(src.PiSource(frames, args.pi, command=command))
        if args.radio:
            sources.append(src.RadioSource(frames, args.radio, args.baud))
        if not sources:
            parser.error("give --pi HOST, --radio PORT, --demo or --replay FILE")
        title = "live: " + ", ".join(
            part for part in ("Pi %s" % args.pi if args.pi else "", "radio %s" % args.radio if args.radio else "") if part)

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
