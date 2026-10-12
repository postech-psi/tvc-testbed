"""List and download PX4's own logs (ULog, on the Pixhawk's SD card) over MAVLink.

Needs only pyserial. The port must be free: close QGroundControl first. Use the Pixhawk's USB
port: the telemetry radio works too, but at 57600 baud a megabyte takes about four minutes.

    python tools/px4/px4_log_download.py COM5 57600                 list the logs
    python tools/px4/px4_log_download.py COM5 57600 --last 2        download the two newest
    python tools/px4/px4_log_download.py COM5 57600 --id 14 --out logs/px4

The other ways to get the logs: pull the SD card (they are in /log/<date>/<time>.ulg), or
QGroundControl's Analyze Tools > Log Download. For the software build of PX4 the port is
udp:14550 (tools/sim/px4_sitl.sh).
"""
import argparse
import datetime
from pathlib import Path
import socket
import struct
import sys
import time

CRC_EXTRA = {0: 50, 117: 128, 118: 56, 119: 116, 120: 134, 122: 203}
CHUNK = 90                      # bytes of log in one LOG_DATA message
WINDOW = 512 * CHUNK            # bytes asked for in one request


def crc(data, extra):
    c = 0xFFFF
    for x in list(data) + [extra]:
        t = x ^ (c & 0xFF)
        t = (t ^ (t << 4)) & 0xFF
        c = ((c >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 0xFFFF
    return c


class Link:
    """MAVLink 2 over a serial port, or over UDP for the software build of PX4."""

    def __init__(self, port, baud):
        self.buffer = bytearray()
        self.sequence = 0
        self.peer = None
        if port.startswith("udp:"):
            self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.socket.bind(("0.0.0.0", int(port[4:])))
            self.socket.settimeout(0.05)
            self.serial = None
        else:
            import serial
            self.serial = serial.Serial(port, baud, timeout=0.05)
            self.socket = None

    def read(self):
        if self.serial is not None:
            self.buffer.extend(self.serial.read(8192))
            return
        try:
            data, self.peer = self.socket.recvfrom(65535)
            self.buffer.extend(data)
        except socket.timeout:
            pass

    def send(self, message, payload):
        head = bytes([len(payload), 0, 0, self.sequence & 0xFF, 254, 190,
                      message & 0xFF, (message >> 8) & 0xFF, (message >> 16) & 0xFF])
        self.sequence += 1
        c = crc(head + payload, CRC_EXTRA[message])
        frame = bytes([0xFD]) + head + payload + bytes([c & 0xFF, c >> 8])
        if self.serial is not None:
            self.serial.write(frame)
        elif self.peer is not None:
            self.socket.sendto(frame, self.peer)

    def receive(self, wanted, timeout):
        """Yield (message id, payload padded to its full length) until `timeout` passes quietly."""
        deadline = time.time() + timeout
        while time.time() < deadline:
            self.read()
            buf = self.buffer
            while True:
                start = buf.find(b"\xfd")
                if start < 0:
                    buf.clear()
                    break
                del buf[:start]
                if len(buf) < 12:
                    break
                length = buf[1]
                total = 12 + length + (13 if buf[2] & 1 else 0)
                if len(buf) < total:
                    break
                message = buf[7] | buf[8] << 8 | buf[9] << 16
                if message in wanted:
                    if crc(bytes(buf[1:10 + length]), CRC_EXTRA[message]) != buf[10 + length] | buf[11 + length] << 8:
                        del buf[:1]
                        continue
                    payload = bytes(buf[10:10 + length])
                    del buf[:total]
                    deadline = time.time() + timeout
                    yield message, payload + bytes(128)
                else:
                    del buf[:total]

    def wait_for_vehicle(self, timeout=6.0):
        for _message, _payload in self.receive({0}, timeout):
            return True
        return False


def list_logs(link):
    """[(id, size in bytes, UTC time or None)], oldest first."""
    for _attempt in range(3):
        link.send(117, struct.pack("<HHBB", 0, 0xFFFF, 1, 1))
        logs, expected = {}, None
        for _message, payload in link.receive({118}, 1.5):
            utc, size, log_id, expected, _last = struct.unpack_from("<IIHHH", payload)
            if expected == 0:
                return []
            logs[log_id] = (log_id, size, utc or None)
            if len(logs) >= expected:
                return [logs[k] for k in sorted(logs)]
        if logs and expected and len(logs) >= expected:
            break
    return [logs[k] for k in sorted(logs)]


def download(link, log_id, size, path):
    """Fetch one log, asking again for whatever did not arrive."""
    data = bytearray(size)
    have = bytearray(size // CHUNK + 1)             # one flag per chunk
    start = shown = time.time()
    stalls = 0
    while stalls < 20:
        missing = have.find(0, 0, -(-size // CHUNK))
        if missing < 0:
            break
        offset = missing * CHUNK
        link.send(119, struct.pack("<IIHBB", offset, min(WINDOW, size - offset), log_id, 1, 1))
        got = 0
        for _message, payload in link.receive({120}, 0.6):
            ofs, got_id, count = struct.unpack_from("<IHB", payload)
            if got_id != log_id or count == 0 or ofs + count > size:
                continue
            data[ofs:ofs + count] = payload[7:7 + count]
            have[ofs // CHUNK] = 1
            got += count
            if ofs + count >= min(offset + WINDOW, size):
                break
        stalls = 0 if got else stalls + 1
        if time.time() - shown > 2.0:
            shown = time.time()
            done = sum(have) * CHUNK
            print("  %s: %d of %d kB, %.0f kB/s" % (
                path.name, min(done, size) // 1000, size // 1000, done / 1000.0 / max(shown - start, 0.1)),
                flush=True)
    link.send(122, struct.pack("<BB", 1, 1))
    if have.find(0, 0, -(-size // CHUNK)) >= 0:
        print("  incomplete: the vehicle stopped answering. Nothing written.")
        return False
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(bytes(data))
    return True


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("port", help="serial port (COM5) or udp:14550")
    parser.add_argument("baud", type=int, nargs="?", default=57600)
    parser.add_argument("--last", type=int, default=0, help="download the N newest logs")
    parser.add_argument("--id", type=int, action="append", help="download this log (may be repeated)")
    parser.add_argument("--out", default="logs/px4", help="folder for the downloads")
    args = parser.parse_args(argv)

    link = Link(args.port, args.baud)
    if not link.wait_for_vehicle():
        raise SystemExit("no heartbeat on %s: is the port right and QGroundControl closed?" % args.port)
    logs = list_logs(link)
    if not logs:
        raise SystemExit("the vehicle reports no logs (no SD card, or logging has never run)")
    print("%d logs on the vehicle:" % len(logs))
    for log_id, size, utc in logs:
        when = datetime.datetime.fromtimestamp(utc, datetime.timezone.utc).strftime("%Y-%m-%d %H:%M:%S UTC") \
            if utc else "no clock"
        print("  id %3d  %8.1f kB  %s" % (log_id, size / 1000.0, when))
    # PX4's ids are not in order of time: "newest" goes by the log's own time, where it has one.
    by_time = sorted(logs, key=lambda entry: (entry[2] or 0, entry[0]))
    wanted = set(args.id or []) | {entry[0] for entry in by_time[len(by_time) - args.last:] if args.last}
    for log_id, size, utc in logs:
        if log_id in wanted:
            stamp = datetime.datetime.fromtimestamp(utc, datetime.timezone.utc).strftime("%Y%m%d_%H%M%S") \
                if utc else "noclock"
            path = Path(args.out) / ("px4_%03d_%s.ulg" % (log_id, stamp))
            if download(link, log_id, size, path):
                print("  saved %s" % path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
