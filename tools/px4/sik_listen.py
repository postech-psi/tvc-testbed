"""Check the telemetry link: listen on the SiK ground radio and summarise the MAVLink traffic.

Read-only: nothing is sent to the vehicle. QGroundControl must be closed, because it holds the
radio's serial port while it runs. The radio is the FTDI "USB Serial Port" in Windows Device
Manager (COM4 on the team laptop); the Pixhawk's own USB port is a different COM port.

Usage: python tools/px4/sik_listen.py PORT BAUD SECONDS [--save FILE]

Prints the valid frame count and CRC failures, the rate of each message, the last heartbeat
(armed flag) and the radio's own link report (message 109) when the radio sends one. With
--save, the MAVLink 2 frames are also written in QGroundControl's log format, so PX4's arming
and failsafe events can be decoded without QGroundControl:

  python tools/px4/sik_listen.py COM4 57600 20 --save radio.tlog
  python tools/px4/qgc_log_events.py --log radio.tlog
"""
import argparse
import collections
import struct
import time

import serial

# CRC seeds for the messages that are checked; other messages are counted without a CRC check.
CRC_EXTRA = {0: 50, 1: 124, 24: 24, 30: 39, 31: 246, 32: 185, 33: 104, 65: 118, 74: 20, 109: 185,
             147: 154, 230: 163, 241: 90, 242: 104, 245: 130, 253: 83}
NAMES = {0: 'HEARTBEAT', 1: 'SYS_STATUS', 24: 'GPS_RAW', 30: 'ATTITUDE', 31: 'ATTITUDE_QUATERNION',
         32: 'LOCAL_POSITION', 33: 'GLOBAL_POSITION', 65: 'RC_CHANNELS', 74: 'VFR_HUD',
         109: 'RADIO_STATUS', 147: 'BATTERY_STATUS', 230: 'ESTIMATOR_STATUS', 241: 'VIBRATION',
         245: 'EXTENDED_SYS_STATE', 253: 'STATUSTEXT', 410: 'EVENT'}


def crc(data, extra):
    c = 0xFFFF
    for x in list(data) + [extra]:
        t = x ^ (c & 0xFF)
        t = (t ^ (t << 4)) & 0xFF
        c = ((c >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 0xFFFF
    return c


def frames(buf):
    """Yield (version, system, message id, payload, raw frame) for each complete frame in buf.

    Consumes buf. A frame whose CRC is wrong is reported with a payload of None."""
    while True:
        i = next((k for k, x in enumerate(buf) if x in (0xFD, 0xFE)), -1)
        if i < 0:
            buf.clear()
            return
        del buf[:i]
        if buf[0] == 0xFE:                       # MAVLink 1, used for the radio's own report
            if len(buf) < 8 or len(buf) < 8 + buf[1]:
                return
            n = buf[1]
            raw = bytes(buf[:8 + n])
            msg, system, payload = raw[5], raw[3], raw[6:6 + n]
            ok = msg not in CRC_EXTRA or crc(raw[1:6 + n], CRC_EXTRA[msg]) == raw[6 + n] | raw[7 + n] << 8
            del buf[:(8 + n) if ok else 1]
            yield 1, system, msg, (payload if ok else None), raw
        else:                                    # MAVLink 2
            if len(buf) < 12:
                return
            n = buf[1]
            total = 10 + n + 2 + (13 if buf[2] & 1 else 0)
            if len(buf) < total:
                return
            raw = bytes(buf[:total])
            msg, system, payload = raw[7] | raw[8] << 8 | raw[9] << 16, raw[5], raw[10:10 + n]
            ok = msg not in CRC_EXTRA or crc(raw[1:10 + n], CRC_EXTRA[msg]) == raw[10 + n] | raw[11 + n] << 8
            del buf[:total if ok else 1]
            yield 2, system, msg, (payload if ok else None), raw


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('port')
    parser.add_argument('baud', type=int)
    parser.add_argument('seconds', type=float)
    parser.add_argument('--save', help='write the MAVLink 2 frames in QGroundControl log format')
    args = parser.parse_args()

    port = serial.Serial(args.port, args.baud, timeout=0.1)
    out = open(args.save, 'wb') if args.save else None
    buf, counts = bytearray(), collections.Counter()
    bad = raw_bytes = 0
    heartbeat = radio = None
    start = time.time()
    while time.time() - start < args.seconds:
        data = port.read(4096)
        raw_bytes += len(data)
        buf.extend(data)
        for version, system, msg, payload, raw in frames(buf):
            if payload is None:
                bad += 1
                continue
            counts[(system, msg)] += 1
            padded = payload + bytes(40)
            if msg == 0:
                heartbeat = (system, padded[4], padded[6])          # type, base mode
            elif msg == 109:
                radio = (system,) + struct.unpack_from('<HHBBBBB', padded)
            if out and version == 2:
                out.write(struct.pack('>Q', int(time.time() * 1e6)) + raw)
    print('%s at %d baud: %d bytes in %.0f s, %d valid frames, %d CRC failures' % (
        args.port, args.baud, raw_bytes, args.seconds, sum(counts.values()), bad))
    for (system, msg), n in sorted(counts.items(), key=lambda item: -item[1]):
        print('  system %3d  message %4d %-20s %4d  (%.1f/s)' % (
            system, msg, NAMES.get(msg, ''), n, n / args.seconds))
    if heartbeat:
        print('last heartbeat: system %d, armed=%s' % (heartbeat[0], bool(heartbeat[2] & 0x80)))
    else:
        print('no heartbeat received: check the radios, the baud rate and that QGroundControl is closed')
    if radio:
        print('radio report (system %d): rssi %d, remote rssi %d, tx buffer %d %%, noise %d, '
              'remote noise %d, rx errors %d, fixed %d' % (
                  radio[0], radio[3], radio[4], radio[5], radio[6], radio[7], radio[1], radio[2]))
    else:
        print('no radio report (message 109) seen: link strength not measured')


if __name__ == '__main__':
    main()
