"""Talk MAVLink to PX4 over a serial port: read and write parameters, run shell commands, reboot.

Needs only pyserial. The port must be free: QGroundControl holds the Pixhawk's USB port and the
SiK radio port while it runs, so close it first. TELEM2 is the DDS link and does not speak
MAVLink.

Usage: python tools/px4/px4_mavlink.py PORT BAUD ARGUMENT...
  Windows, Pixhawk USB:        python tools/px4/px4_mavlink.py COM5 57600 EKF2_MAG_TYPE
  Windows, SiK ground radio:   python tools/px4/px4_mavlink.py COM4 57600 "sh:pwm_out status"

Arguments, processed in order:
  NAME            read a parameter
  set:NAME=INT    write an int32 parameter and read it back
  setf:NAME=FLOAT write a float parameter and read it back
  sh:COMMAND      run a PX4 shell command and print its output
  reboot          reboot the autopilot (refused if armed)

Write parameters only while the vehicle is disarmed, and record before and after values in
docs/bringup_log.md.
"""
import struct
import sys
import time

import serial

PORT, BAUD = sys.argv[1], int(sys.argv[2])
EXTRA = {0: 50, 20: 214, 22: 220, 23: 168, 76: 152, 77: 143, 126: 220}
STX2 = 0xFD
seq = 0
buf = bytearray()


def crc(data, extra):
    c = 0xFFFF
    for x in list(data) + [extra]:
        t = x ^ (c & 0xFF)
        t = (t ^ (t << 4)) & 0xFF
        c = ((c >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 0xFFFF
    return c


def send(s, msgid, pay):
    global seq
    hdr = bytes([len(pay), 0, 0, seq & 0xFF, 254, 190, msgid & 0xFF, (msgid >> 8) & 0xFF, (msgid >> 16) & 0xFF])
    seq += 1
    c = crc(hdr + pay, EXTRA[msgid])
    s.write(bytes([STX2]) + hdr + pay + bytes([c & 0xFF, c >> 8]))


def recv(s, wanted, timeout):
    """Yield (sysid, msgid, payload) for wanted ids until timeout."""
    t0 = time.time()
    while time.time() - t0 < timeout:
        buf.extend(s.read(4096))
        while True:
            i = next((k for k, x in enumerate(buf) if x == STX2), -1)
            if i < 0:
                buf.clear()
                break
            del buf[:i]
            if len(buf) < 12:
                break
            ln = buf[1]
            tot = 12 + ln + (13 if buf[2] & 1 else 0)
            if len(buf) < tot:
                break
            mid = buf[7] | buf[8] << 8 | buf[9] << 16
            if mid in wanted:
                body = bytes(buf[1:10 + ln])
                c = buf[10 + ln] | buf[11 + ln] << 8
                if crc(body, EXTRA[mid]) != c:
                    del buf[:1]
                    continue
                sysid = buf[5]
                pay = bytes(buf[10:10 + ln])
                del buf[:tot]
                yield sysid, mid, pay
            else:
                del buf[:tot]


def pad(p, n):
    return (p + bytes(n))[:n]


def read_param(s, name):
    for _ in range(3):
        send(s, 20, struct.pack('<hBB16s', -1, 1, 1, name.encode()))
        for _sys, _mid, pay in recv(s, {22}, 1.5):
            v, _cnt, _idx, pid, typ = struct.unpack('<fHH16sB', pad(pay, 25))
            if pid.split(bytes(1))[0].decode() == name:
                return struct.unpack('<i', struct.pack('<f', v))[0] if typ != 9 else round(v, 6)
    return None


def armed(s):
    for sysid, _mid, pay in recv(s, {0}, 4.0):
        _cm, _typ, ap, bm, _st, _ver = struct.unpack('<IBBBBB', pad(pay, 9))
        if sysid == 1 and ap == 12:
            return bool(bm & 0x80)
    return None


s = serial.Serial(PORT, BAUD, timeout=0.1)
time.sleep(0.5)

for arg in sys.argv[3:]:
    if arg.startswith(('set:', 'setf:')) and armed(s) is not False:
        s.close()
        raise SystemExit('PARAMETER WRITE REFUSED: vehicle is armed or state unknown')
    if arg.startswith('set:'):
        name, val = arg[4:].split('=')
        before = read_param(s, name)
        raw = struct.unpack('<f', struct.pack('<i', int(val)))[0]
        send(s, 23, struct.pack('<fBB16sB', raw, 1, 1, name.encode(), 6))
        time.sleep(0.8)
        after = read_param(s, name)
        print(f'SET {name}: {before} -> {after} (wanted {val}) {"OK" if after == int(val) else "FAILED"}')
    elif arg.startswith('setf:'):
        name, val = arg[5:].split('=')
        before = read_param(s, name)
        send(s, 23, struct.pack('<fBB16sB', float(val), 1, 1, name.encode(), 9))
        time.sleep(0.8)
        after = read_param(s, name)
        ok = after is not None and abs(after - float(val)) < 1e-4
        print(f'SETF {name}: {before} -> {after} (wanted {val}) {"OK" if ok else "FAILED"}')
    elif arg.startswith('sh:'):
        cmd = arg[3:]
        print(f'--- nsh> {cmd}')
        data = (cmd + '\n').encode()
        send(s, 126, struct.pack('<IHBBB70s', 0, 0, 10, 6, len(data), data))
        out = bytearray()
        for _sys, _mid, pay in recv(s, {126}, 7.0):
            count = pad(pay, 9)[8]
            out += pad(pay, 79)[9:9 + count]
        print(out.decode(errors='replace').replace('\r', '').replace('\x1b[K', ''))
    elif arg == 'reboot':
        a = armed(s)
        print(f'armed={a}')
        if a is not False:
            print('REBOOT REFUSED: vehicle is armed or state unknown')
            continue
        send(s, 76, struct.pack('<7fHBBB', 1, 0, 0, 0, 0, 0, 0, 246, 1, 1, 0))
        res = None
        for _sys, _mid, pay in recv(s, {77}, 3.0):
            cmd, result = struct.unpack('<HB', pad(pay, 3))
            if cmd == 246:
                res = result
                break
        print(f'reboot command ack result={res} (0 = accepted)')
    else:
        v = read_param(s, arg)
        print(f'{arg} = {v if v is not None else "(no reply: not in use)"}')
s.close()
