"""Print Pixhawk parameters from QGroundControl's cache, without touching a serial port.

QGroundControl saves every parameter it downloads; the cache is as fresh as its last
connection to the vehicle (check the file time printed below). Works while it is running.

Usage: python tools/px4/qgc_params.py [NAME_PREFIX ...]
  python tools/px4/qgc_params.py PWM_AUX EKF2_MAG_TYPE BAT1
With no prefix, every parameter is printed.

File format (Qt data stream): count, then per parameter a UTF-16 name, a type, a QVariant
type (2 int, 3 unsigned, 6 or 38 double), a null flag and the value, all big-endian.
"""
import datetime
import glob
import os
import struct
import sys


def read_cache(path):
    """Return {parameter name: value} from one QGroundControl ParamCache file."""
    with open(path, 'rb') as f:
        data = f.read()
    offset = 0

    def take(fmt):
        nonlocal offset
        value = struct.unpack_from(fmt, data, offset)[0]
        offset += struct.calcsize(fmt)
        return value

    params = {}
    for _ in range(take('>I')):
        length = take('>I')
        name = data[offset:offset + length].decode('utf-16-be')
        offset += length
        take('>I')                      # parameter type, not needed here
        variant = take('>I')
        offset += 1                     # null flag
        if variant == 2:
            params[name] = take('>i')
        elif variant == 3:
            params[name] = take('>I')
        elif variant in (6, 38):
            params[name] = take('>d')
        else:
            raise SystemExit('unknown value type %d for %s' % (variant, name))
    return params


def main():
    pattern = os.path.expandvars(r'%APPDATA%\QGroundControl\*\ParamCache\*.v2')
    paths = glob.glob(pattern)
    if not paths:
        raise SystemExit('no QGroundControl parameter cache at %s' % pattern)
    path = max(paths, key=os.path.getmtime)
    saved = datetime.datetime.fromtimestamp(os.path.getmtime(path)).strftime('%Y-%m-%d %H:%M')
    params = read_cache(path)
    print('%s, saved %s, %d parameters' % (path, saved, len(params)))
    prefixes = tuple(sys.argv[1:])
    for name in sorted(params):
        if not prefixes or name.startswith(prefixes):
            value = params[name]
            if isinstance(value, float):
                value = int(value) if value.is_integer() else round(value, 6)
            print('%-18s %s' % (name, value))


if __name__ == '__main__':
    main()
