"""Read PX4's own messages out of a QGroundControl telemetry log (Windows laptop).

Prints status texts, decoded events (arming-check failures, armed/disarmed reasons, failsafes)
and changes of the armed flag and flight mode. Works while QGroundControl is running, so it
shows why PX4 refuses to arm without touching the serial ports QGroundControl holds.

Usage: python tools/px4/qgc_log_events.py [--since HH:MM:SS] [--log FILE]

Defaults: the live log QGroundControl writes to %TEMP% and the event definitions it cached
from the vehicle. Log format: 8-byte big-endian timestamp in microseconds, then a MAVLink 2
frame. Saved logs are in "Documents/QGroundControl*/Telemetry/*.tlog".
"""
import argparse
import datetime
import glob
import json
import os
import struct

HEARTBEAT, STATUSTEXT, EVENT = 0, 253, 410
ARG_FORMATS = {'uint8_t': 'B', 'int8_t': 'b', 'uint16_t': 'H', 'int16_t': 'h', 'uint32_t': 'I',
               'int32_t': 'i', 'uint64_t': 'Q', 'int64_t': 'q', 'float': 'f'}
# PX4 custom main modes, as carried in the heartbeat.
MAIN_MODES = {1: 'Manual', 2: 'Altitude', 3: 'Position', 4: 'Auto', 5: 'Acro', 6: 'Offboard',
              7: 'Stabilized'}


def newest(pattern):
    paths = glob.glob(os.path.expandvars(pattern))
    if not paths:
        raise SystemExit('nothing matches %s' % pattern)
    return max(paths, key=os.path.getmtime)


def load_event_definitions():
    """Return ({event id: (group, definition)}, {enum name: definition}) from QGC's cache."""
    pattern = r'%LOCALAPPDATA%\QGroundControl\*\cache\QGCCompInfoCache\*.cache'
    for path in sorted(glob.glob(os.path.expandvars(pattern)), key=os.path.getmtime, reverse=True):
        with open(path, encoding='utf-8') as f:
            head = f.read(200)
            if '"components"' not in head:
                continue
            f.seek(0)
            metadata = json.load(f)
        events, enums = {}, {}
        for component_id, component in metadata['components'].items():
            enums.update(component.get('enums', {}))
            for group, content in component.get('event_groups', {}).items():
                for event_id, definition in content.get('events', {}).items():
                    events[(int(component_id) << 24) | int(event_id)] = (group, definition)
        return events, enums
    raise SystemExit('no event definitions in QGroundControl cache: connect QGC to the vehicle once')


def frames(data):
    """Yield (time text, system id, message id, payload) for each MAVLink 2 frame in a QGC log."""
    i, n = 0, len(data)
    while i + 20 < n:
        stamp = struct.unpack_from('>Q', data, i)[0]
        if not 1.6e15 < stamp < 2.0e15 or data[i + 8] != 0xFD:
            i += 1
            continue
        length, signed = data[i + 9], data[i + 10] & 1
        message_id = data[i + 15] | data[i + 16] << 8 | data[i + 17] << 16
        payload = data[i + 18:i + 18 + length]
        clock = datetime.datetime.fromtimestamp(stamp / 1e6).strftime('%H:%M:%S')
        yield clock, data[i + 13], message_id, payload
        i += 8 + 12 + length + (13 if signed else 0)


def decode_arguments(definition, raw, enums):
    """Return the event's arguments as 'name=value' texts."""
    out, offset = [], 0
    for argument in definition.get('arguments', []):
        kind = argument['type'].split('::')[-1]
        enum = enums.get(kind)
        fmt = ARG_FORMATS[enum['type'] if enum else kind]
        value = struct.unpack_from('<' + fmt, raw, offset)[0]
        offset += struct.calcsize(fmt)
        if enum and enum.get('is_bitfield'):
            names = [e['name'] for bit, e in enum['entries'].items() if value & int(bit)]
            value = '|'.join(names) or '0'
        elif enum:
            value = enum['entries'].get(str(value), {}).get('name', value)
        elif isinstance(value, float):
            value = round(value, 4)
        out.append('%s=%s' % (argument['name'], value))
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--since', default='00:00:00', help='first time of day to show')
    parser.add_argument('--log', default=None, help='log file; default: QGC live log')
    args = parser.parse_args()

    log = args.log or newest(r'%TEMP%\FlightData*.mavlink')
    events, enums = load_event_definitions()
    with open(log, 'rb') as f:
        data = f.read()
    print('log: %s (%d bytes)' % (log, len(data)))

    seen_sequence, last_text, last_state = {}, None, None
    for clock, system_id, message_id, payload in frames(data):
        if system_id != 1 or clock < args.since:
            continue
        if message_id == HEARTBEAT:
            padded = (payload + bytes(9))[:9]
            custom_mode, _type, autopilot, base_mode = struct.unpack_from('<IBBB', padded)
            if autopilot != 12:       # PX4
                continue
            main_mode = (custom_mode >> 16) & 0xFF
            state = (bool(base_mode & 0x80), MAIN_MODES.get(main_mode, main_mode))
            if state != last_state:
                last_state = state
                print('%s  armed=%s mode=%s' % (clock, state[0], state[1]))
        elif message_id == STATUSTEXT:
            text = payload[1:51].split(b'\0')[0].decode(errors='replace').strip()
            if (clock, text) != last_text:     # the same text arrives once per link
                last_text = (clock, text)
                print('%s  text: %s' % (clock, text))
        elif message_id == EVENT:
            padded = (payload + bytes(53))[:53]
            event_id, _boot_ms, sequence = struct.unpack_from('<IIH', padded)
            if seen_sequence.get(sequence) == event_id:
                continue
            seen_sequence[sequence] = event_id
            group, definition = events.get(event_id, ('?', None))
            if definition is None:
                print('%s  event 0x%08x (not in the cached definitions)' % (clock, event_id))
                continue
            arguments = decode_arguments(definition, padded[13:], enums)
            print('%s  [%s] %s: %s  {%s}' % (clock, group, definition['name'],
                                             definition.get('message', ''), ', '.join(arguments)))


if __name__ == '__main__':
    main()
