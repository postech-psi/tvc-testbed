"""Compare PX4 local height and raw GNSS altitude before arm, from Pi run bags (read only).

Needs ROS 2 with px4_msgs (the WSL workspace, docs/GUIDE.md):
    source /opt/ros/jazzy/setup.bash; source ~/tvc_ws/install/setup.bash
    python3 tools/analysis/bag_height_sources.py logs/pi/<run> [logs/pi/<run> ...]

Prints the change of both heights in 30 s windows from the first 3D fix to arm. Nothing here
shows that the vehicle was still: check the horizontal spread and what the team saw.
"""
import math
import pathlib
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

WINDOW_S = 30.0
TOPICS = ('vehicle_local_position', 'vehicle_gps_position', 'vehicle_status')


def read(run):
    """Return {short topic name: [(receive time s, message)]} for one run folder."""
    bag = next(pathlib.Path(run, 'bag').glob('*.mcap'))
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    names = {n: key for n in types for key in TOPICS if key in n}
    data = {key: [] for key in TOPICS}
    try:
        while reader.has_next():
            topic, raw, stamp = reader.read_next()
            if topic in names:
                message = deserialize_message(raw, get_message(types[topic]))
                data[names[topic]].append((stamp * 1e-9, message))
    except Exception as error:  # an unfinished copy ends early
        print(' stopped reading:', str(error)[:120])
    return data


def report(run):
    data = read(run)
    local, gps = data['vehicle_local_position'], data['vehicle_gps_position']
    start = local[0][0]
    arm = next((t for t, m in data['vehicle_status'] if m.arming_state == 2), local[-1][0])
    lt = np.array([t for t, _ in local])
    up = np.array([-m.z for _, m in local])
    resets = np.array([m.z_reset_counter for _, m in local])
    gt = np.array([t for t, _ in gps])
    alt = np.array([m.altitude_msl_m for _, m in gps])
    vacc = np.array([m.epv for _, m in gps])
    lat = np.array([m.latitude_deg for _, m in gps])
    lon = np.array([m.longitude_deg for _, m in gps])
    good = np.array([m.fix_type >= 3 for _, m in gps]) & (gt < arm)
    print('==', pathlib.Path(run).name)
    if not good.any():
        print(' no 3D fix before arm')
        return
    north = lat * 111320.0
    east = lon * 111320.0 * math.cos(math.radians(float(np.median(lat[good]))))
    first = gt[good][0]
    window = (lt >= first) & (lt < arm)
    print(' %.0f s of 3D fix before arm; GNSS vertical accuracy median %.2f m; z reset counters %s'
          % (arm - first, np.median(vacc[good]), sorted(set(resets[window].tolist()))))
    spans = [(lo, lo + WINDOW_S) for lo in np.arange(first, arm - WINDOW_S + 1.0, WINDOW_S)]
    for lo, hi in spans + [(first, arm)]:
        m = (lt >= lo) & (lt < hi)
        g = (gt >= lo) & (gt < hi) & good
        print('  %4.0f-%-4.0f s  PX4 range %.2f change %+.2f | GNSS range %.2f change %+.2f | '
              'GNSS horizontal spread %.2f m'
              % (lo - start, hi - start, np.ptp(up[m]), up[m][-1] - up[m][0],
                 np.ptp(alt[g]), alt[g][-1] - alt[g][0],
                 math.hypot(np.ptp(north[g]), np.ptp(east[g]))))


for folder in sys.argv[1:]:
    report(folder)
