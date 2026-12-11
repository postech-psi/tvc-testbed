"""Join recorder commands to acquisition-time ROS odometry and score causal increments."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from pathlib import Path
import sys

import numpy as np
import pandas as pd

from studies.attitude_learning.adaptive_residual.experiment import ROOT, SETTINGS, setup
from studies.attitude_learning.adaptive_residual.flight_data import runs
from tvc_control.config import load_vehicle_params
from tvc_control.control.mathx import quat_rotate

from .signals import Nominal, acceleration_residual


OUT = ROOT / "out/attitude_learning/full_state_20261118"
DEPS = OUT / "deps"
FIELDS = (
    "stamp_s", "height_m", "tilt_deg", "armed", "offboard", "battery_V",
    "gimbal_inner_deg", "gimbal_outer_deg", "motor_a", "motor_b",
    "rate_x_dps", "rate_y_dps", "rate_z_dps",
)


@dataclass(frozen=True)
class Segment:
    name: str
    time: np.ndarray
    raw: np.ndarray
    physics: np.ndarray
    residual: np.ndarray
    sample_valid: np.ndarray

    def spans(self, window):
        a = 0
        while a + 1 < len(self.time):
            b = int(np.searchsorted(self.time, self.time[a] + window - 1e-7))
            if b >= len(self.time):
                break
            yield a, b
            a = b


def read_bag(path, stamps):
    """Stream because some of the recovered archives have an incomplete footer."""
    sys.path.insert(0, str(DEPS))
    from mcap.reader import NonSeekingReader
    from mcap.exceptions import EndOfFile
    from mcap_ros2.decoder import DecoderFactory

    wanted = set(np.rint(stamps * 1e6).astype(np.int64).tolist())
    state, quality = {}, None
    first, last = stamps[0] - 1., stamps[-1] + 1.
    topics = ["/tvc/state", "/tvc/autopilot"]
    truncated = False
    with path.open("rb") as src:
        reader = NonSeekingReader(src, decoder_factories=[DecoderFactory()])
        try:
            messages = reader.iter_decoded_messages(topics=topics, start_time=int(first*1e9),
                                                   log_time_order=False)
            for _, channel, record, msg in messages:
                receipt = record.log_time * 1e-9
                if receipt > last:
                    break
                if channel.topic == "/tvc/autopilot":
                    status = bool(msg.position_valid and msg.heading_valid and msg.gps_valid)
                    resets = tuple(getattr(msg, key, 0) for key in (
                        "xy_reset_counter", "vxy_reset_counter", "heading_reset_counter", "height_reset_counter"))
                    quality = receipt, status, bool(msg.height_valid), resets
                    continue
                stamp = msg.header.stamp
                micro = round((stamp.sec + stamp.nanosec*1e-9) * 1e6)
                if micro not in wanted:
                    continue
                pos, quat = msg.pose.pose.position, msg.pose.pose.orientation
                velocity, rate = msg.twist.twist.linear, msg.twist.twist.angular
                q = (quat.w, quat.x, quat.y, quat.z)
                v = quat_rotate(q, (velocity.x, velocity.y, velocity.z))
                data = np.r_[(pos.x, pos.y, pos.z), v, q, (rate.x, rate.y, rate.z)]
                flag = quality is not None and 0. <= receipt-quality[0] <= .35
                flags = (flag and quality[1], flag and quality[2])
                resets = quality[3] if flag else (-1, -1, -1, -1)
                state[micro] = data, flags, resets
                if len(state) == len(wanted):
                    break
        except EndOfFile:
            truncated = True
    return state, truncated


def prepare_record(path, config, candidate):
    with path.open(encoding="utf-8") as stream:
        if stream.readline().strip() != "# axis_convention: rocket_v2":
            raise ValueError(f"Unexpected frame in {path}")
    original = pd.read_csv(path, usecols=FIELDS, comment="#")
    chosen = (original.armed.eq(1) & original.offboard.eq(1)).to_numpy()
    active = original.loc[chosen]
    bag, truncated = read_bag(path.parent/"bag/bag_0.mcap", active.stamp_s.to_numpy())
    params = load_vehicle_params(path.parent/"settings/vehicle.yaml")
    eligibility = config["replay"]
    segments, matched, eligible = [], 0, 0
    for arm, (a,b) in enumerate(runs(chosen), 1):
        frame = original.iloc[a:b]
        rows = frame.loc[:, FIELDS].to_numpy(float)
        stamp = np.rint(rows[:, 0]*1e6).astype(np.int64)
        match = [bag.get(int(t)) for t in stamp]
        present = np.array([m is not None and np.isfinite(m[0]).all() for m in match])
        matched += int(present.sum())
        finite = present & np.isfinite(rows).all(axis=1)
        for start, stop in runs(finite):
            time = rows[start:stop, 0]
            dt = np.diff(time)
            gaps = np.flatnonzero((dt <= 0.) | (dt > eligibility["max_gap_s"])) + 1 + start
            for left,right in zip(np.r_[start,gaps],np.r_[gaps,stop]):
                part = rows[left:right]
                if len(part) <= 1 or part[-1,0]-part[0,0] < eligibility["min_segment_s"]:
                    continue
                group = replay_chunk(f"{path.parent.name}/arm{arm}", part, match[left:right],
                                     params, candidate, config)
                segments.extend(group)
                eligible += sum(len(s.time) for s in group)
    receipt = dict(recording=path.parent.name, active_rows=len(active), matched=matched,
                   eligible=eligible, truncated_stream=truncated)
    if not segments:
        raise ValueError(f"No joined eligible intervals in {path.parent.name}")
    return segments, receipt


def replay_chunk(name, rows, matches, params, settings, config):
    time = rows[:, 0].copy()
    time -= time[0]
    state = np.stack([entry[0] for entry in matches])
    flags = np.array([entry[1] for entry in matches], dtype=bool)
    counters = np.array([entry[2] for entry in matches])
    np.testing.assert_allclose(state[:,10:], np.radians(rows[:,10:13]), atol=8e-4, rtol=0)
    height, tilt, voltage = rows[:, 1], rows[:, 2], rows[:, 5]
    commands = np.column_stack((np.radians(rows[:,6:8]), rows[:,8:10]))
    rules = config["replay"]
    keep = ((height >= rules["min_height_m"]) & (tilt <= rules["max_tilt_deg"])
            & (voltage >= rules["min_voltage_v"]) & np.all(commands[:,2:] >= rules["min_motor"], axis=1)
            & (time >= rules["warmup_s"]))
    pieces = [(a,b) for a,b in runs(keep) if time[b-1]-time[a] >= rules["min_segment_s"]]
    if not pieces:
        return []
    count = pieces[-1][1]
    observer = Nominal(params, settings, config["motor_limit"])
    raw, phi = [], []
    labels, valid = np.zeros((count,6)), np.ones((count,6),dtype=bool)
    valid[0] = False
    for i in range(count):
        dt = time[i] - time[i-1] if i else settings.lqr_period_s
        if i:
            nominal = observer.advance(state[i-1], dt)
            labels[i] = acceleration_residual(state[i-1],state[i],dt,nominal)
            changes = counters[i] != counters[i-1]
            valid[i,:2] = flags[i,0] and flags[i-1,0] and not np.any(changes[:3])
            valid[i,2] = flags[i,1] and flags[i-1,1] and not changes[3]
        raw_row, phi_row = observer.features(state[i], height[i], voltage[i], dt)
        raw.append(raw_row)
        phi.append(phi_row)
        observer.record(commands[i])
    raw, phi = np.stack(raw), np.stack(phi)
    return [Segment(name,time[a:b],raw[a:b],phi[a:b],labels[a+1:b],valid[a+1:b])
            for a,b in pieces]


def archive(path, segments):
    names = [s.name for s in segments]
    offsets = np.r_[0,np.cumsum([len(s.time) for s in segments])]
    intervals = np.r_[0,np.cumsum([len(s.residual) for s in segments])]
    arrays = {k:np.concatenate([getattr(s,k) for s in segments])
              for k in ("time","raw","physics","residual","sample_valid")}
    np.savez_compressed(path, names=names, offsets=offsets, intervals=intervals, **arrays)


def load_segments(path):
    with np.load(path,allow_pickle=False) as stored:
        samples = [stored[k] for k in ("time","raw","physics")]
        targets = [stored[k] for k in ("residual","sample_valid")]
        return [Segment(str(name), *(v[a:b] for v in samples), *(v[i:j] for v in targets))
                for name,a,b,i,j in zip(stored["names"],stored["offsets"][:-1],stored["offsets"][1:],
                                        stored["intervals"][:-1],stored["intervals"][1:])]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers",type=int,default=3)
    args = parser.parse_args()
    config, recordings, _, candidate = setup()
    OUT.mkdir(parents=True,exist_ok=True)
    receipts = []
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        jobs = {role:[pool.submit(prepare_record,p,config,candidate) for p in paths]
                for role,paths in recordings.items()}
        for role, work in jobs.items():
            segments = []
            for future in work:
                pieces, receipt = future.result()
                segments.extend(pieces)
                receipts.append(dict(receipt,split=role))
                print(role,receipt,flush=True)
            archive(OUT/f"{role}.npz",segments)
    pd.DataFrame(receipts).to_csv(OUT/"recording_coverage.csv",index=False)


if __name__ == "__main__":
    main()
