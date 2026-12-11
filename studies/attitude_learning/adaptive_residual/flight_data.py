"""Rebuild nominal ring/thrust response from recorded commands and sensor time."""

from dataclasses import dataclass
from types import SimpleNamespace

import numpy as np
import pandas as pd

from tvc_control.control.actuator_observer import ActuatorObserver

from .models import SIGNALS, features


FIELDS = (
    "stamp_s", "armed", "offboard", "height_m", "tilt_deg", "battery_V",
    "rate_x_dps", "rate_y_dps", "rate_z_dps", "gimbal_inner_deg", "gimbal_outer_deg",
    "motor_a", "motor_b", "thrust_N", "tau_p_Nm",
)


def runs(mask):
    edges = np.flatnonzero(np.diff(np.r_[False, mask, False]))
    return zip(edges[::2], edges[1::2])


@dataclass(frozen=True)
class Segment:
    flight: str
    time: np.ndarray
    rate: np.ndarray
    nominal: np.ndarray
    raw: np.ndarray

    @property
    def dt(self):
        return np.diff(self.time)

    @property
    def residual(self):
        return np.diff(self.rate[:, :2], axis=0) / self.dt[:, None] - self.nominal[1:]

    def intervals(self, interval_s):
        """Non-overlapping complete blocks; arrays of interval starts and ends."""
        starts, ends = [], []
        start = 0
        while start < len(self.time) - 1:
            stop = int(np.searchsorted(self.time, self.time[start] + interval_s - 1e-9))
            if stop >= len(self.time):
                break
            starts.append(start)
            ends.append(stop)
            start = stop
        return np.asarray(starts, dtype=int), np.asarray(ends, dtype=int)

    def block_average(self, values, interval_s):
        steps = self.dt
        start, end = self.intervals(interval_s)
        integral = np.vstack((np.zeros(values.shape[1]), np.cumsum(values * steps[:, None], axis=0)))
        return (integral[end] - integral[start]) / (self.time[end] - self.time[start])[:, None]


def replay_recording(path, params, settings, motor_limit, config):
    with path.open(encoding="utf-8") as stream:
        convention = stream.readline().strip()
    if convention != "# axis_convention: rocket_v2":
        raise ValueError(f"Unexpected axis convention in {path}")
    log = pd.read_csv(path, comment="#", usecols=list(FIELDS))[list(FIELDS)]
    data = log.to_numpy(dtype=float)
    active = (data[:, 1] == 1) & (data[:, 2] == 1)
    result = []
    for arm, (first, last) in enumerate(runs(active), start=1):
        group = data[first:last]
        valid = np.all(np.isfinite(group), axis=1)
        for a, b in runs(valid):
            continuous = group[a:b]
            step = np.diff(continuous[:, 0])
            cut = np.flatnonzero((step <= 0.) | (step > config["max_gap_s"])) + 1
            for rows in np.split(continuous, cut):
                if len(rows) < 2 or rows[-1, 0] - rows[0, 0] < config["min_segment_s"]:
                    continue
                flight = f"{path.parent.name}/arm{arm}"
                result.extend(replay_chunk(flight, rows, params, settings, motor_limit, config))
    return result


def replay_chunk(flight, rows, params, settings, motor_limit, config):
    time, height, tilt, voltage = rows[:, 0], rows[:, 3], rows[:, 4], rows[:, 5]
    rate = np.radians(rows[:, 6:9])
    rings = np.radians(rows[:, 9:11])
    motors = rows[:, 11:13]
    eligible = ((height >= config["min_height_m"]) & (tilt <= config["max_tilt_deg"])
                & (voltage >= config["min_voltage_v"])
                & np.all(motors >= config["min_motor"], axis=1)
                & (time >= time[0] + config["warmup_s"]))
    windows = [(s, e) for s, e in runs(eligible)
               if time[e - 1] - time[s] >= config["min_segment_s"]]
    if not windows:
        return []
    stop = windows[-1][1]
    observer = ActuatorObserver(params, settings, motor_limit, True)
    nominal = np.zeros((stop, 2), dtype=float)
    raw = np.empty((stop, len(SIGNALS)), dtype=float)
    for k in range(stop):
        dt = settings.lqr_period_s if k == 0 else time[k] - time[k - 1]
        nominal[k] = observer.advance(rate[k], dt)
        raw[k] = features(observer, rate[k], nominal[k], voltage[k])
        observer.record(SimpleNamespace(delta_cmd=tuple(rings[k]), u_a=motors[k, 0],
                                        u_b=motors[k, 1], T_cmd=rows[k, 13], tau_p=rows[k, 14]))
    return [Segment(flight, time[s:e].copy(), rate[s:e].copy(), nominal[s:e], raw[s:e])
            for s, e in windows]


def predict(segment, estimator):
    """Forward-only replay. The actual next gyro sample arrives after prediction."""
    estimator.reset()
    estimator.advance(segment.rate[0], segment.nominal[0], segment.dt[0], segment.raw[0])
    forecasts = np.empty((len(segment.rate) - 1, 2))
    for k, dt in enumerate(segment.dt):
        forecasts[k] = estimator.disturbance
        estimator.advance(segment.rate[k + 1], segment.nominal[k + 1], dt, segment.raw[k + 1])
    return forecasts
