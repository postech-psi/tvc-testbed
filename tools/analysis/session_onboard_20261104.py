"""Inventory the November flight-test ULogs and associate every armed interval.

python tools/analysis/session_onboard_20261104.py
Only complete local extents in the declared 109–119 flight-test scope are read.
No hardware access, gain changes or model fitting. Cached per-source summaries.
"""
import datetime
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from pyulog import ULog

from flight_evidence import intervals
from ulog_coverage import compare
from flight_report import read

OUT = Path("out/todays_tests_20261104")
CARD = Path("logs/analysis/20261104_full_retrieval/card_before.json")
TOPICS = ["vehicle_status", "vehicle_attitude", "vehicle_angular_velocity", "battery_status",
          "actuator_motors", "actuator_servos", "actuator_outputs", "manual_control_setpoint",
          "vehicle_local_position", "vehicle_land_detected", "vehicle_command", "vehicle_command_ack",
          "vehicle_air_data", "system_power", "cpuload", "failsafe_flags"]
KST = datetime.timezone(datetime.timedelta(hours=9))


def native_topic(u, name, instance=0):
    return next((x.data for x in u.data_list if x.name == name and x.multi_id == instance), None)


def stamp(d, sample=False):
    return d["timestamp_sample" if sample and "timestamp_sample" in d else "timestamp"].astype(float)*1e-6


def zoh(t, values, query, default=0.):
    i = np.searchsorted(t, query, side="right")-1
    return np.where(i >= 0, values[np.maximum(i, 0)], default)


def span_time(t, mask, start, end, max_gap=None):
    left = np.maximum(t, start)
    right = np.minimum(np.r_[t[1:], end], end)
    dt = np.maximum(0., right-left)
    if max_gap is not None:
        dt = np.minimum(dt, max_gap)
    return float(dt@mask)


def parse_native(path, listed):
    source_hash = hashlib.sha256(path.read_bytes()).hexdigest()
    u = ULog(str(path), TOPICS)
    state, att, gyro, batt, motors, servo, pwm, rc = [native_topic(u, x, 1 if x == "actuator_outputs" else 0)
        for x in ("vehicle_status", "vehicle_attitude", "vehicle_angular_velocity", "battery_status",
                  "actuator_motors", "actuator_servos", "actuator_outputs", "manual_control_setpoint")]
    if state is None or att is None:
        return dict(id=listed["id"], sha256=source_hash, file_corruption=u.file_corruption, intervals=[]), []
    at = stamp(att, True)
    q = np.array([att[f"q[{i}]"] for i in range(4)], float)
    q /= np.linalg.norm(q, axis=0)
    tilt = np.degrees(np.arccos(np.clip(1-2*(q[1]**2+q[2]**2), -1., 1.)))
    wt = stamp(gyro, True) if gyro is not None else at
    rate = np.degrees(np.hypot(gyro["xyz[0]"], gyro["xyz[1]"])) if gyro is not None else tilt*0
    mt = stamp(motors)
    controls = np.array([motors[f"control[{i}]"] for i in range(2)], float)
    maximum_motor = np.max(np.nan_to_num(controls, nan=0.), axis=0)
    st = stamp(servo)
    rails = (abs(servo["control[0]"]) >= .995) | (abs(servo["control[1]"]) >= .995)
    bt = stamp(batt)
    status_t = stamp(state)
    rows, traces = [], []
    for number, (a, b) in enumerate(intervals(state["arming_state"] == 2)):
        start = float(state["armed_time"][a] or state["timestamp"][a])*1e-6
        end = float(state["timestamp"][b])*1e-6 if b < len(status_t) else float(u.last_timestamp)*1e-6
        body = (at >= start) & (at <= end)
        powered_body = body & (zoh(mt, maximum_motor, at) > .20)
        rotation = (wt >= start) & (wt <= end)
        powered_rotation = rotation & (zoh(mt, maximum_motor, wt) > .20)
        voltage_use = (bt >= start) & (bt <= end)
        motor_use = (mt >= start) & (mt <= end)
        sat_use = (st >= start) & (st <= end) & (zoh(mt, maximum_motor, st) > .20)
        approximate_wall = listed["utc"]-(u.last_timestamp*1e-6-start)
        row = dict(ulog_id=listed["id"], interval=number, start_boot_s=start, end_boot_s=end,
                   armed_s=end-start, end_status_observed=bool(b < len(status_t)),
                   approximate_start_kst=datetime.datetime.fromtimestamp(approximate_wall, KST).isoformat(),
                   max_armed_tilt_deg=float(tilt[body].max()) if body.any() else None,
                   powered_s=span_time(mt, maximum_motor > .20, start, end, .05),
                   max_powered_tilt_deg=float(tilt[powered_body].max()) if powered_body.any() else None,
                   powered_tilt_rms_deg=float(np.sqrt(np.mean(tilt[powered_body]**2))) if powered_body.any() else None,
                   max_powered_rate_dps=float(rate[powered_rotation].max()) if powered_rotation.any() else None,
                   powered_rate_rms_dps=float(np.sqrt(np.mean(rate[powered_rotation]**2))) if powered_rotation.any() else None,
                   min_armed_voltage_v=float(batt["voltage_v"][voltage_use].min()) if voltage_use.any() else None,
                   min_powered_voltage_v=None,
                   max_motor_command=float(maximum_motor[motor_use].max()) if motor_use.any() else None,
                   motor_cap_time_s=span_time(mt, maximum_motor >= .895, start, end, .05),
                   servo_rail_time_s=span_time(st, rails & (zoh(mt, maximum_motor, st) > .20), start, end, .05),
                   disarm_reason_code=int(state["latest_disarming_reason"][b]) if b < len(status_t) else None)
        command_times = st[(st >= start) & (st <= end)]
        row["servo_command_interval_ms_p50_p99_max"] = (np.percentile(np.diff(command_times), (50,99,100))*1000).tolist() if len(command_times)>1 else None
        age = (servo["timestamp"].astype(float)-servo["timestamp_sample"])*1e-3
        row["servo_timestamp_age_ms_median"] = float(np.median(age[(st >= start)&(st <= end)])) if len(command_times) else None
        if pwm is not None:
            pt = stamp(pwm)
            at_arm = (pt >= start)&(pt <= end)
            row["pwm_sample_interval_ms_median"] = float(np.median(np.diff(pt[at_arm]))*1000) if np.sum(at_arm)>1 else None
            for channel in (5,6):
                values = pwm[f"output[{channel-1}]"]
                low,high = [u.initial_parameters.get(f"PWM_AUX_{name}{channel}") for name in ("MIN","MAX")]
                row[f"aux{channel}_at_calibrated_limit_samples"] = int(np.sum(at_arm&((abs(values-low)<=1)|(abs(values-high)<=1)))) if low is not None and high is not None else None
        powered_voltage = voltage_use & (zoh(mt, maximum_motor, bt) > .20)
        if powered_voltage.any():
            row["min_powered_voltage_v"] = float(batt["voltage_v"][powered_voltage].min())
        grid = np.arange(start, end, .05)
        angles = np.interp(grid, at, tilt)
        rates = np.interp(grid, wt, rate)
        m = zoh(mt, maximum_motor, grid)
        sticks = np.column_stack([zoh(stamp(rc), rc[k], grid) for k in ("roll", "pitch")])
        neutral = np.max(abs(sticks), axis=1) <= .1
        quiet = (m > .20) & neutral & (angles <= 3.) & (rates <= 10.)
        spans = [(right-left)*.05 for left, right in intervals(quiet)]
        row["longest_low_motion_neutral_s"] = float(max(spans, default=0.))
        row["low_motion_neutral_total_s"] = float(sum(x for x in spans if x >= 1.))
        row["max_abs_lateral_stick"] = float(np.max(abs(sticks[m > .20]))) if np.any(m > .20) else None
        rows.append(row)
        traces.append(dict(id=listed["id"], interval=number, time=(grid-start).tolist(),
                           tilt=angles.tolist(), rate=rates.tolist(),
                           voltage=np.interp(grid, bt, batt["voltage_v"]).tolist(), motor=m.tolist(),
                           servo_rail=zoh(st, rails.astype(float), grid).tolist()))
    selected_params = {k:v for k,v in u.initial_parameters.items() if k.startswith(("PWM_AUX_", "RC_MAP_", "COM_OF_", "COM_OBL_", "SDLOG_", "BAT1_"))}
    meta = dict(id=listed["id"], path=str(path), bytes=path.stat().st_size, sha256=source_hash,
                firmware=u.msg_info_dict.get("ver_sw"), file_corruption=u.file_corruption,
                file_span_s=(u.last_timestamp-u.start_timestamp)*1e-6, logger_dropouts=len(u.dropouts),
                dropout_duration_ms=float(sum(x.duration for x in u.dropouts)),
                parameter_change_count=len(u.changed_parameters), initial_parameters=selected_params,
                armed_parameter_changes=[dict(boot_us=int(t), name=k, value=v) for t,k,v in u.changed_parameters
                    if any(r["start_boot_s"] <= t*1e-6 <= r["end_boot_s"] for r in rows)],
                intervals=rows)
    return meta, traces


def associations(native, traces):
    candidates = []
    for path in Path("logs/pi").glob("20261103_*/controller.csv"):
        data = read(path)
        if not np.all(np.diff(data["t_s"]) > 0):
            continue
        for a, b in intervals(data["armed"] == 1):
            if b-a < 10:
                continue
            candidates.append((path.parent.name, a, b, data))
    results = []
    for record in native:
        for row in record["intervals"]:
            tr = next(x for x in traces if x["id"] == row["ulog_id"] and x["interval"] == row["interval"])
            segment = dict(path=record["path"], segment=row["interval"],
                           start_boot_s=row["start_boot_s"], duration_s=row["armed_s"],
                           at=np.array(tr["time"]), tilt=np.array(tr["tilt"]),
                           wt=np.array(tr["time"]), rate=np.array(tr["rate"]),
                           bt=np.array(tr["time"]), voltage=np.array(tr["voltage"]))
            found = []
            for name, a, b, data in candidates:
                match = compare(data, data["t_s"][a], data["t_s"][b-1], segment)
                if match is not None:
                    found.append(dict(run=name, **match))
            found.sort(key=lambda x:x["score"])
            results.append(dict(ulog_id=row["ulog_id"], interval=row["interval"], candidates=found[:2]))
    return results


def ground_records():
    rows = []
    for folder in list(Path("logs/ground").glob("20261103_23*_flight"))+list(Path("logs/ground").glob("20261104_00*_flight")):
        points, endings, seen_armed = [], set(), False
        with (folder/"telemetry.jsonl").open(encoding="utf-8") as stream:
            for line in stream:
                frame = json.loads(line)
                ap, ctl = frame.get("ap"), frame.get("ctl")
                if ap and ap.get("armed"):
                    seen_armed = True
                if ap and seen_armed and not ap.get("armed") and ap.get("end_reason"):
                    endings.add(ap["end_reason"])
                if not ap or not ctl or not ap.get("armed") or ctl.get("phase") != "fly" or ctl.get("thrust", 0) <= 0:
                    continue
                points.append((frame.get("t_vehicle", frame["t"]), np.hypot(*ctl["err"][:2]), ctl["tilt"]))
        if points:
            p = np.unique(np.array(points), axis=0)
            rows.append(dict(ground_run=folder.name, samples=len(p), tracking_rms_20hz_deg=float(np.sqrt(np.mean(p[:,1]**2))),
                             max_requested_control_tilt_deg=float(p[:,2].max()), end_reasons=sorted(endings)))
    return rows


def ground_associations(traces):
    """Resolve the two intervals lacking full Pi CSV using the recorded Pi stream."""
    output = []
    for native_id, folder in ((115, "20261104_003618_flight"), (119, "20261104_005813_flight")):
        curve = next((x for x in traces if x["id"] == native_id), None)
        if curve is None:
            continue
        rows = []
        with (Path("logs/ground")/folder/"telemetry.jsonl").open(encoding="utf-8") as stream:
            for line in stream:
                f = json.loads(line)
                if f.get("ap", {}).get("armed") and "ctl" in f:
                    rows.append((f["t_vehicle"], f["ctl"]["tilt"],
                                 np.hypot(*f["ctl"]["rate"][:2])))
        data = np.unique(np.array(rows), axis=0)
        t = data[:,0]-data[0,0]
        grid = np.arange(.6, min(t[-1], curve["time"][-1])-.6, .05)
        y = np.interp(grid,t,data[:,1])
        candidates = []
        for shift in np.arange(-.6,.6001,.005):
            pred = np.interp(grid+shift, curve["time"], curve["tilt"])
            candidates.append(dict(shift_s=float(shift),tilt_rmse_deg=float(np.sqrt(np.mean((pred-y)**2))),
                                   correlation=float(np.corrcoef(pred,y)[0,1])))
        best = min(candidates, key=lambda c:c["tilt_rmse_deg"])
        output.append(dict(ulog_id=native_id, ground_run=folder, samples=len(grid),
                           ground_observed_armed_span_s=float(t[-1]), **best))
    return output


def draw(traces):
    selected = [t for t in traces if t["id"] in (113, 114, 116, 117, 118, 119)]
    if not selected:
        return
    fig, axes = plt.subplots(len(selected), 3, figsize=(13, 2.15*len(selected)), squeeze=False)
    for row, tr in enumerate(selected):
        t = tr["time"]
        for col, (key,label) in enumerate((("tilt", "body tilt (deg)"), ("rate", "lateral rate (deg/s)"), ("voltage", "pack voltage (V)"))):
            ax = axes[row,col]
            ax.plot(t,tr[key],lw=1)
            ax.grid(alpha=.2)
            ax.set_ylabel(f"ULog {tr['id']}\n{label}")
            if row == len(selected)-1:
                ax.set_xlabel("seconds after arm")
    fig.suptitle("Whole armed records: differing stick/contact/support conditions; no causal gain ranking")
    fig.tight_layout()
    fig.savefig(OUT/"whole_flight_comparison.png", dpi=150)
    plt.close(fig)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    script_hash = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    card = json.loads(CARD.read_text())
    metadata, traces = [], []
    for listed in card:
        if not 109 <= listed["id"] <= 119:
            continue
        files = list(Path("logs/px4").glob(f"px4_{listed['id']:03d}_*.ulg"))
        files = [f for f in files if f.stat().st_size == listed["size"]]
        if not files:
            continue
        assert len(files) == 1
        cache = OUT/f"native_{listed['id']}.json"
        if cache.exists() and json.loads(cache.read_text()).get("script_sha256") == script_hash:
            cached = json.loads(cache.read_text())
            info, curves = cached["record"], cached["traces"]
        else:
            info, curves = parse_native(files[0], listed)
            cache.write_text(json.dumps(dict(script_sha256=script_hash, record=info, traces=curves), allow_nan=False)+"\n", encoding="utf-8", newline="\n")
        metadata.append(info)
        traces.extend(curves)
        print("Parsed", listed["id"], len(info["intervals"]), "armed segments", flush=True)
    rows = [r for m in metadata for r in m["intervals"]]
    match = associations(metadata, traces)
    ground = ground_records()
    ground_match = ground_associations(traces)
    pd.DataFrame(rows).to_csv(OUT/"armed_intervals.csv", index=False, lineterminator="\n")
    (OUT/"summary.json").write_text(json.dumps(dict(sources=metadata, associations=match, ground=ground,
        ground_associations=ground_match,
        received_ids=[x["id"] for x in metadata], missing_ids=sorted(set(range(109,120))-{x["id"] for x in metadata}),
        source_sha256=script_hash, method="Armed records on native boot clock; body tilt from quaternion, "
        "lateral rate norm, powered mask max motor command >0.20, servo rail abs(command)>=0.995. "
        "Command rail duration uses held samples with gaps capped at 50 ms. Motor command is not "
        "measured thrust; PWM log samples are distinct. Low-motion: neutral sticks <=0.1, tilt<=3 deg, "
        "rate<=10 deg/s, motor>0.2; this is not verified airborne hover. Associations use duration "
        "and trace agreement, not filename time alone. Same PX4 estimator is shared by Pi and ULog. "
        "Late fast trials have operator-confirmed continual hand/line contact; force unknown."),
        indent=2, allow_nan=False)+"\n", encoding="utf-8", newline="\n")
    draw(traces)
    print(pd.DataFrame(rows).to_string(index=False), flush=True)


if __name__ == "__main__":
    main()
