"""Reconcile recovered actual-flight sources and analyse tests, without vehicle access.

Stages write to out/flight_reanalysis_20261209; raw files remain unchanged.
Use --bags to audit every received MCAP and extract recent/CSV-missing source topics.
"""
from __future__ import annotations

import argparse
from collections import Counter, defaultdict
import csv
import hashlib
import json
from pathlib import Path
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "out/flight_reanalysis_20261209"
RECENT_SUFFIXES = (
    "20261128_192601", "20261128_193750", "20261129_154317", "20261129_160839",
    "20261129_161338", "20261129_161724", "20261129_163524", "20261129_163922",
    "20261129_164615", "20261129_164814", "20261203_184256", "20261204_170828",
    "20261204_172811", "20261205_010413", "20261205_011634")


def write_json(path, value):
    if path.is_symlink() or not path.resolve().is_relative_to(ROOT):
        raise ValueError(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes((json.dumps(value, ensure_ascii=False, indent=2) + "\n").encode())


def acquired():
    snapshot=OUT/'source_index_snapshot.json'
    if not snapshot.is_file():
        write_json(snapshot,json.loads((ROOT/'logs/analysis/pi_recovery_cache.json').read_bytes()))
    cache=json.loads(snapshot.read_bytes())
    for key, row in cache["local"].items():
        path = Path(row["path"])
        stat=path.stat();current=[stat.st_size,stat.st_mtime_ns,stat.st_ino]
        if path.is_symlink() or not path.resolve().is_relative_to(ROOT) or current != row["signature"]:
            raise ValueError("Changed acquired file " + key)
    return cache


def flattened(message, topic):
    result = {}
    header = getattr(message, "header", None)
    if header is not None:
        result["header_s"] = header.stamp.sec + header.stamp.nanosec * 1e-9
    for name in getattr(message, "__slots__", vars(message)):
        value = getattr(message, name)
        if isinstance(value, (bool, int, float, str, np.generic)):
            result[name] = value.item() if isinstance(value, np.generic) else value
        elif isinstance(value, (list, tuple, np.ndarray)) and len(value) <= 16:
            for index, scalar in enumerate(value):
                if isinstance(scalar, (bool, int, float, np.generic)):
                    result[f"{name}_{index}"] = scalar.item() if isinstance(scalar, np.generic) else scalar
    if topic == "/tvc/state":
        pose, twist = message.pose.pose, message.twist.twist
        for name, obj in (("position", pose.position), ("orientation", pose.orientation),
                          ("velocity", twist.linear), ("rate", twist.angular)):
            for axis in ("x", "y", "z", "w"):
                if hasattr(obj, axis):
                    result[name + "_" + axis] = getattr(obj, axis)
    return result


def scan_bags():
    from mcap.stream_reader import StreamReader
    from mcap.records import Schema, Channel, Message, Footer
    from mcap_ros2.decoder import DecoderFactory
    cache = acquired()
    rows = []
    bags = [(key, row) for key, row in cache["local"].items() if key.endswith(".mcap")]
    no_csv = {r["run"] for r in cache["source"]["runs"] if r["selected"] and r["reason"].startswith("unclassified")}
    for number, (key, source) in enumerate(sorted(bags), 1):
        run = key.split("/")[0]
        extract = any(run.endswith("_" + suffix) for suffix in RECENT_SUFFIXES) or run in no_csv
        folder = OUT / "bags" / run / Path(key).name
        folder.mkdir(parents=True, exist_ok=True)
        report = folder / "summary.json"
        if report.is_file():
            previous = json.loads(report.read_bytes())
            if previous.get("source_sha256") == source["sha256"] and (not extract or previous.get("extract_revision") == 2 and (folder / "topics.npz").is_file()):
                rows.append(previous)
                continue
        started = time.monotonic()
        path = Path(source["path"])
        schemas, channels, decoders = {}, {}, {}
        counts, decode_errors = Counter(), Counter()
        times, data = {}, defaultdict(lambda: defaultdict(list))
        factory = DecoderFactory()
        error, footer = None, False
        with path.open("rb") as stream:
            try:
                for record in StreamReader(stream, validate_crcs=True).records:
                    if isinstance(record, Schema):
                        schemas[record.id] = record
                    elif isinstance(record, Channel):
                        channels[record.id] = record
                    elif isinstance(record, Footer):
                        footer = True
                    elif isinstance(record, Message):
                        channel = channels[record.channel_id]
                        topic = channel.topic
                        counts[topic] += 1
                        bounds = times.setdefault(topic, [record.log_time, record.log_time])
                        bounds[0] = min(bounds[0], record.log_time)
                        bounds[1] = max(bounds[1], record.log_time)
                        wanted = topic.startswith("/tvc/") or any(s in topic for s in (
                            "vehicle_local_position", "vehicle_gps_position", "vehicle_status", "battery_status",
                            "vehicle_command", "failsafe_flags", "estimator_status_flags"))
                        if not extract or not wanted:
                            continue
                        try:
                            decoder = decoders.get(record.channel_id)
                            if decoder is None:
                                decoder = factory.decoder_for(channel.message_encoding, schemas[channel.schema_id])
                                decoders[record.channel_id] = decoder
                            if decoder is None:
                                raise ValueError("No schema decoder")
                            values = flattened(decoder(record.data), topic)
                            values["log_s"] = record.log_time * 1e-9
                            for name, value in values.items():
                                data[topic][name].append(value)
                        except Exception:
                            decode_errors[topic] += 1
            except Exception as exception:
                error = type(exception).__name__ + ": " + str(exception)[:220]
        final_magic = False
        if path.stat().st_size >= 8:
            with path.open("rb") as stream:
                stream.seek(-8, 2)
                final_magic = stream.read(8) == b"\x89MCAP0\r\n"
        topic_rows = {topic: dict(messages=count, first_log_ns=times[topic][0], last_log_ns=times[topic][1])
                      for topic, count in counts.items()}
        result = dict(run=run, path=str(path.relative_to(ROOT)), source_sha256=source["sha256"],
                      bytes=path.stat().st_size, extract_revision=2, extracted=extract,
                      crc_validation_enabled=True, footer_seen=footer, final_magic=final_magic,
                      stream_error=error, topic_summary=topic_rows, decode_errors=dict(decode_errors),
                      schema_names=sorted(s.name for s in schemas.values()), elapsed_s=time.monotonic()-started)
        if extract:
            arrays = {}
            for topic, fields in data.items():
                for field, values in fields.items():
                    arrays[topic + ":" + field] = np.asarray(values)
            np.savez_compressed(folder / "topics.npz", **arrays)
            result["extracted_topic_fields"] = {topic: sorted(fields) for topic, fields in data.items()}
        write_json(report, result)
        rows.append(result)
        print("BAG %d/%d %s %.1f s %s" % (number, len(bags), run, result["elapsed_s"], error or "OK"), flush=True)
        write_json(OUT / "bag_inventory.json", dict(records=rows, complete=len(rows)==len(bags)))
    write_json(OUT / "bag_inventory.json", dict(records=rows, complete=True))


def read_csv(path):
    fields = "t_s stamp_s armed offboard thrust_N height_m height_target_m climb_mps altitude_hold_active landing_active position_hold_state position_error_x_m position_error_y_m tilt_deg gimbal_inner_deg gimbal_outer_deg rate_x_dps rate_y_dps battery_V battery_A compute_s state_age_s dt_s sat_gimbal sat_thrust motor_a motor_b".split()
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.reader(line for line in stream if line.strip() and not line.lstrip().startswith("#"))
        header = next(reader, [])
        keys = [k for k in fields if k in header]
        ids = [header.index(k) for k in keys]
        rows, malformed = [], 0
        for row in reader:
            if len(row) != len(header):
                malformed += 1
                continue
            try:
                rows.append([float(row[j]) for j in ids])
            except ValueError:
                malformed += 1
    array = np.asarray(rows, dtype=float).reshape((-1, len(keys))) if keys else np.empty((0, 0))
    return {k: array[:, j] for j, k in enumerate(keys)}, header, malformed


def finite_stat(values, which="max"):
    values = np.asarray(values)
    values = values[np.isfinite(values)]
    if not len(values):
        return None
    return float(getattr(np, which)(values))


def census():
    import yaml
    import labmeeting_flights_20261209 as old
    cache = acquired()
    records, intervals = [], []
    for number, source in enumerate(cache["source"]["runs"], 1):
        name = source["run"]
        record = dict(source)
        record["files_in_verified_snapshot"] = sum(key.startswith(name + "/") for key in cache["local"])
        if not source["selected"]:
            record["analysis_disposition"] = "excluded acquisition: " + source["reason"]
            records.append(record)
            continue
        refs = {key[len(name)+1:]: value for key, value in cache["local"].items() if key.startswith(name + "/")}
        metadata = {}
        if "run.txt" in refs:
            for line in Path(refs["run.txt"]["path"]).read_text().splitlines():
                key, sep, value = line.partition(":")
                if sep:
                    metadata[key.strip()] = value.strip()
        record["manifest"] = metadata
        settings = {}
        for filename, ref in refs.items():
            if filename.startswith("settings/") and filename.endswith(".yaml") and not Path(filename).name.startswith("._"):
                settings[Path(filename).stem] = yaml.safe_load(Path(ref["path"]).read_text())
        record["settings"] = settings
        csv_ref = refs.get("controller.csv")
        if csv_ref is None:
            record["analysis_disposition"] = "CSV missing; bag prefix audited/extracted, physical scope unclassified"
            records.append(record)
            continue
        c, header, malformed = read_csv(Path(csv_ref["path"]))
        record.update(csv_columns=header, parsed_rows=len(next(iter(c.values()), [])), malformed_csv_rows=malformed,
                      csv_sha256=csv_ref["sha256"], csv_path=str(Path(csv_ref["path"]).relative_to(ROOT)))
        if "armed" not in c:
            record["analysis_disposition"] = "missing armed channel; retain as unclassified"
            records.append(record)
            continue
        historical_support = any(word in name.lower() for word in ("hang", "held", "strapped", "tilt_armed", "lean_r2", "lean_r3"))
        recent = any(name.endswith("_"+suffix) for suffix in RECENT_SUFFIXES)
        record["analysis_disposition"] = ("recent flight/attempt cohort; test-level analysis" if recent else
             "documented support/test name; historical context only" if historical_support else
             "historical armed record; census/context, no automatic free-flight claim")
        record["nonincreasing_source_times"] = int(np.sum(np.diff(c.get("t_s", [])) <= 0))
        record["arm_intervals"] = 0
        for index, b in enumerate(old.blocks(c["armed"] == 1), 1):
            record["arm_intervals"] += 1
            t = c.get("t_s", np.arange(len(c["armed"])))
            powered = c.get("thrust_N", np.zeros(len(t)))[b] > 5
            active = b[powered]
            row = dict(run=name, index=index, controller=metadata.get("attitude_controller", "historical/unspecified"),
                       gains=metadata.get("gains"), disposition=record["analysis_disposition"],
                       start_t_s=float(t[b[0]]), end_t_s=float(t[b[-1]]),
                       observed_armed_s=float(t[b[-1]]-t[b[0]]), powered_samples=int(powered.sum()),
                       max_source_gap_s=finite_stat(np.diff(t[b])),
                       start_stamp_s=float(c["stamp_s"][b[0]]) if "stamp_s" in c else None,
                       end_stamp_s=float(c["stamp_s"][b[-1]]) if "stamp_s" in c else None)
            for field in ("tilt_deg", "battery_A", "compute_s", "state_age_s", "height_m", "thrust_N"):
                row["max_"+field] = finite_stat(c[field][b]) if field in c else None
            row["min_battery_V"] = finite_stat(c["battery_V"][b], "min") if "battery_V" in c else None
            row["max_abs_inner_command_deg"] = finite_stat(np.abs(c["gimbal_inner_deg"][active])) if "gimbal_inner_deg" in c else None
            row["max_abs_outer_command_deg"] = finite_stat(np.abs(c["gimbal_outer_deg"][active])) if "gimbal_outer_deg" in c else None
            intervals.append(row)
        records.append(record)
        print("CSV %d %s %d arms" % (number, name, record["arm_intervals"]), flush=True)
    write_json(OUT / "record_census.json", dict(scope="Every one of the 107 source run folders accounted for; ARM/supported/unknown records are not all free flights.",
               records=records, arm_intervals=intervals))
    keys = sorted(set().union(*(r.keys() for r in intervals)))
    with (OUT / "all_arm_intervals.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=keys, lineterminator="\n")
        writer.writeheader(); writer.writerows(intervals)


def load_recent():
    import labmeeting_flights_20261209 as old
    old.SOURCE_INDEX=acquired()['local']
    result = {}
    for suffix in RECENT_SUFFIXES:
        result[suffix] = old.load(suffix)
    for suffix, expected in (("20261129_161338", .42882897563422223), ("20261129_163922", .45746946775075137)):
        c = result[suffix]["c"]; b = old.get_test(result[suffix], "square_4m")
        assert abs(old.rms(c["xy_error"][b])-expected) < 1e-9
    return result


def land_events(runs):
    import labmeeting_flights_20261209 as old
    rows = []
    for run in runs.values():
        c = run["c"]; t = c["t_s"]
        for b in old.blocks((c["landing_active"] == 1) & (c["armed"] == 1)):
            k = b[0]
            row = dict(run=run["suffix"], controller=run["method"], gains=run["gains"],
                       entry_t_s=float(t[k]), observed_s=float(t[b[-1]]-t[k]),
                       initial_xy_error_m=float(c["xy_error"][k]), initial_height_m=float(c["height_m"][k]),
                       initial_climb_mps=float(c["climb_mps"][k]),
                       gps_state_at_entry=int(c["position_hold_state"][k]),
                       gps_active_first_3s=bool(np.all(c["position_hold_state"][b[t[b]-t[k]<=3]]==3)))
            if row["observed_s"] >= 3:
                first = b[t[b]-t[k] <= 3.05]
                gap = float(np.max(np.diff(t[first])))
                row["max_gap_first_3s_s"] = gap
                if gap <= .05:
                    grid = t[k] + np.linspace(0, 3, 301)
                    x, y = [np.interp(grid, t[b], c[field][b]) for field in ("x_m", "y_m")]
                    row.update(motion_first_3s_m=float(np.hypot(x[-1]-x[0], y[-1]-y[0])),
                               max_xy_error_first_3s_m=float(np.max(np.interp(grid, t[b], c["xy_error"][b]))),
                               max_tilt_first_3s_deg=float(np.max(np.interp(grid, t[b], c["tilt_deg"][b]))))
            rows.append(row)
    return rows


def plot_recovered(runs):
    import matplotlib.pyplot as plt
    import labmeeting_flights_20261209 as old
    old.OUT = OUT / "figures"; old.OUT.mkdir(exist_ok=True); old.style()
    metrics = {}
    # Four newly identified PI flights; initial state and manual interventions are retained.
    fig, axes = plt.subplots(3, 4, figsize=(7.2, 5.3))
    latest = [(runs["20261205_010413"], 0)] + [(runs["20261205_011634"], i) for i in range(3)]
    latest_rows = []
    for j, (run, index) in enumerate(latest):
        c = run["c"]; b = old.arm_blocks(c)[index]; t = c["t_s"][b]-c["t_s"][b[0]]
        referenced = ((c["altitude_hold_active"][b]==1) | (c["landing_active"][b]==1)) & (c['phase'][b]>=2) & (c['phase'][b]<=4)
        axes[0,j].plot(t, np.where(referenced,c["height_m"][b],np.nan), color=old.INNER)
        axes[0,j].plot(t, np.where(c["altitude_hold_active"][b]==1, c["height_target_m"][b], np.nan), "--", color=old.CONTEXT)
        axes[1,j].plot(t, c["xy_error"][b], color=old.COLOR["pi"])
        axes[2,j].plot(t, c["tilt_deg"][b], color=old.COLOR["pi"])
        for row in range(3):
            axes[row,j].set_xlabel("Time from ARM (s)"); axes[row,j].set_xlim(0,t[-1])
            old.panel(axes[row,j], "ABCDEFGHIJKL"[row*4+j], "PI flight %d"%(j+1) if row==0 else ("Position error" if row==1 else "Body tilt"))
        latest_rows.append(dict(run=run["suffix"], arm=index+1, duration_s=float(t[-1]),
             max_xy_error_m=float(np.nanmax(c["xy_error"][b])), max_tilt_deg=float(np.nanmax(c["tilt_deg"][b])),
             min_battery_V=float(np.min(c["battery_V"][b]))))
    for row, label in enumerate(("Estimated height / target (m)","Estimated XY error (m)","Tilt from vertical (deg)")):
        axes[row,0].set_ylabel(label)
    old.save(fig,"fig17_dec05_pi_four_flights","Team, 2026. Dec 5 01:04/01:16/01:18/01:19; Pi CSV, PI fast_plus confirmed by run manifests. Height shown only during ALT/LAND, avoiding joins to the manual-mode height field; applied target dashed. Different inputs/initial states, not four matched repetitions. Height and XY are PX4 estimates.",bottom=.15)
    metrics["dec05_four_flights"] = latest_rows
    lands = land_events(runs); metrics["all_land_episodes"] = lands
    fig, axes = plt.subplots(1, 3, figsize=(7.2, 2.8))
    scored = [r for r in lands if "motion_first_3s_m" in r and r['gps_active_first_3s']]
    for j, (key, label) in enumerate((("initial_xy_error_m","XY error at entry (m)"),("motion_first_3s_m","Motion over first 3 s (m)"),("max_tilt_first_3s_deg","Maximum tilt over 3 s (deg)"))):
        for n,row in enumerate(scored):
            axes[j].scatter(n,row[key],s=16,color=old.COLOR[row["controller"]],marker="s" if row["run"].startswith("20261205") else "o")
        axes[j].set_ylabel(label);axes[j].set_xlabel("Chronological observed LAND episode")
        old.panel(axes[j],"ABC"[j],("Starting state","Early displacement","Attitude excursion")[j])
    old.save(fig,"fig18_land_fixed_horizon_all","Team, 2026. Pi-covered LAND episodes after Nov 18 with GPS correction active over the first 3 s, observation gaps <=50 ms; all other episodes retained in the metrics inventory. Squares: Dec 5 PI. Black PI, crimson PI+ESO, blue LQR+ESO. Different entry states preclude assigning drift differences to controller choice.",bottom=.24)
    # Command input matching includes the newly received, often unsettled Dec 5 references.
    height_rows = [row for _,_,_,row in old.height_events(runs)]
    metrics["all_height_steps"] = height_rows
    fig, axes = plt.subplots(1, 3, figsize=(7.2, 2.8))
    for row in height_rows:
        if "fixed_3s_height_rms_m" not in row: continue
        color = old.COLOR[row["controller"]]
        marker = "s" if row["run"].startswith("20261205") else "o"
        axes[0].scatter(row["to_m"]-row["from_m"],row["initial_error_to_old_target_m"],color=color,marker=marker,s=14)
        axes[1].scatter(row["initial_error_to_old_target_m"],row["fixed_3s_height_rms_m"],color=color,marker=marker,s=14)
        axes[2].scatter(row["fixed_3s_height_rms_m"],row["peak_abs_climb_first_3s_mps"],color=color,marker=marker,s=14)
    axes[0].set(xlabel="Target change (m)",ylabel="Initial error to old target (m)")
    axes[1].set(xlabel="Initial error to old target (m)",ylabel="Height-error RMS over 3 s (m)")
    axes[2].set(xlabel="Height-error RMS over 3 s (m)",ylabel="Peak climb magnitude (m/s)")
    for ax,letter,title in zip(axes,"ABC",("Input and initial state","Error is condition dependent","Transient effort")):old.panel(ax,letter,title)
    old.save(fig,"fig19_height_test_initial_states","Team, 2026. All qualifying height changes in 15 recent Pi launches, first 3 s only, source gaps <=50 ms. Squares: recovered Dec 5 PI. Large pre-existing height error makes several changes unsuitable as matched step-response repetitions; no pooled controller ranking is inferred.",bottom=.24)
    timing=[]; fig, axes=plt.subplots(1,3,figsize=(7.2,2.8))
    for key,run in runs.items():
        c=run["c"];mask=c["armed"]==1
        if not mask.any():continue
        for j,field in enumerate(("compute_s","state_age_s","dt_s")):
            values=c[field][mask]*1000;values=values[np.isfinite(values)]
            if not len(values):continue
            values=np.sort(values);axes[j].plot(values,np.arange(1,len(values)+1)/len(values),color=old.COLOR[run["method"]],alpha=.6,lw=.7)
            timing.append(dict(run=key,controller=run["method"],field=field,min_ms=float(values[0]),negative_samples=int(np.sum(values<0)),p50_ms=float(np.median(values)),p95_ms=float(np.percentile(values,95)),p99_ms=float(np.percentile(values,99)),max_ms=float(values[-1])))
    for ax,letter,title in zip(axes,"ABC",("Controller computation","Reported state age","Control-step interval")):
        ax.set(xlabel="Reported interval (ms)",ylabel="Cumulative fraction");old.panel(ax,letter,title)
    old.save(fig,"fig20_timing_all_recent","Team, 2026. Armed samples in all 15 recent launch CSVs. Reported compute, state age and control-step intervals are distinct; none measures loaded servo motion. Black PI, crimson PI+ESO, blue LQR+ESO. Whole-run timing describes implementation load, not a controlled performance experiment.",bottom=.24)
    metrics["timing"] = timing
    write_json(OUT/"recent_metrics.json",old.clean(metrics))
    plot_alt_enable(runs)
    return metrics


def plot_alt_enable(runs):
    import matplotlib.pyplot as plt
    import labmeeting_flights_20261209 as old
    rows=[];fig,axes=plt.subplots(2,2,figsize=(7.2,4.4))
    for key in ("20261204_170828","20261205_010413","20261205_011634"):
        run=runs[key];c=run["c"];t=c["t_s"]
        active=(c["armed"]==1)&(c["offboard"]==1)&(c["altitude_hold_active"]==1)&(c["landing_active"]!=1)
        for b in old.blocks(active):
            k=b[0]
            if abs(c["height_target_m"][k]-.8)>.01:continue
            end=b[np.flatnonzero(np.isclose(c["height_target_m"][b],.8))]
            # Stop at the first changed reference or authority interruption.
            changed=np.flatnonzero(~np.isclose(c["height_target_m"][b],.8))
            if len(changed):end=b[:changed[0]]
            if not len(end):continue
            first=end[t[end]-t[k]<=3]
            if len(first)<2:continue
            tt=t[first]-t[k];gap=float(np.max(np.diff(t[first])))
            # Draw observed pairs only. Missing brackets are not connected.
            hh=c["height_m"][first]-.8;rr=c["body_rate"][first]
            hh=np.where(np.r_[False,np.diff(tt)>.05],np.nan,hh)
            rr=np.where(np.r_[False,np.diff(tt)>.05],np.nan,rr)
            style="--" if key.startswith("20261204") else "-"
            axes[0,0].plot(tt,hh,color="black",ls=style,alpha=.6,lw=.8)
            axes[0,1].plot(tt,rr,color="black",ls=style,alpha=.6,lw=.8)
            row=dict(run=key,entry_t_s=float(t[k]),initial_height_m=float(c["height_m"][k]),
                     initial_climb_mps=float(c["climb_mps"][k]),initial_tilt_deg=float(c["tilt_deg"][k]),
                     observed_constant_target_s=float(t[end[-1]]-t[k]),max_gap_first_3s_s=gap,
                     independent_repeat=False)
            if row["observed_constant_target_s"]>=3 and gap<=.05:
                grid=t[k]+np.linspace(0,3,301)
                h=np.interp(grid,t[end],c["height_m"][end])
                row["height_rms_first_3s_m"]=old.time_rms(grid,h-.8)
                axes[1,0].scatter(row["initial_height_m"],row["height_rms_first_3s_m"],color="black",marker="s" if key.startswith("20261205") else "o",s=18)
                rate=np.interp(grid,t[end],c["body_rate"][end])
                row["body_rate_rss_rms_first_3s_dps"]=old.time_rms(grid,rate)
                axes[1,1].scatter(row["initial_tilt_deg"],row["body_rate_rss_rms_first_3s_dps"],color="black",marker="s" if key.startswith("20261205") else "o",s=18)
            rows.append(row)
    axes[0,0].set(xlabel="Time after ALT ON (s)",ylabel="Height minus 0.8 m target (m)",xlim=(0,3))
    axes[0,1].set(xlabel="Time after ALT ON (s)",ylabel="Lateral body-rate magnitude (deg/s)",xlim=(0,3))
    axes[1,0].set(xlabel="Height at entry (m)",ylabel="Height-error RMS over 3 s (m)")
    axes[1,1].set(xlabel="Tilt at entry (deg)",ylabel="Body-rate RMS over 3 s (deg/s)")
    for ax,letter,title in zip(axes.flat,"ABCD",("Same nominal height request","Attitude response","Initial-height dependence","Initial-attitude dependence")):old.panel(ax,letter,title)
    old.save(fig,"fig23_pi_same_08m_command","Team, 2026. Every PI fast_plus ALT-ON episode starting at a 0.8 m reference in Dec 4/5 Pi CSVs. Dashes/circles: Dec 4; solid/squares: Dec 5. All observed prefixes shown, interrupted episodes retained; lower panels require 3 s with <=50 ms gaps. Repeated enables in one ARM are not independent flights. Initial states and inner limit differ.",bottom=.18)
    write_json(OUT/"pi_alt_enable_08m.json",old.clean(rows))


def native_audit():
    from pyulog import ULog
    import hashlib
    import matplotlib.pyplot as plt
    import labmeeting_flights_20261209 as old
    old.style()
    rows = []
    sources = [p for p in (ROOT/"logs/px4").glob("*.ulg") if not p.is_symlink()]
    sources += [p for p in (ROOT/"logs/px4/recovery_20261209").glob("*.ulg") if not p.is_symlink()]
    sources += [p for p in (ROOT/"logs/px4/recovered_backup_20261209").glob("*.ulg") if not p.is_symlink()]
    snapshot=OUT/'native_source_snapshot.json'
    if snapshot.is_file():
        pinned=json.loads(snapshot.read_bytes())
        sources=[ROOT/row['path'] for row in pinned]
    else:
        pinned=[dict(path=str(p.relative_to(ROOT)),bytes=p.stat().st_size,
                     sha256=hashlib.sha256(p.read_bytes()).hexdigest())for p in sorted(sources)]
        write_json(snapshot,pinned)
    expected={row['path']:row for row in pinned}
    for path in sorted(sources):
        u = ULog(str(path),["vehicle_status","vehicle_attitude","vehicle_local_position","vehicle_gps_position","vehicle_command","input_rc","actuator_outputs","battery_status"])
        topics = {d.name:d.data for d in u.data_list if d.name != "actuator_outputs"}
        s=topics.get("vehicle_status");p=topics.get("vehicle_local_position");g=topics.get("vehicle_gps_position")
        row=dict(path=str(path.relative_to(ROOT)),bytes=path.stat().st_size,
                 sha256=hashlib.sha256(path.read_bytes()).hexdigest(),corrupt=bool(u.file_corruption),logger_dropouts=len(u.dropouts),arms=[])
        assert row['sha256']==expected[row['path']]['sha256'] and row['bytes']==expected[row['path']]['bytes']
        gps_offset=None
        if g is not None:
            valid=g["time_utc_usec"]>1_500_000_000_000_000
            if valid.any():gps_offset=float(np.median((g["time_utc_usec"][valid].astype(float)-g["timestamp"][valid].astype(float))/1e6))
        if s is not None:
            for b in old.blocks(s["arming_state"]==2):
                start=float(s["armed_time"][b[0]] or s["timestamp"][b[0]])*1e-6
                next_index=min(b[-1]+1,len(s["timestamp"])-1)
                end=float(s["timestamp"][next_index])*1e-6
                arm=dict(start_boot_s=start,end_boot_s=end,observed_s=end-start,
                         arm_utc_s=gps_offset+start if gps_offset is not None else None)
                if p is not None:
                    mask=(p["timestamp"]*1e-6>=start)&(p["timestamp"]*1e-6<=end)
                    if mask.any():
                        arm["max_horizontal_speed_mps"]=float(np.max(np.hypot(p["vx"][mask],p["vy"][mask])))
                        arm["reset_counters"]={key:np.unique(p[key][mask]).tolist() for key in p if "reset_counter" in key}
                row["arms"].append(arm)
        rows.append(row)
        if path.name != "px4_008_20261204_083432.ulg":
            continue
        start,end=row["arms"][0]["start_boot_s"],row["arms"][0]["end_boot_s"]
        a=topics["vehicle_attitude"];c=topics["vehicle_command"];rc=topics["input_rc"]
        q=[a[f"q[{i}]"] for i in range(4)]
        tilt=np.degrees(np.arccos(np.clip(1-2*(q[1]**2+q[2]**2),-1,1)))
        output=next(d.data for d in u.data_list if d.name=="actuator_outputs" and d.multi_id==1)
        forced=np.flatnonzero((c["command"]==400)&(c["param1"]==0)&(c["param2"]==21196))
        force_t=float(c["timestamp"][forced[0]])*1e-6-start
        cross=float(a["timestamp"][np.flatnonzero(tilt>45)[0]])*1e-6-start
        gps_speed=np.hypot(g["vel_n_m_s"],g["vel_e_m_s"])
        fig,axes=plt.subplots(2,3,figsize=(7.2,4.7))
        axes[0,0].plot(a["timestamp"]*1e-6-start,tilt,color=old.COLOR["pi_eso"])
        axes[0,0].axhline(45,color=old.CONTEXT,ls="--");axes[0,0].set_ylabel("Body tilt (deg)")
        axes[0,1].plot(p["timestamp"]*1e-6-start,np.hypot(p["x"]-p["x"][0],p["y"]-p["y"][0]),color=old.COLOR["pi_eso"])
        axes[0,1].set_ylabel("Local XY motion from start (m)")
        axes[0,2].plot(p["timestamp"]*1e-6-start,np.hypot(p["vx"],p["vy"]),color=old.COLOR["pi_eso"],label="Local estimate")
        axes[0,2].plot(g["timestamp"]*1e-6-start,gps_speed,color="black",ls="--",label="GNSS velocity")
        axes[0,2].set_ylabel("Horizontal speed (m/s)");axes[0,2].legend(fontsize=5)
        for index,color,label in ((4,old.INNER,"Inner"),(5,old.OUTER,"Outer")):
            axes[1,0].plot(output["timestamp"]*1e-6-start,output[f"output[{index}]"],color=color,label=label)
        axes[1,0].set_ylabel("Gimbal output PWM (us)");axes[1,0].legend(fontsize=5)
        for index,color,label in ((0,old.COLOR["pi_eso"],"Motor A"),(1,"black","Motor B")):
            axes[1,1].plot(output["timestamp"]*1e-6-start,output[f"output[{index}]"],color=color,label=label)
        axes[1,1].set_ylabel("Motor output PWM (us)");axes[1,1].legend(fontsize=5)
        battery=topics.get("battery_status")
        if battery is not None:axes[1,2].plot(battery["timestamp"]*1e-6-start,battery["voltage_v"],color=old.COLOR["pi_eso"])
        axes[1,2].set_ylabel("Battery voltage (V)")
        for ax,letter,title in zip(axes.flat,"ABCDEF",("Tilt-stop threshold","No position reset","Velocity evidence","Inner output reaches limit","Motor PWM surge and idle","Loaded voltage")):
            ax.axvline(force_t,color="black",ls=":",lw=.7);ax.set_xlim(0,14);ax.set_xlabel("Time from ARM (s)");old.panel(ax,letter,title)
        old.OUT=OUT/"figures";old.OUT.mkdir(exist_ok=True);old.style()
        old.save(fig,"fig21_dec04_crash_native","Team, 2026. ULog recovery ID 008, Dec 4 17:34:18; native PX4 attitude, local position, GNSS, AUX PWM and battery. Dotted: Pi forced DISARM, 45 ms after tilt first exceeds 45 deg; RC kill unchanged in this record. Data after DISARM are retained. PWM is delivered command, not measured motor thrust or ring angle. State/GNSS evidence is not independent ground truth.",bottom=.16)
        row["crash_sequence"]=dict(tilt_first_45_s=cross,forced_disarm_s=force_t,
            threshold_to_command_ms=(force_t-cross)*1000,rc_kill_channel_values=np.unique(rc["values[5]"]).tolist(),
            max_tilt_while_armed_deg=float(np.max(tilt[(a["timestamp"]*1e-6>=start)&(a["timestamp"]*1e-6<=end)])),
            max_gnss_horizontal_speed_while_armed_mps=float(np.max(gps_speed[(g["timestamp"]*1e-6>=start)&(g["timestamp"]*1e-6<=end)])),
            gps_eph_range_m=[float(np.min(g["eph"])),float(np.max(g["eph"]))])
        out_t=output['timestamp']*1e-6-start
        idle=np.flatnonzero((out_t>10)&(output['output[0]']<=1080))
        stopped=np.flatnonzero((out_t>10)&(output['output[0]']<=1000))
        row['crash_sequence'].update(first_late_idle_pwm_sample_s=float(out_t[idle[0]]),
                    first_late_stopped_pwm_sample_s=float(out_t[stopped[0]]),
                    pwm_timing_note='Output logging is about 10 Hz; first observed PWM samples do not identify exact actuator latency.')
    write_json(OUT/"native_inventory.json",dict(records=rows))


def plot_lqr_interruptions():
    from pyulog import ULog
    import matplotlib.pyplot as plt
    import labmeeting_flights_20261209 as old
    old.OUT=OUT/"figures";old.style()
    fig,axes=plt.subplots(2,5,figsize=(7.2,4.0));rows=[]
    for j,path in enumerate(sorted((ROOT/"logs/px4/recovery_20261209").glob("px4_13[3-7]_*.ulg"))):
        u=ULog(str(path),["vehicle_status","vehicle_attitude","actuator_outputs","failsafe_flags"])
        s=next(d.data for d in u.data_list if d.name=="vehicle_status")
        a=next(d.data for d in u.data_list if d.name=="vehicle_attitude")
        o=next(d.data for d in u.data_list if d.name=="actuator_outputs" and d.multi_id==1)
        f=next(d.data for d in u.data_list if d.name=="failsafe_flags")
        start=float(s["armed_time"][s["arming_state"]==2][0])*1e-6
        st=s["timestamp"]*1e-6-start;ix=np.flatnonzero((s["nav_state"]==4)&(st>=0))
        first=float(s['nav_state_timestamp'][ix[0]])*1e-6-start
        next_mode=np.flatnonzero((np.arange(len(st))>ix[-1])&(s['nav_state']!=4))
        last=float(s['nav_state_timestamp'][next_mode[0]])*1e-6-start if len(next_mode) else float(st[ix[-1]])
        tilt=np.degrees(np.arccos(np.clip(1-2*(a['q[1]']**2+a['q[2]']**2),-1,1)))
        for k,color in ((0,old.COLOR["pi_eso"]),(1,"black")):
            axes[0,j].plot(o["timestamp"]*1e-6-start,o[f"output[{k}]"],color=color,lw=.7)
        axes[1,j].plot(a["timestamp"]*1e-6-start,tilt,color=old.COLOR["lqr_eso"])
        for axis in axes[:,j]:
            axis.axvspan(first,last,color=old.CONTEXT,alpha=.3);axis.set_xlabel("Time from ARM (s)");axis.set_xlim(0,float(st[-1]))
        axes[0,j].set_ylim(950,2050);axes[1,j].set_ylim(0,15)
        old.panel(axes[0,j],"ABCDE"[j],"Attempt %d"%(j+1));old.panel(axes[1,j],"FGHIJ"[j],"Body tilt")
        before=(a["timestamp"]*1e-6-start>=0)&(a["timestamp"]*1e-6-start<first)
        rows.append(dict(path=str(path.relative_to(ROOT)),first_hold_from_arm_s=first,
                    observed_hold_span_s=last-first,battery_low_remaining_time=bool(f["battery_low_remaining_time"].any()),
                    max_tilt_before_hold_deg=float(np.max(tilt[before]))))
    axes[0,0].set_ylabel("Motor output PWM (us)");axes[1,0].set_ylabel("Tilt from vertical (deg)")
    old.save(fig,"fig22_lqr_five_interrupted_attempts","Team, 2026. Nov 29 five short LQR+ESO attempts, historical U153-157/current U133-137. Native PX4 mode, PWM and attitude; grey: navigation state 4 (Hold), entered from Offboard state 14, with battery-low-remaining-time flags. These intervals lose the candidate controller's flight authority and cannot count as uninterrupted controller-performance trials.",bottom=.22)
    write_json(OUT/"lqr_interruptions.json",rows)


def reconcile_ground():
    import labmeeting_flights_20261209 as old
    native=json.loads((OUT/"native_inventory.json").read_bytes())["records"]
    census_rows=json.loads((OUT/"record_census.json").read_bytes())["arm_intervals"]
    native_arms=[dict(arm,path=row["path"]) for row in native for arm in row["arms"] if arm["arm_utc_s"] is not None]
    rows=[]
    for folder in sorted((ROOT/"logs/ground").glob("2026*_flight")):
        stamp=folder.name[:15]
        if not "20261118"<=stamp[:8]<= "20261208":continue
        g=old.load_ground(stamp);b=np.flatnonzero(g["armed"])
        if not len(b):continue
        source_start=float(g["vehicle_time"][b[0]]);source_end=float(g["vehicle_time"][b[-1]])
        row=dict(ground_record=stamp,ground_arm_source_s=source_start,ground_last_armed_source_s=source_end)
        candidates=sorted((abs(r["start_stamp_s"]-source_start),i,r) for i,r in enumerate(census_rows) if r["start_stamp_s"] is not None)
        delta,_,match=candidates[0]
        if delta<.2:
            row.update(csv_run=match["run"],csv_arm_start_offset_s=delta,controller=match["controller"],gains=match["gains"],
                       csv_end_margin_s=match["end_stamp_s"]-source_end,csv_covers_end=match["end_stamp_s"]>=source_end-.2)
            bag=OUT/"bags"/match["run"]/'bag_0.mcap/topics.npz'
            if bag.is_file():
                with np.load(bag) as topics:
                    key='/tvc/debug:header_s'
                    if key in topics:row['bag_debug_end_margin_s']=float(topics[key][-1])-source_end
        else:
            row.update(csv_run=None,controller="inferred pi_eso" if stamp=="20261204_173418" else "excluded motor-disabled bench or unclassified")
        time_start=float(g["t"][b[0]])
        if native_arms:
            distance,_,n=min((abs(r["arm_utc_s"]-time_start),i,r) for i,r in enumerate(native_arms))
            if distance<2:
                row.update(native_ulog=n["path"],native_gnss_arm_time_offset_s=distance)
        rows.append(row)
    write_json(OUT/"source_coverage_by_ground_record.json",dict(records=rows,
            note="Pi linkage uses shared source stamps; ULog linkage uses decoded GNSS UTC, not filenames. Ground wall clock offsets and estimator truth remain distinct."))


def command_gap_audit(runs):
    from pyulog import ULog
    import matplotlib.pyplot as plt
    import labmeeting_flights_20261209 as old
    old.OUT=OUT/"figures";old.style()
    fig,axes=plt.subplots(2,3,figsize=(7.2,4.7));rows=[]
    for j,suffix in enumerate(("20261129_164814","20261204_172811")):
        run=runs[suffix];c=run["c"];i=int(np.argmax(np.diff(c["stamp_s"])));lo,hi=c["stamp_s"][i:i+2]
        path=OUT/"bags"/run["run_name"]/'bag_0.mcap/topics.npz'
        with np.load(path) as bag:
            result=dict(run=suffix,csv_source_gap_s=float(hi-lo),recorded_dt_after_gap_s=float(c['dt_s'][i+1]),
                compute_before_after_s=c['compute_s'][i:i+2].tolist(),
                state_age_before_after_s=c['state_age_s'][i:i+2].tolist(),streams={})
            for n,topic in enumerate(("/tvc/command","/tvc/debug","/tvc/state")):
                header=bag[topic+':header_s'];received=bag[topic+':log_s']
                mask=(header>lo-.15)&(header<hi+.15);indices=np.flatnonzero(mask)
                result['streams'][topic]=dict(samples_in_gap=int(np.sum((header>lo+.03)&(header<hi-.03))),
                    max_header_gap_s=float(np.max(np.diff(header[indices]))),
                    max_receive_gap_s=float(np.max(np.diff(received[indices]))))
                if topic!='/tvc/debug':
                    axes[0,j].plot(header[mask]-lo,np.full(mask.sum(),0 if topic=='/tvc/command' else 1),'|',
                                   color=old.COLOR['pi_eso'] if topic=='/tvc/command' else 'black',ms=7)
            native_path=(ROOT/'logs/px4/recovered_backup_20261209/px4_161_20261129_074954.ulg' if j==0 else
                         ROOT/'logs/px4/recovery_20261209/px4_005_20261204_083130.ulg')
            native=ULog(str(native_path),['vehicle_local_position','actuator_outputs','vehicle_status'])
            position=next(d.data for d in native.data_list if d.name=='vehicle_local_position')
            outputs=next(d.data for d in native.data_list if d.name=='actuator_outputs' and d.multi_id==1)
            status=next(d.data for d in native.data_list if d.name=='vehicle_status')
            topic='/fmu/out/vehicle_local_position_v1';receive=bag[topic+':log_s']
            endpoints=[np.flatnonzero(receive<lo+.001)[-1],np.flatnonzero(receive>hi-.001)[0]]
            native_times=[]
            for endpoint in endpoints:
                error=np.zeros(len(position['timestamp']))
                for field in ('x','y','z','vx','vy','vz'):
                    error+=(position[field].astype(float)-bag[topic+':'+field][endpoint])**2
                native_times.append(float(position['timestamp'][np.argmin(error)])*1e-6)
            core=(outputs['timestamp']*1e-6>native_times[0]+.05)&(outputs['timestamp']*1e-6<native_times[1]-.05)
            nearby=(status['timestamp']*1e-6>native_times[0]-.6)&(status['timestamp']*1e-6<native_times[1]+.6)
            result['native_output_hold']=dict(path=str(native_path.relative_to(ROOT)),
                association='Closest recorded local-position/velocity fingerprint on each side; core excludes 50 ms at both ends',
                matched_bounds_boot_s=native_times,output_samples=int(core.sum()),
                observed_pwm_values={str(channel):np.unique(outputs[f'output[{channel}]'][core]).tolist() for channel in (0,1,4,5)},
                nearby_nav_states=np.unique(status['nav_state'][nearby]).tolist())
            axes[0,j].set(yticks=[0,1],yticklabels=['Command','State'],xlabel='Time around command gap (s)',xlim=(-.15,float(hi-lo)+.15),ylim=(-.5,1.5))
            window=np.flatnonzero((c['stamp_s']>lo-.15)&(c['stamp_s']<hi+.15))
            actual=np.r_[np.nan,np.diff(c['stamp_s'])]*1000
            axes[1,j].vlines(c['stamp_s'][window]-lo,0,actual[window],color='black',lw=.7)
            axes[1,j].plot(c['stamp_s'][window]-lo,actual[window],color='black',marker='o',ms=3,ls='none',label='Source interval')
            axes[1,j].plot(c['stamp_s'][window]-lo,c['dt_s'][window]*1000,color=old.COLOR['pi_eso'],marker='s',ms=3,ls='none',label='Logged control dt')
            axes[1,j].set(xlabel='Time around command gap (s)',ylabel='Step interval (ms)',xlim=(-.15,float(hi-lo)+.15))
            if j==0:axes[1,j].legend(fontsize=5)
            if j==0:
                event=next((k,b,row)for _,k,b,row in old.height_events({suffix:run}) if abs(row['from_m']-1)<.01 and abs(row['to_m']-1.5)<.01)
                k,b,row=event;t0=c['stamp_s'][k];grid=t0+np.linspace(0,3,301)
                ref=c['z_m'][k]-c['height_m'][k]
                selected=b[c['stamp_s'][b]<=t0+3]
                assert np.max(np.abs((c['z_m'][selected]-c['height_m'][selected])-ref))<1e-5
                state_t=bag['/tvc/state:header_s'];state_z=bag['/tvc/state:position_z']
                height=old.interpolate_observed(grid,state_t,state_z)-ref
                assert np.isfinite(height).all()
                # The recorder contains the same odometry input as the CSV on both sides.
                agreement=np.interp(c['stamp_s'][selected],state_t,state_z)-c['z_m'][selected]
                assert np.max(np.abs(agreement))<1e-4
                recovered=old.time_rms(grid,height-1.5)
                result['recovered_height_test']=dict(from_m=1.,to_m=1.5,entry_t_s=row['entry_t_s'],
                     initial_height_m=row['initial_height_m'],reference_offset_m=float(ref),
                     height_rms_first_3s_m=recovered,max_bag_csv_z_disagreement_m=float(np.max(np.abs(agreement))),
                     measurement='Continuous independently recorded /tvc/state odometry, same estimator/frame as CSV, not simulated or independent ground truth')
                axes[0,2].plot(grid-t0,height,color='black',label='Recorded state')
                h=np.where(np.r_[False,np.diff(c['stamp_s'][selected])>.05],np.nan,c['height_m'][selected])
                axes[0,2].plot(c['stamp_s'][selected]-t0,h,'o',color=old.COLOR['pi_eso'],ms=2,label='Controller CSV')
                axes[0,2].axhline(1.5,color=old.CONTEXT,ls='--');axes[0,2].set(xlabel='Time from 1.0 to 1.5 m step (s)',ylabel='Estimated height (m)',xlim=(0,3));axes[0,2].legend(fontsize=5)
                heights=[x for _,_,_,x in old.height_events(runs) if x['run'].startswith('20261129') and abs(x['from_m']-1)<.01 and abs(x['to_m']-1.5)<.01]
                values={x['controller']:x['fixed_3s_height_rms_m'] for x in heights if 'fixed_3s_height_rms_m' in x}
                values['pi_eso']=recovered
                for n,method in enumerate(('pi','pi_eso','lqr_eso')):
                    axes[1,2].bar(n,values[method],color=old.COLOR[method],width=.6)
                axes[1,2].set(xticks=[0,1,2],xticklabels=['PI','PI+ESO','LQR+ESO'],ylabel='Height-error RMS over 3 s (m)')
            rows.append(result)
    for ax,letter,title in zip(axes.flat,'ABCDEF',('Nov 29: input continues','Dec 4: input continues','Missing response recovered','619 ms source / 50 ms dt','379 ms source / 50 ms dt','Same step, n=1 per setup')):old.panel(ax,letter,title)
    old.save(fig,'fig24_command_gaps_and_recovered_step','Team, 2026. Pi CSV/ROS topics, Nov 29 16:48 and Dec 4 17:28. State input continues while command/debug pause; logged dt capped at 50 ms. Native AUX PWM stays constant in 5/2 matched core samples, mode remains Offboard. ESO height score uses recorded odometry with frame/overlap checks; it includes runtime interruption, not isolated control-law performance.',bottom=.18)
    write_json(OUT/'command_gap_audit.json',old.clean(rows))
    all_gaps=[]
    for suffix,run in runs.items():
        c=run['c'];path=OUT/'bags'/run['run_name']/'bag_0.mcap/topics.npz'
        if not path.is_file():continue
        with np.load(path) as bag:
            if '/tvc/command:header_s' not in bag:continue
            times=bag['/tvc/command:header_s'];states=bag['/tvc/state:header_s']
            for b in old.arm_blocks(c):
                ix=np.flatnonzero((times>=c['stamp_s'][b[0]])&(times<=c['stamp_s'][b[-1]]))
                if len(ix)<2:continue
                for n in np.flatnonzero(np.diff(times[ix])>.05):
                    left,right=times[ix[n]],times[ix[n+1]]
                    sample=states[(states>=left-.03)&(states<=right+.03)]
                    all_gaps.append(dict(run=suffix,controller=run['method'],start_stamp_s=float(left),gap_s=float(right-left),
                        state_samples_inside=int(np.sum((states>left+.02)&(states<right-.02))),
                        state_max_gap_s=float(np.max(np.diff(sample))) if len(sample)>1 else None))
    write_json(OUT/'all_recent_command_gaps.json',old.clean(all_gaps))


def command_gap_frequency(runs):
    """Count observed command intervals, preserving absent tails and ground clock offsets."""
    from datetime import datetime
    from zoneinfo import ZoneInfo
    import labmeeting_flights_20261209 as old
    coverage=json.loads((OUT/'source_coverage_by_ground_record.json').read_bytes())['records']
    census=json.loads((OUT/'figures/analysis.json').read_bytes())['metrics']['controller_record_census']
    by_id={row['record']:row for row in census}
    rows,events=[],[]
    for suffix,run in runs.items():
        c=run['c'];path=OUT/'bags'/run['run_name']/'bag_0.mcap/topics.npz'
        if not path.is_file():continue
        with np.load(path) as bag:
            if '/tvc/command:header_s' not in bag:continue
            times=bag['/tvc/command:header_s'];receive=bag['/tvc/command:log_s']
            states=bag['/tvc/state:header_s']
            for block in old.arm_blocks(c):
                start,end=c['stamp_s'][block[[0,-1]]]
                matches=sorted((abs(row['ground_arm_source_s']-start),row['ground_record'])
                    for row in coverage if row.get('csv_run')==run['run_name'])
                assert matches and matches[0][0]<.2,(suffix,start)
                ground=matches[0][1];eligible=not bool(by_id[ground].get('excluded'))
                ix=np.flatnonzero((times>=start)&(times<=end))
                if len(ix)<2:continue
                delta=np.diff(times[ix]);assert np.all(delta>=0)
                rows.append(dict(run=suffix,ground_record=ground,controller=run['method'],
                    eligible_powered_attempt=eligible,csv_arm_from_s=float(start),csv_arm_to_s=float(end),
                    command_observed_s=float(times[ix[-1]]-times[ix[0]]),command_samples=len(ix),
                    command_intervals=len(delta),gaps_over_50ms=int(np.sum(delta>.05)),
                    max_command_gap_s=float(np.max(delta))))
                for n in np.flatnonzero(delta>.05):
                    i,j=ix[n],ix[n+1];left,right=times[i],times[j]
                    local=states[(states>=left-.03)&(states<=right+.03)]
                    g=old.load_ground(ground)
                    near=(np.abs(g['vehicle_time']-left)<10)&np.isfinite(g['vehicle_time'])&np.isfinite(g['t'])
                    assert np.any(near)
                    offset=float(np.median(g['t'][near]-g['vehicle_time'][near]))
                    wall=datetime.fromtimestamp(float(left)+offset,ZoneInfo('Asia/Seoul')).isoformat(timespec='milliseconds')
                    k=int(block[np.argmin(np.abs(c['stamp_s'][block]-left))])
                    status={field:float(c[field][k]) for field in ('height_m','height_target_m',
                        'altitude_hold_active','landing_active','tilt_deg','xy_error','thrust_N') if field in c}
                    events.append(dict(run=suffix,ground_record=ground,controller=run['method'],
                        eligible_powered_attempt=eligible,approx_ground_wall_time=wall,
                        time_from_csv_arm_s=float(left-start),gap_s=float(right-left),
                        receive_gap_s=float(receive[j]-receive[i]),
                        state_samples_inside=int(np.sum((states>left)&(states<right))),
                        state_max_gap_s=float(np.max(np.diff(local))) if len(local)>1 else None,
                        nearby_controller_state=status))
    selected=[row for row in rows if row['eligible_powered_attempt']]
    chosen=[event for event in events if event['eligible_powered_attempt']]
    summary=dict(scope='Command-topic observed ARM prefixes for eligible powered attempts; no extrapolation into missing tails or final Dec 4 flight. All 15 recent Pi launches inspected.',
        observed_powered_attempts=len(selected),observed_launches=len({row['run'] for row in selected}),
        observed_command_time_s=sum(row['command_observed_s'] for row in selected),
        command_intervals=sum(row['command_intervals'] for row in selected),
        attempts_with_gap=len({event['ground_record'] for event in chosen}),
        launches_with_gap=len({event['run'] for event in chosen}),gaps_over_50ms=len(chosen),
        gaps_over_100ms=sum(event['gap_s']>.1 for event in chosen),
        gaps_over_200ms=sum(event['gap_s']>.2 for event in chosen),
        gaps_over_500ms=sum(event['gap_s']>.5 for event in chosen),
        total_long_gap_duration_s=sum(event['gap_s'] for event in chosen))
    summary['long_gap_time_fraction']=summary['total_long_gap_duration_s']/summary['observed_command_time_s']
    summary['note']='Approximate wall times use local ground wall/source offset; source clock dates are not trusted. Counts are receiver observations; two largest gaps additionally matched to held native AUX samples. No claim that all remaining gaps were independently confirmed at actuator output.'
    prior=json.loads((OUT/'all_recent_command_gaps.json').read_bytes())
    assert len(events)==len(prior)
    assert all(abs(a['gap_s']-b['gap_s'])<1e-9 for a,b in zip(events,prior))
    write_json(OUT/'timing_gap_frequency.json',old.clean(dict(summary=summary,events=events,observed_arms=rows)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bags", action="store_true")
    parser.add_argument("--census", action="store_true")
    parser.add_argument("--plots", action="store_true")
    parser.add_argument("--native", action="store_true")
    parser.add_argument("--coverage", action="store_true")
    args = parser.parse_args()
    if OUT.is_symlink() or not OUT.resolve().is_relative_to(ROOT) or (OUT/'figures').is_symlink():
        raise ValueError('Linked/outside analysis destination')
    OUT.mkdir(parents=True, exist_ok=True)
    all_stages = not any((args.bags,args.census,args.plots,args.native,args.coverage))
    if args.bags or all_stages:
        scan_bags()
    if args.census or all_stages:
        census()
    runs=None
    if all_stages:
        import labmeeting_flights_20261209 as old
        old.SOURCE_INDEX=acquired()['local'];old.OUT=OUT/'figures'
        runs=old.main()
    if args.plots or all_stages:
        runs=runs or load_recent()
        plot_recovered(runs)
        command_gap_audit(runs)
    if args.native or all_stages:
        native_audit()
        plot_lqr_interruptions()
    if args.coverage or all_stages:
        reconcile_ground()
    import labmeeting_flights_20261209 as old
    captions={}
    previous=OUT/'figure_captions.json'
    if previous.is_file():captions.update(json.loads(previous.read_bytes()))
    baseline=OUT/'figures/analysis.json'
    if args.plots or all_stages:
        command_gap_frequency(runs or load_recent())
    if baseline.is_file():captions.update(json.loads(baseline.read_bytes())['figures'])
    captions.update(old.CAPTIONS)
    write_json(previous,captions)
    import importlib.metadata as metadata
    cache=acquired();inputs={}
    for row in cache['local'].values():
        path=Path(row['path']);inputs[str(path.relative_to(ROOT))]=dict(path=str(path.relative_to(ROOT)),bytes=path.stat().st_size,sha256=row['sha256'])
    native=OUT/'native_source_snapshot.json'
    if native.is_file():
        for row in json.loads(native.read_bytes()):inputs[row['path']]=row
    if baseline.is_file():
        for row in json.loads(baseline.read_bytes())['inputs']:inputs[row['path']]=row
    scripts=[]
    for path in (Path(__file__),ROOT/'tools/analysis/labmeeting_flights_20261209.py',ROOT/'tools/pi/fetch_flight_logs.py'):
        scripts.append(dict(path=str(path.relative_to(ROOT)),sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
    versions={name:metadata.version(name)for name in ('numpy','scipy','matplotlib','PyYAML','pyulog','mcap','mcap-ros2-support')}
    write_json(OUT/'provenance.json',dict(inputs=sorted(inputs.values(),key=lambda r:r['path']),scripts=scripts,packages=versions))


if __name__ == "__main__":
    main()
