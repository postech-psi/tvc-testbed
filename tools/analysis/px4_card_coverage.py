"""Audit the November 3 card downloads and match October 11 Pi runs offline.

Usage: python tools/analysis/px4_card_coverage.py
Reads raw records and writes only docs/vehicle/data_catalog/px4_card_20261103.json.
"""
import hashlib
import json
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np
from pyulog import ULog

from archive_audit import DEST, ROOT, linked, rel, sha, walk
from flight_report import read
from ulog_coverage import classify, compare, load_ulog, segments, topic


ACQUISITION = ROOT / "logs/analysis/20261103_px4_retrieval"
PX4 = ROOT / "logs/px4"


def prefix_hash(path, size):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        remaining = size
        while remaining:
            block = stream.read(min(remaining, 1024 * 1024))
            if not block:
                raise ValueError(f"file shorter than requested prefix: {rel(path)}")
            digest.update(block)
            remaining -= len(block)
    return digest.hexdigest()


def acquisition_report(files, hashes):
    listing_path = ACQUISITION / "card_listing.json"
    listing = json.loads(listing_path.read_bytes())
    records = {number: (size, timestamp) for number, size, timestamp in listing}
    if len(records) != len(listing):
        raise ValueError("card listing repeats an ID")
    after_path = ACQUISITION / "card_listing_after.json"
    after = {number: size for number, size, _ in json.loads(after_path.read_bytes())}
    checks_path = ACQUISITION / "source_recheck.json"
    rechecked = {row["id"]: row for row in json.loads(checks_path.read_bytes())}
    acquired = []
    for number in range(96, 107):
        manifest_path = ACQUISITION / f"log_{number}.json"
        size, timestamp = records[number]
        row = dict(id=number, card_bytes=size, card_reported_epoch=timestamp)
        check = rechecked[number]
        offsets = check["byte_offsets_verified"]
        if (check["source_size_at_first_inventory"] != size or
                check["source_size_at_recheck"] != after[number] or
                len(set(offsets)) != 3 or min(offsets) != 0 or max(offsets) >= size):
            raise ValueError(f"invalid source recheck for ID {number}")
        row.update(card_bytes_at_recheck=after[number], sampled_source_chunk_offsets=offsets,
                   extent_changed=after[number] != size)
        if manifest_path.is_file():
            manifest = json.loads(manifest_path.read_bytes())
            name = manifest["file"]
            if Path(name).name != name or manifest["id"] != number:
                raise ValueError(f"unexpected manifest for ID {number}")
            path = PX4 / name
            if path not in hashes:
                raise FileNotFoundError(f"missing local ULog for ID {number}")
            parsed = ULog(str(path), ["vehicle_status", "battery_status"])
            row.update(path=rel(path), local_bytes=path.stat().st_size, sha256=hashes[path],
                       manifest_sha256=sha(manifest_path), parse_corrupt=manifest["parse_corrupt"],
                       logger_dropouts=manifest["dropouts"], audit_parse_corrupt=bool(parsed.file_corruption),
                       audit_parsed_dropouts=len(parsed.dropouts))
            row["local_verified"] = (
                path.stat().st_size == manifest["size"] == size
                and timestamp == manifest["utc"] and hashes[path] == manifest["sha256"]
                and not manifest["parse_corrupt"] and not parsed.file_corruption
                and len(parsed.dropouts) == manifest["dropouts"]
            )
        else:
            row["local_verified"] = False
        acquired.append(row)

    old = [p for p in files if p.name.startswith("px4_096_")]
    old96 = [dict(path=rel(p), bytes=p.stat().st_size, sha256=hashes[p]) for p in old]
    if "path" in acquired[0]:
        current = ROOT / acquired[0]["path"]
        for item in old96:
            if item["bytes"] < current.stat().st_size:
                prefix = prefix_hash(current, item["bytes"])
                item["card_file_prefix_sha256_same_length"] = prefix
                item["matches_prefix"] = prefix == item["sha256"]
    return dict(listing_path=rel(listing_path), listing_sha256=sha(listing_path),
                second_listing_path=rel(after_path), second_listing_sha256=sha(after_path),
                source_recheck_path=rel(checks_path), source_recheck_sha256=sha(checks_path),
                listed_unique_ids=len(records), listed_id_min=min(records), listed_id_max=max(records),
                listed_ids_without_a_local_ulog=sorted(set(records) -
                                                   {int(p.name.split("_")[1]) for p in files}),
                newly_requested_ids=acquired, local_id96_files=old96,
                integrity_scope="Full local hashes match acquisition manifests. Source recheck verified first/middle/final chunks of the downloaded extent against the card. No independent on-card full-file hash. A changed source extent is a snapshot only; the verified chunks and armed status apply solely to the bytes acquired.")


def r8_vertical_fingerprint(d, start, end, candidates):
    """A separate estimator channel for the quiet R8 armed-idle record."""
    grid = np.arange(0.6, end-start-0.6, 0.05)
    pi_z = np.interp(grid, d["t_s"]-start, d["z_m"])
    rows = []
    for candidate in candidates:
        log = ULog(str(ROOT / candidate["ulog"]), ["vehicle_local_position"])
        position = topic(log, "vehicle_local_position")
        if position is None:
            continue
        relative = position["timestamp"] * 1e-6 - candidate["ulog_arm_boot_s"]
        # Flight CSV z is positive up; PX4 local z is positive down.
        log_z = np.interp(grid + candidate["alignment_shift_s"], relative, -position["z"])
        rows.append(dict(ulog=candidate["ulog"], median_ulog_z_up_m=round(float(np.median(log_z)), 4),
                         z_rmse_m=round(float(np.sqrt(np.mean((pi_z-log_z)**2))), 6)))
    return dict(pi_median_z_m=round(float(np.median(pi_z)), 4), candidates=rows,
                note="Local estimator origin, not physical height. Supplementary fingerprint does not alter the original generic screen.")


def match_pi_runs(ulog_segments):
    results = []
    paths = [p for p in walk(ROOT / "logs/pi")
             if p.name == "controller.csv" and p.parent.name.startswith("20261010_")]
    for path in sorted(paths):
        d = read(path)
        row = dict(run=rel(path.parent), csv_sha256=sha(path))
        if "armed" not in d or "tilt_deg" not in d:
            results.append(dict(**row, status="no usable arm/tilt channels"))
            continue
        if np.any(np.diff(d["t_s"]) <= 0):
            results.append(dict(**row, status="nonmonotone time: manual alignment required"))
            continue
        armed = list(segments(d["armed"] > 0))
        if not armed:
            results.append(dict(**row, status="no armed Pi segment"))
        for index, (left, right) in enumerate(armed):
            start, end = float(d["t_s"][left]), float(d["t_s"][right])
            matches = [result for u in ulog_segments if (result := compare(d, start, end, u))]
            matches.sort(key=lambda item: item["score"])
            evidence = dict(**row, armed_segment=index, pi_duration_s=round(end-start, 4),
                            status=classify(matches), duration_screen_candidates=len(matches),
                            candidates=matches[:2])
            if "_r8_fast" in path.parent.name and matches:
                evidence["manual_vertical_fingerprint"] = r8_vertical_fingerprint(d, start, end, matches)
            if "_r11_" in path.parent.name and evidence["status"] == "trace-supported association":
                best = matches[0]
                u = next(s for s in ulog_segments if s["path"] == best["ulog"]
                         and s["segment"] == best["segment"])
                # Direct battery-topic samples relative to this ULog's own armed interval.
                eligible = np.flatnonzero((u["bt"] >= 0) & (u["bt"] < u["duration_s"])
                                          & np.isfinite(u["voltage"]))
                lowest = eligible[np.argmin(u["voltage"][eligible])]
                evidence["armed_voltage"] = dict(
                    pi_min_V=round(float(np.nanmin(d["battery_V"][left:right+1])), 6),
                    ulog_min_V=round(float(u["voltage"][lowest]), 6),
                    ulog_min_s_after_arm=round(float(u["bt"][lowest]), 4),
                    ulog_battery_sample_count=len(eligible),
                    ulog_samples_under_7V=int(np.sum(u["voltage"][eligible] < 7.0)),
                    note="Direct battery_status voltage_v; both logs observe the PX4 battery monitor.")
            results.append(evidence)
    return results


def main():
    files = sorted(p for p in walk(ROOT / "logs") if p.suffix.lower() == ".ulg")
    hashes = {p: sha(p) for p in files}
    historical = json.loads((DEST / "ulog.json").read_bytes())
    changed = [item["path"] for item in historical
               if hashes.get(ROOT / item["path"]) != item.get("sha256")]
    groups = defaultdict(list)
    for path, digest in hashes.items():
        groups[digest].append(path)
    card = acquisition_report(files, hashes)
    if not all(row["local_verified"] for row in card["newly_requested_ids"]):
        raise ValueError("acquisition incomplete or integrity mismatch; no final report written")
    ulogs = []
    for members in groups.values():
        ulogs.extend(load_ulog(members[0]))
    segments_by_file = defaultdict(list)
    for segment in ulogs:
        segments_by_file[segment["path"]].append(round(segment["duration_s"], 4))
    for row in card["newly_requested_ids"] + card["local_id96_files"]:
        representative = rel(groups[row["sha256"]][0])
        row["armed_segment_durations_s"] = segments_by_file[representative]
    results = match_pi_runs(ulogs)
    report = dict(
        date="2026-11-03", acquisition=card, local_ulog_file_count=len(files),
        distinct_ulog_sha256=len(groups), distinct_armed_segments=len(ulogs),
        october_catalog_file_count=len(historical), october_catalog_missing_or_changed=changed,
        duplicate_contents=[dict(sha256=h, paths=[rel(p) for p in members])
                            for h, members in groups.items() if len(members) > 1],
        comparison_scope="All complete local .ulg files under logs; byte-identical copies scored once. Pi directories with 20261010_ prefix identify this overnight session. Include unarmed attempts and R8 armed-idle. compare/classify thresholds inherited unchanged from ulog_coverage.py.",
        independent_measurement_limit="Pi and ULog traces share the PX4 sensors; a match verifies record identity, not an independent estimate of flight state.",
        pi_status_counts=dict(Counter(r["status"] for r in results)), pi_runs=results)
    destination = DEST / "px4_card_20261103.json"
    if linked(destination) or not destination.resolve().is_relative_to(ROOT):
        raise ValueError("unsafe output path")
    destination.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n",
                           encoding="utf-8", newline="\n")
    print(f"{len(files)} local ULogs, {len(groups)} distinct; {report['pi_status_counts']}")
    for row in results:
        candidates = row.get("candidates", [])
        print(row["run"].split("/")[-1], row["status"], candidates[0]["ulog"] if candidates else "")


if __name__ == "__main__":
    main()
