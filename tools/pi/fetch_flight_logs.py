"""Recover Pi flight records by CSV arming evidence, without using folder dates.

Run on the laptop: python3 tools/pi/fetch_flight_logs.py
Requires SSH alias ugrp3-hotspot and rsync on both computers; Python standard library only.
No vehicle commands, source changes, deletions, or overwrites of existing copies.
"""

import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path, PurePosixPath
import re
import subprocess
import sys
import tempfile


def digest(path):
    result = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            result.update(block)
    return result.hexdigest()


def signature(path):
    info = path.stat()
    return info.st_size, info.st_mtime_ns, info.st_ino


def linked(path):
    return path.is_symlink() or (hasattr(path, "is_junction") and path.is_junction())


def safe_file(root, relative):
    """Resolve a named regular file without accepting symlink ancestors."""
    parts = PurePosixPath(relative).parts
    if not parts or PurePosixPath(relative).is_absolute() or any(p in (".", "..") for p in parts):
        return None
    current = root
    if linked(current):
        return None
    for part in parts:
        current = current / part
        if linked(current):
            return None
    return current if current.is_file() else None


def classify_run(folder):
    """Armed attempts are retained; uncertain records are retained for reconciliation."""
    manifest = safe_file(folder, "run.txt")
    motors_enabled = None
    if manifest:
        for line in manifest.read_text(encoding="utf-8", errors="replace").splitlines():
            key, separator, value = line.partition(":")
            if separator and key.strip() == "motors_enabled":
                if value.strip().lower() in ("true", "false"):
                    motors_enabled = value.strip().lower() == "true"
    csv_path = safe_file(folder, "controller.csv")
    result = dict(run=folder.name, motors_enabled=motors_enabled,
                  armed_samples=0, csv_rows=0, malformed_rows=0)
    if motors_enabled is False:
        return dict(result, selected=False, reason="motor-disabled bench manifest")
    if csv_path is None:
        return dict(result, selected=True, reason="unclassified: CSV missing; retain originals")
    before = signature(csv_path)
    try:
        with csv_path.open(encoding="utf-8-sig", errors="replace", newline="") as stream:
            rows = csv.DictReader(line for line in stream if line.strip() and not line.lstrip().startswith("#"))
            if not rows.fieldnames or "armed" not in rows.fieldnames:
                return dict(result, selected=True, reason="unclassified: no armed column")
            for row in rows:
                result["csv_rows"] += 1
                value = row.get("armed")
                try:
                    armed = float(value)
                    if not math.isfinite(armed):
                        raise ValueError("nonfinite armed field")
                    result["armed_samples"] += int(armed > 0.5)
                except (TypeError, ValueError):
                    result["malformed_rows"] += 1
    except (csv.Error, OSError) as error:
        return dict(result, selected=True, reason="unclassified: CSV read failure", error=str(error))
    if before != signature(csv_path):
        raise RuntimeError("Source CSV is changing; retry after the run has closed: " + folder.name)
    if result["armed_samples"]:
        return dict(result, selected=True, reason="armed samples in controller CSV")
    if not result["csv_rows"] or result["malformed_rows"]:
        return dict(result, selected=True, reason="unclassified: empty/incomplete CSV")
    return dict(result, selected=False, reason="CSV contains only disarmed samples")


def regular_files(folder):
    """Walk only this named folder, never following directory or file links."""
    for entry in sorted(os.scandir(folder), key=lambda item: item.name):
        if linked(Path(entry.path)):
            continue
        path = Path(entry.path)
        if entry.is_dir(follow_symlinks=False):
            yield from regular_files(path)
        elif entry.is_file(follow_symlinks=False):
            yield path


def classification_inputs(folder):
    result = {}
    for name in ("controller.csv", "run.txt"):
        path = safe_file(folder, name)
        result[name] = list(signature(path)[:2]) if path else None
    return result


def inventory(base, previous=None, verify_all=False):
    if linked(base) or not base.is_dir():
        raise RuntimeError("Pi log root is missing or is a link")
    previous = previous or {}
    old_files = {r["relative_path"]: r for r in previous.get("files", [])}
    old_runs = {r["run"]: r for r in previous.get("runs", [])}
    runs, files = [], []
    stats = dict(classifications_reused=0, classifications_scanned=0,
                 hashes_reused=0, hashes_computed=0)
    for entry in sorted(os.scandir(base), key=lambda item: item.name):
        if entry.name == ".recovery" or linked(Path(entry.path)) or not entry.is_dir(follow_symlinks=False):
            continue
        folder = Path(entry.path)
        bag = folder / "bag"
        has_bag = not linked(bag) and bag.is_dir()
        if not any(safe_file(folder, name) for name in ("controller.csv", "run.txt")) and not has_bag:
            continue
        inputs = classification_inputs(folder)
        old_run = old_runs.get(entry.name)
        old_inputs = old_run.get("classification_inputs") if old_run else None
        # Migrate the first collector's already-verified selected-run inventory.
        if old_inputs is None and old_run and old_run["selected"]:
            old_inputs = {}
            for name in inputs:
                row = old_files.get(entry.name + "/" + name)
                old_inputs[name] = [row["bytes"], row["mtime_ns"]] if row else None
        if not verify_all and old_run and inputs == old_inputs:
            run = dict(old_run)
            stats["classifications_reused"] += 1
        else:
            print("Inspecting " + entry.name, file=sys.stderr, flush=True)
            run = classify_run(folder)
            stats["classifications_scanned"] += 1
        run["classification_inputs"] = inputs
        runs.append(run)
        if not run["selected"]:
            continue
        for path in regular_files(folder):
            before = signature(path)
            relative = path.relative_to(base).as_posix()
            old = old_files.get(relative)
            if not verify_all and old and [old["bytes"], old["mtime_ns"]] == list(before[:2]):
                checksum = old["sha256"]
                stats["hashes_reused"] += 1
            else:
                checksum = digest(path)
                stats["hashes_computed"] += 1
            if before != signature(path):
                raise RuntimeError("Source file is changing; no verified snapshot: " + str(path.relative_to(base)))
            files.append(dict(relative_path=relative,
                              bytes=before[0], mtime_ns=before[1], sha256=checksum))
    return dict(selection="CSV arming evidence and motor-enable manifest; no date filtering. Missing/incomplete CSV records retained as unclassified.",
                runs=runs, files=files, scan_stats=stats)


def recovery_plan(source, roots, local_cache=None, verify_all=False):
    local_cache = local_cache or {}
    needed, reused = [], []
    for row in source["files"]:
        match = None
        for root in roots:
            path = safe_file(root, row["relative_path"])
            if path and path.stat().st_size == row["bytes"]:
                before = signature(path)
                cached = local_cache.get(row["relative_path"], {})
                unchanged = (not verify_all and cached.get("path") == str(path)
                             and cached.get("signature") == list(before)
                             and cached.get("sha256") == row["sha256"])
                if unchanged or (digest(path) == row["sha256"] and before == signature(path)):
                    match = str(path)
                    break
        if match:
            reused.append(dict(row, existing_copy=match, local_signature=list(signature(Path(match)))))
        else:
            needed.append(row)
    return needed, reused


def write_json(path, value):
    path.write_bytes((json.dumps(value, indent=2, ensure_ascii=False) + "\n").encode("utf-8"))


def previous_cache(logs, host):
    path = logs / "analysis/pi_recovery_cache.json"
    if path.is_file() and not path.is_symlink():
        cached = json.loads(path.read_bytes())
        if cached.get("host") == host:
            return cached
    result = dict(host=host, source={}, local={})
    if host != "ugrp3-hotspot":
        return result
    # Import the completed initial recovery: it already hashed every copied/reused file.
    receipts = []
    for entry in os.scandir(logs):
        if entry.is_symlink() or not entry.name.startswith("pi_recovery_"):
            continue
        receipt = safe_file(Path(entry.path), ".recovery/verified.json")
        if receipt:
            receipts.append((receipt.stat().st_mtime_ns, Path(entry.path)))
    for verified_ns, folder in sorted(receipts):
        metadata = folder / ".recovery"
        receipt = json.loads((metadata / "verified.json").read_bytes())
        if not receipt.get("verified"):
            continue
        source = json.loads((metadata / "source_inventory.json").read_bytes())
        plan = json.loads((metadata / "transfer_plan.json").read_bytes())
        result["source"] = source
        known = {r["relative_path"]: r for r in source["files"]}
        for row in plan["needed"] + plan["reused"]:
            original = known.get(row["relative_path"])
            if not original or original["sha256"] != row["sha256"]:
                continue
            local = Path(row["existing_copy"]) if "existing_copy" in row else folder / row["relative_path"]
            roots = [logs / "pi", folder]
            if not any(safe_file(root, row["relative_path"]) == local for root in roots):
                continue
            if local.stat().st_size == row["bytes"] and local.stat().st_mtime_ns <= verified_ns:
                result["local"][row["relative_path"]] = dict(path=str(local), signature=list(signature(local)), sha256=row["sha256"])
    return result


def save_cache(logs, host, source, references):
    path = logs / "analysis/pi_recovery_cache.json"
    if linked(path) or linked(path.parent):
        raise RuntimeError("Cache must not be a symlink")
    path.parent.mkdir(exist_ok=True)
    local = {}
    for row in references:
        current = Path(row["existing_copy"])
        local[row["relative_path"]] = dict(path=str(current), signature=row["local_signature"], sha256=row["sha256"])
    temporary = path.with_suffix(".json.tmp")
    if temporary.is_symlink():
        raise RuntimeError("Cache temporary file must not be a symlink")
    write_json(temporary, dict(host=host, source=source, local=local))
    temporary.replace(path)


def main():
    if sys.argv[1:] == ["--remote-inventory"]:
        request = globals().get("RECOVERY_REQUEST", {})
        print(json.dumps(inventory(Path.home() / "tvc-logs", request.get("source"), request.get("verify_all", False)), ensure_ascii=False))
        return
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="ugrp3-hotspot")
    parser.add_argument("--verify-all", action="store_true", help="Rehash all source/local files instead of the default incremental check")
    args = parser.parse_args()
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.:-]*", args.host):
        parser.error("Use an SSH host alias")
    root = Path(__file__).resolve().parents[2]
    logs = root / "logs"
    if linked(logs):
        raise RuntimeError("Log destination must not be a symlink")
    logs.mkdir(exist_ok=True)
    cache = previous_cache(logs, args.host)
    destination = Path(tempfile.mkdtemp(prefix="pi_recovery_", dir=str(logs)))
    metadata = destination / ".recovery"
    metadata.mkdir()
    print("Destination: " + str(destination), flush=True)
    subprocess.run(["ssh", "-o", "ConnectTimeout=15", args.host,
                    "command -v python3 >/dev/null && command -v rsync >/dev/null"], check=True)
    request = "RECOVERY_REQUEST = " + repr(dict(source=cache["source"], verify_all=args.verify_all)) + "\n"
    response = subprocess.run(["ssh", "-o", "ConnectTimeout=15", args.host,
                               "python3 - --remote-inventory"],
                              input=request.encode("utf-8") + Path(__file__).read_bytes(), stdout=subprocess.PIPE, check=True)
    source = json.loads(response.stdout)
    write_json(metadata / "source_inventory.json", source)
    roots = [logs / "pi"] + [Path(e.path) for e in os.scandir(logs)
                             if e.name.startswith("pi_recovery_") and not e.is_symlink()
                             and e.is_dir(follow_symlinks=False) and Path(e.path) != destination]
    needed, reused = recovery_plan(source, roots, cache["local"], args.verify_all)
    write_json(metadata / "transfer_plan.json", dict(needed=needed, reused=reused))
    selected = [r for r in source["runs"] if r["selected"]]
    print("Selected %d runs by content; %d files already match SHA-256; %d files / %.1f MB to fetch."
          % (len(selected), len(reused), len(needed), sum(r["bytes"] for r in needed) / 1e6), flush=True)
    print("Incremental source scan: " + json.dumps(source.get("scan_stats", {})), flush=True)
    names = metadata / "needed_files.nul"
    names.write_bytes(b"".join(r["relative_path"].encode("utf-8") + b"\0" for r in needed))
    if needed:
        subprocess.run(["rsync", "-rtv", "--partial", "--progress", "--stats", "-0",
                        "--files-from=" + str(names), args.host + ":~/tvc-logs/", str(destination) + "/"], check=True)
    for row in needed:
        path = safe_file(destination, row["relative_path"])
        before = signature(path) if path else None
        if not path or path.stat().st_size != row["bytes"] or digest(path) != row["sha256"] or before != signature(path):
            raise RuntimeError("Copy interrupted or source changed; original copies preserved: " + row["relative_path"])
        row["local_signature"] = list(before)
    for row in reused:
        path = Path(row["existing_copy"])
        if path.is_symlink() or not path.is_file() or list(signature(path)) != row["local_signature"]:
            raise RuntimeError("Previously matched local copy changed: " + row["relative_path"])
    references = reused + [dict(row, existing_copy=str(destination / row["relative_path"])) for row in needed]
    save_cache(logs, args.host, source, references)
    write_json(metadata / "verified.json", dict(verified=True, copied_files=len(needed),
               reused_files=len(reused), selected_runs=len(selected),
               unclassified_runs=[r["run"] for r in selected if r["reason"].startswith("unclassified")],
               source_inventory="source_inventory.json", plan="transfer_plan.json"))
    print("New/changed files verified against Pi SHA-256; unchanged files reuse prior verification. Original copies preserved.", flush=True)
    print("Receipt: " + str(metadata / "verified.json"), flush=True)


if __name__ == "__main__":
    main()
