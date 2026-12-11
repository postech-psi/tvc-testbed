"""Protect evidence selection and partial-copy recovery without a Pi connection."""
import importlib.util
from pathlib import Path


SPEC = importlib.util.spec_from_file_location(
    "pi_log_recovery", Path(__file__).resolve().parents[1] / "tools/pi/fetch_flight_logs.py")
recovery = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(recovery)


def run_folder(base, name, csv_text=None, motors=True):
    folder = base / name
    folder.mkdir(parents=True)
    (folder / "run.txt").write_text("motors_enabled: %s\n" % str(motors).lower())
    if csv_text is not None:
        (folder / "controller.csv").write_text(csv_text)
    return folder


def test_wrong_dates_do_not_exclude_an_armed_attempt(tmp_path):
    folder = run_folder(tmp_path, "20000101_wrong_clock", "# frame note\nt_s,armed\n1,0\n2,1\n3,0\n")
    result = recovery.classify_run(folder)
    assert result["selected"] and result["armed_samples"] == 1


def test_motor_disabled_and_disarmed_records_are_excluded(tmp_path):
    disabled = run_folder(tmp_path, "bench", "t_s,armed\n1,1\n", motors=False)
    idle = run_folder(tmp_path, "idle", "t_s,armed\n1,0\n2,0\n")
    assert not recovery.classify_run(disabled)["selected"]
    assert not recovery.classify_run(idle)["selected"]


def test_missing_or_damaged_arm_evidence_is_preserved(tmp_path):
    for name, text in [("missing", None), ("short", "t_s,armed\n"),
                       ("malformed", "t_s,armed\n1,\n"), ("legacy", "t_s,z_m\n1,0\n")]:
        result = recovery.classify_run(run_folder(tmp_path, name, text))
        assert result["selected"] and result["reason"].startswith("unclassified")


def test_inventory_skips_links_and_existing_partial_folders_do_not_hide_files(tmp_path):
    source, existing = tmp_path / "remote", tmp_path / "existing"
    source.mkdir()
    folder = run_folder(source, "bad_clock", "t_s,armed\n1,1\n")
    (folder / "bag").mkdir()
    (folder / "bag/data.mcap").write_bytes(b"original-bag")
    outside = tmp_path / "outside"
    outside.mkdir()
    (outside / "private").write_bytes(b"must not copy")
    (folder / "linked-folder").symlink_to(outside, target_is_directory=True)
    (folder / "linked-file").symlink_to(outside / "private")
    saved = existing / folder.name
    saved.mkdir(parents=True)
    # Identical CSV is reused, same-size damaged manifest is recovered, absent bag is recovered.
    (saved / "controller.csv").write_bytes((folder / "controller.csv").read_bytes())
    (saved / "run.txt").write_bytes(b"x" * (folder / "run.txt").stat().st_size)
    inventory = recovery.inventory(source)
    needed, reused = recovery.recovery_plan(inventory, [existing])
    assert {r["relative_path"] for r in needed} == {"bad_clock/run.txt", "bad_clock/bag/data.mcap"}
    assert [r["relative_path"] for r in reused] == ["bad_clock/controller.csv"]
    assert (saved / "run.txt").read_bytes().startswith(b"xxx")
    assert not any("linked" in r["relative_path"] for r in inventory["files"])


def test_unchanged_verified_files_skip_csv_rescan_and_hashes(tmp_path, monkeypatch):
    base = tmp_path / "remote"
    base.mkdir()
    run_folder(base, "wrong_clock", "t_s,armed\n1,1\n")
    initial = recovery.inventory(base)
    needed, reused = recovery.recovery_plan(initial, [base])
    local_cache = {r["relative_path"]: dict(path=r["existing_copy"],
                   signature=r["local_signature"], sha256=r["sha256"]) for r in reused}
    def forbidden(*args):
        raise AssertionError("unchanged originals must not be read again")
    monkeypatch.setattr(recovery, "digest", forbidden)
    monkeypatch.setattr(recovery, "classify_run", forbidden)
    current = recovery.inventory(base, initial)
    needed, reused = recovery.recovery_plan(current, [base], local_cache)
    assert not needed and len(reused) == 2
    assert current["scan_stats"]["hashes_computed"] == 0
    assert current["scan_stats"]["classifications_scanned"] == 0


def test_changed_csv_is_reclassified_even_when_its_date_moves_backwards(tmp_path):
    import os
    base = tmp_path / "remote"
    base.mkdir()
    folder = run_folder(base, "wrong_clock", "t_s,armed\n1,0\n")
    previous = recovery.inventory(base)
    path = folder / "controller.csv"
    prior = path.stat().st_mtime_ns
    path.write_text("t_s,armed\n1,1\n")
    os.utime(path, ns=(prior - 10_000_000_000, prior - 10_000_000_000))
    current = recovery.inventory(base, previous)
    assert current["runs"][0]["selected"]
    assert current["scan_stats"]["classifications_scanned"] == 1
