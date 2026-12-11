"""GPS recordings may contain cached fixes, null receiver placeholders, or no coordinates."""
from datetime import datetime, timedelta
import json
import math
from pathlib import Path
import sys

import pytest
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "analysis"))
import gps_report


def radio(t, sample_t, fix=3, **gps):
    return dict(src="radio", t=t, radio=dict(gps=dict(sample_t=sample_t, fix=fix, **gps)))


def recording(tmp_path, frames):
    path = tmp_path / "telemetry.jsonl"
    path.write_text("".join(json.dumps(f) + "\n" for f in frames), encoding="utf-8")
    return path


def test_cached_samples_and_placeholders_do_not_extend_a_fix(tmp_path):
    frames = [radio(1, .9), radio(2, .9), radio(3, None), radio(3.2, .9),
              radio(3.3, 3.3), radio(5, 5), radio(8, 5), radio(9, 9),
              radio(10, 10, fix=8), radio(10.5, 10.5)]
    samples, _, _, _ = gps_report.read(recording(tmp_path, frames))
    assert [s.t for s in samples] == [.9, 3.3, 5, 9, 10, 10.5]
    assert [s.gap_before for s in samples] == [True, True, False, True, False, False]
    result = gps_report.summary(samples, outdoor=2)
    assert result["first_3d_after_outdoor_s"] == 1.3
    assert result["longest_observed_3d_span_s"] == 1.7
    assert result["sustained_10s_confirmed_after_outdoor_s"] is None


def test_marker_measures_first_observed_and_confirmed_fix(tmp_path):
    frames = [radio(1, 1), dict(t=2, src="station", event="station: GPS outdoors", gps_marker="outdoors"),
              radio(2.5, 2.5, fix=2, satellites=0, hacc_m=99), radio(3, 3, hacc_m=1.2)]
    frames.extend(radio(t, t, fix=6, satellites=8, hacc_m=1.5) for t in range(5, 15, 2))
    samples, markers, _, _ = gps_report.read(recording(tmp_path, frames))
    assert markers == [2]
    measured = gps_report.summary(samples, markers[0])
    assert measured["first_3d_after_outdoor_s"] == 1
    assert measured["sustained_10s_confirmed_after_outdoor_s"] == 11
    assert measured["longest_observed_3d_span_s"] == 10
    assert measured["outdoor_sample_window_after_marker_s"] == [.5, 11]
    assert measured["outdoor_sample_span_s"] == 10.5
    assert measured["outdoor_satellites_minmax"] == [0, 8]
    assert measured["outdoor_3d_receiver_hacc_median_m"] == 1.5
    assert gps_report.summary(samples, None)["first_3d_after_outdoor_s"] is None


def test_local_track_missing_inputs_and_crossing_dateline(tmp_path):
    frames = [radio(1, 1, fix=0, lat_deg=0, lon_deg=0), radio(2, 2),
              radio(3, 3, lat_deg=10, lon_deg=179.99999),
              radio(4, 4, lat_deg=10.00001, lon_deg=-179.99999),
              radio(5, 5, lat_deg=120, lon_deg=4)]
    samples, _, _, _ = gps_report.read(recording(tmp_path, frames))
    points = gps_report.local_track(samples)
    valid = [(x,y) for x,y in points if math.isfinite(x)]
    assert valid[0] == (0, 0)
    assert valid[1] == pytest.approx((2.19, 1.11), abs=.02)
    assert len(valid) == 2
    assert math.isnan(points[-1][0])


def test_resolve_kst_time_across_midnight():
    start = datetime(2026, 11, 3, 23, 59, 55, tzinfo=gps_report.KST)
    end = start + timedelta(seconds=20)
    assert gps_report.outdoor_time("00:00:03", start.timestamp(), end.timestamp()) == start.timestamp() + 8
    with pytest.raises(ValueError):
        gps_report.outdoor_time("08:00:00", start.timestamp(), end.timestamp())


def test_old_recording_without_gps_still_plots(tmp_path, capsys):
    recording_path = recording(tmp_path, [dict(t=100, src="radio", radio=dict(tilt=0.3))])
    assert gps_report.main([str(recording_path)]) == 0
    result = json.loads(capsys.readouterr().out)
    assert result["gps_samples"] == 0 and result["station_outdoor_markers"] == 0
    assert result["outdoor_marker_kst"] is None
    assert result["outdoor_samples"] is None
    assert result["satellites_minmax"] is None
    assert result["recording_duration_s"] == 0
    assert Path(result["plot"]).read_bytes().startswith(b"\x89PNG\r\n\x1a\n")


def example_map(tmp_path):
    Image.new("RGB", (90, 70)).save(tmp_path / "background.jpg")
    meta = dict(west=129.32, east=129.324, south=36.02, north=36.023, width_px=90, height_px=70,
                image="background.jpg", source="Test fixture", fetched="2026-11-03",
                landmark=dict(lat=36.0215, lon=129.322, label="Test landmark"))
    path = tmp_path / "basemap.json"
    path.write_text(json.dumps(meta), encoding="utf-8")
    return path


def test_mercator_extent_route_and_gaps(tmp_path):
    base = gps_report.Basemap(example_map(tmp_path))
    assert base.xy(base.north, base.west) == pytest.approx((0, base.height))
    assert base.xy(base.south, base.east) == pytest.approx((base.width, 0))
    x, y = base.landmark
    assert x / base.width == pytest.approx(.5)
    assert y / base.height < .5  # exact Web Mercator, not linear latitude
    def sample(t, fix=3, lon=129.322, gap=False):
        return gps_report.Sample(t, dict(fix=fix, lat_deg=36.0215, lon_deg=lon), gap)
    rows = [sample(1), sample(2, fix=2), sample(3), sample(4, lon=130),
            sample(5), sample(9, gap=True), sample(10, lon=129.3222)]
    line, positions, outside = base.track(rows)
    assert len(positions) == 5 and outside == 1
    assert [i for i,(x,_) in enumerate(line) if math.isnan(x)] == [1, 3, 5]
    west, east, south, north = gps_report.crop_extent(positions, base)
    assert east - west == pytest.approx(35) and north - south == pytest.approx(35)
    assert all(west <= x <= east and south <= y <= north for x, y in positions)


def test_companion_map_and_missing_map_rerun(tmp_path, capsys):
    log = recording(tmp_path, [radio(1, 1, fix=0, lat_deg=36.0215, lon_deg=129.322)])
    base = example_map(tmp_path)
    args = [str(log), "--basemap", str(base)]
    assert gps_report.main(args) == 0
    result = json.loads(capsys.readouterr().out)
    assert result["map_samples_drawn"] == result["map_samples_outside"] == 0
    path = tmp_path / "gps_report_map.png"
    assert path.is_file() and Path(result["map_plot"]) == path
    base.unlink()
    assert gps_report.main(args) == 0
    result = json.loads(capsys.readouterr().out)
    assert result["map_plot"] is None and result["map_error"]
    assert not path.exists() and Path(result["plot"]).is_file()
    path.write_bytes(b"unrelated file with the companion name")
    assert gps_report.main(args) == 0
    assert path.read_bytes() == b"unrelated file with the companion name"
