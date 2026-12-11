"""Check the crop against tile-grid coordinates independently of a local imagery installation."""
import json
import math
from pathlib import Path
import sys

import pytest
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "analysis"))
import prepare_gps_map as maps


SITE = dict(center_lat=36.0210304, center_lon=129.3213501, zoom=19,
            meters_per_pixel=0.24149359258668857, offset_x_m=-1042.7373446672502,
            offset_y_m=1023.1742168537478, width_px=8704, height_px=8448,
            source="VWorld Satellite (국토교통부)", fetched="2026-08-08 03:38:50")


def test_native_crop_bounds_and_wind_tunnel_pixel():
    box, manifest = maps.plan_crop(SITE, (8704, 8448))
    assert box == (3281, 2944, 5351, 5014)
    world = 256 * 2**19
    x0, y0 = 115319040, 52691456  # northwest tile corner of the original mosaic
    for key_lat, key_lon, dx, dy in [("north", "west", *box[:2]), ("south", "east", *box[2:])]:
        actual = maps.world_pixels(manifest[key_lat], manifest[key_lon], world)
        assert actual == pytest.approx((x0 + dx, y0 + dy), rel=0, abs=1e-6)
    x, y = maps.world_pixels(36.0215896, 129.3213454, world)
    assert (x - x0 - box[0], y - y0 - box[1]) == pytest.approx((1035.11525, 1035.08750), abs=1e-5)
    assert (manifest["width_px"], manifest["height_px"]) == (2070, 2070)
    assert manifest["source"] == SITE["source"] and manifest["fetched"] == SITE["fetched"]


@pytest.mark.parametrize("changes, error", [
    (dict(height_px=100), "dimensions"),
    (dict(center_lat=100), "bounds"),
    (dict(meters_per_pixel=1), "metres per pixel"),
    (dict(offset_x_m=SITE["offset_x_m"] + 0.5), "tile grid"),
    (dict(offset_y_m=math.nan), "tile grid"),
    (dict(source=""), "missing imagery source"),
    (dict(offset_x_m=SITE["offset_x_m"] + 8704 * SITE["meters_per_pixel"]), "outside the source"),
])
def test_bad_metadata_or_missing_coverage_is_rejected(changes, error):
    with pytest.raises(ValueError, match=error):
        maps.plan_crop({**SITE, **changes}, (8704, 8448))


def test_cli_writes_local_assets_and_preserves_source(tmp_path):
    src, out = tmp_path / "source", tmp_path / "out"
    src.mkdir()
    # Small synthetic mosaic made of complete zoom-16 tiles around the same location.
    world = 256 * 2**16
    cx, cy = maps.world_pixels(SITE["center_lat"], SITE["center_lon"], world)
    mpp = SITE["meters_per_pixel"] * 8
    x0, y0 = (int(v // 256 - 1) * 256 for v in (cx, cy))
    meta = dict(SITE, zoom=16, width_px=768, height_px=768, meters_per_pixel=mpp,
                offset_x_m=(x0 - cx) * mpp, offset_y_m=(cy - y0) * mpp)
    input_json = src / "site.json"
    input_json.write_text(json.dumps(meta), encoding="utf-8")
    png = src / "site.png"
    Image.new("RGB", (768, 768), (32, 65, 130)).save(png)
    before = png.read_bytes(), input_json.read_bytes()
    assert maps.main([str(input_json), "--output-dir", str(out)]) == 0
    manifest = json.loads((out / "wind_tunnel.json").read_text(encoding="utf-8"))
    with Image.open(out / manifest["image"]) as crop:
        assert crop.size == (manifest["width_px"], manifest["height_px"])
        assert crop.format == "JPEG"
    assert (png.read_bytes(), input_json.read_bytes()) == before


def test_output_must_not_replace_input_metadata(tmp_path):
    input_json = tmp_path / "wind_tunnel.json"
    input_json.write_text("original", encoding="utf-8")
    with pytest.raises(ValueError, match="overwrite a source"):
        maps.prepare(input_json, tmp_path)
    assert input_json.read_text(encoding="utf-8") == "original"
