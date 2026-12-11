"""Crop the operator's local VWorld tile mosaic to 500 m around the POSTECH wind tunnel.

    python tools/analysis/prepare_gps_map.py ~/Downloads/ground-station/basemaps/site2.json

The sibling PNG and its JSON were written by fetch_basemap.py. Offsets locate
the mosaic's northwest edge in metres east/north of its metadata centre.
"""
import argparse
import json
import math
import os
import re
from pathlib import Path

from PIL import Image

LANDMARK = dict(lat=36.0215896, lon=129.3213454, label="POSTECH Wind Tunnel")
DEFAULT_OUTPUT = Path(__file__).resolve().parents[2] / "ground_station" / "web" / "local_map"
TILE_SIZE = 256


def world_pixels(lat, lon, world):
    """Slippy-map coordinates in pixels, east and south from the northwest corner."""
    return (world * (lon + 180) / 360,
            world * (1 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2)


def lat_lon(x, y, world):
    return (math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * y / world)))),
            x * 360 / world - 180)


def plan_crop(meta, image_size, landmark=None, size_m=500, basename="wind_tunnel"):
    """Compute integer source-image crop bounds and the geographic edges of that exact crop."""
    landmark = LANDMARK if landmark is None else landmark
    if not re.fullmatch(r'[a-z0-9_]+', basename):
        raise ValueError('invalid map name')
    if not math.isfinite(size_m) or not 10 <= size_m <= 5000:
        raise ValueError('invalid map size')
    zoom = meta["zoom"]
    if type(zoom) is not int or not 0 <= zoom <= 30:
        raise ValueError("invalid tile zoom")
    world = TILE_SIZE * 2**zoom
    width, height = image_size
    if image_size != (meta["width_px"], meta["height_px"]) or width % TILE_SIZE or height % TILE_SIZE:
        raise ValueError("metadata dimensions must match the tile mosaic")
    lat, lon, mpp = meta["center_lat"], meta["center_lon"], meta["meters_per_pixel"]
    if not (-85.05112878 <= lat <= 85.05112878 and -180 <= lon <= 180):
        raise ValueError("centre outside Web Mercator bounds")
    expected_scale = 2 * math.pi * 6378137 * math.cos(math.radians(lat)) / world
    if not math.isclose(mpp, expected_scale, rel_tol=0.0001):
        raise ValueError("metres per pixel disagree with zoom and latitude")
    cx, cy = world_pixels(lat, lon, world)
    origin = (cx + meta["offset_x_m"] / mpp, cy - meta["offset_y_m"] / mpp)
    if not all(math.isfinite(v) and abs(v - TILE_SIZE * round(v / TILE_SIZE)) < 0.01 for v in origin):
        raise ValueError("mosaic origin does not match the tile grid")
    x0, y0 = map(round, origin)
    if min(x0, y0) < 0 or x0 + width > world or y0 + height > world:
        raise ValueError("mosaic lies outside the tile grid")

    landmark_x, landmark_y = world_pixels(landmark["lat"], landmark["lon"], world)
    landmark_scale = 2 * math.pi * 6378137 * math.cos(math.radians(landmark["lat"])) / world
    side = round(size_m / landmark_scale)
    x, y = round(landmark_x - side / 2), round(landmark_y - side / 2)
    left, top = x - x0, y - y0
    if side < 1 or min(left, top) < 0 or left + side > width or top + side > height:
        raise ValueError("the full site crop is outside the source mosaic")
    north, west = lat_lon(x, y, world)
    south, east = lat_lon(x + side, y + side, world)
    if not all(isinstance(meta[key], str) and meta[key].strip() for key in ("source", "fetched")):
        raise ValueError("missing imagery source or fetch date")
    manifest = dict(west=west, south=south, east=east, north=north, width_px=side, height_px=side,
                    source=meta["source"], fetched=meta["fetched"], landmark=landmark, image=basename + ".jpg")
    return (left, top, left + side, top + side), manifest


def prepare(metadata_path, output_dir, landmark=None, size_m=500, basename="wind_tunnel"):
    output_dir = Path(os.path.abspath(output_dir))
    if output_dir != output_dir.resolve():
        raise ValueError("output directory follows a symlink or junction")
    if not re.fullmatch(r'[a-z0-9_]+', basename):
        raise ValueError('invalid map name')
    image_path, manifest_path = output_dir / (basename + ".jpg"), output_dir / (basename + ".json")
    if (image_path.is_symlink() or manifest_path.is_symlink() or
            manifest_path.resolve() == metadata_path.resolve()):
        raise ValueError("output would overwrite a source file or follow a symlink")
    meta = json.loads(metadata_path.read_text(encoding="utf-8"))
    with Image.open(metadata_path.with_suffix(".png")) as original:
        if original.format != "PNG":
            raise ValueError("expected a PNG mosaic")
        box, manifest = plan_crop(meta, original.size, landmark, size_m, basename)
        crop = original.crop(box).convert("RGB")
    output_dir.mkdir(parents=True, exist_ok=True)
    crop.save(image_path, quality=92, optimize=True)
    manifest_path.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + "\n",
                             encoding="utf-8", newline="\n")
    return manifest


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("metadata", type=Path, help="the source mosaic JSON with a matching .png")
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--lat", type=float)
    parser.add_argument("--lon", type=float)
    parser.add_argument("--label", default="Field site")
    parser.add_argument("--size-m", type=float, default=500)
    parser.add_argument("--name", default="wind_tunnel")
    args = parser.parse_args(argv)
    try:
        if (args.lat is None) != (args.lon is None):
            raise ValueError('provide both latitude and longitude')
        landmark = None if args.lat is None else dict(lat=args.lat, lon=args.lon, label=args.label)
        manifest = prepare(args.metadata.expanduser(), args.output_dir.expanduser(), landmark, args.size_m, args.name)
    except (KeyError, OSError, TypeError, ValueError, Image.DecompressionBombError) as exc:
        parser.error(str(exc))
    print(json.dumps(manifest, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
