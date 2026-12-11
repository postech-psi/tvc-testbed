"""Plot GPS receiver observations from a ground-station telemetry.jsonl recording.

    python tools/analysis/gps_report.py RECORDING --plot out/gps.png
    python tools/analysis/gps_report.py RECORDING --outdoor-at 14:23:05

Use the first station "outdoors" marker, or override it with an observed KST time
within this recording. The output JSON and figure use station receipt times.
When the offline imagery is available, a second PNG overlays the measured path.
"""
import argparse
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
import json
import math
from pathlib import Path
from statistics import median
from textwrap import fill

KST = timezone(timedelta(hours=9))
STALE_S = 3.0              # same freshness criterion as the live station
HOLD_S = 10.0
EARTH_RADIUS_M = 6371008.8
DEFAULT_BASEMAP = Path(__file__).resolve().parents[2] / "ground_station/web/local_map/wind_tunnel.json"
MAP_OUTPUT_TAG = "tvc-gps-report-satellite-v1"


@dataclass
class Sample:
    t: float
    gps: dict
    gap_before: bool

    @property
    def valid(self):
        return self.gps.get("fix") in (3, 4, 5, 6)


def finite(value):
    return isinstance(value, (float, int)) and not isinstance(value, bool) and math.isfinite(value)


def read(path):
    samples, markers = [], []
    start, end = math.inf, -math.inf
    gap = True
    with path.open(encoding="utf-8") as stream:
        for i, line in enumerate(stream, 1):
            if not line.strip():
                continue
            try:
                frame = json.loads(line)
            except json.JSONDecodeError as exc:
                if not line.endswith("\n"):  # the recorder may still be writing its last frame
                    break
                raise ValueError(f"invalid JSON at line {i}") from exc
            t = frame.get("t")
            if not finite(t):
                raise ValueError(f"missing station timestamp at line {i}")
            start, end = min(start, t), max(end, t)
            if frame.get("src") == "station" and frame.get("gps_marker") == "outdoors":
                markers.append(t)
            if frame.get("src") != "radio" or "radio" not in frame:
                continue
            gps = (frame["radio"] or {}).get("gps") or {}
            sample_t = gps.get("sample_t")
            if not finite(sample_t) or t - sample_t >= STALE_S:
                gap = True
                continue
            if samples and sample_t <= samples[-1].t:
                continue   # other radio messages republish cached GPS samples
            gap = gap or bool(samples and sample_t - samples[-1].t >= STALE_S)
            samples.append(Sample(sample_t, gps, gap))
            gap = False
    if start == math.inf:
        raise ValueError("recording has no complete frames")
    if samples:
        start = min(start, samples[0].t)
    return samples, sorted(markers), start, end


def outdoor_time(clock, start, end):
    """Resolve a KST clock reading within the recorded days, including a midnight crossing."""
    reading = datetime.strptime(clock, "%H:%M:%S").time()
    day = datetime.fromtimestamp(start, KST).date()
    stamp = datetime.combine(day, reading, KST).timestamp()
    if stamp < math.floor(start):
        stamp += 86400
    if stamp > end or stamp + 86400 <= end:
        raise ValueError("--outdoor-at must identify one time within this recording (HH:MM:SS KST)")
    return stamp


def coordinates(sample):
    lat, lon = sample.gps.get("lat_deg"), sample.gps.get("lon_deg")
    if (sample.valid and finite(lat) and abs(lat) <= 90 and finite(lon) and abs(lon) <= 180):
        return lat, lon
    return None


def local_track(samples):
    """Small-area east/north projection from the first valid point; gaps stay visible."""
    origin, points = None, []
    for sample in samples:
        if sample.gap_before:
            points.append((math.nan, math.nan))
        coord = coordinates(sample)
        if coord is None:
            points.append((math.nan, math.nan))
            continue
        if origin is None:
            origin = coord
        lat, lon = coord
        dlon = (lon - origin[1] + 180) % 360 - 180
        east = EARTH_RADIUS_M * math.cos(math.radians(origin[0])) * math.radians(dlon)
        north = EARTH_RADIUS_M * math.radians(lat - origin[0])
        points.append((east, north))
    return points


def summary(samples, outdoor):
    scoped = [s for s in samples if outdoor is None or s.t >= outdoor]
    first = next((s.t for s in scoped if s.valid), None)
    begin = confirmed = None
    longest = 0.0
    for s in scoped:
        if not s.valid:
            begin = None
            continue
        if begin is None or s.gap_before:
            begin = s.t
        longest = max(longest, s.t - begin)
        if confirmed is None and s.t - begin >= HOLD_S:
            confirmed = s.t
    valid_n = sum(s.valid for s in samples)
    outdoor_samples = scoped if outdoor is not None else []
    satellites = [s.gps["satellites"] for s in samples if finite(s.gps.get("satellites"))]
    outdoor_satellites = [s.gps["satellites"] for s in outdoor_samples if finite(s.gps.get("satellites"))]
    outdoor_hacc = [s.gps["hacc_m"] for s in outdoor_samples if s.valid and finite(s.gps.get("hacc_m"))]
    return dict(gps_samples=len(samples), fix_3d_samples=valid_n,
                fix_3d_samples_with_coordinates=sum(coordinates(s) is not None for s in samples),
                recorded_fix_types=sorted({s.gps["fix"] for s in samples if isinstance(s.gps.get("fix"), int)}),
                outdoor_marker_kst=datetime.fromtimestamp(outdoor, KST).isoformat() if outdoor is not None else None,
                first_3d_after_outdoor_s=round(first - outdoor, 2) if outdoor is not None and first is not None else None,
                sustained_10s_confirmed_after_outdoor_s=round(confirmed - outdoor, 2)
                if outdoor is not None and confirmed is not None else None,
                longest_observed_3d_span_s=round(longest, 2),
                span_scope="after outdoor marker" if outdoor is not None else "whole recording",
                satellites_minmax=[min(satellites), max(satellites)] if satellites else None,
                outdoor_samples=len(outdoor_samples) if outdoor is not None else None,
                outdoor_sample_window_after_marker_s=[round(s.t - outdoor, 2) for s in
                                                     (outdoor_samples[0], outdoor_samples[-1])] if outdoor_samples else None,
                outdoor_sample_span_s=round(outdoor_samples[-1].t - outdoor_samples[0].t, 2) if outdoor_samples else None,
                outdoor_satellites_minmax=[min(outdoor_satellites), max(outdoor_satellites)] if outdoor_satellites else None,
                outdoor_3d_receiver_hacc_median_m=round(median(outdoor_hacc), 3) if outdoor_hacc else None,
                gap_break_s=STALE_S)


def plot(samples, start, end, outdoor, result, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.ticker import MaxNLocator

    fig = plt.figure(figsize=(11, 6.6), layout="constrained")
    grid = fig.add_gridspec(3, 2, width_ratios=(1.45, 1))
    timeline = [fig.add_subplot(grid[i, 0]) for i in range(3)]
    track = fig.add_subplot(grid[:, 1])
    fig.suptitle("GPS reception  |  " + datetime.fromtimestamp(start, KST).strftime("%Y-%m-%d  %H:%M:%S KST"),
                 fontsize=15, fontweight="bold")
    times, fixes, satellites, accuracies = [], [], [], []
    for s in samples:
        if s.gap_before:
            for series in (times, fixes, satellites, accuracies):
                series.append(math.nan)
        times.append(s.t - start)
        fix = s.gps.get("fix")
        fixes.append(fix)
        satellites.append(s.gps.get("satellites"))
        accuracies.append(s.gps.get("hacc_m") if fix in (2, 3, 4, 5, 6) else None)
    labels = ("Receiver fix type", "Satellites", "Receiver horizontal\naccuracy estimate (m)")
    empty = ("No fix reports", "No satellite counts reported", "No horizontal accuracy estimate reported")
    last_measured_axis = None
    for ax, data, label, color, missing in zip(timeline, (fixes, satellites, accuracies), labels,
                                               ("#245887", "#207c6a", "#92571a"), empty):
        ax.plot(times, data, ".-", markersize=3, lw=1, c=color,
                drawstyle="steps-post" if ax is timeline[0] else "default")
        ax.set(xlim=(0, max(1, end - start)), ylabel=label)
        if not any(finite(value) for value in data):
            ax.set(xticks=[], yticks=[])
            ax.text(.5, .5, missing, ha="center", va="center", color="#59636b", transform=ax.transAxes)
            continue
        last_measured_axis = ax
        ax.grid(alpha=0.22)
        if outdoor is not None:
            ax.axvline(outdoor - start, c="#ba3d33", lw=1.2, ls="--", label="Outdoors (marked)")
    if outdoor is not None and result["recorded_fix_types"]:
        observed = result["first_3d_after_outdoor_s"]
        if observed is not None:
            timeline[0].axvline(outdoor - start + observed, c="#207c6a", ls=":", lw=1.4,
                                label=f"First measured 3D (+{observed:.1f} s)")
        timeline[0].legend(loc="upper right", fontsize=8)
    timeline[0].set_ylim(bottom=-.35, top=max(3, max(result["recorded_fix_types"], default=0)) + .35)
    if result["recorded_fix_types"]:
        timeline[0].set_yticks(sorted({0, 1, 2, 3, *result["recorded_fix_types"]}))
    timeline[0].set_title("Receiver samples  ·  3–6 = measured 3D fix", loc="left", fontsize=11)
    if result["satellites_minmax"] is not None:
        # Leave room under a measured zero while restricting tick labels to whole counts.
        top = max(6, result["satellites_minmax"][1] + 1)
        timeline[1].set_ylim(-0.2, top)
        timeline[1].yaxis.set_major_locator(MaxNLocator(nbins=6, integer=True))
    if last_measured_axis is not None:
        last_measured_axis.set_xlabel("Seconds from recording start")
    track.set_title("3D-fix positions from the first point")
    if result["fix_3d_samples_with_coordinates"]:
        track.set(xlabel="East (m)", ylabel="North (m)", aspect="equal")
        track.grid(alpha=.22)
        x, y = zip(*local_track(samples))
        track.plot(x, y, ".-", c="#245887", lw=1, markersize=3)
        track.scatter([0], [0], marker="+", s=100, c="#ba3d33", label="First point")
        track.legend(fontsize=8)
    else:
        track.set(xticks=[], yticks=[])
        track.text(.5, .5, "No 3D positions recorded", ha="center", va="center", color="#59636b", transform=track.transAxes)
    fig.savefig(path, dpi=145)
    plt.close(fig)


class Basemap:
    """North-up Web Mercator raster expressed in local metres at its centre latitude."""

    def __init__(self, manifest):
        from PIL import Image

        meta = json.loads(manifest.read_text(encoding="utf-8"))
        self.west, self.south, self.east, self.north = (meta[k] for k in ("west", "south", "east", "north"))
        if not (-180 <= self.west < self.east <= 180 and -85.05113 <= self.south < self.north <= 85.05113):
            raise ValueError("invalid Web Mercator bounds")
        self.scale = 6378137 * math.cos(math.radians((self.south + self.north) / 2))
        self.width, self.height = self.xy(self.north, self.east)
        with Image.open(manifest.parent / meta["image"]) as image:
            if image.size != (meta["width_px"], meta["height_px"]):
                raise ValueError("basemap raster dimensions differ from manifest")
            self.image = image.convert("RGB")
        landmark = meta["landmark"]
        self.landmark = self.xy(landmark["lat"], landmark["lon"])
        self.label = landmark["label"]
        self.credit = str(meta.get("attribution") or meta["source"])
        self.source, self.fetched = str(meta["source"]), str(meta["fetched"])

    def xy(self, lat, lon):
        def mercator_y(latitude):
            return math.asinh(math.tan(math.radians(latitude)))
        return (self.scale * math.radians(lon - self.west),
                self.scale * (mercator_y(lat) - mercator_y(self.south)))

    def track(self, samples):
        """Break the polyline when a sample is invalid, outside coverage or follows a gap."""
        line, positions = [], []
        outside = 0
        for sample in samples:
            coord = coordinates(sample)
            if coord is None or sample.gap_before:
                line.append((math.nan, math.nan))
            if coord is None:
                continue
            lat, lon = coord
            if not (self.west <= lon <= self.east and self.south <= lat <= self.north):
                line.append((math.nan, math.nan))
                outside += 1
                continue
            xy = self.xy(lat, lon)
            line.append(xy)
            positions.append(xy)
        return line, positions, outside


def crop_extent(positions, basemap):
    """Fit a short walk with context; keep the viewport inside the offline photograph."""
    xs, ys = zip(*(positions or [basemap.landmark]))
    side = max(35 if positions else 160, 1.45 * (max(xs) - min(xs)), 1.45 * (max(ys) - min(ys)))
    def interval(values, limit):
        size = min(side, limit)
        low = min(max(0, (min(values) + max(values) - size) / 2), limit - size)
        return low, low + size
    return (*interval(xs, basemap.width), *interval(ys, basemap.height))


def satellite_plot(basemap, samples, start, result, path):
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    from matplotlib.patches import Rectangle

    line, positions, outside = basemap.track(samples)
    view = crop_extent(positions, basemap)
    xmin, xmax, ymin, ymax = view
    extent = (0, basemap.width, 0, basemap.height)
    fig = plt.figure(figsize=(10, 7.5), layout="constrained")
    grid = fig.add_gridspec(2, 2, width_ratios=[3.2, 1.35], height_ratios=[1.1, 1.25])
    ax = fig.add_subplot(grid[:, 0])
    locator = fig.add_subplot(grid[0, 1])
    info = fig.add_subplot(grid[1, 1])
    fig.suptitle("GPS receiver track   |   " + datetime.fromtimestamp(start, KST).strftime("%Y-%m-%d  %H:%M KST"),
                 fontsize=16, fontweight="bold")
    for image_ax in (ax, locator):
        image_ax.imshow(basemap.image, extent=extent, origin="upper", interpolation="bilinear")
        image_ax.set(xticks=[], yticks=[])
        image_ax.scatter(*basemap.landmark, marker="D", s=60, facecolor="#ffd05d",
                         edgecolor="#28271d", linewidth=1, zorder=5)
    ax.set(xlim=(xmin, xmax), ylim=(ymin, ymax), title="Recorded positions")
    locator.set(xlim=(0, basemap.width), ylim=(0, basemap.height), title="Image coverage")
    locator.add_patch(Rectangle((xmin, ymin), xmax - xmin, ymax - ymin,
                                fill=False, edgecolor="white", linewidth=1.6))
    if positions:
        xs, ys = zip(*line)
        ax.plot(xs, ys, linewidth=3.2, color="#172622", alpha=.75)
        ax.plot(xs, ys, ".-", linewidth=1.5, markersize=4, color="#67ffe0")
        ax.scatter(*positions[0], marker="o", s=78, facecolors="none", edgecolors="white", linewidths=1.4)
        ax.scatter(*positions[-1], marker="x", s=58, color="#ff7970", linewidths=1.8)
    # The raster's horizontal units are local ground metres, accounting for Mercator scale.
    span = xmax - xmin
    scale_unit = 10 ** math.floor(math.log10(span * .28))
    scale_bar = max(v * scale_unit for v in (1, 2, 5) if v * scale_unit <= span * .28)
    left, bottom = xmin + span * .045, ymin + (ymax - ymin) * .06
    ax.plot([left, left + scale_bar], [bottom, bottom], linewidth=5, color="#222")
    ax.plot([left, left + scale_bar], [bottom, bottom], linewidth=2.5, color="white")
    badge = dict(facecolor="#172522", edgecolor="none", alpha=.8, pad=2.5)
    ax.annotate(f"{scale_bar:g} m", (left, bottom), xytext=(0, 5), textcoords="offset points",
                fontsize=9, color="white", bbox=badge)
    ax.text(.96, .97, "↑ N", ha="right", va="top", transform=ax.transAxes, color="white", bbox=badge)
    if not positions:
        note = "3D positions outside this image" if outside else "No measured 3D positions"
        ax.text(.5, .04, note, ha="center", va="bottom", transform=ax.transAxes, color="white", bbox=badge)
    no_coordinates = result["fix_3d_samples"] - result["fix_3d_samples_with_coordinates"]
    info.set_axis_off()
    family = ["DejaVu Sans"]
    installed = {font.name for font in font_manager.fontManager.ttflist}
    family.extend(name for name in ("Malgun Gothic", "Noto Sans CJK KR", "Apple SD Gothic Neo") if name in installed)
    info.text(0, .98, basemap.label, fontfamily=family, fontsize=12, va="top", weight="bold", wrap=True)
    info.text(0, .84, "Gold diamond   Map landmark\nWhite box   Detail shown at left", va="top", fontsize=10)
    lines = [f"On image   {len(positions):,}", f"Outside image   {outside:,}",
             f"3D fixes without coordinates   {no_coordinates:,}"]
    if positions:
        lines += ["", "Cyan   Measured receiver track", "White ring   First shown", "Red cross   Last shown"]
    info.text(0, .62, "\n".join(lines), va="top", fontsize=10, linespacing=1.55)
    credit = basemap.credit if basemap.credit == basemap.source else f"{basemap.source} · {basemap.credit}"
    fig.supxlabel(fill(f"Imagery: {credit}  |  Retrieved {basemap.fetched}", width=110),
                  fontfamily=family, fontsize=8, color="#47545a")
    fig.savefig(path, dpi=150, metadata={"Description": MAP_OUTPUT_TAG})
    plt.close(fig)
    return dict(map_plot=str(path), map_samples_drawn=len(positions), map_samples_outside=outside)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("recording", type=Path)
    parser.add_argument("--plot", type=Path, help="PNG output (default: gps_report.png beside the recording)")
    parser.add_argument("--outdoor-at", help="override the first station outdoors marker, HH:MM:SS KST")
    parser.add_argument("--basemap", type=Path, default=DEFAULT_BASEMAP,
                        help="offline imagery manifest (default: POSTECH wind tunnel)")
    args = parser.parse_args(argv)
    try:
        samples, markers, start, end = read(args.recording)
        outdoor = outdoor_time(args.outdoor_at, start, end) if args.outdoor_at else next(iter(markers), None)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    path = args.plot or args.recording.with_name("gps_report.png")
    path.parent.mkdir(parents=True, exist_ok=True)
    result = summary(samples, outdoor)
    result.update(recording_duration_s=round(end - start, 2), station_outdoor_markers=len(markers),
                  marker_source="--outdoor-at" if args.outdoor_at
                  else "station" if markers else None, plot=str(path))
    plot(samples, start, end, outdoor, result, path)
    map_path = path.with_name(path.stem + "_map.png")
    try:
        basemap = Basemap(args.basemap)
    except (OSError, KeyError, TypeError, ValueError) as exc:
        result.update(map_plot=None, map_error=str(exc))
        # Only discard a companion previously written by this tool.
        if map_path.is_file() and not map_path.is_symlink():
            from PIL import Image
            try:
                with Image.open(map_path) as image:
                    previous_map = image.info.get("Description") == MAP_OUTPUT_TAG
            except OSError:
                previous_map = False
            if previous_map:
                map_path.unlink()
    else:
        result.update(satellite_plot(basemap, samples, start, result, map_path))
    print(json.dumps(result, indent=2, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
