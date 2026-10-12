"""The station program: collects the frames of every source, records them, and serves the
page in web/ together with one live stream of those frames.

    GET  /            the page (web/index.html and its files)
    GET  /events      the live stream (server-sent events, one JSON object per frame)
    POST /stop        end the flight: passed to the Pi
    POST /record      start or stop a recording (the REC button)

Recordings are short, one folder each under logs/ground/: one starts by itself when the
vehicle arms and ends a few seconds after it disarms, and the REC button starts and stops one
by hand. The Pi's run folder and PX4's log are the flight's records; this one is what the
station received, for replaying the screen.

Only this computer can reach it (127.0.0.1). Standard library only.
"""
import collections
import datetime
import functools
import http.server
import json
import math
from pathlib import Path
import queue
import threading
import time

from .sources import ROOT, ReplaySource

WEB_DIR = Path(__file__).resolve().parent / "web"
BATTERY_LOW_V_PER_CELL = 3.5
HISTORY_S = 30.0            # a page that opens late is first sent this much of the past
PREROLL_S = 5.0             # a recording starts with this much of what came before it
AFTER_DISARM_S = 5.0        # a recording started by arming goes on this long after the disarm


def vehicle_hello():
    """What the page needs to know about the vehicle, from the settings files."""
    from tvc_control.config import load, load_flight, load_px4, load_vehicle_params
    from tvc_control.physics.environment import feet_from_settings

    vehicle, flight, params, px4 = load(), load_flight(), load_vehicle_params(), load_px4()
    model = vehicle.raw["gazebo_model"]
    body = model["body"]
    cg = vehicle.cg
    return dict(
        configuration=dict(id=px4.get("configuration_id"), mounting=px4["mounting"],
                           provenance="station_settings", deployed_configuration_verified=False),
        metadata_note="Display geometry uses this laptop's settings; the deployed vehicle configuration is not verified.",
        max_tilt_deg=float(flight["stops"]["max_tilt_deg"]),
        link_timeout_s=float(flight["stops"]["link_timeout_s"]),
        pilot_lean_deg=float(flight["control"]["pilot_lean_deg"]),
        cap_fraction=float(flight["flight"]["cap_fraction"]),
        weight_n=params.m * params.g,
        battery_low_v=3 * BATTERY_LOW_V_PER_CELL,
        gimbal_deg=dict(inner=[math.degrees(params.delta_min[0]), math.degrees(params.delta_max[0])],
                        outer=[math.degrees(params.delta_min[1]), math.degrees(params.delta_max[1])]),
        # Heights from the gimbal pivot, as in vehicle.yaml.
        shape=dict(top=body["top_z_mm"] / 1000.0, bottom=body["bottom_z_mm"] / 1000.0,
                   radius=body["radius_mm"] / 1000.0, rotor_radius=model["rotor_radius_mm"] / 1000.0,
                   rotor_z=0.5 * (model["rotor_a"]["z_mm"] + model["rotor_b"]["z_mm"]) / 1000.0,
                   feet=[[f[0] + cg[0], f[1] + cg[1], f[2] + cg[2]] for f in feet_from_settings(vehicle)],
                   cg_z=cg[2]))


def recording_hello(path):
    """Restore the recording's display metadata without consulting current settings.

    Old telemetry JSONL files did not record geometry or coordinate configuration.
    Their numbers remain playable, but a current shape would make a false claim
    about the old vehicle's axes. Missing/invalid metadata therefore stays unknown.
    """
    try:
        metadata = json.loads(Path(path).with_name("metadata.json").read_text(encoding="utf-8"))
        hello = metadata["vehicle"]
        if metadata["schema_version"] != 1 or not isinstance(hello, dict):
            raise ValueError("unsupported metadata")
        for key in ("max_tilt_deg", "link_timeout_s", "pilot_lean_deg", "cap_fraction",
                    "weight_n", "battery_low_v"):
            if not math.isfinite(hello[key]) or hello[key] < 0:
                raise ValueError("invalid display limit")
        shape = hello["shape"]
        for key in ("top", "bottom", "radius", "rotor_radius", "rotor_z", "cg_z"):
            if not math.isfinite(shape[key]):
                raise ValueError("invalid geometry")
        if not shape["feet"] or any(len(foot) != 3 or any(not math.isfinite(v) for v in foot)
                                    for foot in shape["feet"]):
            raise ValueError("invalid feet")
        for axis in ("inner", "outer"):
            bounds = hello["gimbal_deg"][axis]
            if len(bounds) != 2 or not all(math.isfinite(v) for v in bounds) or bounds[0] >= bounds[1]:
                raise ValueError("invalid gimbal limits")
        if not isinstance(hello["configuration"], dict):
            raise ValueError("invalid configuration")
        hello["metadata_note"] = "Replay uses the station settings saved with this recording."
        return hello
    except (OSError, ValueError, KeyError, TypeError, OverflowError):
        return dict(shape=None, configuration=dict(id=None, provenance="unrecorded"),
                    max_tilt_deg=None, link_timeout_s=None, pilot_lean_deg=None,
                    cap_fraction=None, weight_n=None, battery_low_v=None, gimbal_deg=None,
                    metadata_note="Recording has no usable vehicle metadata: geometry, frame configuration "
                                  "and limits are unknown. Recorded telemetry is shown unchanged.")


def with_rotation(part):
    """Add what the page draws the attitude from: the rotation matrix world <- body, and the
    lean of the thrust axis as (degrees to the right, degrees forward)."""
    from tvc_control.control.mathx import euler_to_quat, quat_to_rotmat

    angles = [part.get(key) for key in ("pitch", "yaw", "roll")] if "att" not in part else part["att"]
    if angles is None or any(a is None for a in angles):
        return
    R = quat_to_rotmat(euler_to_quat(*(math.radians(a) for a in angles)))
    x, y, z = R[0][2], R[1][2], R[2][2]             # the thrust axis in the world
    side = math.hypot(x, y)
    tilt = math.degrees(math.atan2(side, z))
    part["R"] = [[round(float(v), 5) for v in row] for row in R]
    part["lean"] = [round(-y / side * tilt, 3), round(x / side * tilt, 3)] if side > 1e-9 else [0.0, 0.0]


class Hub(threading.Thread):
    """Takes every frame off the sources' queue, records it, and hands it to each open page."""

    def __init__(self, frames, record_dir=None, auto_record=True, vehicle_metadata=None):
        super().__init__(daemon=True)
        self.frames = frames
        self.listeners = set()
        self.history = collections.deque()          # (time, frame as text)
        self.lock = threading.Lock()
        self.record_dir = Path(record_dir) if record_dir else None
        # Freeze the same display/configuration snapshot that the page receives.
        selected = vehicle_metadata if vehicle_metadata is not None else vehicle_hello() if record_dir else None
        self.vehicle_metadata = json.loads(json.dumps(selected))
        self.auto_record = auto_record
        self.rec_lock = threading.RLock()
        self.preroll = collections.deque()          # (time, frame as it arrived, as text)
        self.recording = self.events = self.folder = None
        self.rec_since = self.rec_kind = None
        self.rec_frames = 0
        self._armed = False
        self._disarmed_at = None

    # --- recording ---------------------------------------------------------------------------
    def rec_state(self):
        """What the page shows next to the REC button."""
        # A browser/observer must not see a half-opened or half-closed recording.
        with self.rec_lock:
            folder = ""
            if self.folder:
                try:
                    folder = str(self.folder.relative_to(ROOT)).replace("\\", "/")
                except ValueError:
                    folder = str(self.folder)
            return dict(possible=self.record_dir is not None, on=self.recording is not None, folder=folder,
                        since=self.rec_since, kind=self.rec_kind, frames=self.rec_frames, auto=self.auto_record)

    def start_recording(self, kind, t=None):
        """Open a new folder and begin it with the last PREROLL_S seconds. kind: flight or manual."""
        with self.rec_lock:
            if self.record_dir is None or self.recording is not None:
                return False
            self.folder = self.record_dir / (datetime.datetime.now().strftime("%Y%m%d_%H%M%S") + "_" + kind)
            self.folder.mkdir(parents=True, exist_ok=True)
            (self.folder / "metadata.json").write_text(
                json.dumps(dict(schema_version=1, vehicle=self.vehicle_metadata), indent=2) + "\n",
                encoding="utf-8", newline="\n")
            self.recording = open(self.folder / "telemetry.jsonl", "w", encoding="utf-8", newline="\n")
            self.events = open(self.folder / "events.txt", "w", encoding="utf-8", newline="\n")
            self.rec_since, self.rec_kind, self.rec_frames = t or time.time(), kind, 0
            for _, text in self.preroll:
                self._write(json.loads(text), text)
        self.announce("station: recording started (%s): %s" % (kind, self.rec_state()["folder"]))
        return True

    def stop_recording(self):
        with self.rec_lock:
            if self.recording is None:
                return False
            self.recording.close()
            self.events.close()
            self.recording = self.events = None
            frames, self.rec_since, self.rec_kind = self.rec_frames, None, None
        self.announce("station: recording stopped, %d frames: %s" % (frames, self.rec_state()["folder"]))
        return True

    def announce(self, text):
        self.frames.put(dict(src="station", t=time.time(), event=text, rec=self.rec_state()))

    def _write(self, frame, text):
        self.recording.write(text + "\n")
        self.rec_frames += 1
        if "event" in frame:
            self.events.write("%s  %s\n" % (
                datetime.datetime.fromtimestamp(frame["t"]).strftime("%H:%M:%S.%f")[:-3], frame["event"]))
            self.events.flush()

    def _auto(self, frame):
        """A flight records itself: from arming until AFTER_DISARM_S after the disarm."""
        ap = frame.get("ap")
        if not ap or "armed" not in ap:
            return
        armed, t = bool(ap["armed"]), frame["t"]
        if armed and not self._armed and self.auto_record:
            self.start_recording("flight", t)
        if armed:
            self._disarmed_at = None
        elif self._armed:
            self._disarmed_at = t
        elif self._disarmed_at is not None and t - self._disarmed_at >= AFTER_DISARM_S:
            self._disarmed_at = None
            if self.rec_kind == "flight":
                self.stop_recording()
        self._armed = armed

    def run(self):
        last_flush = time.time()
        while True:
            frame = self.frames.get()
            raw = json.dumps(frame, separators=(",", ":"))
            if frame.get("src") != "station":
                self.preroll.append((frame["t"], raw))
                while self.preroll[0][0] < frame["t"] - PREROLL_S:
                    self.preroll.popleft()
            self._auto(frame)
            with self.rec_lock:
                if self.recording:
                    self._write(frame, raw)
                    if frame["t"] - last_flush > 1.0:
                        self.recording.flush()
                        last_flush = frame["t"]
            for part in (frame.get("ctl"), frame.get("radio")):
                if part:
                    with_rotation(part)
            text = json.dumps(frame, separators=(",", ":"))
            with self.lock:
                self.history.append((frame["t"], text))
                while self.history[0][0] < frame["t"] - HISTORY_S:
                    self.history.popleft()
                for listener in list(self.listeners):
                    try:
                        listener.put_nowait(text)
                    except queue.Full:              # a page that stopped reading
                        self.listeners.discard(listener)

    def listen(self):
        listener = queue.Queue(maxsize=4000)
        with self.lock:
            for _, text in self.history:
                listener.put_nowait(text)
            self.listeners.add(listener)
        return listener

    def leave(self, listener):
        with self.lock:
            self.listeners.discard(listener)


class Handler(http.server.SimpleHTTPRequestHandler):
    hub = None
    hello = None
    send_stop = None

    def end_headers(self):
        # Always load the files as they are on disk now.
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def log_message(self, *args):
        pass

    def do_GET(self):
        if self.path.split("?")[0] != "/events":
            return super().do_GET()
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.end_headers()
        listener = self.hub.listen()
        try:
            hello = dict(self.hello, rec=self.hub.rec_state())
            self.wfile.write(b"data: " + json.dumps(dict(hello=hello)).encode() + b"\n\n")
            self.wfile.flush()
            while True:
                try:
                    text = listener.get(timeout=5.0)
                except queue.Empty:
                    text = None
                self.wfile.write(b": keep-alive\n\n" if text is None else b"data: " + text.encode() + b"\n\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionError, OSError):
            pass
        finally:
            self.hub.leave(listener)

    def do_POST(self):
        if self.path == "/stop":
            answer = dict(sent=bool(self.send_stop()))
        elif self.path == "/record":
            if self.hub.recording is None:
                self.hub.start_recording("manual")
            else:
                self.hub.stop_recording()
            answer = self.hub.rec_state()
        else:
            self.send_error(404)
            return
        body = json.dumps(answer).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)


def serve(frames, sources, title, port=8770, record_dir=None, auto_record=True):
    """Start the hub and the web server. Returns (server, url); server.serve_forever() runs it."""
    replay = next((source for source in sources if isinstance(source, ReplaySource)), None)
    vehicle = recording_hello(replay.path) if replay is not None else vehicle_hello()
    hub = Hub(frames, record_dir, auto_record, vehicle_metadata=vehicle)
    hub.start()
    names = sorted({name for source in sources for name in source.provides})

    def send_stop():
        sent = [source.send("stop operator stop (ground station)") for source in sources]
        frames.put(dict(src="station", t=time.time(), event="station: STOP %s" % (
            "sent to the Pi" if any(sent) else "NOT sent: no link to the Pi")))
        return any(sent)

    Handler.hub = hub
    Handler.send_stop = staticmethod(send_stop)
    Handler.hello = dict(vehicle, title=title, sources=names,
                         can_stop=any(source.can_stop for source in sources))
    server = http.server.ThreadingHTTPServer(
        ("127.0.0.1", port), functools.partial(Handler, directory=str(WEB_DIR)))
    server.daemon_threads = True
    return server, "http://localhost:%d/" % port
