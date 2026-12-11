"""The station program: collects the frames of every source, records them, and serves the
page in web/ together with one live stream of those frames.

    GET  /            the page (web/index.html and its files)
    GET  /events      the live stream (server-sent events, one JSON object per frame)
    POST /stop        end the flight: passed to the Pi
    POST /record      start or stop a recording (the REC button)
    POST /gps/outdoors  mark the operator's arrival under open sky in a manual recording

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
import re
import threading
import time
import uuid

from .sources import ROOT, PiSource, ReplaySource
from .runs import DISARMED_UNKNOWN, RunControl

WEB_DIR = Path(__file__).resolve().parent / "web"
BATTERY_LOW_V_PER_CELL = 3.5
HISTORY_S = 30.0            # a page that opens late is first sent this much of the past
PREROLL_S = 5.0             # a recording starts with this much of what came before it
AFTER_DISARM_S = 5.0        # a recording started by arming goes on this long after the disarm


def vehicle_hello():
    """What the page needs to know about the vehicle, from the settings files."""
    from tvc_control.config import load, load_flight, load_px4, load_vehicle_params
    from tvc_control.control.sequence import FlightProfile, FlightSequence
    from tvc_control.physics.environment import feet_from_settings

    vehicle, flight, params, px4 = load(), load_flight(), load_vehicle_params(), load_px4()
    model = vehicle.raw["gazebo_model"]
    body = model["body"]
    cg = vehicle.cg
    sequence = FlightSequence(FlightProfile(**flight["flight"]), params.m * params.g,
                              params.T_min, params.T_max)
    return dict(
        configuration=dict(id=px4.get("configuration_id"), mounting=px4["mounting"],
                           provenance="station_settings", deployed_configuration_verified=False),
        metadata_note="Display geometry uses this laptop's settings; the deployed vehicle configuration is not verified.",
        max_tilt_deg=float(flight["stops"]["max_tilt_deg"]),
        link_timeout_s=float(flight["stops"]["link_timeout_s"]),
        pilot_lean_deg=float(flight["control"]["pilot_lean_deg"]),
        cap_fraction=sequence.cap_n / sequence.weight_n,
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
        self.outdoor_at = None
        self.rec_frames = 0
        self._armed = False
        self._disarmed_at = None
        self.arming = None
        self.pi_link = None
        self.autopilot = None
        self.autopilot_at = -math.inf
        self.radio = None
        self.radio_at = -math.inf
        self.control = None
        self.control_at = -math.inf
        self.arming_at = -math.inf
        self.arm_requested_at = -math.inf
        self.arm_request_id = None
        self.arm_completed_id = None
        self.arm_check_pending = False

    def network_disarmed(self):
        """Only a fresh PX4 radio heartbeat proves disarm without an on-demand DDS check.

        The bridge republishes cached vehicle_status, so a fresh bridge heartbeat
        is not proof that its DISARMED value still belongs to a live PX4 sample.
        """
        with self.lock:
            states = []
            if self.autopilot is not None and 0 <= time.monotonic() - self.autopilot_at <= 0.5:
                ap = self.autopilot
                if ap.get('armed') is True:
                    states.append(True)
            if self.radio is not None and 0 <= time.monotonic() - self.radio_at <= 2.0:
                stamp = self.radio.get('heartbeat_t')
                if isinstance(stamp, (int, float)) and 0 <= time.time() - stamp <= 2.0:
                    states.append(self.radio.get('armed'))
            if any(state is True for state in states):
                return False, 'Network changes require the vehicle to be disarmed'
            if not any(state is False for state in states):
                return False, DISARMED_UNKNOWN
            return True, ''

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
                        since=self.rec_since, kind=self.rec_kind, frames=self.rec_frames, auto=self.auto_record,
                        outdoor_at=self.outdoor_at)

    def start_recording(self, kind, t=None):
        """Open a new folder and begin it with the last PREROLL_S seconds. kind: flight or manual."""
        with self.rec_lock:
            if self.record_dir is None or self.recording is not None:
                return False
            self.folder = self.record_dir / (datetime.datetime.now().strftime("%Y%m%d_%H%M%S") + "_" + kind)
            try:
                self.folder.mkdir(parents=True, exist_ok=True)
                (self.folder / "metadata.json").write_text(
                    json.dumps(dict(schema_version=1, vehicle=self.vehicle_metadata), indent=2) + "\n",
                    encoding="utf-8", newline="\n")
                self.recording = open(self.folder / "telemetry.jsonl", "w", encoding="utf-8", newline="\n")
                self.events = open(self.folder / "events.txt", "w", encoding="utf-8", newline="\n")
            except OSError as error:
                self._recording_failed(error)
                return False
            self.rec_since, self.rec_kind, self.rec_frames = t or time.time(), kind, 0
            self.outdoor_at = None
            for _, text in self.preroll:
                if not self._write(json.loads(text), text):
                    return False
        self.announce("station: recording started (%s): %s" % (kind, self.rec_state()["folder"]))
        return True

    def stop_recording(self):
        with self.rec_lock:
            if self.recording is None:
                return False
            error = self._close_recording()
            frames = self.rec_frames
        if error is not None:
            self.announce("station: recording stopped with a file error: %s" % error)
            return True
        self.announce("station: recording stopped, %d frames: %s" % (frames, self.rec_state()["folder"]))
        return True

    def _close_recording(self):
        streams = (self.recording, self.events)
        self.recording = self.events = self.rec_since = self.rec_kind = None
        error = None
        for stream in streams:
            if stream is not None:
                try:
                    stream.close()
                except OSError as closing_error:
                    error = closing_error
        return error

    def _recording_failed(self, error):
        self._close_recording()
        self.announce("station: recording stopped with a file error: %s" % error)

    def mark_outdoors(self):
        """Persist one operator marker per manual recording, including on double-click."""
        with self.rec_lock:
            if self.rec_kind == "manual" and self.outdoor_at is None:
                self.outdoor_at = time.time()
                frame = dict(src="station", t=self.outdoor_at, gps_marker="outdoors",
                             event="station: GPS outdoors", rec=self.rec_state())
                text = json.dumps(frame, separators=(",", ":"))
                if not self._write(frame, text, flush=True):
                    return self.rec_state()
                self.publish(frame["t"], text)
            return self.rec_state()

    def announce(self, text):
        self.frames.put(dict(src="station", t=time.time(), event=text, rec=self.rec_state()))

    def _write(self, frame, text, flush=False):
        try:
            self.recording.write(text + "\n")
            self.rec_frames += 1
            if "event" in frame:
                self.events.write("%s  %s\n" % (
                    datetime.datetime.fromtimestamp(frame["t"]).strftime("%H:%M:%S.%f")[:-3], frame["event"]))
                self.events.flush()
            if flush:
                self.recording.flush()
        except OSError as error:
            self._recording_failed(error)
            return False
        return True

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
            if frame.get('src') == 'radio' and 'radio' in frame:
                with self.lock:
                    self.radio = dict(frame['radio'])
                    self.radio_at = time.monotonic()
            if frame.get('src') == 'pi' and 'pi_link' in frame:
                with self.lock:
                    self.pi_link = frame['pi_link']
                    self.arming = None
                    self.arming_at = -math.inf
                    self.autopilot = None
                    self.autopilot_at = -math.inf
                    self.control = None
                    self.control_at = -math.inf
                    self.arm_requested_at = -math.inf
                    self.arm_request_id = self.arm_completed_id = None
            if frame.get('src') == 'pi' and 'ctl' in frame:
                with self.lock:
                    if self.pi_link and frame['t'] >= self.pi_link['t']:
                        self.control = frame['ctl']
                        self.control_at = time.monotonic()
            if frame.get('src') == 'pi' and 'ap' in frame:
                with self.lock:
                    self.autopilot = frame['ap']
                    self.autopilot_at = time.monotonic()
            if frame.get('src') == 'pi' and 'arming' in frame:
                with self.lock:
                    self.arming = frame['arming']
                    self.arming_at = time.monotonic()
                    event = frame.get('event', '')
                    if (frame.get('ap', {}).get('armed') or
                            self.arm_request_id is not None and
                            frame.get('arm_request_id') == self.arm_request_id and
                            isinstance(event, str) and event.startswith((
                                'PX4 ARM:', 'PX4 ARMED', 'station ARM withheld:'))):
                        self.arm_completed_id = self.arm_request_id
                        self.arm_requested_at = -math.inf
            raw = json.dumps(frame, separators=(",", ":"))
            if frame.get("src") != "station":
                self.preroll.append((frame["t"], raw))
                while self.preroll[0][0] < frame["t"] - PREROLL_S:
                    self.preroll.popleft()
            self._auto(frame)
            with self.rec_lock:
                if self.recording:
                    flush = frame["t"] - last_flush > 1.0
                    if self._write(frame, raw, flush=flush) and flush:
                        last_flush = frame["t"]
            for part in (frame.get("ctl"), frame.get("radio")):
                if part:
                    with_rotation(part)
            text = json.dumps(frame, separators=(",", ":"))
            self.publish(frame["t"], text)

    def publish(self, t, text):
        with self.lock:
            self.history.append((t, text))
            while self.history[0][0] < t - HISTORY_S:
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
    send_arm = None
    send_position_hold = None
    send_altitude_hold = None
    send_position_test = None
    send_landing = None
    send_controller = None
    run_operation = None
    run_choices = None
    network_choices = None
    network_operation = None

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
            hello = dict(self.hello, rec=self.hub.rec_state(), pi_link=self.hub.pi_link)
            if self.run_choices is not None:
                hello['runs'] = self.run_choices()
            if self.network_choices is not None:
                hello['network'] = self.network_choices()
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
        ordering = {}
        if self.path.startswith(('/position-hold/', '/altitude-hold/', '/position-test/', '/landing/')):
            client, raw_sequence = self.headers.get('X-TVC-Client'), self.headers.get('X-TVC-Sequence')
            if client is not None or raw_sequence is not None:
                try:
                    sequence = int(raw_sequence)
                    if (not isinstance(client, str) or not re.fullmatch(r'[A-Za-z0-9_-]{1,64}', client)
                            or str(sequence) != raw_sequence or not 0 < sequence <= 2**53 - 1):
                        raise ValueError('Invalid ordering token')
                except (ValueError, TypeError):
                    self.send_error(400, 'Invalid command ordering token')
                    return
                ordering = dict(client=client, sequence=sequence)
        if self.path == '/network/mode':
            port = self.server.server_address[1]
            allowed = ('http://localhost:%d' % port, 'http://127.0.0.1:%d' % port)
            if self.headers.get('Origin') not in allowed or self.headers.get('X-TVC-Intent') != 'network_mode':
                self.send_error(403, 'Network changes must come from this station page')
                return
            try:
                size = int(self.headers.get('Content-Length', '0'))
                if not 0 < size <= 256:
                    raise ValueError('Invalid request size')
                options = json.loads(self.rfile.read(size))
                if not isinstance(options, dict) or set(options) != {'mode'} or options['mode'] not in ('campus', 'hotspot'):
                    raise ValueError('Invalid network mode')
            except (ValueError, UnicodeError):
                self.send_error(400, 'Invalid network mode')
                return
            answer = self.network_operation(options['mode'], self.headers.get('X-TVC-Link'))
        elif self.path in ('/run/start', '/run/offboard', '/run/end', '/run/poweroff'):
            action = self.path.rsplit('/', 1)[1]
            port = self.server.server_address[1]
            allowed = ('http://localhost:%d' % port, 'http://127.0.0.1:%d' % port)
            if self.headers.get('Origin') not in allowed or self.headers.get('X-TVC-Intent') != action:
                self.send_error(403, 'Run operations must come from this station page')
                return
            try:
                size = int(self.headers.get('Content-Length', '0'))
                if size <= 0 or size > 4096:
                    raise ValueError('Invalid request size')
                options = json.loads(self.rfile.read(size))
                if not isinstance(options, dict):
                    raise ValueError('Expected run options')
            except (ValueError, UnicodeError):
                self.send_error(400, 'Invalid run options')
                return
            answer = self.run_operation(action, options)
        elif self.path == "/stop":
            port = self.server.server_address[1]
            local = ('http://localhost:%d' % port, 'http://127.0.0.1:%d' % port)
            if (self.headers.get("Origin") not in (None, *local)
                    or self.headers.get("Sec-Fetch-Site") == "cross-site"):
                self.send_error(403, "STOP must come from the ground station or a local client")
                return
            answer = dict(sent=bool(self.send_stop()))
        elif self.path == "/arm":
            port = self.server.server_address[1]
            allowed = ("http://localhost:%d" % port, "http://127.0.0.1:%d" % port)
            if self.headers.get("Origin") not in allowed or self.headers.get("X-TVC-Intent") != "arm":
                self.send_error(403, "ARM must come from this station page")
                return
            answer = self.send_arm(self.headers.get("X-TVC-Link"))
        elif self.path in ('/position-hold/on', '/position-hold/off'):
            action = self.path.rsplit('/', 1)[1]
            port = self.server.server_address[1]
            allowed = ('http://localhost:%d' % port, 'http://127.0.0.1:%d' % port)
            if (self.headers.get('Origin') not in allowed or
                    self.headers.get('X-TVC-Intent') != 'position_hold_' + action):
                self.send_error(403, 'GPS HOLD must come from this station page')
                return
            answer = self.send_position_hold(action, self.headers.get('X-TVC-Link'), **ordering)
        elif self.path == '/controller':
            port = self.server.server_address[1]
            allowed = ('http://localhost:%d' % port, 'http://127.0.0.1:%d' % port)
            if self.headers.get('Origin') not in allowed or self.headers.get('X-TVC-Intent') != 'controller':
                self.send_error(403, 'Controller switching must come from this station page')
                return
            try:
                size = int(self.headers.get('Content-Length', '0'))
                if not 0 < size <= 256:
                    raise ValueError('Invalid request size')
                options = json.loads(self.rfile.read(size))
                if not isinstance(options, dict) or set(options) != {'attitude_controller', 'gains'}:
                    raise ValueError('Invalid request')
            except (TypeError, ValueError):
                self.send_error(400, 'Invalid controller request')
                return
            answer = self.send_controller(options['attitude_controller'], options['gains'],
                                          self.headers.get('X-TVC-Link'))
        elif self.path in ('/landing/on', '/landing/off'):
            action = self.path.rsplit('/', 1)[1]
            port = self.server.server_address[1]
            allowed = ('http://localhost:%d' % port, 'http://127.0.0.1:%d' % port)
            if (self.headers.get('Origin') not in allowed or
                    self.headers.get('X-TVC-Intent') != 'landing_' + action):
                self.send_error(403, 'LAND must come from this station page')
                return
            answer = self.send_landing(action, self.headers.get('X-TVC-Link'), **ordering)
        elif self.path in ('/altitude-hold/on', '/altitude-hold/off', '/altitude-hold/target'):
            action = self.path.rsplit('/', 1)[1]
            port = self.server.server_address[1]
            allowed = ('http://localhost:%d' % port, 'http://127.0.0.1:%d' % port)
            if (self.headers.get('Origin') not in allowed or
                    self.headers.get('X-TVC-Intent') != 'altitude_hold_' + action):
                self.send_error(403, 'ALT HOLD must come from this station page')
                return
            target_m = None
            if action != 'off':
                try:
                    size = int(self.headers.get('Content-Length', '0'))
                    if not 0 < size <= 256:
                        raise ValueError('Invalid request size')
                    options = json.loads(self.rfile.read(size))
                    if not isinstance(options, dict) or set(options) != {'target_m'}:
                        raise ValueError('Expected a target height')
                    target_m = options['target_m']
                except (ValueError, UnicodeError):
                    self.send_error(400, 'Invalid altitude hold target')
                    return
            answer = self.send_altitude_hold(action, self.headers.get('X-TVC-Link'), target_m, **ordering)
        elif self.path in ('/position-test/start', '/position-test/stop'):
            action = self.path.rsplit('/', 1)[1]
            port = self.server.server_address[1]
            allowed = ('http://localhost:%d' % port, 'http://127.0.0.1:%d' % port)
            if (self.headers.get('Origin') not in allowed or
                    self.headers.get('X-TVC-Intent') != 'position_test_' + action):
                self.send_error(403, 'Position tests must come from this station page')
                return
            pattern = None
            if action == 'start':
                try:
                    size = int(self.headers.get('Content-Length', '0'))
                    if not 0 < size <= 256:
                        raise ValueError('Invalid request size')
                    options = json.loads(self.rfile.read(size))
                    if not isinstance(options, dict) or set(options) != {'pattern'}:
                        raise ValueError('Expected a test pattern')
                    pattern = options['pattern']
                except (ValueError, UnicodeError):
                    self.send_error(400, 'Invalid position test pattern')
                    return
            answer = self.send_position_test(action, self.headers.get('X-TVC-Link'), pattern, **ordering)
        elif self.path == "/record":
            if self.hub.recording is None:
                self.hub.start_recording("manual")
            else:
                self.hub.stop_recording()
            answer = self.hub.rec_state()
        elif self.path == "/gps/outdoors":
            answer = self.hub.mark_outdoors()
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

    pi = next((source for source in sources if isinstance(source, PiSource)), None)
    runs = RunControl(pi) if pi is not None else None

    def run_operation(action, options):
        answer = (runs.request(action, options, hub) if runs is not None else
                  dict(sent=False, reason='Run controls require a live Pi connection'))
        hub.announce('station: %s: %s' % (action, answer['reason']))
        return answer

    def network_operation(mode, link_token):
        answer = (runs.request('network', dict(mode=mode, link=link_token), hub) if runs is not None else
                  dict(sent=False, reason='Network controls require a Pi connection'))
        if pi is not None:
            answer.setdefault('network', pi.network_snapshot())
        hub.announce('station: Pi network %s: %s' % (mode, answer['reason']))
        return answer

    def request_arm(link_token=None):
        with hub.lock:
            if pi is not None:
                try:
                    link_time = float(link_token)
                except (TypeError, ValueError):
                    link_time = None
                if (not hub.pi_link or hub.pi_link['state'] not in ('live', 'unverified') or
                        hub.pi_link['t'] != link_time):
                    return dict(sent=False, reason="Pi link changed; check the current vehicle launch")
            if hub.arm_check_pending or time.monotonic() - hub.arm_requested_at < 3.0:
                return dict(sent=False, reason="ARM already requested")
            hub.arm_check_pending = True
            request_id = uuid.uuid4().hex
            hub.arm_request_id = request_id
        sent = False
        try:
            sent = (pi.send_arm(link_time, request_id) if pi is not None else
                    any(source.send("arm") for source in sources if source.can_arm))
        finally:
            with hub.lock:
                hub.arm_check_pending = False
                if sent and hub.arm_completed_id != request_id:
                    hub.arm_requested_at = time.monotonic()
        hub.announce("station: ARM requested" if sent else "station: ARM not sent, Pi unavailable")
        return dict(sent=sent, reason="" if sent else "Vehicle launch or Pi command stream changed")

    def send_arm(link_token=None):
        if runs is None:
            return request_arm(link_token)
        if time.monotonic() < runs.poweroff_until:
            return dict(sent=False, reason='Pi shutdown requested')
        if pi.network_pending():
            return dict(sent=False, reason='Pi network transition is still pending')
        if not runs.lock.acquire(blocking=False):
            return dict(sent=False, reason='A run operation is in progress')
        try:
            return request_arm(link_token)
        finally:
            runs.lock.release()

    def command_link(link_token):
        try:
            link_time = float(link_token)
        except (TypeError, ValueError):
            return None
        return link_time if math.isfinite(link_time) else None

    def send_position_hold(action, link_token=None, client=None, sequence=None):
        if pi is None or runs is None:
            return dict(sent=False, reason='GPS HOLD requires a live Pi connection')
        sent = pi.send_position_hold('position_hold_' + action, command_link(link_token), client, sequence)
        reason = ('GPS HOLD %s requested; waiting for controller status' % action.upper() if sent else
                  'GPS HOLD not sent; request superseded or Pi stream unavailable/changed')
        hub.announce('station: ' + reason)
        return dict(sent=sent, reason=reason)

    def send_altitude_hold(action, link_token=None, target_m=None, client=None, sequence=None):
        if pi is None or runs is None:
            return dict(sent=False, reason='ALT HOLD requires a live Pi connection')
        if action != 'off' and not pi.valid_altitude_target(target_m):
            return dict(sent=False, reason='Choose an available altitude preset')
        sent = pi.send_altitude_hold(action, command_link(link_token), target_m, client, sequence)
        selection = action.upper() if action == 'off' else '%s %.1f m' % (action.upper(), target_m)
        reason = ('ALT HOLD %s requested; waiting for controller status' % selection if sent else
                  'ALT HOLD not sent; request superseded or Pi stream unavailable/changed')
        hub.announce('station: ' + reason)
        return dict(sent=sent, reason=reason)

    def send_position_test(action, link_token=None, pattern=None, client=None, sequence=None):
        if pi is None or runs is None:
            return dict(sent=False, reason='Position tests require a live Pi connection')
        if action == 'start' and pattern not in pi.position_test_patterns:
            return dict(sent=False, reason='Choose an available position test pattern')
        sent = pi.send_position_test(action, command_link(link_token), pattern, client, sequence)
        selection = 'START ' + pattern if action == 'start' else 'STOP TEST'
        reason = ('Position test %s requested; waiting for controller status' % selection if sent else
                  'Position test not sent; request superseded or Pi stream unavailable/changed')
        hub.announce('station: ' + reason)
        return dict(sent=sent, reason=reason)

    def send_landing(action, link_token=None, client=None, sequence=None):
        if pi is None or runs is None:
            return dict(sent=False, reason='LAND requires a live Pi connection')
        sent = pi.send_landing(action, command_link(link_token), client, sequence)
        reason = ('LAND %s requested; waiting for controller status' % action.upper() if sent else
                  'LAND not sent; request superseded or Pi stream unavailable/changed')
        hub.announce('station: ' + reason)
        return dict(sent=sent, reason=reason)

    def send_controller(method, gains, link_token=None):
        if pi is None or runs is None:
            return dict(sent=False, reason='Switching requires a live Pi connection')
        choices = runs.choices()
        if method not in choices['attitude_controllers'] or gains not in choices['gains']:
            return dict(sent=False, reason='Choose a displayed controller and gain profile')
        sent = pi.send_controller(method, gains, command_link(link_token))
        reason = ('Switch to %s + %s requested (disarmed only)' % (method, gains) if sent else
                  'Switch not sent; Pi stream unavailable or changed')
        hub.announce('station: ' + reason)
        return dict(sent=sent, reason=reason)

    Handler.hub = hub
    Handler.send_controller = staticmethod(send_controller)
    Handler.send_stop = staticmethod(send_stop)
    Handler.send_arm = staticmethod(send_arm)
    Handler.send_position_hold = staticmethod(send_position_hold)
    Handler.send_altitude_hold = staticmethod(send_altitude_hold)
    Handler.send_position_test = staticmethod(send_position_test)
    Handler.send_landing = staticmethod(send_landing)
    Handler.run_operation = staticmethod(run_operation)
    Handler.run_choices = staticmethod(runs.choices) if runs is not None else None
    Handler.network_choices = staticmethod(pi.network_snapshot) if pi is not None else None
    Handler.network_operation = staticmethod(network_operation)
    Handler.hello = dict(vehicle, title=title, sources=names,
                         runs=runs.choices() if runs is not None else None,
                         can_stop=any(source.can_stop for source in sources),
                         can_arm=any(source.can_arm for source in sources),
                         can_network=pi is not None,
                         network=pi.network_snapshot() if pi is not None else None,
                         can_position_hold=pi is not None,
                         can_altitude_hold=pi is not None,
                         altitude_hold=pi.altitude_hold_choices if pi is not None else None,
                         can_position_test=pi is not None,
                         can_landing=pi is not None,
                         position_test_patterns=list(pi.position_test_patterns) if pi is not None else [],
                         xz=pi.xz_choices if pi is not None else None)
    server = http.server.ThreadingHTTPServer(
        ("127.0.0.1", port), functools.partial(Handler, directory=str(WEB_DIR)))
    server.daemon_threads = True
    return server, "http://localhost:%d/" % port
