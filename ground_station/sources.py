"""Where the ground station's data comes from. Each source runs in its own thread and puts
frames (plain dicts) on a queue; the station program only ever reads the queue.

    PiSource      the Pi's telemetry_stream over SSH: the controller's internals at 20 Hz, and
                  the way back for STOP
    RadioSource   the SiK radio's MAVLink stream: what PX4 itself says, a few times a second,
                  with no Pi and no Wi-Fi involved
    ReplaySource  a recording made by this program
    DemoSource    a Python rehearsal of the flight, played at real speed, for trying the
                  station without the vehicle

Frame layout: {"src": name, "t": seconds on this computer's clock, ...}. A Pi frame carries
"ap", "ctl", "cmd" as telemetry_stream prints them. A radio frame carries "radio".
"""
import json
import math
from pathlib import Path
import queue
import struct
import subprocess
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "tvc_control"))
sys.path.insert(0, str(ROOT / "tools" / "px4"))

PI_COMMAND = ("cd ~/tvc-testbed/docker/pi && docker compose run --rm -T ros "
              "ros2 run tvc_control telemetry_stream")
MAIN_MODES = {1: "Manual", 2: "Altitude", 3: "Position", 4: "Auto", 5: "Acro", 6: "Offboard",
              7: "Stabilized"}


class Source(threading.Thread):
    """A thread that produces frames. Subclasses implement produce()."""

    name = "source"
    provides = ()           # which kinds of frame it produces: "pi", "radio"
    can_stop = False        # it can carry STOP to the vehicle

    def __init__(self, frames: queue.Queue):
        super().__init__(daemon=True)
        self.frames = frames
        self.stopping = threading.Event()

    def emit(self, **frame):
        frame.setdefault("src", self.name)
        frame.setdefault("t", time.time())
        self.frames.put(frame)

    def note(self, text):
        """A line for the event log."""
        self.emit(event="%s: %s" % (self.name, text))

    def run(self):
        try:
            self.produce()
        except Exception as error:      # a dead source must say so, not vanish
            self.note("stopped: %s" % error)

    def send(self, text):
        """Send a line back to the vehicle. Sources that cannot, ignore it."""
        return False

    def close(self):
        self.stopping.set()


class PiSource(Source):
    """telemetry_stream on the Pi, through `ssh host`. Standard input carries the stop."""

    name = "pi"
    provides = ("pi",)
    can_stop = True

    def __init__(self, frames, host, command=PI_COMMAND):
        super().__init__(frames)
        self.host, self.command = host, command
        self.process = None

    def produce(self):
        while not self.stopping.is_set():
            self.note("connecting to %s" % self.host)
            self.process = subprocess.Popen(
                ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5", "-o", "ServerAliveInterval=2",
                 "-o", "ServerAliveCountMax=3", self.host, self.command],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, bufsize=1)
            for line in self.process.stdout:
                if self.stopping.is_set():
                    break
                if not line.startswith("{"):
                    continue
                try:
                    data = json.loads(line)
                except ValueError:
                    continue
                data["t_vehicle"] = data.pop("t", None)
                self.emit(**data)
            error = (self.process.stderr.read() or "").strip().splitlines()
            self.note("link ended%s" % (": " + error[-1] if error else ""))
            self.process = None
            self.stopping.wait(3.0)

    def send(self, text):
        process = self.process
        if process is None or process.poll() is not None:
            return False
        try:
            process.stdin.write(text + "\n")
            process.stdin.flush()
            return True
        except (OSError, ValueError):
            return False

    def close(self):
        super().close()
        if self.process is not None:
            self.process.terminate()


class RadioSource(Source):
    """PX4's own MAVLink stream from the SiK ground radio. Read-only: nothing is sent."""

    name = "radio"
    provides = ("radio",)

    def __init__(self, frames, port, baud=57600, save=None):
        super().__init__(frames)
        self.port, self.baud, self.save = port, baud, save

    def produce(self):
        import serial
        from sik_listen import frames as mavlink_frames

        convert = px4_attitude_converter()
        link = serial.Serial(self.port, self.baud, timeout=0.1)
        log = open(self.save, "ab") if self.save else None
        self.note("listening on %s at %d baud" % (self.port, self.baud))
        buffer, state, count, bad, window = bytearray(), {}, 0, 0, time.time()
        try:
            while not self.stopping.is_set():
                buffer.extend(link.read(4096))
                for version, system, message, payload, raw in mavlink_frames(buffer):
                    if payload is None:
                        bad += 1
                        continue
                    count += 1
                    if log and version == 2:
                        log.write(struct.pack(">Q", int(time.time() * 1e6)) + raw)
                    text = decode_mavlink(system, message, payload, state, convert)
                    if text:
                        self.note(text)
                now = time.time()
                if now - window >= 0.25:
                    state.update(frames_per_s=count / (now - window), crc_failures=bad)
                    count, window = 0, now
                    self.emit(radio=dict(state))
        finally:
            link.close()
            if log:
                log.close()


def px4_attitude_converter():
    """Function taking a PX4 attitude quaternion to (pitch, yaw, roll, tilt) in degrees, in the
    project's convention, with the heading at the first sample as the reference (as the bridge)."""
    from tvc_control.config import load_px4
    from tvc_control.control.mathx import quat_to_euler, tilt_angle
    from tvc_control.ros.px4_convert import frame_matrix, px4_heading, state_from_px4

    mounting = math.radians(load_px4()["mounting"]["forward_to_body_x_deg"])
    body = frame_matrix(mounting)
    world = []

    def convert(q):
        if not world:
            world.append(frame_matrix(px4_heading(q) + mounting))
        quat = state_from_px4(q, (0, 0, 0), (0, 0, 0), (0, 0, 0), False, body, world[0])[2]
        pitch, yaw, roll = (math.degrees(a) for a in quat_to_euler(quat))
        return pitch, yaw, roll, math.degrees(tilt_angle(quat))

    return convert


def decode_mavlink(system, message, payload, state, convert):
    """Fold one MAVLink message into `state`. Returns a text for the event log, or None."""
    data = payload + bytes(64)
    if message == 0 and system == 1:                       # HEARTBEAT from PX4
        custom_mode, _type, autopilot, base_mode = struct.unpack_from("<IBBB", data)
        if autopilot != 12:
            return None
        armed = bool(base_mode & 0x80)
        mode = MAIN_MODES.get((custom_mode >> 16) & 0xFF, str((custom_mode >> 16) & 0xFF))
        changed = (armed, mode) != (state.get("armed"), state.get("mode")) and "armed" in state
        state.update(armed=armed, mode=mode, heartbeat_t=time.time())
        return "PX4 %s, mode %s" % ("ARMED" if armed else "disarmed", mode) if changed else None
    if message == 1 and system == 1:                       # SYS_STATUS
        voltage, current = struct.unpack_from("<Hh", data, 14)
        state.update(battery_v=voltage / 1000.0 if voltage != 0xFFFF else None,
                     battery_a=current / 100.0 if current != -1 else None)
    elif message == 31 and system == 1:                    # ATTITUDE_QUATERNION
        q = struct.unpack_from("<4f", data, 4)
        if abs(sum(v * v for v in q) - 1.0) < 0.05:
            pitch, yaw, roll, tilt = convert(q)
            state.update(pitch=pitch, yaw=yaw, roll=roll, tilt=tilt, attitude_t=time.time())
    elif message == 65 and system == 1:                    # RC_CHANNELS
        channels = struct.unpack_from("<18H", data, 4)
        state.update(rc_channels=list(channels[:8]), rc_rssi=data[41])
    elif message == 109:                                   # RADIO_STATUS, from the radio itself
        _errors, _fixed, rssi, remote, _txbuf, noise, remote_noise = struct.unpack_from("<HHBBBBB", data)
        state.update(rssi=rssi, remote_rssi=remote, noise=noise, remote_noise=remote_noise)
    elif message == 253 and system == 1:                   # STATUSTEXT
        return "PX4: " + data[1:51].split(b"\0")[0].decode(errors="replace").strip()
    return None


class ReplaySource(Source):
    """Play a recording back at the speed it was made (or faster)."""

    name = "replay"
    provides = ("pi", "radio")

    def __init__(self, frames, path, speed=1.0):
        super().__init__(frames)
        self.path, self.speed = path, speed

    def produce(self):
        first = start = None
        with open(self.path, encoding="utf-8") as recording:
            for line in recording:
                if self.stopping.is_set():
                    return
                frame = json.loads(line)
                if first is None:
                    first, start = frame["t"], time.time()
                wait = (frame["t"] - first) / self.speed - (time.time() - start)
                if wait > 0:
                    self.stopping.wait(wait)
                frame["t"] = time.time()
                self.frames.put(frame)
        self.emit(src="replay", event="replay: end of %s" % self.path)


class DemoSource(Source):
    """A rehearsed flight played at real speed, shaped like the Pi's and the radio's frames."""

    name = "demo"
    provides = ("pi", "radio")
    can_stop = True         # STOP ends the rehearsed flight, as it would end a real one

    def __init__(self, frames, loop=True):
        super().__init__(frames)
        self.loop = loop
        self.stop_requested = threading.Event()

    def send(self, text):
        if text.startswith("stop"):
            self.stop_requested.set()
        return True

    def produce(self):
        from tvc_control.flight_sim import PHASES, FlightConfig, push, simulate_flight

        self.note("computing a rehearsal: take-off, 0.5 m held, two light pushes, landing")
        r = simulate_flight(FlightConfig(hold_s=20.0, t_final=34.0, pilot_holds_position=True,
                                         pushes=(push(11.0, 0.3, 0.12, 30.0), push(18.0, 0.3, 0.15, 200.0))))
        events, t = list(r["events"]), r["t_s"]
        value = lambda key, i: float(r[key][i])
        number = lambda key, i: None if math.isnan(r[key][i]) else float(r[key][i])
        while not self.stopping.is_set():
            start, done, reason, stopped = time.time(), 0, "", False
            self.stop_requested.clear()
            for i in range(0, len(t), 5):                   # 100 Hz rehearsal -> 20 Hz frames
                if self.stopping.wait(max(0.0, start + t[i] - time.time())):
                    return
                if self.stop_requested.is_set() and not stopped and bool(r["armed"][i]):
                    stopped, reason = True, "operator stop (ground station)"
                    self.emit(src="pi", event="vehicle: stop: " + reason)
                while done < len(events) and events[done][0] <= t[i]:
                    text = events[done][1]
                    self.emit(src="pi", event="vehicle: " + text)
                    if text.startswith(("landed", "stop: ")):
                        reason = text.replace("stop: ", "")
                    done += 1
                armed = bool(r["armed"][i]) and not stopped
                phase = PHASES[int(r["phase"][i])]
                thrust = value("thrust_N", i) if phase in ("climb", "fly", "land") and armed else 0.0
                self.emit(src="pi", t_vehicle=float(t[i]), ap=dict(
                    armed=armed, offboard=armed, preflight_ok=True, mode="Offboard", height_valid=True,
                    rc=True, throttle=0.0, sticks=[value("stick_right", i), value("stick_forward", i), 0.0],
                    kill_visible=True, kill=False, battery_v=round(value("battery_V", i), 2),
                    battery_a=round(1.95 * value("thrust_N", i) + 1.2, 1), stopping=False,
                    end_reason=reason, state_age_ms=8.0, loop_ms=1.2), ctl=dict(
                    phase=phase if armed else "idle", note="",
                    att=[value(k, i) for k in ("pitch_deg", "yaw_deg", "roll_deg")], err=[0.0, 0.0, 0.0],
                    rate=[value(k, i) for k in ("rate_x_dps", "rate_y_dps", "rate_z_dps")],
                    rate_target=[0.0, 0.0, 0.0], tilt=value("tilt_deg", i),
                    height=value("height_est_m", i), height_target=number("height_target_m", i),
                    climb=value("climb_mps", i), thrust=thrust, hold=False,
                    dt_ms=10.0, age_ms=8.0, compute_ms=0.4), cmd=dict(
                    inner=value("gimbal_inner_cmd_deg", i) if armed else 0.0,
                    outer=value("gimbal_outer_cmd_deg", i) if armed else 0.0,
                    motor_a=value("motor_a", i) if armed else 0.0, motor_b=value("motor_b", i) if armed else 0.0,
                    tau_p=value("tau_p_Nm", i), sat=[bool(r["sat_gimbal"][i]) and armed, False, False]))
                if i % 25 == 0:                             # the radio is slower
                    self.emit(src="radio", radio=dict(
                        armed=armed, mode="Offboard", heartbeat_t=time.time(), attitude_t=time.time(),
                        pitch=value("pitch_deg", i), yaw=value("yaw_deg", i), roll=value("roll_deg", i),
                        tilt=value("tilt_deg", i), battery_v=round(value("battery_V", i), 2), battery_a=None,
                        rssi=205, remote_rssi=198, noise=52, remote_noise=55, frames_per_s=14.0, crc_failures=0))
            if not self.loop:
                return
            self.note("rehearsal ended: starting again")
            self.stopping.wait(4.0)
