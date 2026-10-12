"""The laptop's side of a flight: the ground station (decoding the radio, replaying a
recording, what it tells the page) and the report of a controller log. Runs without ROS and
without a browser."""
import json
import math
from pathlib import Path
import queue
import struct
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/tvc_control"))
sys.path.insert(0, str(ROOT / "tools" / "analysis"))
sys.path.insert(0, str(ROOT))
from tvc_control.flight_sim import FlightConfig, simulate_flight
from tvc_control.plotting import save_table
from ground_station import sources, station
import flight_report


class RadioAndReplay(unittest.TestCase):
    def decode(self, system, message, payload, state):
        return sources.decode_mavlink(system, message, payload, state, lambda q: (1.0, 2.0, 3.0, 4.0))

    def test_heartbeat_gives_armed_and_mode(self):
        state = {}
        offboard = 6 << 16
        self.assertIsNone(self.decode(1, 0, struct.pack("<IBBBBB", offboard, 2, 12, 0x51, 4, 3), state))
        self.assertEqual((state["armed"], state["mode"]), (False, "Offboard"))
        text = self.decode(1, 0, struct.pack("<IBBBBB", offboard, 2, 12, 0xD1, 4, 3), state)
        self.assertTrue(state["armed"])
        self.assertIn("ARMED", text)

    def test_battery_radio_and_text(self):
        state = {}
        self.decode(1, 1, bytes(14) + struct.pack("<Hh", 11350, 2140), state)
        self.assertAlmostEqual(state["battery_v"], 11.35)
        self.assertAlmostEqual(state["battery_a"], 21.4)
        self.decode(51, 109, struct.pack("<HHBBBBB", 0, 0, 205, 198, 90, 52, 55), state)
        self.assertEqual((state["rssi"], state["remote_rssi"], state["noise"]), (205, 198, 52))
        text = self.decode(1, 253, bytes([4]) + b"Kill engaged" + bytes(38), state)
        self.assertEqual(text, "PX4: Kill engaged")

    def test_short_payloads_are_padded(self):
        """MAVLink 2 drops trailing zero bytes; a truncated message must still decode."""
        state = {}
        self.decode(1, 31, struct.pack("<I4f", 1000, 1.0, 0.0, 0.0, 0.0), state)
        self.assertEqual(state["tilt"], 4.0)

    def test_replay_plays_a_recording(self):
        frames = queue.Queue()
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "telemetry.jsonl"
            path.write_text('{"src":"pi","t":10.0,"ap":{"armed":true}}\n'
                            '{"src":"pi","t":10.1,"event":"vehicle: armed"}\n', encoding="utf-8")
            source = sources.ReplaySource(frames, str(path), speed=50.0)
            source.run()
        got = [frames.get_nowait() for _ in range(3)]
        self.assertTrue(got[0]["ap"]["armed"])
        self.assertEqual(got[1]["event"], "vehicle: armed")
        self.assertIn("end of", got[2]["event"])


class StationProgram(unittest.TestCase):
    def test_lean_is_right_and_forward_as_the_page_draws_it(self):
        forward = dict(att=[0.0, 5.0, 0.0])         # yaw is the rotation about body y
        station.with_rotation(forward)
        self.assertAlmostEqual(forward["lean"][1], 5.0, places=3)
        self.assertAlmostEqual(forward["lean"][0], 0.0, places=3)
        right = dict(pitch=5.0, yaw=0.0, roll=40.0)  # a radio frame; the heading must not matter
        station.with_rotation(right)
        self.assertAlmostEqual(math.hypot(*right["lean"]), 5.0, places=3)
        self.assertEqual(len(right["R"]), 3)

    def test_page_is_told_the_limits_and_the_shape_from_the_settings(self):
        hello = station.vehicle_hello()
        self.assertEqual(hello["max_tilt_deg"], 45.0)
        self.assertEqual(len(hello["shape"]["feet"]), 3)
        self.assertLess(hello["gimbal_deg"]["inner"][0], 0.0)
        self.assertEqual(hello["configuration"]["provenance"], "station_settings")
        self.assertFalse(hello["configuration"]["deployed_configuration_verified"])
        json.dumps(hello)

    def test_recording_preserves_its_shape_and_configuration_for_replay(self):
        frames = queue.Queue()
        metadata = station.vehicle_hello()
        metadata["shape"]["feet"][0] = [0.123, -0.456, -0.3]
        metadata["configuration"]["id"] = "recorded_test_configuration"
        metadata["configuration"]["mounting"]["forward_to_body_x_deg"] = -150.0
        with tempfile.TemporaryDirectory() as folder:
            hub = station.Hub(frames, folder, vehicle_metadata=metadata)
            # Later settings changes must not replace the startup snapshot.
            metadata["shape"]["feet"][0] = [9.0, 9.0, 9.0]
            hub.start_recording("manual")
            hub.stop_recording()
            path = hub.folder / "telemetry.jsonl"
            saved = json.loads((hub.folder / "metadata.json").read_text(encoding="utf-8"))
            self.assertEqual(saved["schema_version"], 1)
            replay = sources.ReplaySource(frames, path)
            with patch.object(station, "vehicle_hello", side_effect=AssertionError("read current settings")):
                server, _ = station.serve(frames, [replay], "replay", port=0)
            try:
                hello = station.Handler.hello
                self.assertEqual(hello["shape"]["feet"][0], [0.123, -0.456, -0.3])
                self.assertEqual(hello["configuration"]["id"], "recorded_test_configuration")
                self.assertEqual(hello["configuration"]["mounting"]["forward_to_body_x_deg"], -150.0)
                self.assertFalse(hello["can_stop"])
            finally:
                server.server_close()

    def test_legacy_replay_leaves_geometry_and_limits_unknown(self):
        frames = queue.Queue()
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "telemetry.jsonl"
            path.write_text('{"src":"pi","t":10.0,"ctl":{"att":[1.0,2.0,3.0]}}\n',
                            encoding="utf-8", newline="\n")
            replay = sources.ReplaySource(frames, path)
            with patch.object(station, "vehicle_hello", side_effect=AssertionError("read current settings")):
                server, _ = station.serve(frames, [replay], "legacy replay", port=0)
            try:
                hello = station.Handler.hello
                self.assertIsNone(hello["shape"])
                self.assertIsNone(hello["gimbal_deg"])
                self.assertIsNone(hello["max_tilt_deg"])
                self.assertEqual(hello["configuration"]["provenance"], "unrecorded")
                self.assertIn("unknown", hello["metadata_note"])
            finally:
                server.server_close()

    def test_invalid_replay_metadata_does_not_fall_back_to_current_vehicle(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "telemetry.jsonl"
            sidecar = Path(folder) / "metadata.json"
            for text in ("not json", "[]", '{"schema_version":1,"vehicle":{}}'):
                sidecar.write_text(text, encoding="utf-8", newline="\n")
                with patch.object(station, "vehicle_hello", side_effect=AssertionError("read current settings")):
                    self.assertIsNone(station.recording_hello(path)["shape"])

    def wait(self, condition, seconds=2.0):
        deadline = time.time() + seconds
        while not condition() and time.time() < deadline:
            time.sleep(0.01)
        self.assertTrue(condition())

    def test_a_page_that_opens_late_gets_the_recent_past(self):
        frames = queue.Queue()
        hub = station.Hub(frames)
        hub.start()
        now = time.time()
        frames.put(dict(src="pi", t=now - 60.0, ctl=dict(att=[0.0, 0.0, 0.0])))      # too old to resend
        frames.put(dict(src="pi", t=now, ctl=dict(att=[1.0, 2.0, 3.0])))
        self.wait(lambda: len(hub.history) == 1)
        late = hub.listen()
        got = [json.loads(late.get_nowait()) for _ in range(late.qsize())]
        self.assertEqual(len(got), 1)
        self.assertIn("R", got[0]["ctl"])
        self.assertFalse(hub.rec_state()["possible"])
        self.assertFalse(hub.start_recording("manual"))

    def test_a_flight_records_itself_and_the_button_records_by_hand(self):
        frames = queue.Queue()
        with tempfile.TemporaryDirectory() as folder:
            hub = station.Hub(frames, folder)
            hub.start()
            now = time.time()
            frames.put(dict(src="pi", t=now - 20.0, ap=dict(armed=False)))               # before the pre-roll
            frames.put(dict(src="pi", t=now - 1.0, ap=dict(armed=False), ctl=dict(att=[1.0, 2.0, 3.0])))
            frames.put(dict(src="pi", t=now, ap=dict(armed=True)))
            frames.put(dict(src="pi", t=now + 0.1, event="vehicle: armed"))
            self.wait(lambda: hub.rec_state()["on"])
            flight = hub.folder
            self.assertEqual(hub.rec_state()["kind"], "flight")
            frames.put(dict(src="pi", t=now + 1.0, ap=dict(armed=False)))
            frames.put(dict(src="pi", t=now + 2.0, ap=dict(armed=False)))
            self.wait(lambda: hub.frames.empty())
            self.assertTrue(hub.rec_state()["on"])                                        # still inside the tail
            frames.put(dict(src="pi", t=now + 1.0 + station.AFTER_DISARM_S + 0.1, ap=dict(armed=False)))
            self.wait(lambda: not hub.rec_state()["on"])
            recorded = (flight / "telemetry.jsonl").read_text(encoding="utf-8").splitlines()
            events = (flight / "events.txt").read_text(encoding="utf-8")
            self.assertTrue(hub.start_recording("manual"))
            self.assertNotEqual(hub.folder, flight)
            self.assertTrue(hub.stop_recording())
        self.assertTrue(flight.name.endswith("_flight"))
        self.assertEqual(json.loads(recorded[0])["t"], now - 1.0)     # the pre-roll, without the old frame
        self.assertNotIn('"R"', recorded[0])        # the recording holds what arrived, nothing derived
        self.assertIn("vehicle: armed", events)

    def test_demo_frames_have_what_the_page_reads(self):
        frames = queue.Queue()
        demo = sources.DemoSource(frames, loop=False)
        demo.start()
        frame, deadline = None, time.time() + 30.0
        while time.time() < deadline:
            candidate = frames.get(timeout=30.0)
            if "ctl" in candidate:
                frame = candidate
                break
        demo.close()
        self.assertIsNotNone(frame)
        for part, keys in (("ap", ("armed", "height_valid", "sticks", "kill", "stopping", "end_reason", "loop_ms")),
                           ("ctl", ("phase", "att", "rate", "tilt", "height", "height_target", "climb", "thrust")),
                           ("cmd", ("inner", "outer", "motor_a", "motor_b", "sat"))):
            for key in keys:
                self.assertIn(key, frame[part], "%s.%s" % (part, key))
        self.assertTrue(demo.send("stop"))


class FlightReport(unittest.TestCase):
    def test_report_reads_a_controller_style_log(self):
        r = simulate_flight(FlightConfig(hold_s=3.0, t_final=16.0, pilot_holds_position=True))
        n = len(r["t_s"])
        columns = {
            "t_s": r["t_s"], "pitch_deg": r["pitch_deg"], "yaw_deg": r["yaw_deg"], "roll_deg": r["roll_deg"],
            "gimbal_outer_deg": r["gimbal_outer_cmd_deg"], "gimbal_inner_deg": r["gimbal_inner_cmd_deg"],
            "thrust_N": r["thrust_N"], "rate_x_dps": r["rate_x_dps"], "rate_y_dps": r["rate_y_dps"],
            "rate_z_dps": r["rate_z_dps"], "err_x_deg": [0.1] * n, "err_y_deg": [0.1] * n,
            "tilt_deg": r["tilt_deg"], "height_m": r["height_est_m"], "height_target_m": r["height_target_m"],
            "climb_mps": r["climb_mps"], "motor_a": r["motor_a"], "motor_b": r["motor_b"],
            "sat_gimbal": r["sat_gimbal"], "sat_roll": [0] * n, "sat_thrust": [0] * n, "phase": r["phase"],
            "armed": r["armed"], "battery_V": r["battery_V"], "dt_s": [0.01] * n,
            "state_age_s": [0.008] * n, "compute_s": [0.0004] * n}
        with tempfile.TemporaryDirectory() as folder:
            path = str(Path(folder) / "controller.csv")
            save_table(columns, path)
            text = "\n".join(flight_report.report(flight_report.read(path)))
        for expected in ("climb", "attitude loop on", "height hold", "state age when used  mean 8.00"):
            self.assertIn(expected, text)


if __name__ == "__main__":
    unittest.main()
