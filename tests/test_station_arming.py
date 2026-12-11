"""ARM readiness and the station HTTP path, using an in-memory Pi source."""
import json
import math
from pathlib import Path
import queue
import sys
import threading
import time
import unittest
import urllib.request
import urllib.error

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "src/tvc_control")]
from ground_station import station
from tvc_control.control.arming import arm_block_reason


def ready_autopilot():
    return dict(armed=False, stopping=False, offboard=True, preflight_ok=True,
                rc=True, kill_visible=True, kill=False, throttle=0.01)


class ArmReadiness(unittest.TestCase):
    def reason(self, ap=None, command=None, age=0.1):
        return arm_block_reason(ap if ap is not None else ready_autopilot(),
                                command if command is not None else dict(motor_a=0., motor_b=0.),
                                age, max_throttle=0.05, timeout_s=0.5)

    def test_low_throttle_ready_and_boundary(self):
        self.assertEqual(self.reason(), "")
        self.assertEqual(self.reason(dict(ready_autopilot(), throttle=0.05)), "")

    def test_stale_unknown_and_nonfinite_status(self):
        for age in (0.501, math.inf, math.nan):
            with self.subTest(age=age):
                self.assertEqual(self.reason(age=age), "WAITING FOR PI")
        self.assertTrue(arm_block_reason(None, None, 0., max_throttle=.05, timeout_s=.5))

    def test_offboard_is_selected_by_arm_not_a_blocking_condition(self):
        # 2026-11-29: one ARM button selects Offboard first (telemetry_stream).
        self.assertEqual(self.reason(dict(ready_autopilot(), offboard=False)), "")

    def test_each_readiness_condition_blocks(self):
        cases = [
            ("armed", True, "ARMED"), ("stopping", True, "STOPPING"),
            ("preflight_ok", False, "PX4 CHECKS FAIL"), ("rc", False, "TRANSMITTER LOST"),
            ("kill_visible", False, "KILL NOT SEEN"), ("kill", True, "RELEASE KILL"),
        ]
        for key, value, reason in cases:
            with self.subTest(key=key):
                self.assertEqual(self.reason(dict(ready_autopilot(), **{key: value})), reason)

    def test_invalid_throttle_and_nonzero_motor_commands_block(self):
        for value in (None, math.nan, math.inf, -.01, .051, 1.):
            with self.subTest(throttle=value):
                self.assertEqual(self.reason(dict(ready_autopilot(), throttle=value)), "LOWER THROTTLE")
        for a, b in ((.08, 0.), (0., .08), (None, 0.), (0., math.nan)):
            with self.subTest(motors=(a, b)):
                self.assertEqual(self.reason(command=dict(motor_a=a, motor_b=b)), "CONTROLLER NOT IDLE")

    def test_kill_then_release_and_low_throttle_is_ready_without_reset(self):
        ap = dict(ready_autopilot(), kill=True, end_reason="kill switch", throttle=.6)
        self.assertEqual(self.reason(ap), "RELEASE KILL")
        ap["kill"] = False
        self.assertEqual(self.reason(ap), "LOWER THROTTLE")
        ap["throttle"] = .01
        self.assertEqual(self.reason(ap), "")


class StationArmRequest(unittest.TestCase):
    def test_http_arm_defers_readiness_to_pi_and_suppresses_only_uncorrelated_duplicates(self):
        class FakePi:
            provides = ("pi",)
            can_stop = True
            can_arm = True
            sent = []

            def send(self, text):
                self.sent.append(text)
                return True

        pi = FakePi()
        server, _ = station.serve(queue.Queue(), [pi], "test", port=0)
        worker = threading.Thread(target=server.serve_forever, daemon=True)
        worker.start()
        url = "http://127.0.0.1:%d/arm" % server.server_address[1]

        def request():
            headers = {"Origin": url.rsplit("/", 1)[0], "X-TVC-Intent": "arm"}
            with urllib.request.urlopen(urllib.request.Request(url, method="POST", headers=headers), timeout=2) as f:
                return json.load(f)

        try:
            with self.assertRaises(urllib.error.HTTPError) as denied:
                urllib.request.urlopen(urllib.request.Request(url, method="POST"), timeout=2)
            self.assertEqual(denied.exception.code, 403)
            hub = station.Handler.hub
            hub.arming, hub.arming_at = dict(ready=False, reason="RELEASE KILL"), -math.inf
            # Readiness here is a display hint. The current Pi callback owns all
            # physical checks, including RC/kill/throttle and source freshness.
            self.assertTrue(request()["sent"])
            self.assertEqual(pi.sent, ["arm"])
            self.assertFalse(request()["sent"])
            self.assertEqual(pi.sent, ["arm"])
            listener = hub.listen()

            def feedback(stamp, event=None, request_id=None):
                frame = dict(src='pi', t=stamp, arming=dict(ready=True))
                if event:
                    frame['event'] = event
                if request_id:
                    frame['arm_request_id'] = request_id
                hub.frames.put(frame)
                while True:
                    observed = json.loads(listener.get(timeout=2))
                    if observed.get('src') == 'pi' and observed.get('t') == stamp:
                        return

            # A queued READY or an outcome from before this request must not
            # unlock a duplicate. A current rejection must not leave a dead 3 s timer.
            feedback(time.time())
            self.assertFalse(request()['sent'])
            feedback(time.time(), 'PX4 ARM: denied', 'older-request')
            self.assertFalse(request()['sent'])
            feedback(time.time(), 'PX4 ARM: denied')
            self.assertFalse(request()['sent'])
            feedback(time.time(), 'PX4 ARM: denied', hub.arm_request_id)
            hub.arming_at = time.monotonic() - .75
            self.assertTrue(request()['sent'])
            self.assertEqual(pi.sent, ['arm', 'arm'])
            hub.leave(listener)
        finally:
            server.shutdown()
            server.server_close()
            worker.join()


if __name__ == "__main__":
    unittest.main()
