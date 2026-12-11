"""The laptop station follows the sole vehicle launch without starting or arming one."""
import json
import queue
import subprocess
import threading
import time
import unittest
import urllib.request
from unittest.mock import MagicMock, patch

from ground_station import sources, station


OLD_ID = "a" * 64
NEW_ID = "b" * 64
AGENT_ID = "c" * 64
LAUNCH = "/usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch tvc_control vehicle.launch.py"
INVENTORY = f"""TVC-CONTAINER {AGENT_ID} dds-agent
PID CMD
21 /usr/bin/MicroXRCEAgent serial --dev /dev/ttyAMA0
TVC-CONTAINER {NEW_ID} arbitrary-container-name
PID CMD
37 /bin/bash -c {LAUNCH} run:=fast
48 {LAUNCH} run:=fast
57 /opt/ros/jazzy/bin/ros2 run tvc_control telemetry_stream
63 /usr/bin/grep vehicle.launch.py
"""


class PiRunDiscovery(unittest.TestCase):
    def test_real_launch_is_distinct_from_its_parent_shell_or_telemetry(self):
        source = sources.PiSource(queue.Queue(), "test-pi")
        result = subprocess.CompletedProcess("ssh", 0, stdout=INVENTORY, stderr="")
        with patch.object(sources.subprocess, "run", return_value=result) as run:
            self.assertEqual(source.discover(), [(NEW_ID, "arbitrary-container-name", "48")])
        ssh = run.call_args.args[0]
        self.assertIn("test-pi", ssh)
        self.assertIn("docker top", ssh[-1])

    def test_two_processes_in_one_container_remain_two_launches(self):
        rows = INVENTORY + f"81 {LAUNCH} run:=second\n"
        self.assertEqual(sources.vehicle_launches(rows),
                         [(NEW_ID, "arbitrary-container-name", "48"), (NEW_ID, "arbitrary-container-name", "81")])

    def test_only_one_launch_can_receive_the_telemetry_process(self):
        old = (OLD_ID, "old-run", 19)
        new = (NEW_ID, "new-run", 48)
        for pin in (None, "old-run"):
            source = sources.PiSource(queue.Queue(), "test-pi", container=pin)
            for launches in ([], [old, new], [old, (OLD_ID, "old-run", 49)]):
                with self.subTest(pin=pin, launches=launches):
                    target, state, message = source.select(launches)
                    self.assertIsNone(target)
                    self.assertTrue(message)
                    if len(launches) > 1:
                        self.assertEqual(state, "ambiguous")

    def test_explicit_pin_waits_for_its_run_instead_of_switching(self):
        old = (OLD_ID, "old-run", 19)
        new = (NEW_ID, "new-run", 48)
        for pin in ("old-run", OLD_ID, OLD_ID[:12]):
            with self.subTest(pin=pin):
                source = sources.PiSource(queue.Queue(), "test-pi", container=pin)
                target, state, _ = source.select([new])
                self.assertIsNone(target)
                self.assertEqual(state, "missing")
                self.assertEqual(source.select([old])[0], old)

    def test_reconnect_finds_the_replacement_and_waits_during_overlap_or_gap(self):
        old = (OLD_ID, "old-run", 19)
        new = (NEW_ID, "new-run", 48)
        source = sources.PiSource(queue.Queue(), "test-pi")

        def attached(target):
            if target == new:
                source.stopping.set()

        with patch.object(source, "discover", side_effect=[[old], [old, new], [], [new]]), \
                patch.object(source, "_attach", side_effect=attached) as attach, \
                patch.object(source.changed, "wait", return_value=False):
            source.produce()
        self.assertEqual([call.args[0] for call in attach.call_args_list], [old, new])

    def test_failed_inventory_does_not_attach_to_a_partial_result(self):
        source = sources.PiSource(queue.Queue(), "test-pi")
        failed = subprocess.CalledProcessError(1, "ssh", output=INVENTORY, stderr="top failed")
        with patch.object(sources.subprocess, "run", side_effect=failed) as run, \
                patch.object(source, "_attach") as attach, \
                patch.object(source.changed, "wait", side_effect=lambda *_: source.stopping.set()):
            source.produce()
        self.assertTrue(run.call_args.kwargs["check"])
        attach.assert_not_called()

    def test_attachment_and_arm_recheck_address_the_same_run(self):
        source = sources.PiSource(queue.Queue(), "test-pi")
        target = (OLD_ID, "run", "73")
        replaced = (OLD_ID, "run", "131")
        process = MagicMock()
        process.poll.return_value = None
        with patch.object(sources.subprocess, "Popen", return_value=process) as open_stream, \
                patch.object(threading.Thread, "start"):
            source._attach(target)
        command = open_stream.call_args.args[0][-1]
        self.assertIn("docker exec -i " + OLD_ID, command)
        self.assertIn("telemetry_stream", command)
        self.assertNotIn("compose run", command)
        source._status("live", "Connected", target[1])
        link = source.link["t"]
        with patch.object(source, "discover", side_effect=[[target, replaced], [replaced], [target]]):
            self.assertFalse(source.send_arm(link - 1))
            self.assertFalse(source.send_arm(link))     # second launch
            self.assertFalse(source.send_arm(link))     # original PID no longer present
            process.stdin.write.assert_not_called()
            # The current Pi command receiver owns the final physical checks;
            # an older laptop copy is not an additional veto.
            self.assertTrue(source.send_arm(link))
            process.stdin.write.assert_called_once_with("arm\n")

    def test_link_generations_stay_distinct_with_identical_clock_reads(self):
        source = sources.PiSource(queue.Queue(), 'test-pi')
        with patch.object(sources.time, 'time', return_value=100.0):
            tokens = []
            for state in ('connecting', 'live', 'unverified', 'live'):
                source._status(state, state, 'run')
                tokens.append(source.link['t'])
        self.assertEqual(len(set(tokens)), len(tokens))
        self.assertEqual(tokens, sorted(tokens))

    def test_inventory_keeps_stop_stream_until_closing_run_actually_exits(self):
        source = sources.PiSource(queue.Queue(), 'test-pi')
        target = (OLD_ID, 'run', '73')
        source.target = source.ending = target
        process = MagicMock()
        process.poll.return_value = None
        source.process = process
        source._status('closing', 'Closing', target[1])

        def checked():
            self.assertIs(source.process, process)
            self.assertTrue(source.send('stop operator stop'))
            self.assertFalse(source.send_position_hold('position_hold_on', source.link['t']))
            source.stopping.set()

        with patch.object(source, 'discover', return_value=[target]), patch.object(
                source, '_refresh_network', side_effect=checked), patch.object(source.changed, 'wait'):
            source.produce()
        process.stdin.write.assert_called_once_with('stop operator stop\n')

    def test_arm_recheck_failure_preserves_stop_on_the_existing_link(self):
        source = sources.PiSource(queue.Queue(), "test-pi")
        process = MagicMock()
        process.poll.return_value = None
        source.process = process
        source.target = (OLD_ID, "old-run", "73")
        source._status("live", "Connected", "old-run")
        with patch.object(source, "discover", side_effect=subprocess.TimeoutExpired("ssh", timeout=8)):
            self.assertFalse(source.send_arm(source.link["t"]))
        self.assertEqual(source.link["state"], "unverified")
        self.assertTrue(source.send("stop operator stop"))
        process.stdin.write.assert_called_once_with("stop operator stop\n")
        # A subsequent deliberate ARM may reverify this same retained stream
        # immediately instead of waiting for the periodic inventory poll.
        token = source.link['t']
        with patch.object(source, 'discover', return_value=[source.target]):
            self.assertTrue(source.send_arm(token, 'current-request'))
        self.assertEqual(source.link['t'], token)
        self.assertEqual(process.stdin.write.call_args.args, ('arm current-request\n',))

    def test_browser_click_for_old_connection_cannot_arm_the_replacement(self):
        frames = queue.Queue()
        source = sources.PiSource(frames, "test-pi")
        server, _ = station.serve(frames, [source], "test", port=0)
        worker = threading.Thread(target=server.serve_forever, daemon=True)
        worker.start()
        url = "http://127.0.0.1:%d" % server.server_address[1]
        live = time.time()
        hub = station.Handler.hub
        with hub.lock:
            hub.pi_link = dict(state="live", t=live, target="new-run", message="Connected")
            hub.arming = dict(ready=True)

        def request(link):
            with hub.lock:
                hub.arming_at = time.monotonic()
            headers = {"Origin": url, "X-TVC-Intent": "arm"}
            if link is not None:
                headers["X-TVC-Link"] = str(link)
            post = urllib.request.Request(url + "/arm", method="POST", headers=headers)
            with urllib.request.urlopen(post, timeout=2) as response:
                return json.load(response)["sent"]

        try:
            with patch.object(source, "send_arm", return_value=True) as arm:
                for stamp in (None, live - 1):
                    self.assertFalse(request(stamp))
                arm.assert_not_called()
                self.assertTrue(request(live))
                self.assertEqual(arm.call_args.args[0], live)
                self.assertRegex(arm.call_args.args[1], r'^[0-9a-f]{32}$')
        finally:
            server.shutdown()
            server.server_close()
            worker.join()
