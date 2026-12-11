"""SITL shell guards, tested without starting PX4, a DDS Agent or a ROS node.

Run with Linux Python (including WSL); the laptop suite skips these on Windows.
"""

import os
from pathlib import Path
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
HELPER = ROOT / "tools/sim/px4_sitl.sh"
SUITE = ROOT / "tools/sim/px4_sitl_tests.sh"


@unittest.skipUnless(os.name == "posix", "SITL helpers require Linux; run this test in WSL")
class SitlIsolation(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.base = Path(self.temporary.name)
        self.env = dict(os.environ, PX4_DIR=str(self.base / "px4"),
                        TVC_WS=str(self.base / "ws"), TVC_SITL_RUN=str(self.base / "run"))
        self.env.pop("TVC_SITL_DOMAIN_ID", None)
        self.env.pop("TVC_SITL_BUILD", None)
        self.marker = self.base / "unexpected-process"
        self.build = self.base / "px4/build/px4_sitl_nolockstep"
        binary = self.build / "bin/px4"
        binary.parent.mkdir(parents=True)
        binary.write_text("#!/bin/sh\ntouch '" + str(self.marker) + "'\nexit 99\n")
        binary.chmod(0o755)
        (self.build / "px4_boardconfig.h").write_text("#define CONFIG_BOARD_NOLOCKSTEP 1\n")
        self.rcs = self.build / "etc/init.d-posix/rcS"
        self.rcs.parent.mkdir(parents=True)
        self.rcs.write_text("# intentionally missing required isolation hooks\n")

    def command(self, script, *args):
        return subprocess.run(["bash", str(script), *args], env=self.env,
                              text=True, capture_output=True, timeout=10)

    def test_shell_syntax(self):
        for script in (HELPER, SUITE):
            result = subprocess.run(["bash", "-n", str(script)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)

    def test_domain_zero_and_invalid_domains_fail_before_start(self):
        for domain in ("0", "-1", "233", "1000", "bad", "1;true", "028"):
            with self.subTest(domain=domain):
                self.env["TVC_SITL_DOMAIN_ID"] = domain
                result = self.command(HELPER, "start")
                self.assertEqual(result.returncode, 2)
                self.assertIn("1 to 232", result.stderr)
                self.assertFalse(self.marker.exists())

    def test_unknown_startup_file_is_rejected_before_any_process(self):
        result = self.command(HELPER, "start")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("before client start", result.stderr)
        self.assertFalse(self.marker.exists())

    def test_lockstep_or_unknown_clock_build_is_rejected_before_any_process(self):
        for header in ("", "#define CONFIG_BOARD_LOCKSTEP 1\n"):
            with self.subTest(header=header):
                (self.build / "px4_boardconfig.h").write_text(header)
                result = self.command(HELPER, "start")
                self.assertNotEqual(result.returncode, 0)
                self.assertIn("no-lockstep", result.stderr)
                self.assertFalse(self.marker.exists())

    def test_explicit_build_override_is_checked_instead_of_default(self):
        self.env["TVC_SITL_BUILD"] = str(self.base / "missing alternate build")
        result = self.command(HELPER, "start")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn(self.env["TVC_SITL_BUILD"], result.stdout)
        self.assertFalse(self.marker.exists())

    def test_hooks_after_client_start_are_rejected(self):
        self.rcs.write_text('uxrce_dds_client start -t udp\n'
                           'param set UXRCE_DDS_DOM_ID $ROS_DOMAIN_ID\n'
                           '"PX4_PARAM_"*) param set test 1 ;;\n')
        result = self.command(HELPER, "start")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("before client start", result.stderr)
        self.assertFalse(self.marker.exists())

    def test_unowned_instance_blocks_check_and_shell_commands(self):
        for args in (("check",), ("shell", "commander", "arm")):
            result = self.command(HELPER, *args)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("refusing command", result.stderr)
            self.assertFalse(self.marker.exists())

    def test_suite_refuses_to_run_without_verified_instance(self):
        result = self.command(SUITE, "kill")
        self.assertEqual(result.returncode, 2)
        self.assertIn("refusing command", result.stderr)
        self.assertNotIn("== kill", result.stdout)

    def test_run_restores_isolation_after_workspace_setup(self):
        if not Path("/opt/ros/jazzy/setup.bash").is_file():
            self.skipTest("ROS environment scripts are not installed")
        setup = self.base / "ws/install/setup.bash"
        setup.parent.mkdir(parents=True)
        setup.write_text("export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 PX4_PARAM_UXRCE_DDS_PTCFG=0\n")
        for domain in (None, "42"):
            if domain is None:
                self.env.pop("TVC_SITL_DOMAIN_ID", None)
            else:
                self.env["TVC_SITL_DOMAIN_ID"] = domain
            result = self.command(HELPER, "run", "bash", "-c",
                'printf "%s %s %s %s" "$TVC_SITL_DOMAIN_ID" "$ROS_DOMAIN_ID" '
                '"$ROS_LOCALHOST_ONLY" "$PX4_PARAM_UXRCE_DDS_PTCFG"')
            self.assertEqual(result.returncode, 0, result.stderr)
            expected = domain or "28"
            self.assertEqual(result.stdout, f"{expected} {expected} 1 1")


if __name__ == "__main__":
    unittest.main()
