"""Manual-takeoff height toggle, pilot authority, and vertical-loop transitions without ROS."""
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/tvc_control"))

from tvc_control.config import load_flight, load_gains, load_vehicle_params
from tvc_control.control.altitude import AltitudeController
from tvc_control.control.flight import FlightController, Pilot
from tvc_control.control.sequence import (FLY, HEIGHT, OFF, THRUST, AltitudeHoldSettings,
                                          FlightProfile, stick_thrust)
from tvc_control.control.types import EstimatedState


class RuntimeAltitudeHold(unittest.TestCase):
    def setUp(self):
        self.params = load_vehicle_params()
        self.flight = FlightController(self.params, load_gains(),
            FlightProfile(vertical="stick", spool_s=0.0, hold_s=0.1,
                          ground_reference_s=10.0), level_thrust=False)
        self.t = 0.0

    def step(self, throttle=0.53, height=0.5, vz=0.0, engaged=True, **kwargs):
        self.t += .01
        state = EstimatedState(pos_i=(0.0, 0.0, 3.0 + height),
                               vel_i=(0.0, 0.0, vz), stamp_s=self.t)
        return self.flight.step(state, .01, engaged, Pilot(throttle), **kwargs)

    def ready(self, throttle=0.53):
        self.step(throttle=0.0, height=0.0, engaged=False)
        self.step(throttle=0.0, height=0.0)
        for _ in range(120):
            self.step(throttle=throttle)
        self.assertEqual(self.flight.altitude_hold_status()["state"], "ready")
        self.assertEqual(self.flight.sequence.ground_z, 3.0)

    def turn_on(self, target=.8, throttle=.53):
        self.ready(throttle)
        self.assertEqual(self.flight.request_altitude_hold(True, target), (True, "on"))
        cmd, seq = self.step(throttle=throttle)
        self.assertEqual(seq.mode, HEIGHT)
        return cmd, seq

    def test_settings_and_strict_preset_validation(self):
        settings = AltitudeHoldSettings(**load_flight()["altitude_hold"])
        self.assertEqual(settings.height_presets_m, (.6, .8, 1.0, 1.2, 1.4, 1.6, 1.8, 2.0))
        self.assertEqual(settings.height_presets_m, AltitudeHoldSettings().height_presets_m)
        for target in settings.height_presets_m:
            self.assertTrue(settings.valid_target(target))
        for invalid in (True, "0.7", .7, 1.55, 2.2, math.nan, math.inf, -1, 10**400):
            with self.subTest(invalid=invalid):
                self.assertFalse(settings.valid_target(invalid))
                self.assertFalse(self.flight.request_altitude_hold(False, invalid)[0])
        self.assertFalse(self.flight.request_altitude_hold(1)[0])
        with self.assertRaises(ValueError):
            AltitudeHoldSettings(default_height_m=.75)
        with self.assertRaises(ValueError):
            AltitudeHoldSettings(throttle_override_delta=0)

    def test_on_requires_flight_phase_and_usable_thrust_but_not_integral_threshold(self):
        self.assertFalse(self.flight.request_altitude_hold(True, .8)[0])
        self.step(throttle=0, height=0, engaged=False)
        self.assertFalse(self.flight.request_altitude_hold(True)[0])
        self.step(throttle=0, height=0)
        self.assertFalse(self.flight.request_altitude_hold(True)[0])
        for _ in range(100):
            cmd, seq = self.step(throttle=.3, height=0)
        self.assertEqual(seq.phase, FLY)
        self.assertFalse(seq.hold_integrators)
        self.assertTrue(self.flight.request_altitude_hold(True)[0])
        previous = cmd.thrust_n
        cmd, seq = self.step(throttle=.3, height=0)
        self.assertEqual(seq.mode, HEIGHT)
        self.assertTrue(self.flight.altitude_hold_status()["enabled"])
        self.assertLessEqual(abs(cmd.thrust_n - previous),
                             self.flight.sequence.p.thrust_slew_n_per_s * .01 + 1e-9)

    def test_persistent_hold_uses_display_reference_and_not_mission_timer(self):
        self.turn_on()
        for _ in range(300):
            cmd, seq = self.step(height=.8)
        self.assertEqual(seq.phase, FLY)
        self.assertEqual(seq.mode, HEIGHT)
        self.assertFalse(seq.finished)
        self.assertAlmostEqual(seq.z_des, self.flight.sequence.ground_z + .8)
        self.assertTrue(self.flight.altitude_hold_status()["active"])

    def test_on_target_change_and_off_limit_thrust_before_allocation(self):
        self.ready()
        previous = self.flight._commanded_n
        self.flight.request_altitude_hold(True, 1.0)
        for height in (.2, .2, 2.0, 2.0):
            cmd, seq = self.step(height=height)
            self.assertLessEqual(abs(cmd.thrust_n - previous), .12 + 1e-8)
            self.assertLessEqual(cmd.thrust_n, self.flight.sequence.cap_n)
            previous = cmd.thrust_n
        self.assertTrue(self.flight.request_altitude_hold(True, .6)[0])
        cmd, seq = self.step(height=2.0)
        self.assertAlmostEqual(seq.z_des, 3.6)
        # Runtime ALT HOLD has no climb/descent cap of its own: only the gains' vz_max.
        vz_max = self.flight.controller.gains.vz_max
        self.assertLess(self.flight.controller.altitude.vz_des, -.2)
        self.assertGreaterEqual(self.flight.controller.altitude.vz_des, -vz_max)
        previous = cmd.thrust_n
        # OFF in flight starts LAND (team, 2026-12-11); MANUAL then hands over smoothly.
        accepted, reason = self.flight.request_altitude_hold(False)
        self.assertTrue(accepted)
        self.assertIn('LAND', reason)
        cmd, seq = self.step()
        self.assertEqual(seq.mode, HEIGHT)
        self.assertTrue(self.flight.landing_status()['enabled'])
        previous = cmd.thrust_n
        self.flight.request_landing(False)
        cmd, seq = self.step()
        self.assertEqual(seq.mode, THRUST)
        self.assertLessEqual(abs(cmd.thrust_n - previous), .12 + 1e-8)
        for _ in range(100):
            cmd, seq = self.step()
        expected = stick_thrust(.53, self.flight.weight_n, self.flight.sequence.cap_n,
                                self.flight.sequence.p.stick_knee,
                                self.flight.sequence.p.stick_knee_fraction)
        self.assertAlmostEqual(cmd.thrust_n, expected, places=6)

    def test_tiny_jitter_ignored_then_override_requires_new_on(self):
        self.turn_on()
        self.step(throttle=.579)
        self.assertTrue(self.flight.altitude_hold_status()["enabled"])
        self.step(throttle=.58)
        self.assertFalse(self.flight.altitude_hold_status()["enabled"])
        self.assertEqual(self.flight.altitude_hold_status()["reason"], "throttle override")
        for _ in range(30):
            self.step(throttle=.53)
        self.assertFalse(self.flight.altitude_hold_status()["enabled"])

    def test_target_updates_do_not_move_throttle_override_anchor(self):
        self.turn_on()
        for throttle in (.531, .528, .534, .579):
            self.step(throttle=throttle)
            self.assertTrue(self.flight.altitude_hold_status()["enabled"])
        self.flight.controller.altitude.pid_vz.integral = .125
        self.assertTrue(self.flight.request_altitude_hold(True, 1.0)[0])
        self.assertEqual(self.flight.controller.altitude.pid_vz.integral, .125)
        self.step(throttle=.58)
        self.assertFalse(self.flight.altitude_hold_status()["enabled"])
        self.assertEqual(self.flight.altitude_hold_status()["reason"], "throttle override")

    def test_explicit_disarm_clears_active_hold_and_next_flight_stays_manual(self):
        self.turn_on()
        self.step(throttle=0, height=0, engaged=False, armed=False)
        self.assertFalse(self.flight.altitude_hold_status()["enabled"])
        self.step(throttle=0, height=0)
        for _ in range(120):
            cmd, seq = self.step()
        self.assertEqual(seq.mode, THRUST)
        self.assertEqual(self.flight.altitude_hold_status()["state"], "ready")

    def test_armed_offboard_interruption_cannot_recapture_airborne_height_reference(self):
        self.turn_on()
        self.step(engaged=False, armed=True, height=1.2)
        self.assertFalse(self.flight.altitude_hold_status()["enabled"])
        self.assertFalse(self.flight.altitude_hold_status()["reference_ready"])
        for _ in range(30):
            self.step(engaged=False, armed=True, height=1.2)
        # Existing manual sequence still accepts the usual low-stick re-entry,
        # but the new height toggle must wait for an actual disarm.
        self.step(throttle=0, height=1.2, armed=True)
        for _ in range(120):
            cmd, seq = self.step(height=1.2, armed=True)
        self.assertEqual(seq.mode, THRUST)
        self.assertFalse(self.flight.altitude_hold_status()["reference_ready"])
        self.assertFalse(self.flight.request_altitude_hold(True)[0])
        self.step(engaged=False, armed=False, height=0, throttle=0)
        self.step(height=0, throttle=0)
        for _ in range(120):
            self.step(height=.5)
        self.assertEqual(self.flight.sequence.ground_z, 3.0)
        self.assertTrue(self.flight.request_altitude_hold(True)[0])

    def test_downward_override_and_low_stick_do_not_trigger_a_timed_disarm(self):
        self.turn_on()
        self.step(throttle=.48)
        self.assertFalse(self.flight.altitude_hold_status()["enabled"])
        self.step()
        self.assertTrue(self.flight.request_altitude_hold(True)[0])
        cmd, seq = self.step(throttle=0)
        self.assertEqual(seq.mode, OFF)
        self.assertEqual(cmd.motor_a, self.flight.sequence.p.idle_motor)
        self.assertFalse(seq.finished)
        for _ in range(301):
            cmd, seq = self.step(throttle=0)
        self.assertFalse(seq.finished)
        self.assertEqual(seq.phase, FLY)
        self.assertEqual(cmd.motor_a, self.flight.sequence.p.idle_motor)
        for _ in range(100):
            cmd, seq = self.step(throttle=.53)
        self.assertEqual(seq.mode, THRUST)
        self.assertFalse(self.flight.altitude_hold_status()["enabled"])

    def test_stale_invalid_nonfinite_or_reset_height_returns_manual_without_stop(self):
        cases = [dict(height_valid=False), dict(height_stamp_s=-10),
                 dict(height_reset_counter=1), dict(height=math.nan), dict(vz=math.nan)]
        for kwargs in cases:
            with self.subTest(kwargs=kwargs):
                self.setUp()
                self.turn_on()
                baseline = self.flight.sequence.ground_z
                cmd, seq = self.step(**kwargs)
                self.assertEqual(seq.mode, THRUST)
                self.assertEqual(seq.phase, FLY)
                self.assertFalse(seq.finished)
                self.assertFalse(self.flight.altitude_hold_status()["enabled"])
                self.assertEqual(self.flight.sequence.ground_z, baseline)
                self.assertTrue(math.isfinite(cmd.thrust_n))

    def test_reset_invalidates_reference_until_disarmed_but_clock_adjustment_does_not(self):
        self.turn_on()
        self.step(now_s=.1, height_stamp_s=.1)
        self.assertTrue(self.flight.altitude_hold_status()["enabled"])
        self.step(height_reset_counter=1)
        self.step(height_reset_counter=1)
        self.assertFalse(self.flight.request_altitude_hold(True)[0])
        self.assertFalse(self.flight.altitude_hold_status()["reference_ready"])
        self.step(height=0, throttle=0, engaged=False, height_reset_counter=1)
        self.assertTrue(self.flight.altitude_hold_status()["reference_ready"])

    def test_missing_rc_outputs_zero_and_disarm_clears_toggle(self):
        self.turn_on()
        cmd, seq = self.step(throttle=None)
        self.assertFalse(self.flight.altitude_hold_status()["enabled"])
        self.assertEqual(seq.mode, OFF)
        self.assertEqual((cmd.motor_a, cmd.motor_b), (0.0, 0.0))
        self.assertFalse(seq.finished)
        self.step(throttle=0, height=0, engaged=False)
        self.assertFalse(self.flight.altitude_hold_status()["active"])
        self.assertFalse(self.flight.request_altitude_hold(True)[0])

    def test_switches_reset_only_vertical_loop_and_preserve_gps_selection(self):
        self.ready()
        with patch.object(self.flight.controller, "reset") as all_reset, \
             patch.object(self.flight.position_hold, "reset") as gps_reset:
            self.flight.position_hold.enabled = True
            self.flight.controller.altitude.pid_vz.integral = 2.0
            self.flight.request_altitude_hold(True, .8)
            self.assertEqual(self.flight.controller.altitude.pid_vz.integral, 0)
            self.flight.controller.altitude.pid_vz.integral = 1.0
            self.flight.request_altitude_hold(False)
            self.assertEqual(self.flight.controller.altitude.pid_vz.integral, 0)
            self.assertTrue(self.flight.position_hold.enabled)
            all_reset.assert_not_called()
            gps_reset.assert_not_called()

    def test_once_on_manual_thrust_gate_does_not_cancel_descent(self):
        self.turn_on(throttle=.36)
        # Keep the throttle fixed while the altitude loop asks for descent.
        for _ in range(60):
            cmd, seq = self.step(throttle=.36, height=4.0)
        self.assertLess(cmd.thrust_n, .9 * self.flight.weight_n)
        self.assertFalse(seq.hold_integrators)
        self.assertTrue(self.flight.altitude_hold_status()["enabled"])
        self.assertEqual(seq.mode, HEIGHT)
        # A low integral-authority flag is no longer an extra selection gate.
        # Explicit OFF/ON still uses the same valid ground reference and RC.
        self.flight.request_altitude_hold(False)
        self.assertTrue(self.flight.request_altitude_hold(True)[0])
        self.assertNotEqual(self.flight.altitude_hold_status()["state"], "ready")

    def test_one_dimensional_plant_reaches_both_presets_then_returns_to_manual(self):
        # Ideal vertical mass model checks loop sign and transfer; it is not a
        # free-flight qualification and deliberately has no pressure/attitude errors.
        self.ready()
        self.flight.request_altitude_hold(True, .6)
        z, vz = .5, 0.0
        for target in (.6, 2.0):
            self.flight.request_altitude_hold(True, target)
            for _ in range(1800):
                cmd, seq = self.step(height=z, vz=vz)
                vz += (cmd.thrust_n / self.params.m - self.params.g) * .01
                z += vz * .01
                # No separate ALT HOLD climb cap (2026-11-29): only the gains' vz_max.
                self.assertLess(abs(vz), self.flight.controller.gains.vz_max)
            self.assertAlmostEqual(z, target, delta=.025)
            self.assertEqual(seq.phase, FLY)
        self.flight.request_altitude_hold(False)          # in flight: LAND first
        cmd, seq = self.step(height=z, vz=vz)
        self.assertEqual(seq.mode, HEIGHT)
        self.assertTrue(self.flight.landing_status()['enabled'])
        self.flight.request_landing(False)
        cmd, seq = self.step(height=z, vz=vz)
        self.assertEqual(seq.mode, THRUST)


class AltitudeSlewAntiWindup(unittest.TestCase):
    def test_lower_slew_limit_reports_saturation_and_freezes_integral(self):
        p = load_vehicle_params()
        altitude = AltitudeController(p, load_gains())
        bound = p.m * p.g
        command = altitude.update(2, 0, (1, 0, 0, 0), (0, 0), 0, .01,
                                  thrust_min=bound, thrust_max=bound + .1)
        self.assertAlmostEqual(command, bound)
        self.assertTrue(altitude.thrust_saturated)
        integral = altitude.pid_vz.integral
        altitude.update(2, 0, (1, 0, 0, 0), (0, 0), 0, .01,
                        thrust_min=bound, thrust_max=bound + .1)
        self.assertEqual(altitude.pid_vz.integral, integral)


if __name__ == "__main__":
    unittest.main()
