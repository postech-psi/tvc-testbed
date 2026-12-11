"""The vehicle's interface to PX4: frame and actuator conversions, and the geometry of the
hand-tilt check. Runs without ROS."""
import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/tvc_control"))
from tvc_control.config import load_gains, load_px4, load_vehicle_params
from tvc_control.control.flight import FlightController
from tvc_control.control.mathx import euler_to_quat, quat_mul, quat_to_euler
from tvc_control.control.sequence import FlightProfile
from tvc_control.control.types import EstimatedState
from tvc_control.ros.px4_convert import (body_x_azimuth, frame_matrix, lean_azimuth, motor_value,
                                         nearest_leg, px4_heading, servo_value, stack_azimuth,
                                         state_from_px4, stick_to_throttle, wrap_deg)


def px4_quat(roll, pitch, yaw):
    """PX4 attitude quaternion (w, x, y, z) from aerospace Euler angles, radians."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


class Px4Conversion(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.params = load_vehicle_params()
        cls.px4 = load_px4()
        cls.identity = frame_matrix(0.0)

    def convert(self, q, omega=(0, 0, 0), pos=(0, 0, 0), vel=(0, 0, 0), in_body=False,
                body=None, world=None):
        return state_from_px4(q, omega, pos, vel, in_body,
                              self.identity if body is None else body,
                              self.identity if world is None else world)

    def test_level_px4_attitude_is_upright_here(self):
        _, _, quat, _, valid = self.convert(px4_quat(0, 0, 0))
        np.testing.assert_allclose(quat, (1, 0, 0, 0), atol=1e-12)
        self.assertTrue(valid)

    def test_axis_names_and_signs(self):
        a = math.radians(5.0)
        cases = {"px4 roll is our pitch": (px4_quat(a, 0, 0), euler_to_quat(a, 0, 0)),
                 "px4 pitch is our yaw negated": (px4_quat(0, a, 0), euler_to_quat(0, -a, 0)),
                 "px4 yaw is our roll negated": (px4_quat(0, 0, a), euler_to_quat(0, 0, -a))}
        for name, (q_px4, expected) in cases.items():
            _, _, quat, _, _ = self.convert(q_px4)
            np.testing.assert_allclose(quat, expected, atol=1e-12, err_msg=name)

    def test_rates_position_and_velocity(self):
        pos_i, vel_i, _, omega_b, _ = self.convert(
            px4_quat(0, 0, 0), omega=(0.1, 0.2, 0.3), pos=(1.0, 2.0, -3.0), vel=(0.5, 0.0, -1.0))
        np.testing.assert_allclose(omega_b, (0.1, -0.2, -0.3))
        np.testing.assert_allclose(pos_i, (1.0, -2.0, 3.0))     # 3 m up
        np.testing.assert_allclose(vel_i, (0.5, 0.0, 1.0))      # climbing

    def test_body_frame_velocity_is_rotated_into_the_world(self):
        q = px4_quat(0, 0, math.radians(90.0))                 # facing east
        _, vel_i, _, _, _ = self.convert(q, vel=(1.0, 0.0, 0.0), in_body=True)
        np.testing.assert_allclose(vel_i, (0.0, -1.0, 0.0), atol=1e-12)   # east is -y here

    def test_missing_position_is_flagged_and_zeroed(self):
        nan = float("nan")
        pos_i, vel_i, quat, _, valid = self.convert(px4_quat(0.1, 0, 0), pos=(nan, nan, nan))
        self.assertFalse(valid)
        self.assertEqual(pos_i, (0.0, 0.0, 0.0))
        self.assertEqual(vel_i, (0.0, 0.0, 0.0))
        self.assertTrue(np.isfinite(quat).all())

    def test_start_heading_reference_removes_initial_heading(self):
        heading = math.radians(137.0)
        q = px4_quat(math.radians(3.0), 0, heading)
        self.assertAlmostEqual(px4_heading(q), heading)
        _, _, quat, _, _ = self.convert(q, world=frame_matrix(heading))
        pitch, yaw, roll = quat_to_euler(quat)
        self.assertAlmostEqual(roll, 0.0, places=9)
        self.assertAlmostEqual(math.hypot(pitch, yaw), math.radians(3.0), places=9)

    def test_start_heading_with_a_mounting_offset_starts_at_zero_roll(self):
        """World x is where body x points at the start: Pixhawk heading plus the mounting angle."""
        heading, mounting = math.radians(70.0), math.radians(-150.0)
        _, _, quat, _, _ = self.convert(px4_quat(0, 0, heading), body=frame_matrix(mounting),
                                        world=frame_matrix(heading + mounting))
        np.testing.assert_allclose(quat, (1, 0, 0, 0), atol=1e-12)

    def test_mounting_offset_rotates_the_body_axes(self):
        body = frame_matrix(math.radians(90.0))                # body +x is the Pixhawk's right
        _, _, _, omega_b, _ = self.convert(px4_quat(0, 0, 0), omega=(0.0, 1.0, 0.0), body=body)
        np.testing.assert_allclose(omega_b, (1.0, 0.0, 0.0), atol=1e-12)

    def test_servo_values_reproduce_the_calibrated_pulse(self):
        for ring in ("inner", "outer"):
            axis, out = self.params.gimbal_axes[ring], self.px4["servos"][ring]
            limits = (out["pwm_min"], out["pwm_center"], out["pwm_max"])
            for deg in (axis.min_deg, -3.0, 0.0, 3.0, axis.max_deg):
                value = servo_value(math.radians(deg), axis, *limits)
                self.assertGreaterEqual(value, -1.0)
                self.assertLessEqual(value, 1.0)
                lo, mid, hi = limits
                pwm = mid + value * ((hi - mid) if value >= 0 else (mid - lo))   # PX4's mapping
                wanted = min(max(axis.deg_to_pwm(deg), lo), hi)
                self.assertAlmostEqual(pwm, wanted, places=6)
            polarity = math.copysign(1.0, axis.gain)
            # A request past the travel gives the travel limit's value, with the right sign.
            # Only the inner negative side (-10 deg, 2026-12-04) stops short of PX4's range.
            for request, limit, sign in ((90.0, axis.max_deg, polarity), (-90.0, axis.min_deg, -polarity)):
                value = servo_value(math.radians(request), axis, *limits)
                self.assertAlmostEqual(value, servo_value(math.radians(limit), axis, *limits))
                self.assertEqual(math.copysign(1.0, value), sign)
            self.assertLess(abs(servo_value(0.0, axis, *limits)), 0.01)

    def test_inner_high_pwm_extension_preserves_the_main_calibration(self):
        axis = self.params.gimbal_axes["inner"]
        out = self.px4["servos"]["inner"]
        for pwm in (1352, 1524.1, 1600, 1710):
            self.assertAlmostEqual(axis.pwm_to_deg(pwm), axis.gain * (pwm - axis.neutral))
        for pwm in (1710, 1710.1, 1770, 1818):
            self.assertAlmostEqual(axis.deg_to_pwm(axis.pwm_to_deg(pwm)), pwm)
        # The 2000 us fixture angle stays the calibration; the commanded travel stops at
        # -10 deg (2026-12-04), about 1818 us, inside PX4's 2000 us output limit.
        self.assertAlmostEqual(axis.pwm_to_deg(out["pwm_max"]), -15.13)
        self.assertAlmostEqual(axis.min_deg, -10.0)
        self.assertAlmostEqual(axis.deg_to_pwm(-20.0), 1818.17, places=2)
        self.assertLess(axis.deg_to_pwm(axis.min_deg), out["pwm_max"])

    def test_new_build_polarity_matches_observed_lower_motor_motion(self):
        """10-11 independent visual checks: low PWM -> leg 1 / image right.

        Exact angles are legacy-scale requests, not measured deflections.
        These pulses must now encode positive geometric inner/outer angles.
        """
        observed = {"inner": (1470.588294314381, 0.0),
                    "outer": (1491.917705968754, 270.0)}
        for ring, (pulse, azimuth) in observed.items():
            axis, out = self.params.gimbal_axes[ring], self.px4["servos"][ring]
            self.assertAlmostEqual(axis.deg_to_pwm(2.0), pulse, places=6)
            self.assertAlmostEqual(axis.pwm_to_deg(pulse), 2.0, places=6)
            value = servo_value(math.radians(2.0), axis, out["pwm_min"],
                                out["pwm_center"], out["pwm_max"])
            self.assertLess(value, 0.0)
            inner, outer = (math.radians(2.0), 0.0) if ring == "inner" else (0.0, math.radians(2.0))
            self.assertAlmostEqual(stack_azimuth(inner, outer, 180.0), azimuth)

    def test_motor_values_are_clamped(self):
        self.assertEqual(motor_value(-0.2), 0.0)
        self.assertEqual(motor_value(0.4), 0.4)
        self.assertEqual(motor_value(1.7), 1.0)
        self.assertEqual(motor_value(0.9, limit=0.3), 0.3)


def lean_toward(azimuth_deg, angle_deg, body_x_deg):
    """Attitude of a vehicle whose top leans `angle_deg` toward `azimuth_deg` (from leg 1,
    counter-clockwise seen from above), given where body +x points."""
    a = math.radians(azimuth_deg - body_x_deg)                 # the direction in body axes
    half = math.radians(angle_deg) / 2.0
    # Leaning toward u is a rotation about z x u, the horizontal axis 90 degrees to its left:
    # it takes the thrust axis (0, 0, 1) to (u sin, cos).
    axis = (-math.sin(a), math.cos(a))
    return (math.cos(half), axis[0] * math.sin(half), axis[1] * math.sin(half), 0.0)


class HandTiltGeometry(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        mounting = load_px4()["mounting"]
        cls.body_x = body_x_azimuth(float(mounting["forward_to_body_x_deg"]),
                                  float(mounting.get("forward_azimuth_from_leg1_deg", 0.0)))

    def test_body_x_follows_the_mounting_setting(self):
        self.assertAlmostEqual(body_x_azimuth(-150.0), 150.0)
        self.assertAlmostEqual(body_x_azimuth(30.0), 330.0)
        self.assertAlmostEqual(body_x_azimuth(0.0, 180.0), 180.0)
        self.assertAlmostEqual(body_x_azimuth(7.0, 180.0), 173.0)

    def test_new_layout_keeps_board_and_leg_references_separate(self):
        """New sketch: board forward points between legs 2/3, not at leg 1."""
        body_x = body_x_azimuth(0.0, 180.0)
        body = frame_matrix(0.0)
        np.testing.assert_allclose(body @ (1.0, 0.0, 0.0), (1.0, 0.0, 0.0))
        np.testing.assert_allclose(body @ (0.0, 1.0, 0.0), (0.0, -1.0, 0.0))
        self.assertAlmostEqual(lean_azimuth(lean_toward(0.0, 6.0, body_x), body_x), 0.0)
        # Predicted convention; bidirectional drawing does not establish PWM polarity.
        self.assertAlmostEqual(stack_azimuth(math.radians(3.0), 0.0, body_x), 0.0)
        self.assertAlmostEqual(stack_azimuth(0.0, math.radians(3.0), body_x), 270.0)

    def test_lean_direction_is_read_back(self):
        for azimuth in (0.0, 60.0, 120.0, 200.0, 240.0, 330.0):
            q = lean_toward(azimuth, 6.0, self.body_x)
            self.assertAlmostEqual(wrap_deg(lean_azimuth(q, self.body_x) - azimuth), 0.0, places=6)

    def test_heading_does_not_change_the_lean_direction(self):
        q = lean_toward(120.0, 6.0, self.body_x)
        twisted = quat_mul((math.cos(0.4), 0.0, 0.0, math.sin(0.4)), q)   # the whole vehicle turned
        self.assertAlmostEqual(wrap_deg(lean_azimuth(twisted, self.body_x) - 120.0), 0.0, places=6)

    def test_ring_directions_match_the_team_s_observation(self):
        """2026-10-04: inner + moved the stack's bottom away from leg 2, outer + toward leg 3."""
        historical_body_x = body_x_azimuth(-150.0)
        inner = stack_azimuth(math.radians(3.0), 0.0, historical_body_x)
        outer = stack_azimuth(0.0, math.radians(3.0), historical_body_x)
        self.assertEqual(nearest_leg(outer)[0], 3)
        self.assertGreater(abs(wrap_deg(inner - 120.0)), 120.0)             # the far side from leg 2

    def test_controller_swings_the_stack_away_from_a_lean(self):
        """The whole chain: a lean toward any direction must be answered by the bottom of the
        motor stack swinging the other way (the base goes under the top)."""
        params = load_vehicle_params()
        profile = FlightProfile(vertical="fraction", thrust_fraction=0.9, spool_s=0.0, ramp_s=0.05,
                                hold_s=60.0, integrate_fraction=2.0)       # integrators held: pure P
        trim = (params.cg_trim_x / params.L, -params.cg_trim_y / params.L)
        for azimuth in (0.0, 120.0, 240.0, 45.0, 300.0):
            flight = FlightController(params, load_gains(), profile, level_thrust=False)
            state = EstimatedState(quat=lean_toward(azimuth, 5.0, self.body_x))
            for _ in range(20):
                cmd, _seq = flight.step(state, 0.01, engaged=True)
            stack = stack_azimuth(cmd.gimbal_inner_rad - trim[0], cmd.gimbal_outer_rad - trim[1], self.body_x)
            self.assertLess(abs(wrap_deg(stack - azimuth - 180.0)), 10.0, msg="lean toward %s" % azimuth)

    def test_throttle_stick(self):
        self.assertEqual(stick_to_throttle(-1.0), 0.0)
        self.assertEqual(stick_to_throttle(0.0), 0.5)
        self.assertEqual(stick_to_throttle(3.0), 1.0)
        self.assertTrue(math.isnan(stick_to_throttle(float("nan"))))


if __name__ == "__main__":
    unittest.main()
