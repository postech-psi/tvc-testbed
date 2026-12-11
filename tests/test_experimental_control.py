"""Offline candidates: bounds, saturation recovery and optional command notch."""

import math
from dataclasses import replace
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/tvc_control"))
from tvc_control.config import load_gains, load_vehicle_params
from tvc_control.control.attitude import AttitudeController
from tvc_control.control.controller import TvcController
from tvc_control.control.experimental import ExperimentalAttitudeController, Notch
from tvc_control.control.mathx import euler_to_quat


UPRIGHT = (1.0, 0.0, 0.0, 0.0)


class ExperimentalControl(unittest.TestCase):
    def setUp(self):
        self.params = replace(load_vehicle_params(), surface=None,
                              cg_trim_x=0.0, cg_trim_y=0.0)
        self.gains = load_gains()
        self.thrust = self.params.m * self.params.g

    def candidate(self, **kwargs):
        gains = kwargs.pop("gains", self.gains)
        return ExperimentalAttitudeController(self.params, gains,
                                               integral_limit_rad_s2=kwargs.pop("limit", 10.0),
                                               **kwargs)

    def step(self, ctrl, omega=(0.0, 0.0, 0.0), **kwargs):
        return ctrl.update(UPRIGHT, omega, 0.0, 0.0, self.thrust, 0.01, **kwargs)

    def test_matches_baseline_when_limits_do_not_intervene(self):
        baseline = AttitudeController(self.params, self.gains)
        candidate = self.candidate(limit=240.0)
        for k in range(200):
            t = 0.01 * k
            q = euler_to_quat(0.01 * math.sin(t), -0.02 * math.cos(t), 0.03)
            args = (q, (0.02, -0.03, 0.01), 0.0, 0.0, self.thrust, 0.01)
            expected = baseline.update(*args, hold_integrators=k < 20)
            actual = candidate.update(*args, hold_integrators=k < 20)
            self.assertFalse(baseline.last_alloc.gimbal_saturated)
            for got, want in zip(actual, expected):
                self.assertAlmostEqual(got, want, places=14)

    def test_limits_bound_integral_contribution_instead_of_raw_state(self):
        for ki in (0.0, 1.0, 12.0):
            ctrl = self.candidate(gains=replace(self.gains, ki_rate=ki), limit=(0.3, 0.7))
            for _ in range(200):
                ctrl.desired_moment(UPRIGHT, (-20.0, 20.0, 0.0), 0.0, 0.0, 0.0, 0.01)
            expected = (0.3, -0.7) if ki else (0.0, 0.0)
            for got, want in zip(ctrl.lateral_integral_rad_s2, expected):
                self.assertAlmostEqual(got, want)

    def saturated_x(self, **kwargs):
        gains = replace(self.gains, kp_angle=0.0, kp_rate=0.0, ki_rate=1.0,
                        command_lowpass_hz=0.0)
        ctrl = self.candidate(gains=gains, **kwargs)
        ctrl.pid_pitch_rate.integral = 5.0
        self.step(ctrl, hold_integrators=True)
        self.assertTrue(ctrl.last_alloc.gimbal_saturated)
        self.assertGreater(ctrl.allocation_residual_rad_s2[0], 0.0)
        self.assertAlmostEqual(ctrl.allocation_residual_rad_s2[1], 0.0)
        return ctrl

    def test_saturation_blocks_outward_but_allows_unwind(self):
        ctrl = self.saturated_x()
        self.step(ctrl, (-1.0, 0.0, 0.0))
        self.assertEqual(ctrl.lateral_integral_rad_s2[0], 5.0)
        self.assertTrue(ctrl.last_integral_inhibited[0])
        self.step(ctrl, (1.0, 0.0, 0.0))
        self.assertAlmostEqual(ctrl.lateral_integral_rad_s2[0], 4.99)
        self.assertFalse(ctrl.last_integral_inhibited[0])

    def test_feasible_body_direction_can_integrate_during_other_axis_saturation(self):
        ctrl = self.saturated_x()
        self.step(ctrl, (-1.0, -1.0, 0.0))
        self.assertEqual(ctrl.last_integral_inhibited, (True, False))
        self.assertAlmostEqual(ctrl.lateral_integral_rad_s2[1], 0.01)

    def test_pair_scaling_can_inhibit_both_body_axes(self):
        ctrl = self.saturated_x()
        ctrl.pid_yaw_rate.integral = 1.0
        self.step(ctrl, hold_integrators=True)
        self.assertTrue(all(value > 0.0 for value in ctrl.allocation_residual_rad_s2))
        before = ctrl.lateral_integral_rad_s2
        self.step(ctrl, (-1.0, -1.0, 0.0))
        self.assertEqual(ctrl.lateral_integral_rad_s2, before)
        self.assertEqual(ctrl.last_integral_inhibited, (True, True))

    def test_filter_lag_is_not_allocation_saturation(self):
        ctrl = self.candidate()
        for _ in range(5):
            self.step(ctrl, (-0.1, -0.1, 0.0))
            self.assertFalse(ctrl.last_alloc.gimbal_saturated)
            self.assertEqual(ctrl.last_integral_inhibited, (False, False))
        self.assertGreater(ctrl.lateral_integral_rad_s2[0], 0.0)

    def test_feedforward_is_removed_from_achieved_feedback_moment(self):
        params = replace(self.params, cg_trim_x=-0.004, cg_trim_y=0.020)
        ctrl = ExperimentalAttitudeController(params, self.gains, integral_limit_rad_s2=1.0)
        self.step(ctrl)
        self.assertTrue(ctrl.last_alloc.gimbal_saturated)
        inner, outer = ctrl.last_alloc.delta_cmd
        achieved_net_x = (-self.thrust * params.L * math.sin(outer) * math.cos(inner)
                          - params.cg_trim_y * self.thrust)
        self.assertAlmostEqual(ctrl.allocation_residual_rad_s2[0], -achieved_net_x / params.Ix)
        self.assertGreater(ctrl.allocation_residual_rad_s2[0], 0.0)

    def test_reset_clears_integrals_residual_and_all_filters(self):
        ctrl = self.candidate(notch_hz=12.0)
        for _ in range(100):
            self.step(ctrl, (-5.0, 2.0, 1.0))
        ctrl.reset()
        fresh = self.candidate(notch_hz=12.0)
        self.assertEqual(ctrl.lateral_integral_rad_s2, (0.0, 0.0))
        self.assertEqual(ctrl.allocation_residual_rad_s2, (0.0, 0.0))
        self.assertEqual(ctrl.last_integral_inhibited, (False, False))
        for _ in range(5):
            self.assertEqual(self.step(ctrl, (-0.1, 0.2, 0.3)),
                             self.step(fresh, (-0.1, 0.2, 0.3)))

    def test_only_bounded_integral_profiles_run_this_loop_on_the_vehicle(self):
        params = load_vehicle_params()
        default, candidate = load_gains(), load_gains("retuned")
        self.assertIs(type(TvcController(params, default).attitude), AttitudeController)
        chosen = TvcController(params, candidate).attitude
        self.assertIsInstance(chosen, ExperimentalAttitudeController)
        self.assertEqual(chosen.integral_limit_rad_s2, (candidate.i_accel_limit,) * 2)
        self.assertEqual((chosen.notch_x.frequency_hz, chosen.notch_y.frequency_hz), (0.0, 0.0))
        self.assertIsNone(default.i_accel_limit)
        # The candidate changes the lateral loop and nothing else.
        lateral = ("kp_angle", "kp_rate", "ki_rate", "kd_rate", "i_limit", "command_lowpass_hz",
                   "i_accel_limit")
        self.assertEqual(replace(candidate, **{name: getattr(default, name) for name in lateral}),
                         default)

    def test_invalid_bounds_are_rejected(self):
        for limit in (-1.0, math.inf, (1.0,), (1.0, math.nan)):
            with self.assertRaises(ValueError):
                self.candidate(limit=limit)

    def test_fast_plus_bound_retains_allocation_antiwindup_and_unwind(self):
        gains = load_gains('fast_plus')
        ctrl = TvcController(load_vehicle_params(), gains).attitude
        self.assertEqual(ctrl.integral_limit_rad_s2, (3.0, 3.0))
        # A sustained rate error demands more than the actual rings can supply.
        # The configured profile must still stop outward integration and allow
        # an opposite error to unwind, including its unchanged output low-pass.
        for _ in range(100):
            ctrl.update(UPRIGHT, (-1.0, 0.0, 0.0), 0.0, 0.0, 10.36, .01,
                        roll_hold=False)
            self.assertLessEqual(abs(ctrl.lateral_integral_rad_s2[0]), 3.0)
        self.assertTrue(ctrl.last_alloc.gimbal_saturated)
        self.assertTrue(ctrl.last_integral_inhibited[0])
        before = ctrl.lateral_integral_rad_s2[0]
        ctrl.update(UPRIGHT, (1.0, 0.0, 0.0), 0.0, 0.0, 10.36, .01,
                    roll_hold=False)
        self.assertFalse(ctrl.last_integral_inhibited[0])
        self.assertLess(ctrl.lateral_integral_rad_s2[0], before)

    def test_moment_response_maps_allocator_request_back_to_body_demand(self):
        angle, strength = math.radians(30.0), 0.8
        response = ((strength * math.cos(angle), -strength * math.sin(angle)),
                    (strength * math.sin(angle), strength * math.cos(angle)))
        gains = replace(self.gains, kp_angle=0.0, kp_rate=1.0, ki_rate=0.0,
                        command_lowpass_hz=0.0)
        ctrl = self.candidate(gains=gains, moment_response=response)
        self.step(ctrl, (-0.2, 0.3, 0.0))
        self.assertFalse(ctrl.last_alloc.gimbal_saturated)
        inner, outer = ctrl.last_alloc.delta_cmd
        nominal = (-self.thrust * self.params.L * math.sin(outer) * math.cos(inner),
                   -self.thrust * self.params.L * math.sin(inner))
        body = tuple(sum(response[axis][j] * nominal[j] for j in (0, 1)) for axis in (0, 1))
        self.assertAlmostEqual(body[0], 0.2 * self.params.Ix)
        self.assertAlmostEqual(body[1], -0.3 * self.params.Iy)

    def test_rotated_allocation_residual_inhibits_body_direction_not_ring_axis(self):
        ctrl = self.saturated_x(moment_response=((0.0, -1.0), (1.0, 0.0)))
        # Body +x corresponds to nominal allocator -y with this response map.
        self.assertLess(ctrl.last_requested_moment[1], 0.0)
        self.assertGreater(ctrl.allocation_residual_rad_s2[0], 0.0)
        self.step(ctrl, (-1.0, -1.0, 0.0))
        self.assertEqual(ctrl.last_integral_inhibited, (True, False))
        self.assertEqual(ctrl.lateral_integral_rad_s2[0], 5.0)
        self.assertAlmostEqual(ctrl.lateral_integral_rad_s2[1], 0.01)
        self.step(ctrl, (1.0, 0.0, 0.0))
        self.assertAlmostEqual(ctrl.lateral_integral_rad_s2[0], 4.99)

    def test_invalid_moment_maps_are_rejected(self):
        for response in (None, (1.0, 2.0), ((1.0, 0.0),),
                         ((1.0, 0.0), (0.0, math.nan)),
                         ((1.0, 2.0), (2.0, 4.0)), ((0.0, 0.0), (0.0, 0.0))):
            with self.assertRaises(ValueError):
                self.candidate(moment_response=response)


class CommandNotch(unittest.TestCase):
    @staticmethod
    def amplitude(frequency, depth):
        notch = Notch(12.0, q=2.0, depth=depth)
        values = []
        for k in range(1000):
            output = notch.update(math.sin(2.0 * math.pi * frequency * k * 0.01), 0.01)
            if k >= 500:
                values.append(output)
        return math.sqrt(2.0 * sum(value * value for value in values) / len(values))

    def test_notch_rejects_selected_frequency_preserves_slow_correction(self):
        self.assertLess(self.amplitude(12.0, 0.0), 1e-8)
        self.assertAlmostEqual(self.amplitude(12.0, 0.2), 0.2, places=6)
        self.assertGreater(self.amplitude(1.0, 0.0), 0.99)

    def test_off_and_unity_depth_are_exact_bypass(self):
        for notch in (Notch(), Notch(12.0, depth=1.0)):
            for value, dt in ((1.0, 0.01), (-2.0, 0.014), (3.0, 0.007)):
                self.assertEqual(notch.update(value, dt), value)


if __name__ == "__main__":
    unittest.main()
