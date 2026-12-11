"""Full-state LQR (vertical and thrust-axis loops) and the six-channel ESO."""

from dataclasses import replace
from pathlib import Path
import math
import sys
from types import SimpleNamespace
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/tvc_control'))

from tvc_control.config import load_flight, load_gains, load_vehicle_params
from tvc_control.control.actuator_observer import RateESO
from tvc_control.control.attitude_candidates import CandidateSettings
from tvc_control.control.controller import TvcController
from tvc_control.control.full_lqr import AxialLqr, LqrAltitudeController, design_axis_lqr
from tvc_control.control.types import ControlMode, EstimatedState, Setpoint


def settings(**changes):
    values = dict(load_flight()['attitude_candidates'])
    values.pop('method_overrides', None)
    values.pop('residual', None)
    values.update(changes)
    return values


class AxisDesign(unittest.TestCase):
    def test_vertical_and_axial_designs_are_stable_with_delay_and_lag(self):
        for position in (True, False):
            gain, queue = design_axis_lqr(0.01, 0.013, 0.1, 1.2, (25.0, 2.0, 1.0), 0.25,
                                          position=position)
            self.assertEqual(queue, 2)
            self.assertTrue(np.all(np.isfinite(gain)))

    def test_delay_shorter_than_one_sample_is_refused(self):
        with self.assertRaises(ValueError):
            design_axis_lqr(0.01, 0.005, 0.1, 1.2, (1.0, 1.0, 0.0), 1.0, position=True)

    def test_settings_validate_scope_and_channels(self):
        CandidateSettings(**settings(lqr_scope='full', eso_channels=6, lqr_height_integral_weight=0.0))
        for bad in (dict(lqr_scope='everything'), dict(eso_channels=3), dict(lqr_vz_weight=0.0),
                    dict(lqr_axial_integral_weight=-1.0)):
            with self.assertRaises(ValueError):
                CandidateSettings(**settings(**bad))


class GimbalCommandLowpass(unittest.TestCase):
    def ring_response(self, params=None, axis=0, **changes):
        import math
        p = load_vehicle_params() if params is None else params
        ctrl = TvcController(p, load_gains('fast_plus'), ControlMode(), attitude_controller='lqr',
                             candidate_settings=settings(**changes), motor_limit=0.9)
        target = Setpoint(thrust_n=p.m * p.g)
        out = []
        for k in range(300):
            rate = 0.03 * math.sin(2 * math.pi * 12.0 * k * 0.01)
            omega = (rate, 0.0, 0.0) if axis == 0 else (0.0, rate, 0.0)
            command = ctrl.update(EstimatedState(pos_i=(0, 0, 1), omega_b=omega), target, 0.01)
            out.append(command.gimbal_outer_rad if axis == 0 else command.gimbal_inner_rad)
        tail = np.asarray(out[150:])
        return (tail.max() - tail.min()) / 2 / 0.03   # rad ring per rad/s

    def test_design_aware_lowpass_reduces_the_12hz_ring_response(self):
        unfiltered = self.ring_response(lqr_command_lowpass_hz=0.0, lqr_effort_weight=0.2,
                                        lqr_tilt_scale_deg=5.0)
        self.assertLess(self.ring_response(lqr_command_lowpass_hz=2.0, lqr_effort_weight=6.4),
                        0.3 * unfiltered)

    def test_configured_lqr_keeps_the_measured_resonance_guard(self):
        # The fitted delay moved by 15 ms after the November flights. Screen both
        # rings across that uncertainty around the configured delay.
        nominal = load_vehicle_params()
        for offset_ms in range(-15, 16, 5):
            params = replace(nominal, gimbal_deadtime_s=nominal.gimbal_deadtime_s + offset_ms / 1000)
            for axis, ring in enumerate(('outer', 'inner')):
                with self.subTest(ring=ring, delay_ms=1000 * params.gimbal_deadtime_s):
                    self.assertLess(self.ring_response(params, axis), 0.05)


class VerticalLqr(unittest.TestCase):
    def setUp(self):
        self.p = load_vehicle_params()
        self.options = CandidateSettings(**settings(lqr_scope='full'))
        self.thrust = self.p.m * self.p.g
        self.ctrl = LqrAltitudeController(self.p, load_gains('fast_plus'), self.options, lambda: self.thrust)

    def test_below_target_asks_for_more_than_weight_and_holds_weight_at_rest(self):
        q = (1.0, 0.0, 0.0, 0.0)
        self.assertAlmostEqual(self.ctrl.update(1.0, 0.0, q, (0.0, 0.0), 1.0, 0.01), self.thrust, places=6)
        self.ctrl.reset()
        self.assertGreater(self.ctrl.update(0.8, 0.0, q, (0.0, 0.0), 1.0, 0.01), self.thrust)

    def test_climb_limits_and_land_target_bound_the_implied_rate(self):
        q = (1.0, 0.0, 0.0, 0.0)
        self.ctrl.update(0.0, 0.0, q, (0.0, 0.0), 5.0, 0.01, vz_limits=(-0.3, 0.3))
        self.assertAlmostEqual(self.ctrl.vz_des, 0.3)
        self.ctrl.reset()
        thrust = self.ctrl.update(1.0, 0.0, q, (0.0, 0.0), 1.0, 0.01, vz_target=-0.1)
        self.assertAlmostEqual(self.ctrl.vz_des, -0.1)
        self.assertLess(thrust, self.thrust)

    def test_disturbance_feedforward_and_thrust_limits(self):
        q = (1.0, 0.0, 0.0, 0.0)
        pushed = self.ctrl.update(1.0, 0.0, q, (0.0, 0.0), 1.0, 0.01, accel_bias=-1.0)
        self.assertAlmostEqual(pushed - self.thrust, self.p.m, places=6)
        self.ctrl.reset()
        self.ctrl.update(0.0, 0.0, q, (0.0, 0.0), 5.0, 0.01, thrust_max=self.thrust)
        self.assertTrue(self.ctrl.thrust_saturated)


class SixChannelObserver(unittest.TestCase):
    def test_constant_disturbance_converges_and_invalid_channels_freeze(self):
        eso = RateESO((1.0, 1.0, 1.0), 3.0, channels=3)
        rate = np.zeros(3)
        dt = 0.01
        for k in range(600):
            rate = rate + dt * np.array((0.5, -0.3, 0.2))
            valid = (True, True, k < 100)
            eso.update(rate, np.zeros(3), dt, valid=valid)
        self.assertAlmostEqual(eso.disturbance[0], 0.5, places=2)
        self.assertAlmostEqual(eso.disturbance[1], -0.3, places=2)
        self.assertLess(eso.disturbance[2], 0.2)

    def test_names_select_scope_and_channels(self):
        p = load_vehicle_params()
        gains = load_gains('fast_plus')
        mode = ControlMode(altitude_hold=True)
        cases = {('pi_eso', 2, 'gimbal'): (False, False, False), ('pi_eso', 6, 'gimbal'): (True, True, False),
                 ('lqr', 6, 'full'): (False, False, True), ('lqr_eso', 6, 'full'): (True, True, True)}
        for (name, channels, scope), (translation, axial, full) in cases.items():
            ctrl = TvcController(p, gains, mode, attitude_controller=name, motor_limit=0.9,
                                 candidate_settings=settings(eso_channels=channels, lqr_scope=scope))
            self.assertEqual(ctrl.translation_eso is not None, translation, name)
            self.assertEqual(ctrl.attitude.axial_eso is not None, axial, name)
            self.assertEqual(isinstance(ctrl.altitude, LqrAltitudeController), full, name)
            self.assertEqual(ctrl.attitude.axial_lqr is not None, full, name)

    def test_full_scope_runs_with_both_residual_modes(self):
        p = load_vehicle_params()
        values = dict(load_flight()['attitude_candidates'])
        values.pop('method_overrides', None)
        values.update(lqr_scope='full', eso_channels=6)
        for name in ('lqr_eso_fixed', 'lqr_eso_adaptive'):
            ctrl = TvcController(p, load_gains('fast_plus'), ControlMode(altitude_hold=True),
                                 attitude_controller=name, candidate_settings=values, motor_limit=0.9)
            ctrl.battery_voltage = 11.0
            for _ in range(5):
                command = ctrl.update(EstimatedState(pos_i=(0.0, 0.0, 1.0)), Setpoint(z_des=1.0), 0.01)
            self.assertTrue(np.isfinite(command.thrust_n), name)
            self.assertIsInstance(ctrl.altitude, LqrAltitudeController)

    def test_horizontal_estimate_tilts_against_the_disturbance(self):
        p = load_vehicle_params()
        ctrl = TvcController(p, load_gains('fast_plus'), ControlMode(altitude_hold=True),
                             attitude_controller='lqr_eso', motor_limit=0.9,
                             candidate_settings=settings(eso_channels=6, eso_horizontal_trim_tau_s=0.0))
        ctrl.translation_eso.disturbance[:] = (0.5, -0.2, 0.0)
        ctrl.attitude.estimating = True
        ctrl.horizontal_authority = 1.0
        ctrl.update(EstimatedState(pos_i=(0.0, 0.0, 1.0)), Setpoint(z_des=1.0), 0.01)
        # Cancel +x push with a -x tilt (PositionHold: +x tilt accelerates +x).
        vertical = ctrl.horizontal_specific_z
        self.assertAlmostEqual(ctrl.horizontal_tilt_ff[0], math.atan2(-0.5, vertical))
        self.assertAlmostEqual(ctrl.horizontal_tilt_ff[1], math.atan2(0.2, math.hypot(0.5, vertical)))
        ctrl.residual_translation_axes = (False, False, True)
        ctrl.update(EstimatedState(pos_i=(0.0, 0.0, 1.0)), Setpoint(z_des=1.0), 0.01)
        self.assertEqual(ctrl.horizontal_tilt_ff, (0.0, 0.0))

    def test_horizontal_feedforward_waits_for_the_learned_trim(self):
        p = load_vehicle_params()
        ctrl = TvcController(p, load_gains('fast_plus'), ControlMode(altitude_hold=True),
                             attitude_controller='pi_eso', motor_limit=0.9,
                             candidate_settings=settings(eso_channels=6))
        ctrl.translation_eso.disturbance[:] = (0.5, -0.2, 0.0)
        ctrl.update(EstimatedState(pos_i=(0.0, 0.0, 1.0)), Setpoint(z_des=1.0), 0.01)
        self.assertFalse(ctrl.horizontal_trim_ready)
        self.assertEqual(ctrl.horizontal_tilt_ff, (0.0, 0.0))
        ctrl.horizontal_trim_learned_s = 3.0
        ctrl.translation_eso.disturbance[:] = (0.5, -0.2, 0.0)
        ctrl.attitude.estimating = True
        ctrl.update(EstimatedState(pos_i=(0.0, 0.0, 1.0)), Setpoint(z_des=1.0), 0.01)
        # Readiness starts a transfer rather than inserting the full residual.
        scale = 0.01 / ctrl.attitude.settings.transfer_s
        self.assertAlmostEqual(ctrl.horizontal_tilt_ff[0], math.atan2(-0.5*scale, p.g))
        self.assertAlmostEqual(ctrl.horizontal_tilt_ff[1], math.atan2(0.2*scale, math.hypot(0.5*scale, p.g)))

    def observer_only(self, offset_body):
        """A controller whose thrust model claims a horizontal acceleration offset_body
        (body x, y) that the hovering vehicle does not have: the 12-04 ring/IMU trim."""
        p = load_vehicle_params()
        ctrl = TvcController(p, load_gains('fast_plus'), ControlMode(altitude_hold=True),
                             attitude_controller='pi_eso', motor_limit=0.9,
                             candidate_settings=settings(eso_channels=6))
        force = p.m * np.array((offset_body[0], offset_body[1], p.g))
        ctrl.attitude = SimpleNamespace(estimating=True, model=SimpleNamespace(nominal_force_body=force))
        ctrl._last_dt = 0.01
        return ctrl

    @staticmethod
    def heading(deg):
        half = np.radians(deg) / 2.0
        return (float(np.cos(half)), 0.0, 0.0, float(np.sin(half)))

    def test_body_fixed_trim_is_learned_and_no_longer_fed_forward(self):
        ctrl = self.observer_only((0.6, -0.4))
        still = EstimatedState(pos_i=(0.0, 0.0, 1.0), quat=self.heading(0.0))
        for _ in range(4000):
            ctrl._observe_translation(still, True)
        np.testing.assert_allclose(ctrl.horizontal_trim_body, (-0.6, 0.4), atol=0.01)
        self.assertLess(np.hypot(*ctrl.translation_eso.disturbance[:2]), 0.01)
        self.assertTrue(ctrl.horizontal_trim_ready)
        # The offset belongs to the body: after a 90 degree turn it still explains the model.
        turned = EstimatedState(pos_i=(0.0, 0.0, 1.0), quat=self.heading(90.0))
        for _ in range(300):
            ctrl._observe_translation(turned, False)
        self.assertLess(np.hypot(*ctrl.translation_eso.disturbance[:2]), 0.02)
        # A real push after learning is still estimated (and fed forward).
        velocity = 0.0
        for _ in range(100):
            velocity += 0.01 * 0.3
            ctrl._observe_translation(EstimatedState(pos_i=(0.0, 0.0, 1.0), vel_i=(velocity, 0.0, 0.0),
                                                     quat=self.heading(90.0)), True)
        self.assertGreater(ctrl.translation_eso.disturbance[0], 0.2)

    def test_trim_is_not_learned_when_moving_landing_or_invalid(self):
        moving = EstimatedState(pos_i=(0.0, 0.0, 1.0), vel_i=(0.6, 0.0, 0.0))
        ctrl = self.observer_only((0.6, -0.4))
        for _ in range(500):
            ctrl._observe_translation(moving, True)
        self.assertEqual(ctrl.horizontal_trim_learned_s, 0.0)
        np.testing.assert_allclose(ctrl.horizontal_trim_body, (0.0, 0.0))
        still = EstimatedState(pos_i=(0.0, 0.0, 1.0))
        ctrl = self.observer_only((0.6, -0.4))
        for _ in range(500):
            ctrl._observe_translation(still, False)          # LAND or no height hold
        self.assertEqual(ctrl.horizontal_trim_learned_s, 0.0)
        ctrl.residual_validity = (False, False, True, True, True, True)
        for _ in range(500):
            ctrl._observe_translation(still, True)          # no usable horizontal navigation
        self.assertEqual(ctrl.horizontal_trim_learned_s, 0.0)

    def test_learned_trim_survives_reset(self):
        ctrl = self.observer_only((0.6, -0.4))
        for _ in range(2000):
            ctrl._observe_translation(EstimatedState(pos_i=(0.0, 0.0, 1.0)), True)
        learned = ctrl.horizontal_trim_body.copy()
        ctrl.attitude.reset = lambda: None
        ctrl.reset()
        np.testing.assert_allclose(ctrl.horizontal_trim_body, learned)
        self.assertTrue(ctrl.horizontal_trim_ready)

    def test_axial_lqr_opposes_rate_error(self):
        p = load_vehicle_params()
        axial = AxialLqr(p, CandidateSettings(**settings(lqr_scope='full')), 5.0)
        self.assertLess(axial.update(0.2, 0.0, 0.01), 0.0)
        self.assertGreater(axial.update(-0.2, 0.0, 0.01), 0.0)


if __name__ == '__main__':
    unittest.main()
