"""Configured actuator-axis response: inversion once, limits and body residuals."""

import math
from dataclasses import replace
from pathlib import Path
import sys
import tempfile
import unittest

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/tvc_control"))
from tvc_control.config import load, load_gains, load_vehicle_params
from tvc_control.control.allocation import allocate
from tvc_control.control.attitude import AttitudeController
from tvc_control.control.experimental import ExperimentalAttitudeController
from tvc_control.control.lateral_response import IDENTITY, LateralMomentResponse


class LateralResponse(unittest.TestCase):
    def setUp(self):
        self.params = replace(load_vehicle_params(), surface=None,
                              cg_trim_x=0.0, cg_trim_y=0.0,
                              lateral_moment_response=IDENTITY)
        # Two independent axis errors and gains, not just one yaw rotation.
        x, y = math.radians(7.0), math.radians(-4.0)
        self.matrix = ((0.9 * math.cos(x), -1.1 * math.sin(y)),
                       (0.9 * math.sin(x), 1.1 * math.cos(y)))
        self.thrust = self.params.m * self.params.g

    @staticmethod
    def physical_moment(params, delta, thrust, tau):
        # Independent vector construction: lever-arm cross force + rotor torque.
        inner, outer = delta
        nx = math.sin(inner)
        ny = -math.sin(outer) * math.cos(inner)
        nz = math.cos(outer) * math.cos(inner)
        geometric = (params.L * thrust * ny + tau * nx,
                     -params.L * thrust * nx + tau * ny)
        response = params.lateral_moment_response.matrix
        return (sum(response[0][j] * geometric[j] for j in (0, 1)) - params.cg_trim_y * thrust,
                sum(response[1][j] * geometric[j] for j in (0, 1)) + params.cg_trim_x * thrust,
                tau * nz)

    def test_known_ring_angles_recovered_with_unequal_nonorthogonal_axes_and_roll(self):
        params = replace(self.params, lateral_moment_response=self.matrix)
        rings, tau = (0.03, -0.04), 0.025
        demand = self.physical_moment(params, rings, self.thrust, tau)
        command = allocate(demand, self.thrust, params)
        self.assertFalse(command.gimbal_saturated)
        for got, want in zip(command.delta_cmd, rings):
            self.assertAlmostEqual(got, want, places=9)
        self.assertAlmostEqual(command.tau_p, tau, places=9)
        for residual in command.moment_residual:
            self.assertAlmostEqual(residual, 0.0, places=9)

    def test_body_cg_trim_is_cancelled_after_response_not_rotated_with_it(self):
        params = replace(self.params, cg_trim_x=-0.002, cg_trim_y=0.001,
                         lateral_moment_response=self.matrix)
        command = allocate((0.0, 0.0, 0.0), self.thrust, params)
        self.assertFalse(command.gimbal_saturated)
        for value in self.physical_moment(params, command.delta_cmd, self.thrust, command.tau_p):
            self.assertAlmostEqual(value, 0.0, places=12)

    def test_saturated_residual_uses_bounded_angles_and_body_axes(self):
        params = replace(self.params, cg_trim_x=-0.002, cg_trim_y=0.001,
                         lateral_moment_response=self.matrix)
        demand = (0.7, -0.4, 0.01)
        command = allocate(demand, self.thrust, params)
        self.assertTrue(command.gimbal_saturated)
        for angle, lo, hi in zip(command.delta_cmd, params.delta_min, params.delta_max):
            self.assertGreaterEqual(angle, lo)
            self.assertLessEqual(angle, hi)
        truth = self.physical_moment(params, command.delta_cmd, command.T_cmd, command.tau_p)
        for axis in range(3):
            self.assertAlmostEqual(command.achieved_moment[axis], truth[axis], places=14)
            self.assertAlmostEqual(command.moment_residual[axis], demand[axis] - truth[axis], places=14)

    def test_baseline_and_candidate_share_configured_map_without_double_inversion(self):
        params = replace(self.params, lateral_moment_response=self.matrix)
        gains = replace(load_gains(), kp_angle=0.0, kp_rate=1.0, ki_rate=0.0,
                        command_lowpass_hz=0.0)
        baseline = AttitudeController(params, gains)
        configured = ExperimentalAttitudeController(params, gains, integral_limit_rad_s2=1.0)
        override = ExperimentalAttitudeController(params, gains, integral_limit_rad_s2=1.0,
                                                   moment_response=self.matrix)
        args = ((1.0, 0.0, 0.0, 0.0), (-0.2, 0.3, 0.0), 0.0, 0.0, self.thrust, 0.01)
        expected = baseline.update(*args)
        demand = (params.Ix * 0.2, -params.Iy * 0.3, 0.0)
        for controller in (baseline, configured, override):
            if controller is not baseline:
                self.assertEqual(controller.update(*args), expected)
            for got, want in zip(controller.last_alloc.requested_moment, demand):
                self.assertAlmostEqual(got, want, places=14)
            for got, want in zip(controller.last_alloc.achieved_moment, demand):
                self.assertAlmostEqual(got, want, places=12)

    def test_experimental_override_does_not_mutate_supplied_parameters(self):
        original = self.params.lateral_moment_response
        controller = ExperimentalAttitudeController(self.params, load_gains(),
                      integral_limit_rad_s2=1.0, moment_response=self.matrix)
        self.assertIs(self.params.lateral_moment_response, original)
        self.assertEqual(self.params.lateral_moment_response.matrix, IDENTITY)
        self.assertEqual(controller.p.lateral_moment_response.matrix, self.matrix)

    def test_settings_omission_is_identity_and_explicit_matrix_is_validated(self):
        data = load().raw
        data.pop("allocation", None)
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "vehicle.yaml"
            path.write_text(yaml.safe_dump(data), encoding="utf-8", newline="\n")
            self.assertEqual(load_vehicle_params(path).lateral_moment_response.matrix, IDENTITY)
            data["allocation"] = {"lateral_moment_response": [list(row) for row in self.matrix]}
            path.write_text(yaml.safe_dump(data), encoding="utf-8", newline="\n")
            self.assertEqual(load_vehicle_params(path).lateral_moment_response.matrix, self.matrix)
            data["allocation"]["lateral_moment_response"] = [[1.0, 1.0], [1.0, 1.0]]
            path.write_text(yaml.safe_dump(data), encoding="utf-8", newline="\n")
            with self.assertRaises(ValueError):
                load_vehicle_params(path)

    def test_invalid_or_nearly_dependent_axes_fail_before_allocation(self):
        for matrix in (None, (1.0, 2.0), ((1.0,), (0.0, 1.0)),
                       ((1.0, 0.0), (0.0, math.nan)), ((math.inf, 0.0), (0.0, 1.0)),
                       ((1.0, 2.0), (2.0, 4.0)), ((0.0, 0.0), (0.0, 0.0)),
                       ((1.0, 1.0), (1.0, 1.0001)), ((1e-320, 0.0), (0.0, 1e-320))):
            with self.subTest(matrix=matrix), self.assertRaises(ValueError):
                replace(self.params, lateral_moment_response=matrix)

    def test_large_finite_scale_does_not_overflow_determinant_or_hide_bad_condition(self):
        response = LateralMomentResponse(((1e308, 0.0), (0.0, 1e308)))
        self.assertEqual(response.condition_number, 1.0)
        recovered = response.apply(response.solve((0.3, -0.2)))
        self.assertAlmostEqual(recovered[0], 0.3)
        self.assertAlmostEqual(recovered[1], -0.2)
        with self.assertRaises(ValueError):
            LateralMomentResponse(((1e308, 1e308), (1e308, 1e308 - 1e300)))


if __name__ == "__main__":
    unittest.main()
