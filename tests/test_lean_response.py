"""tools/analysis/lean_response.py: the fit must give back the response and the delay of a
vehicle whose answer is known, and must refuse a run that cannot say anything."""
import math
from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/tvc_control"))
sys.path.insert(0, str(ROOT / "tools/analysis"))
import lean_response  # noqa: E402
from tvc_control.config import load_flight, load_gains, load_vehicle_params  # noqa: E402

# The line of 2026-10-11: half the weight, hanging 0.45 m above the CG, rocks the body near 1.4 Hz.
TRUE = dict(G=[[0.90, 0.25], [-0.20, 0.80]], delay=(0.06, 0.05), K=(76.0, 70.0), D=(1.5, 1.2))
LEAN = math.radians(5.0)


def stick(t):
    """Right stick against time -> (right, forward): each way, 2 s on, 2 s off."""
    k, on = int(t // 4.0), (t % 4.0) >= 2.0
    return ((0.0, 1.0), (0.0, -1.0), (1.0, 0.0), (-1.0, 0.0))[k % 4] if on else (0.0, 0.0)


def run_on_the_line(quiet=False, motors_enabled="true", seed=1):
    """A run folder's content, made by the vehicle's own attitude loop on the TRUE model."""
    params, gains = load_vehicle_params(), load_gains()
    thrust, state = 0.5 * params.m * params.g, [0.0, 0.0]

    def target(t):
        for i, wanted in enumerate((0.0, 0.0) if quiet else stick(t)):
            state[i] += 0.01 / (0.15 + 0.01) * (LEAN * wanted - state[i])
        return tuple(state)

    rows = lean_response.closed_loop(params, gains, TRUE, 34.0, thrust, target)[3]
    n = len(rows)
    noise = np.random.default_rng(seed).normal(0.0, math.radians(0.5), (n, 2))
    sticks = np.array([(0.0, 0.0) if quiet else stick(t) for t in rows[:, 0]])
    log = {"stamp_s": 1000.0 + rows[:, 0], "armed": np.ones(n), "phase": np.full(n, lean_response.FLY),
           "thrust_N": np.full(n, thrust), "tau_p_Nm": np.zeros(n),
           "pitch_deg": np.degrees(rows[:, 1]), "yaw_deg": np.degrees(rows[:, 2]), "roll_deg": np.zeros(n),
           "rate_x_dps": np.degrees(rows[:, 3] + noise[:, 0]), "rate_y_dps": np.degrees(rows[:, 4] + noise[:, 1]),
           "rate_z_dps": np.zeros(n), "gimbal_inner_deg": np.degrees(rows[:, 5]),
           "gimbal_outer_deg": np.degrees(rows[:, 6]), "sat_gimbal": rows[:, 7],
           "stick_right": sticks[:, 0], "stick_forward": sticks[:, 1]}
    control = dict(load_flight()["control"], pilot_lean_deg=5.0)
    return dict(name="synthetic", log=log, params=params, control=control, gains="default",
                args={"thrust_fraction": "0.5", "motors_enabled": motors_enabled},
                settings=ROOT / "src/tvc_control/tvc_control/settings")


class LeanResponse(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.run_ = run_on_the_line()

    def test_the_fit_gives_back_the_response_and_the_delay(self):
        model = lean_response.fit(self.run_)
        for got, want in zip(model["delay"], TRUE["delay"]):
            self.assertAlmostEqual(got, want, delta=0.0151)
        for got, want in zip(np.ravel(model["G"]), np.ravel(TRUE["G"])):
            self.assertAlmostEqual(got, want, delta=0.12)
        for got, want in zip(model["K"], TRUE["K"]):
            self.assertAlmostEqual(got, want, delta=8.0)

    def test_every_push_is_found_with_its_direction_and_size(self):
        found = lean_response.steps(self.run_)
        self.assertEqual([(s["stick"], round(s["asked"], 1)) for s in found[:4]],
                         [("forward", 5.0), ("forward", -5.0), ("right", 5.0), ("right", -5.0)])
        for s in found:
            self.assertAlmostEqual(s["hold"], 2.0, delta=0.05)
            self.assertGreater(s["body"] * s["asked"], 0.0)         # the body went the way asked,
            self.assertLess(abs(s["body"]), 0.3 * abs(s["asked"]))  # and the line held most of it back
            ring = s["inner"] if s["stick"] == "forward" else s["outer"]
            self.assertGreater(abs(ring), 1.0)

    def test_the_report_reaches_a_verdict_and_predicts_with_a_gain_profile(self):
        lines, model = lean_response.report(self.run_, ["simulation"])
        text = "\n".join(lines)
        self.assertIsNotNone(model)
        self.assertIn("delay: short", text)
        self.assertIn("free and at the weight", text)

    def test_a_quiet_run_concludes_nothing(self):
        lines, model = lean_response.report(run_on_the_line(quiet=True), None)
        self.assertIsNone(model)
        self.assertIn("not moved enough", "\n".join(lines))

    def test_a_run_without_thrust_is_refused(self):
        lines, model = lean_response.report(run_on_the_line(motors_enabled="false"), None)
        self.assertIsNone(model)
        self.assertIn("motors were not enabled", "\n".join(lines))


if __name__ == "__main__":
    unittest.main()
