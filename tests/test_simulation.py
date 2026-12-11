"""The simulations: the quick one, the actuator model on a fixed step, the floor and the
safety line, and the flight rehearsal with every way a flight ends. Runs without ROS."""
from copy import deepcopy
from dataclasses import replace
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/tvc_control"))
from tvc_control.config import load, load_flight, load_gains, load_vehicle_params
from tvc_control.control.allocation import allocate
from tvc_control.flight_sim import FlightConfig, push, simulate_flight
from tvc_control.physics.actuators import ActuatorChain, FixedStepActuators
from tvc_control.physics.environment import Environment, ground_from_settings, lines_from_settings
from tvc_control.physics.rigidbody import dynamics, rk4_step
from tvc_control.plotting import read_log, save_run
from tvc_control.simulation import SimConfig, simulate


class QuickSimulation(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.params = load_vehicle_params()
        cls.result = simulate(cls.params, load_gains(), SimConfig(t_final=0.2))

    def test_simulation_returns_finite_normalized_state(self):
        self.assertEqual(len(self.result["t"]), 20)
        self.assertTrue(np.isfinite(self.result["pos"]).all())
        np.testing.assert_allclose(np.linalg.norm(self.result["quat"], axis=1), 1.0, atol=1e-9)

    def test_large_request_stays_inside_actuator_limits(self):
        command = allocate((100.0, -100.0, 100.0), 1000.0, self.params)
        self.assertLessEqual(command.T_cmd, self.params.T_max)
        for k, angle in enumerate(command.delta_cmd):
            self.assertGreaterEqual(angle, self.params.delta_min[k])
            self.assertLessEqual(angle, self.params.delta_max[k])
        for motor in (command.u_a, command.u_b):
            self.assertGreaterEqual(motor, 0.0)
            self.assertLessEqual(motor, 1.0)

    def test_saved_run_can_be_read_for_plotting(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "run.csv"
            save_run(self.result, path)
            loaded = read_log(path)
        np.testing.assert_allclose(loaded["z_m"], self.result["pos"][:, 2])
        self.assertEqual(len(loaded["t_s"]), 20)


T0, TAU0 = 11.5, 0.0


def make_chain():
    md = load().motor_dynamics
    return ActuatorChain(load_vehicle_params(), motor_model=md["model"],
                         motor_tau_s=md["tau_s"], motor_deadtime_s=md["deadtime_s"])


def run(step_s, elapsed, delta_cmd=(0.05, -0.04), T_cmd=T0 + 2.0):
    """Settle on the first command, then step it. Returns the achieved state after each call."""
    act = FixedStepActuators(make_chain(), step_s)
    out = [act.advance(0.0, (0.0, 0.0), T0, TAU0)]
    for dt in elapsed:
        out.append(act.advance(dt, delta_cmd, T_cmd, TAU0))
    return out


class ActuatorsOnAFixedStep(unittest.TestCase):
    def test_gimbal_waits_the_configured_dead_time(self):
        delay = load_vehicle_params().gimbal_deadtime_s
        step = 0.002
        n = round(delay / step)
        out = run(step, [step] * (n + 1))
        self.assertTrue(all(np.allclose(o[0], 0.0) for o in out[:n + 1]))   # still holding at 30 ms
        self.assertGreater(abs(out[n + 1][0][0]), 0.0)                      # moving on the next step

    def test_thrust_follows_a_first_order_lag(self):
        tau = load().motor_dynamics["tau_s"]
        step = 0.002
        out = run(step, [step] * round(tau / step))
        reached = (out[-1][1] - T0) / 2.0
        self.assertAlmostEqual(reached, 1.0 - np.exp(-1.0), delta=0.01)

    def test_steady_command_is_not_changed(self):
        out = run(0.002, [0.002] * 400, delta_cmd=(0.0, 0.0), T_cmd=T0)
        self.assertAlmostEqual(out[-1][1], T0, places=9)
        self.assertTrue(np.allclose(out[-1][0], 0.0))

    def test_jittery_clock_gives_the_same_result_as_a_steady_one(self):
        steady = run(0.002, [0.002] * 100)[-1]
        jittery = run(0.002, [0.001, 0.003] * 50)[-1]
        self.assertTrue(np.allclose(steady[0], jittery[0]))
        self.assertAlmostEqual(steady[1], jittery[1], places=9)

    def test_same_chain_and_step_as_the_python_simulation(self):
        reference = make_chain()
        act = FixedStepActuators(make_chain(), 0.01)
        for k in range(60):
            cmd = ((0.03 * np.sin(k / 5.0), 0.02), T0 + 0.1 * k, 0.001 * k)
            got = act.advance(0.01 if k else 0.0, *cmd)
            want = reference.update(cmd[0], cmd[1], cmd[2], 0.01)
            self.assertTrue(np.allclose(got[0], want[0]))
            self.assertAlmostEqual(got[1], want[1], places=9)
            self.assertAlmostEqual(got[2], want[2], places=9)


LINE = dict(name="overhead", attach_mm=[0.0, 0.0, 548.0], anchor_m=[0.0, 0.0, 2.5], length_m=1.6,
            stiffness_n_per_m=2000.0, damping_n_s_per_m=20.0)


def state(position):
    return np.concatenate([position, np.zeros(3), [1.0, 0.0, 0.0, 0.0], np.zeros(3)])


class HeavyMotorStack(unittest.TestCase):
    """The servo carrying the motor stack resonates, and swinging the stack turns the body."""

    def response(self, hz, seconds=4.0, dt=0.001):
        """Rate of the free body about y per degree of inner ring command, at one frequency."""
        params = load_vehicle_params()
        servo = ActuatorChain(params).gimbal
        x = np.concatenate([np.zeros(6), [1.0, 0.0, 0.0, 0.0], np.zeros(3)])
        ring, rate = [], []
        for k in range(int(seconds / dt)):
            delta = servo.update((np.radians(1.0) * np.sin(2 * np.pi * hz * k * dt), 0.0), dt)
            x = rk4_step(dynamics, k * dt, x, dt, 0.0, delta, params, 0.0, None, servo.accel)
            x[:6] = 0.0
            if k * dt > seconds / 2:
                ring.append(np.degrees(delta[0]))
                rate.append(np.degrees(x[11]))
        return np.ptp(ring) / 2, np.ptp(rate) / 2

    def test_inner_ring_overshoots_at_its_resonance(self):
        inner = load_vehicle_params().gimbal_axes["inner"]
        slow, _ = self.response(1.0)
        ringing, _ = self.response(inner.natural_hz)
        self.assertAlmostEqual(slow, 1.0, delta=0.05)
        self.assertAlmostEqual(ringing, 1.0 / (2.0 * inner.damping), delta=0.4)

    def test_swinging_the_stack_turns_the_body_as_measured(self):
        # Hanging vehicle, 2026-10-06: 4.5 to 5.0 deg/s per degree between 11 and 14.5 Hz.
        _, rate = self.response(12.3)
        self.assertGreater(rate, 4.0)
        self.assertLess(rate, 7.0)
        self.assertLess(self.response(2.0)[1], 0.5)

    def test_reaction_has_the_sign_of_the_thrust_moment(self):
        params = load_vehicle_params()
        x = np.concatenate([np.zeros(6), [1.0, 0.0, 0.0, 0.0], np.zeros(3)])
        still = dynamics(0.0, x, 0.0, (0.0, 0.0), params)
        pushed = dynamics(0.0, x, 0.0, (0.0, 0.0), params, 0.0, None, (100.0, 0.0))
        thrust = dynamics(0.0, x, 10.0, (0.05, 0.0), replace(params, dx=0.0, dy=0.0))
        self.assertEqual(still[11], 0.0)
        self.assertLess(pushed[11], 0.0)
        self.assertLess(thrust[11], 0.0)


class RollDirection(unittest.TestCase):
    """The sign of the roll torque, as measured on the hanging vehicle on 2026-10-07."""

    def test_upper_motor_faster_turns_the_body_positive_about_the_thrust_axis(self):
        params = load_vehicle_params()
        _, torque = params.surface.forward_norm(0.3, -0.3)      # motor A above motor B
        self.assertGreater(torque, 0.0)
        command = allocate((0.0, 0.0, 0.02), params.m * params.g, params)
        self.assertGreater(command.u_a, command.u_b)
        x = np.concatenate([np.zeros(6), [1.0, 0.0, 0.0, 0.0], np.zeros(3)])
        self.assertGreater(dynamics(0.0, x, 10.0, (0.0, 0.0), params, torque)[12], 0.0)

    def test_the_spin_of_the_hanging_vehicle_is_explained_by_the_old_sign(self):
        # Logged in that run: motors 0.559 and 0.209 while the body's rate about +z was growing.
        _, torque = load_vehicle_params().surface.forward_norm(2 * 0.559 - 1, 2 * 0.209 - 1)
        self.assertGreater(torque, 0.03)


class FloorAndLine(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.vehicle, cls.params = load(), load_vehicle_params()

    def coast(self, x, env, seconds=1.0):
        for k in range(int(seconds / 0.001)):
            x = rk4_step(dynamics, k * 0.001, x, 0.001, 0.0, (0.0, 0.0), self.params, 0.0, env)
            env.step(x)
        return x

    def test_vehicle_rests_on_its_feet(self):
        ground = ground_from_settings(self.vehicle)
        height = ground.standing_height(self.params.m * self.params.g)
        x = self.coast(state((0.0, 0.0, height)), Environment([ground]), seconds=3.0)
        self.assertAlmostEqual(x[2], height, delta=0.0005)
        self.assertLess(np.abs(x[0:2]).max(), 1e-4)             # it does not creep
        self.assertLess(np.abs(x[3:6]).max(), 1e-4)
        self.assertLess(np.abs(x[10:13]).max(), 1e-3)
        force, _ = Environment([ground]).wrench(0.0, tuple(x[0:3]), (0, 0, 0),
                                               ((1, 0, 0), (0, 1, 0), (0, 0, 1)), (0, 0, 0))
        self.assertAlmostEqual(force[2], self.params.m * self.params.g, delta=0.05)

    def test_safety_line_is_slack_until_stretched(self):
        line = lines_from_settings(self.vehicle, dict(lines=[LINE]))[0]
        self.assertEqual(line.tension(state((0.0, 0.0, 0.6))), 0.0)
        self.assertGreater(line.tension(state((2.0, 0.0, 0.6))), 0.0)

    def test_room_in_the_settings_file_builds(self):
        setup = load_flight()["setup"]
        self.assertEqual(len(lines_from_settings(self.vehicle, setup)), len(setup["lines"]))


def historical_nominal_flight(cfg):
    """Original nominal benchmark, with its historical geometry and exact CG trim.

    Freeze the old body-axis geometry in BOTH the rigid-body parameters and ground
    model: CG [-3.7, 0.3, 97] mm, the old diagonal inertia and leg azimuths. Keep
    current gains/actuator code so this remains a software regression benchmark.
    Enable exact controller CG compensation and its level-thrust lean explicitly.
    This is not a readiness test of the rebuilt vehicle or unknown-CG rejection.
    Its production settings keep both unverified corrections disabled, checked
    separately below. This historical fixture explicitly omits the new ten-second
    preflight reference; HeightPreflightRehearsal covers the production gate.
    """
    cg = (-0.0037, 0.0003, 0.097)
    inertia = dict(Ix=0.0336, Iy=0.0350, Iz=0.00609, Ixy=0.0, Ixz=0.0, Iyz=0.0)
    vehicle = load()
    raw = deepcopy(vehicle.raw)
    raw["configuration_id"] = "historical_nominal_test_fixture"
    raw["mass_properties"]["mass_kg"] = 1.1733
    raw["mass_properties"]["cg_mm"] = [1000.0 * value for value in cg]
    raw["mass_properties"]["inertia_kg_m2"] = dict(
        ixx=inertia["Ix"], iyy=inertia["Iy"], izz=inertia["Iz"], ixy=0.0, ixz=0.0, iyz=0.0)
    raw["geometry"]["compensate_cg_offset"] = True
    raw["allocation"]["lateral_moment_response"] = [[1.0, 0.0], [0.0, 1.0]]
    raw["gazebo_model"]["legs"]["azimuth_deg"] = [-150.0, -30.0, 90.0]
    vehicle = replace(vehicle, mass=1.1733, cg=cg, L=cg[2], raw=raw, **inertia)
    params = load_vehicle_params()
    known = replace(params, m=vehicle.mass, L=vehicle.L,
                    dx=-cg[0], dy=-cg[1], cg_trim_x=cg[0], cg_trim_y=cg[1],
                    lateral_moment_response=((1.0, 0.0), (0.0, 1.0)), **inertia)
    cfg = replace(cfg, ground_reference_s=0.0,
                  control={**(cfg.control or {}), "level_thrust": True})
    with patch("tvc_control.flight_sim.load", return_value=vehicle):
        return simulate_flight(cfg, vparams=known)


class Rehearsal(unittest.TestCase):
    """Historical performance/stop timing with explicit legacy height preparation.

    Stop thresholds remain production defaults; absolute 8 s fault schedules
    intentionally omit the new calibration wait so they still occur in flight.
    """

    SHORT = dict(hold_s=4.0, t_final=20.0, pilot_holds_position=True)

    @classmethod
    def setUpClass(cls):
        cls.flight = historical_nominal_flight(FlightConfig(**cls.SHORT))

    def test_production_defaults_keep_unverified_cg_corrections_disabled(self):
        self.assertFalse(load().raw["geometry"]["compensate_cg_offset"])
        self.assertFalse(load_flight()["control"]["level_thrust"])
        params = load_vehicle_params()
        self.assertEqual((params.cg_trim_x, params.cg_trim_y), (0.0, 0.0))

    def test_flight_takes_off_holds_and_lands(self):
        m = self.flight["metrics"]
        self.assertEqual(m["end"], "landed")
        self.assertGreater(m["fly_feet_min_m"], 0.05)           # clear of the floor
        self.assertLess(m["fly_feet_max_m"], 1.0)
        self.assertLess(m["fly_thrust_tilt_rms_deg"], 1.5)
        self.assertLess(m["max_tilt_deg"], 8.0)
        self.assertLess(m["touchdown_speed_mps"], 0.5)
        self.assertLess(m["final_tilt_deg"], 1.0)               # it is standing
        self.assertEqual(m["gimbal_sat_frac"], 0.0)

    def test_height_is_held_exactly_when_the_estimate_is_exact(self):
        r = historical_nominal_flight(FlightConfig(ideal_sensors=True, **self.SHORT))
        m = r["metrics"]
        self.assertAlmostEqual(m["fly_feet_mean_m"], r["profile"].height_m, delta=0.05)
        self.assertLess(m["fly_feet_std_m"], 0.03)

    def test_the_barometer_error_moves_the_real_height(self):
        low = historical_nominal_flight(FlightConfig(height_thrust_error_m=0.2, **self.SHORT))["metrics"]
        high = historical_nominal_flight(FlightConfig(height_thrust_error_m=-0.2, **self.SHORT))["metrics"]
        self.assertGreater(high["fly_feet_mean_m"] - low["fly_feet_mean_m"], 0.2)
        self.assertEqual((low["end"], high["end"]), ("landed", "landed"))

    def test_thrust_map_off_by_fifteen_percent_still_flies(self):
        for scale in (0.85, 1.15):
            m = historical_nominal_flight(FlightConfig(thrust_scale=scale, **self.SHORT))["metrics"]
            self.assertEqual(m["end"], "landed", "thrust scale %s" % scale)
            self.assertGreater(m["fly_feet_min_m"], 0.05)

    def test_nobody_on_the_stick_drifts_away(self):
        """Attitude and height hold do not hold position: the reason the pilot has the stick."""
        r = historical_nominal_flight(FlightConfig(hold_s=4.0, t_final=9.0))
        self.assertGreater(r["metrics"]["drift_max_m"], 3.0 * self.flight["metrics"]["fly_drift_max_m"])

    def test_recovers_from_a_push(self):
        r = historical_nominal_flight(FlightConfig(pushes=(push(8.0, 0.3, 0.3, 30.0),), **self.SHORT))
        self.assertEqual(r["metrics"]["end"], "landed")
        self.assertLess(r["metrics"]["max_tilt_deg"], 12.0)

    def test_1_someone_stops_it(self):
        r = simulate_flight(FlightConfig(stop_at_s=8.0, hold_s=10.0, t_final=10.0,
                                        ground_reference_s=0.0))
        m = r["metrics"]
        self.assertEqual(m["end"], "operator stop")
        after = r["t_s"] > 8.4
        self.assertLess(r["thrust_N"][after].max(), 0.2)
        self.assertEqual(r["armed"][after].max(), 0.0)

    def test_2_it_tips_over(self):
        r = simulate_flight(FlightConfig(pushes=(push(8.0, 0.6, 8.0, 0.0),), hold_s=10.0, t_final=11.0,
                                        ground_reference_s=0.0))
        self.assertIn("tipped over", r["metrics"]["end"])
        self.assertEqual(r["armed"][-1], 0.0)

    def test_3_a_link_is_lost(self):
        limit = load_flight()["stops"]["link_timeout_s"]
        for cause in ("controller_dies_at_s", "freeze_state_at_s"):
            r = simulate_flight(FlightConfig(hold_s=10.0, t_final=10.0, ground_reference_s=0.0,
                                            **{cause: 8.0}))
            self.assertIn("link lost", r["metrics"]["end"], cause)
            self.assertAlmostEqual(r["metrics"]["end_s"], 8.0 + limit, delta=0.05)
        # A pause shorter than the limit is ridden through: the flight goes on and lands.
        r = simulate_flight(FlightConfig(hold_s=6.0, controller_pause=(8.0, 0.6),
                                        ground_reference_s=0.0))
        self.assertEqual(r["metrics"]["end"], "landed")
        # The whole computer gone: nothing on it can act, PX4 disarms by itself.
        r = simulate_flight(FlightConfig(hold_s=10.0, t_final=10.0, pi_dies_at_s=8.0,
                                        ground_reference_s=0.0))
        self.assertTrue(any("disarmed by PX4" in text for _, text in r["events"]))
        self.assertEqual(r["armed"][-1], 0.0)

    def test_same_seed_gives_the_same_run(self):
        again = historical_nominal_flight(FlightConfig(**self.SHORT))
        np.testing.assert_array_equal(self.flight["feet_m"], again["feet_m"])


class HeightPreflightRehearsal(unittest.TestCase):
    def test_real_default_reference_precedes_simulated_arming(self):
        r = simulate_flight(FlightConfig(t_final=11.0, ideal_sensors=True))
        required = load_flight()["flight"]["ground_reference_s"]
        self.assertEqual(r["profile"].ground_reference_s, required)
        self.assertGreaterEqual(r["metrics"]["armed_s"], required)
        self.assertLess(r["metrics"]["armed_s"], required + .2)
        before = r["t_s"] < required
        self.assertEqual(r["armed"][before].max(), 0.0)
        self.assertEqual(r["thrust_N"][before].max(), 0.0)

    def test_missing_preflight_states_cannot_satisfy_reference(self):
        r = simulate_flight(FlightConfig(t_final=11.0, ideal_sensors=True, freeze_state_at_s=5.0))
        self.assertIsNone(r["metrics"]["armed_s"])
        self.assertEqual(r["armed"].max(), 0.0)
        self.assertEqual(r["thrust_N"].max(), 0.0)


if __name__ == "__main__":
    unittest.main()
