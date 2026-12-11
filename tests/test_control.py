"""The flight logic that runs on the vehicle: attitude error, the three stops, the flight
sequence, and the controller that ties them together. Runs without ROS."""
import math
from dataclasses import astuple, replace
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/tvc_control"))
from tvc_control.config import (load_flight, load_flight_profile, load_gains, load_stop_limits,
                                load_vehicle_params)
from tvc_control.control.allocation import allocate
from tvc_control.control.controller import TvcController
from tvc_control.control.flight import FlightController, Pilot
from tvc_control.control.mathx import attitude_error, euler_to_quat, quat_mul, tilt_angle
from tvc_control.control.sequence import (CLIMB, DONE, FLY, HEIGHT, IDLE, LAND, OFF, SPOOL, THRUST,
                                          FlightProfile, FlightSequence, stick_thrust)
from tvc_control.control.stops import LANDED, StopLimits, Stops
from tvc_control.control.types import ControlMode, EstimatedState, Setpoint

UPRIGHT = (1.0, 0.0, 0.0, 0.0)


def twist(angle):
    """Rotation about the thrust axis."""
    return (math.cos(angle / 2), 0.0, 0.0, math.sin(angle / 2))


class AttitudeError(unittest.TestCase):
    def test_small_errors_match_the_euler_difference(self):
        e = attitude_error(UPRIGHT, euler_to_quat(0.02, -0.03, 0.01))
        for got, want in zip(e, (0.02, -0.03, 0.01)):
            self.assertAlmostEqual(got, want, places=3)

    def test_tilt_error_does_not_depend_on_the_heading(self):
        """The same body tilt must give the same lateral error whatever the twist is."""
        tilt = euler_to_quat(math.radians(4.0), math.radians(-2.0), 0.0)
        reference = attitude_error(tilt, UPRIGHT)
        for heading_deg in (0.0, 30.0, 90.0, 170.0, -120.0):
            q = quat_mul(twist(math.radians(heading_deg)), tilt)
            e = attitude_error(q, UPRIGHT)
            self.assertAlmostEqual(e[0], reference[0], places=9, msg="heading %s" % heading_deg)
            self.assertAlmostEqual(e[1], reference[1], places=9, msg="heading %s" % heading_deg)

    def test_twist_takes_the_short_way_round(self):
        self.assertAlmostEqual(attitude_error(twist(math.radians(170.0)), UPRIGHT)[2],
                               math.radians(-170.0), places=9)
        self.assertAlmostEqual(attitude_error(twist(math.radians(-170.0)), UPRIGHT)[2],
                               math.radians(170.0), places=9)

    def test_tilt_angle(self):
        self.assertAlmostEqual(tilt_angle(euler_to_quat(math.radians(12.0), 0.0, 0.7)),
                               math.radians(12.0), places=9)


class ThreeStops(unittest.TestCase):
    """Someone stops it, it has tipped over, a link is lost. Nothing else ends a flight."""

    def setUp(self):
        self.stops = Stops(StopLimits(max_tilt_deg=45.0, tilt_samples=3, link_timeout_s=0.3))
        self.stops.set_armed(True)
        self.tipped = euler_to_quat(math.radians(60.0), 0.0, 0.0)

    def test_someone_stops_it(self):
        self.assertTrue(self.stops.stop("kill switch"))
        self.assertTrue(self.stops.active)
        self.assertFalse(self.stops.stop("a second reason"))
        self.assertEqual(self.stops.reason, "kill switch")

    def test_tipped_over_needs_consecutive_samples(self):
        self.assertFalse(self.stops.check_tilt(self.tipped))
        self.assertFalse(self.stops.check_tilt(UPRIGHT))        # one good sample starts the count again
        self.assertFalse(self.stops.check_tilt(self.tipped))
        self.assertFalse(self.stops.check_tilt(self.tipped))
        self.assertTrue(self.stops.check_tilt(self.tipped))
        self.assertIn("tipped over", self.stops.reason)

    def test_a_lean_inside_the_limit_is_not_a_stop(self):
        for _ in range(100):
            self.assertFalse(self.stops.check_tilt(euler_to_quat(math.radians(30.0), 0.0, 0.0)))

    def test_link_lost(self):
        self.assertFalse(self.stops.check_link(0.25))
        self.assertTrue(self.stops.check_link(0.31))
        self.assertIn("link lost", self.stops.reason)

    def test_a_disarmed_vehicle_cannot_be_stopped(self):
        """Carrying it, tilting it or pressing STOP on the bench must leave nothing behind."""
        stops = Stops()
        for _ in range(10):
            self.assertFalse(stops.check_tilt(self.tipped))
        self.assertFalse(stops.stop("operator stop"))
        self.assertFalse(stops.check_link(5.0))
        self.assertEqual((stops.active, stops.reason), (False, ""))

    def test_a_stop_is_over_once_disarmed_and_the_reason_stays_until_the_next_arming(self):
        self.stops.stop("kill switch")
        self.stops.set_armed(False)
        self.assertEqual((self.stops.active, self.stops.reason), (False, "kill switch"))
        self.stops.set_armed(True)
        self.assertEqual((self.stops.active, self.stops.reason), (False, ""))

    def test_fast_rotation_and_bad_numbers_do_not_stop_a_flight(self):
        """Only the tilt itself counts: there are no rate limits, and a sample that is not a
        number is not a reason to cut the motors."""
        self.assertFalse(self.stops.check_tilt((float("nan"), 0.0, 0.0, 0.0)))
        self.assertEqual(sorted(name for name in dir(self.stops) if name.startswith("check_")),
                         ["check_link", "check_tilt"])

    def test_settings_file_loads(self):
        limits = load_stop_limits()
        self.assertEqual(sorted(vars(limits)), ["link_timeout_s", "max_tilt_deg", "tilt_samples"])
        self.assertGreater(limits.max_tilt_deg, 30.0)


class Sequence(unittest.TestCase):
    WEIGHT, FLOOR, MAX = 12.0, 2.0, 20.0

    def fly(self, profile, seconds, dt=0.01, throttle=None, engaged=lambda t: True, vehicle=None):
        """Run the sequence. `vehicle(t, step)` returns (z, vz, commanded_n) for the next step."""
        seq = FlightSequence(profile, self.WEIGHT, self.FLOOR, self.MAX)
        steps, z, vz, commanded = [], 0.0, 0.0, 0.0
        for k in range(int(round(seconds / dt))):
            t = k * dt
            step = seq.update(dt, engaged(t), throttle(t) if throttle else None, z=z, vz=vz,
                              commanded_n=commanded, commanded_motor=0.6)
            if vehicle:
                z, vz, commanded = vehicle(t, step, z)
            steps.append((t, step))
        return steps, seq

    @staticmethod
    def follows(t, step, z):
        """A vehicle that climbs and sinks at the commanded limits and stops on the floor."""
        if step.mode != HEIGHT:
            return z, 0.0, 0.0
        vz = step.vz_limits[1] if step.z_des > z + 0.01 else step.vz_limits[0] if step.z_des < z - 0.01 else 0.0
        z_next = max(z + vz * 0.01, 0.0)
        return z_next, (z_next - z) / 0.01, 12.0

    def test_height_flight_goes_through_every_phase(self):
        profile = FlightProfile(vertical="height", height_m=0.5, hold_s=2.0, spool_s=0.5)
        steps, seq = self.fly(profile, 12.0, vehicle=self.follows)
        phases = [s.phase for _, s in steps]
        order = [p for i, p in enumerate(phases) if i == 0 or p != phases[i - 1]]
        self.assertEqual(order, [SPOOL, CLIMB, FLY, LAND, DONE])
        self.assertTrue(steps[-1][1].finished)
        holding = [s for _, s in steps if s.phase == FLY]
        self.assertAlmostEqual(holding[0].z_des, 0.5)
        self.assertEqual(holding[0].vz_limits, (-profile.descend_mps, profile.climb_mps))

    def test_the_thrust_allowed_rises_no_faster_than_the_slew_limit(self):
        profile = FlightProfile(vertical="height", spool_s=0.0, thrust_slew_n_per_s=10.0)
        steps, _ = self.fly(profile, 1.0, vehicle=self.follows)
        ceilings = [s.thrust_n for _, s in steps if s.mode == HEIGHT]
        self.assertAlmostEqual(ceilings[0], self.FLOOR + 0.1, places=6)
        self.assertLessEqual(max(b - a for a, b in zip(ceilings, ceilings[1:])), 0.1 + 1e-9)
        self.assertLessEqual(max(ceilings), self.MAX + 1e-9)

    def test_touchdown_centres_the_gimbal_and_runs_the_motors_down(self):
        profile = FlightProfile(vertical="height", height_m=0.3, hold_s=0.5, spool_s=0.0, settle_s=0.5)
        steps, _ = self.fly(profile, 8.0, vehicle=self.follows)
        landing = [(t, s) for t, s in steps if s.phase == LAND]
        released = [(t, s) for t, s in landing if s.mode == OFF]
        self.assertTrue(released, "the landing never let go")
        # Standing was noticed within a fraction of a second of the descent stopping.
        descent_s = profile.height_m / profile.descend_mps
        self.assertLess(released[0][0] - landing[0][0], descent_s + 0.5)
        motors = [s.motor for _, s in released]
        self.assertTrue(all(b < a for a, b in zip(motors, motors[1:])))

    def test_a_hover_is_not_mistaken_for_standing(self):
        """Before the descent has been seen, a climb rate near zero means nothing."""
        profile = FlightProfile(vertical="height", height_m=0.5, hold_s=0.0, spool_s=0.0)

        def stuck_in_the_air(t, step, z):
            return 0.5, 0.0, 12.0

        steps, _ = self.fly(profile, 4.0, vehicle=stuck_in_the_air)
        self.assertEqual(steps[-1][1].mode, HEIGHT)
        self.assertEqual(steps[-1][1].phase, LAND)

    def test_a_landing_that_never_finds_the_floor_still_ends(self):
        profile = FlightProfile(vertical="height", height_m=0.5, hold_s=0.0, spool_s=0.0)
        steps, _ = self.fly(profile, 12.0, vehicle=lambda t, step, z: (0.5, 0.0, 12.0))
        self.assertTrue(steps[-1][1].finished)

    def test_no_height_estimate_means_no_take_off(self):
        seq = FlightSequence(FlightProfile(vertical="height"), self.WEIGHT, self.FLOOR, self.MAX)
        step = seq.update(0.01, True, z=None)
        self.assertEqual((step.phase, step.mode), (IDLE, OFF))
        self.assertIn("height", step.note)

    def test_nothing_happens_until_engaged_and_disarming_restarts(self):
        profile = FlightProfile(vertical="fraction", spool_s=0.5, ramp_s=1.0, hold_s=5.0)
        steps, _ = self.fly(profile, 6.0, engaged=lambda t: 1.0 <= t < 3.0 or t >= 4.0)
        at = lambda when: next(s for t, s in steps if t >= when)
        self.assertEqual(at(0.5).phase, IDLE)
        self.assertEqual(at(1.2).phase, SPOOL)
        self.assertEqual(at(2.9).phase, FLY)
        self.assertEqual(at(3.5).phase, IDLE)
        self.assertEqual(at(4.2).phase, SPOOL)

    def test_fraction_holds_a_part_of_the_weight_and_comes_down(self):
        profile = FlightProfile(vertical="fraction", thrust_fraction=0.5, spool_s=0.2, ramp_s=1.0, hold_s=1.0)
        steps, _ = self.fly(profile, 6.0)
        thrusts = [s.thrust_n for _, s in steps if s.mode == THRUST]
        self.assertAlmostEqual(max(thrusts), 0.5 * self.WEIGHT, places=6)
        self.assertTrue(steps[-1][1].finished)

    def test_stick_must_start_at_the_bottom(self):
        profile = FlightProfile(vertical="stick", spool_s=0.5)
        steps, _ = self.fly(profile, 1.0, throttle=lambda t: 0.5)
        self.assertTrue(all(s.phase == IDLE for _, s in steps))
        self.assertIn("stick", steps[-1][1].note)

    def test_low_stick_stays_armed_and_can_resume_without_a_reset(self):
        profile = FlightProfile(vertical="stick", spool_s=0.5, thrust_slew_n_per_s=50.0)
        steps, _ = self.fly(profile, 8.0, throttle=lambda t: 0.0 if t < 1.0 or t > 4.0 else 0.5)
        flying = [s.thrust_n for t, s in steps if 2.0 < t < 4.0]
        cap = self.MAX
        self.assertAlmostEqual(max(flying), stick_thrust(0.5, self.WEIGHT, cap), places=6)
        self.assertLess(max(flying), self.MAX)
        self.assertFalse(any(s.finished for _, s in steps))
        self.assertEqual(steps[-1][1].phase, FLY)
        self.assertEqual(steps[-1][1].mode, OFF)
        self.assertEqual(steps[-1][1].motor, profile.idle_motor)
        self.assertIn("low thrust", steps[-1][1].note)

    def test_rc_gap_outputs_zero_without_a_second_landing_sequence(self):
        profile = FlightProfile(vertical="stick", spool_s=0.5, thrust_slew_n_per_s=50.0)
        seq = FlightSequence(profile, self.WEIGHT, self.FLOOR, self.MAX)
        for k in range(300):
            step = seq.update(0.01, True, 0.0 if k < 60 else 0.5, commanded_motor=0.6)
        self.assertEqual(step.phase, FLY)
        gap = [seq.update(0.01, True, None, commanded_motor=0.6) for _ in range(200)]
        self.assertTrue(all(s.phase == FLY and s.mode == OFF and s.motor == 0.0
                            and not s.finished for s in gap))
        self.assertIn("PX4 handles RC loss", gap[-1].note)
        for _ in range(100):
            recovered = seq.update(0.01, True, 0.5)
        self.assertEqual(recovered.mode, THRUST)
        self.assertFalse(recovered.finished)

    def test_rc_gap_during_spool_also_outputs_zero_and_pauses_spool_time(self):
        profile = FlightProfile(vertical="stick", spool_s=2.0)
        seq = FlightSequence(profile, self.WEIGHT, self.FLOOR, self.MAX)
        self.assertEqual(seq.update(.01, True, 0.0).phase, SPOOL)
        for _ in range(300):
            step = seq.update(.01, True, None)
            self.assertEqual(step.motor, 0.0)
            self.assertFalse(step.finished)
        resumed = seq.update(.01, True, 0.0)
        self.assertEqual(resumed.phase, SPOOL)
        self.assertEqual(resumed.motor, profile.idle_motor)

    def test_stick_map(self):
        self.assertEqual(stick_thrust(0.0, 10.0, 12.0), 0.0)
        self.assertAlmostEqual(stick_thrust(0.25, 10.0, 12.0), 8.5)     # the knee
        self.assertEqual(stick_thrust(1.0, 10.0, 12.0), 12.0)
        # One slope from the knee to the top: the same thrust for the same stick travel
        # on either side of the weight.
        hover = 0.25 + 0.75 * (10.0 - 8.5) / (12.0 - 8.5)
        self.assertAlmostEqual(stick_thrust(hover, 10.0, 12.0), 10.0)
        up = stick_thrust(hover + 0.1, 10.0, 12.0) - 10.0
        down = 10.0 - stick_thrust(hover - 0.1, 10.0, 12.0)
        self.assertAlmostEqual(up, down)
        self.assertAlmostEqual(up, 0.1 * (12.0 - 8.5) / 0.75)

    def test_default_modes_reach_vehicle_max_and_integrate_below_the_old_weight_gate(self):
        for vertical in ("stick", "height", "fraction"):
            with self.subTest(vertical=vertical):
                profile = FlightProfile(vertical=vertical, spool_s=0.0, ramp_s=0.0,
                                        height_m=10.0, thrust_fraction=3.0, hold_s=60.0)
                sequence = FlightSequence(profile, self.WEIGHT, self.FLOOR, self.MAX)
                sequence.update(.01, True, throttle=0.0, z=0.0)
                for _ in range(300):
                    step = sequence.update(.01, True, throttle=1.0, z=0.0,
                                           commanded_n=.5 * self.WEIGHT)
                self.assertEqual(sequence.cap_n, self.MAX)
                self.assertAlmostEqual(step.thrust_n, self.MAX)
                self.assertFalse(step.hold_integrators)

    def test_explicit_archived_weight_limits_still_replay(self):
        profile = FlightProfile(vertical="fraction", cap_fraction=1.25,
                                integrate_fraction=.9, spool_s=0.0, ramp_s=0.0)
        sequence = FlightSequence(profile, self.WEIGHT, self.FLOOR, self.MAX)
        step = sequence.update(.01, True)
        self.assertEqual(sequence.cap_n, 1.25 * self.WEIGHT)
        self.assertTrue(step.hold_integrators)

    def test_stick_knee_must_leave_room(self):
        with self.assertRaises(ValueError):
            FlightProfile(vertical="stick", stick_knee=0.0)
        with self.assertRaises(ValueError):
            FlightProfile(vertical="stick", stick_knee_fraction=1.1)

    def test_settings_file_loads(self):
        profile = load_flight_profile()
        self.assertEqual(profile.vertical, "height")
        self.assertIsNone(profile.cap_fraction)
        self.assertEqual(profile.integrate_fraction, 0.0)
        self.assertEqual(sorted(load_flight()),
                         ["altitude_hold", "attitude_candidates", "control", "flight", "landing", "navigation", "residual_model_file", "setup", "stops"])


class FlightControl(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.params = load_vehicle_params()
        cls.gains = load_gains()

    def make(self, vertical="fraction", params=None, **kw):
        profile = FlightProfile(vertical=vertical, thrust_fraction=0.95, spool_s=0.2, ramp_s=0.5,
                                hold_s=5.0, integrate_fraction=0.4)
        return FlightController(params or self.params, self.gains, profile, **kw)

    def test_idle_and_spool_send_no_gimbal_and_no_thrust_request(self):
        flight = self.make()
        cmd, seq = flight.step(EstimatedState(), 0.01, engaged=False)
        self.assertEqual((cmd.motor_a, cmd.motor_b, cmd.gimbal_inner_rad, cmd.gimbal_outer_rad),
                         (0.0, 0.0, 0.0, 0.0))
        cmd, seq = flight.step(EstimatedState(), 0.01, engaged=True)
        self.assertEqual(seq.phase, SPOOL)
        self.assertEqual((cmd.motor_a, cmd.gimbal_inner_rad), (flight.sequence.p.idle_motor, 0.0))

    def test_cg_trim_holds_the_thrust_line_through_the_cg(self):
        """At rest and level, the allocation alone must cancel the CG offset torque."""
        p = replace(self.params, cg_trim_x=-self.params.dx, cg_trim_y=-self.params.dy)
        thrust = p.m * p.g
        alloc = allocate((0.0, 0.0, 0.0), thrust, p)
        d1, d2 = alloc.delta_cmd
        n = (math.sin(d1), -math.sin(d2) * math.cos(d1), math.cos(d1) * math.cos(d2))
        f = tuple(thrust * v for v in n)
        d = (p.dx, p.dy, -p.L)
        torque = (d[1] * f[2] - d[2] * f[1], d[2] * f[0] - d[0] * f[2])
        self.assertAlmostEqual(torque[0], 0.0, places=4)
        self.assertAlmostEqual(torque[1], 0.0, places=4)
        self.assertAlmostEqual(math.degrees(d1), math.degrees(-p.dx / p.L), delta=0.05)

    def test_no_compensation_means_no_trim(self):
        plain = replace(self.params, cg_trim_x=0.0, cg_trim_y=0.0)
        alloc = allocate((0.0, 0.0, 0.0), plain.m * plain.g, plain)
        self.assertAlmostEqual(alloc.delta_cmd[0], 0.0, places=9)
        self.assertAlmostEqual(alloc.delta_cmd[1], 0.0, places=9)

    def test_lean_makes_the_thrust_vertical_whatever_the_heading(self):
        """The lean belongs to the body: it must stay right when the vehicle has turned."""
        for heading_deg in (0.0, 90.0, -140.0):
            known_cg = replace(self.params, cg_trim_x=-self.params.dx, cg_trim_y=-self.params.dy)
            flight = self.make(params=known_cg, level_thrust=True)
            trim = flight.controller.static_trim()
            # This target is a BODY tilt vector, not two successive Euler
            # rotations. Both components are nonzero in the new drawing frame.
            tx, ty = -trim[1], -trim[0]
            angle = math.hypot(tx, ty)
            scale = math.sin(angle / 2.0) / angle if angle else 0.5
            tilt = (math.cos(angle / 2.0), tx * scale, ty * scale, 0.0)
            leaned = EstimatedState(quat=quat_mul(twist(math.radians(heading_deg)),
                                                  tilt))
            for _ in range(200):
                cmd, seq = flight.step(leaned, 0.01, engaged=True)
            self.assertEqual(seq.phase, FLY)
            error = flight.controller.attitude.last_error
            self.assertAlmostEqual(error[0], 0.0, places=5, msg="heading %s" % heading_deg)
            self.assertAlmostEqual(error[1], 0.0, places=5, msg="heading %s" % heading_deg)

    def test_lean_fades_at_low_thrust(self):
        known_cg = replace(self.params, cg_trim_x=-self.params.dx, cg_trim_y=-self.params.dy)
        low = FlightController(known_cg, self.gains, FlightProfile(
            vertical="fraction", thrust_fraction=0.5, spool_s=0.0, ramp_s=0.1, hold_s=5.0))
        for _ in range(100):
            low.step(EstimatedState(), 0.01, engaged=True)
        # Below lean_from the target is a level body: an upright vehicle has no error.
        self.assertAlmostEqual(low.controller.attitude.last_error[1], 0.0, places=6)

    def test_roll_rate_is_damped_but_the_angle_is_left_alone(self):
        flight = self.make(roll_hold=False)
        twisted = EstimatedState(quat=twist(math.radians(60.0)))
        for _ in range(100):
            cmd, _ = flight.step(twisted, 0.01, engaged=True)
        self.assertAlmostEqual(cmd.tau_p_nm, 0.0, places=6)
        spinning = EstimatedState(omega_b=(0.0, 0.0, 1.0))
        cmd, _ = flight.step(spinning, 0.01, engaged=True)
        self.assertLess(cmd.tau_p_nm, 0.0)

    def test_the_right_stick_leans_the_vehicle_the_way_it_is_pushed(self):
        """Forward tilts the thrust toward world +x, right toward world -y."""
        for pilot, axis, sign in ((Pilot(forward=1.0), 1, 1.0), (Pilot(right=1.0), 0, 1.0),
                                  (Pilot(forward=-1.0), 1, -1.0)):
            flight = self.make(level_thrust=False, pilot_lean_deg=5.0)
            for _ in range(300):
                flight.step(EstimatedState(), 0.01, engaged=True, pilot=pilot)
            error = flight.controller.attitude.last_error
            self.assertAlmostEqual(error[axis], sign * math.radians(5.0), places=3)
            self.assertAlmostEqual(error[1 - axis], 0.0, places=6)

    def supported(self, **kw):
        """Half the weight, as on a line: under integrate_fraction for the whole run."""
        profile = FlightProfile(vertical="fraction", thrust_fraction=0.5, spool_s=0.0, ramp_s=0.1,
                                hold_s=30.0, integrate_fraction=.9)
        return FlightController(self.params, self.gains, profile, level_thrust=False, **kw)

    def test_default_low_thrust_control_accepts_pilot_lean(self):
        profile = FlightProfile(vertical="fraction", thrust_fraction=.5, spool_s=0.0,
                                ramp_s=.1, hold_s=30.0)
        flight = FlightController(self.params, self.gains, profile, level_thrust=False)
        for _ in range(300):
            _, step = flight.step(EstimatedState(), .01, engaged=True, pilot=Pilot(forward=1.0))
        self.assertFalse(step.hold_integrators)
        self.assertGreater(flight.setpoint.yaw_des, 0.0)

    def test_a_supported_vehicle_keeps_a_level_target_whatever_the_stick_does(self):
        flight = self.supported(pilot_lean_deg=5.0)
        for _ in range(300):
            _, seq = flight.step(EstimatedState(), 0.01, engaged=True,
                                 pilot=Pilot(forward=1.0, right=-1.0))
        self.assertEqual(seq.phase, FLY)
        self.assertTrue(seq.hold_integrators)
        self.assertEqual(flight.controller.attitude.last_error[:2], (0.0, 0.0))

    def test_the_stick_can_be_let_through_to_a_supported_vehicle(self):
        """pilot_lean_supported: lean, come back and reset at low thrust. It does not release
        the integrators: a line's pull must not be integrated."""
        for pilot, axis, sign in ((Pilot(forward=1.0), 1, 1.0), (Pilot(right=1.0), 0, 1.0),
                                  (Pilot(forward=-1.0), 1, -1.0), (Pilot(right=-1.0), 0, -1.0)):
            flight = self.supported(pilot_lean_deg=2.0, pilot_lean_supported=True)
            attitude = flight.controller.attitude
            turning = EstimatedState(omega_b=(0.01, -0.02, 0.0))    # a rate error to integrate
            for _ in range(300):
                _, seq = flight.step(turning, 0.01, engaged=True, pilot=pilot)
            self.assertEqual(seq.phase, FLY)
            self.assertAlmostEqual(attitude.last_error[axis], sign * math.radians(2.0), places=3)
            self.assertAlmostEqual(attitude.last_error[1 - axis], 0.0, places=6)
            self.assertTrue(seq.hold_integrators)
            self.assertEqual((attitude.pid_pitch_rate.integral, attitude.pid_yaw_rate.integral),
                             (0.0, 0.0))
            for _ in range(300):                                    # stick back to the centre
                flight.step(turning, 0.01, engaged=True, pilot=Pilot())
            self.assertAlmostEqual(attitude.last_error[axis], 0.0, places=5)
            flight.step(turning, 0.01, engaged=True, pilot=pilot)
            self.assertNotEqual(flight.setpoint.pitch_des + flight.setpoint.yaw_des, 0.0)
            cmd, seq = flight.step(turning, 0.01, engaged=False, pilot=pilot)   # disarmed mid-lean
            self.assertEqual((seq.phase, cmd.gimbal_inner_rad, cmd.gimbal_outer_rad), (IDLE, 0.0, 0.0))
            flight.step(turning, 0.01, engaged=True, pilot=Pilot())             # the next arming
            for _ in range(20):
                flight.step(turning, 0.01, engaged=True, pilot=Pilot())
            self.assertAlmostEqual(attitude.last_error[axis], 0.0, places=6)

    def test_the_stick_setting_changes_nothing_once_the_vehicle_flies(self):
        """Above integrate_fraction both settings give the same commands, step for step."""
        flights = [self.make(level_thrust=False, pilot_lean_deg=5.0, pilot_lean_supported=value)
                   for value in (False, True)]
        state = EstimatedState(omega_b=(0.02, -0.01, 0.0))
        seen_flying = False
        for k in range(400):
            pilot = Pilot(forward=0.6 if k > 150 else 0.0, right=-0.3 if k > 250 else 0.0)
            (a, seq), (b, _) = [flight.step(state, 0.01, engaged=True, pilot=pilot) for flight in flights]
            seen_flying = seen_flying or not seq.hold_integrators
            if not seq.hold_integrators:
                self.assertEqual(astuple(a), astuple(b))
        self.assertTrue(seen_flying)

    def test_height_mode_holds_the_height_above_where_it_stood(self):
        flight = self.make(vertical="height")
        floor = EstimatedState(pos_i=(0.0, 0.0, 3.7))          # PX4's height is not zero on the floor
        for _ in range(100):
            cmd, seq = flight.step(floor, 0.01, engaged=True)
        self.assertEqual(seq.phase, CLIMB)
        self.assertAlmostEqual(flight.height_m, flight.sequence.p.height_m, places=6)
        self.assertAlmostEqual(flight.setpoint.z_des, 3.7 + flight.sequence.p.height_m, places=6)
        self.assertGreater(cmd.thrust_n, 0.9 * self.params.m * self.params.g)

    def test_height_mode_waits_without_a_height_estimate(self):
        flight = self.make(vertical="height")
        cmd, seq = flight.step(EstimatedState(), 0.01, engaged=True, height_valid=False)
        self.assertEqual((seq.phase, cmd.motor_a), (IDLE, 0.0))


class WarmUp(unittest.TestCase):
    """The warm-up must not change what the controller does afterwards."""

    @staticmethod
    def make():
        return TvcController(load_vehicle_params(), load_gains(),
                             ControlMode(altitude_hold=True, position_hold=True))

    def assertSameCommand(self, a, b):
        # The lookup tables are built on the first call, which can move a result by one
        # rounding step (about 1e-16), so compare to nine places rather than exactly.
        for x, y in zip(astuple(a), astuple(b)):
            self.assertAlmostEqual(float(x), float(y), places=9)

    def test_commands_are_the_same_with_and_without_warm_up(self):
        state = EstimatedState(pos_i=(0.0, 0.0, 1.98), quat=euler_to_quat(0.1, -0.05, 0.02))
        setpoint = Setpoint(z_des=2.0)
        fresh, warmed = self.make(), self.make()
        warmed.warm_up()
        for _ in range(20):
            self.assertSameCommand(fresh.update(state, setpoint, 0.01), warmed.update(state, setpoint, 0.01))


if __name__ == "__main__":
    unittest.main()
