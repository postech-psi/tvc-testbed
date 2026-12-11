"""Relative height calibration must complete before thrust and survive source timing."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/tvc_control"))

from tvc_control.config import load_gains, load_vehicle_params
from tvc_control.control.flight import FlightController
from tvc_control.control.sequence import (CLIMB, IDLE, LAND, OFF, SPOOL,
                                          FlightProfile, FlightSequence, HeightReference)
from tvc_control.control.types import EstimatedState


class HeightReferenceTests(unittest.TestCase):
    def make_ready(self, baseline=3.0):
        ref = HeightReference(10.0, .25, .1)
        for i in range(101):
            ref.update(i * .1, baseline + (.005 if i % 2 else -.005), True, True)
        self.assertTrue(ref.ready)
        return ref

    def test_source_elapsed_time_not_calls_or_sample_count(self):
        ref = HeightReference(10.0, .25, .1)
        for i in range(1001):
            ref.update(i * .001, 2.0, True, True)
        self.assertFalse(ref.ready)
        self.assertAlmostEqual(ref.elapsed_s, 1.0)
        for _ in range(2000):
            ref.update(1.0, 2.0, True, True)
        self.assertFalse(ref.ready)
        self.assertAlmostEqual(ref.elapsed_s, 1.0)

    def test_reference_freezes_before_motor_pressure_shift(self):
        ref = self.make_ready()
        baseline = ref.value
        for i in range(1, 101):
            self.assertEqual(ref.update(10.0 + i * .1, 3.35, False, False), baseline)
        self.assertEqual(ref.value, baseline)

    def test_disarmed_window_tracks_recent_rest_then_arming_freezes_it(self):
        ref = self.make_ready()
        for i in range(1, 111):
            ref.update(10 + i * .1, 3.03, True, True)
        self.assertAlmostEqual(ref.value, 3.03)
        self.assertAlmostEqual(ref.update(21.2, 3.2, False, False), 3.03)

    def test_motion_or_invalid_height_requires_new_continuous_window(self):
        for z, stationary in ((3.0, False), (None, True), (float("nan"), True)):
            with self.subTest(z=z, stationary=stationary):
                ref = self.make_ready()
                self.assertIsNone(ref.update(10.1, z, stationary, True))
                self.assertFalse(ref.ready)
                ref.update(10.2, 3.0, True, True)
                self.assertEqual(ref.elapsed_s, 0.0)

    def test_gap_does_not_count_as_stationary_observation(self):
        ref = self.make_ready()
        self.assertIsNone(ref.update(30.0, 3.0, True, True))
        self.assertEqual(ref.elapsed_s, 0.0)

    def test_range_limit_restarts_calibration(self):
        ref = self.make_ready()
        self.assertIsNone(ref.update(10.1, 3.2, True, True))
        self.assertEqual(len(ref.samples), 1)
        self.assertFalse(ref.ready)

    def test_armed_estimator_reset_cannot_recapture_ground(self):
        ref = self.make_ready()
        ref.update(10.1, 3.0, True, False)
        self.assertIsNone(ref.update(10.2, 4.0, False, False, reset_counter=1))
        for i in range(101):
            self.assertIsNone(ref.update(10.3 + .1 * i, 4.0, True, False, reset_counter=1))
        self.assertFalse(ref.ready)

    def test_disarm_after_flight_requires_fresh_calibration(self):
        ref = self.make_ready()
        ref.update(10.1, 3.3, False, False)
        self.assertIsNone(ref.update(10.2, 3.05, True, True))
        self.assertFalse(ref.ready)
        self.assertEqual(ref.elapsed_s, 0.0)

    def test_source_clock_adjustment_preserves_armed_reference(self):
        ref = self.make_ready()
        baseline = ref.value
        ref.update(10.1, 3.1, False, False)
        self.assertEqual(ref.update(1.0, 3.1, False, False), baseline)
        self.assertEqual(ref.update(101.0, 3.1, False, False), baseline)
        self.assertTrue(ref.ready)
        # A real vertical estimator-coordinate reset still invalidates it.
        self.assertIsNone(ref.update(101.1, 4.1, False, False, reset_counter=1))
        self.assertFalse(ref.ready)

    def test_source_clock_reversal_restarts_disarmed_calibration(self):
        ref = self.make_ready()
        self.assertIsNone(ref.update(1.0, 3.0, True, True))
        self.assertFalse(ref.ready)
        self.assertEqual(ref.elapsed_s, 0.0)


class HeightSequenceTests(unittest.TestCase):
    def sequence(self, vertical="height"):
        return FlightSequence(FlightProfile(vertical=vertical, ground_reference_s=10.0,
                                            spool_s=.2), 12.0, 3.0, 20.0)

    def calibrate(self, seq):
        # Control dt is deliberately much smaller than actual source intervals.
        for i in range(101):
            step = seq.update(.001, False, z=2.0, stamp_s=.1 * i,
                              ground_stationary=True, disarmed=True)
            self.assertEqual(step.mode, OFF)
        self.assertTrue(seq.height_reference.ready)

    def test_armed_is_not_same_as_disengaged(self):
        seq = self.sequence()
        for i in range(111):
            seq.update(.1, False, z=2.0, stamp_s=.1 * i,
                       ground_stationary=True, disarmed=False)
        step = seq.update(.1, True, z=2.0, stamp_s=11.1,
                          ground_stationary=True, disarmed=False)
        self.assertEqual((step.phase, step.mode, step.motor), (IDLE, OFF, 0.0))
        self.assertIn("disarm", step.note)

    def test_height_waits_for_reference_and_freezes_through_spool(self):
        seq = self.sequence()
        self.calibrate(seq)
        step = seq.update(.1, True, z=2.3, stamp_s=10.1, disarmed=False)
        self.assertEqual(step.phase, SPOOL)
        self.assertEqual(seq.ground_z, 2.0)
        seq.update(.1, True, z=2.3, stamp_s=10.2, disarmed=False)
        step = seq.update(.1, True, z=2.3, stamp_s=10.3, disarmed=False)
        self.assertEqual(step.phase, CLIMB)
        self.assertEqual(step.z_des, 2.5)

    def test_missing_height_at_end_of_spool_waits_until_samples_return(self):
        seq = self.sequence()
        self.calibrate(seq)
        seq.update(.1, True, z=2.0, stamp_s=10.1, disarmed=False)
        for _ in range(4):
            step = seq.update(.1, True, stamp_s=10.1, disarmed=False)
            self.assertEqual((step.phase, step.mode, step.finished), (SPOOL, OFF, False))
            self.assertEqual(step.motor, seq.p.idle_motor)
        step = seq.update(.1, True, z=2.1, stamp_s=10.6, disarmed=False)
        self.assertEqual(step.phase, CLIMB)
        self.assertEqual(step.z_des, 2.5)

    def test_height_reset_uses_existing_height_unavailable_landing(self):
        seq = self.sequence()
        self.calibrate(seq)
        for i in range(1, 4):
            seq.update(.1, True, z=2.1, stamp_s=10 + .1 * i, disarmed=False)
        old_reference = seq.ground_z
        step = seq.update(.1, True, z=4.1, stamp_s=10.4, disarmed=False,
                          commanded_motor=.7, height_reset_counter=1)
        self.assertEqual(step.phase, LAND)
        self.assertEqual(step.mode, OFF)
        self.assertEqual(seq.ground_z, old_reference)

    def test_stick_mode_has_no_new_height_gate(self):
        seq = self.sequence("stick")
        step = seq.update(.1, True, throttle=0.0, z=None, disarmed=False)
        self.assertEqual(step.phase, SPOOL)
        self.assertGreater(step.motor, 0)

    def test_legacy_direct_constructor_keeps_existing_height_flow(self):
        seq = FlightSequence(FlightProfile(), 12.0, 3.0, 20.0)
        step = seq.update(.1, True, z=2.0)
        self.assertEqual(step.phase, SPOOL)
        self.assertEqual(seq.ground_z, 2.0)


class HeightFlightFreshnessTests(unittest.TestCase):
    def test_old_source_repeatedly_arriving_cannot_advance_height_flight(self):
        for clock_jump in (0.0, -10.0, 10.0):
            with self.subTest(clock_jump=clock_jump):
                flight = FlightController(load_vehicle_params(), load_gains(),
                    FlightProfile(vertical="height", ground_reference_s=10.0, spool_s=.1))
                for i in range(101):
                    now = 100.0 + i * .1
                    flight.step(EstimatedState(pos_i=(0, 0, 2), stamp_s=now), .1,
                                False, armed=False, now_s=now, height_stamp_s=now)
                for i in range(1, 4):
                    now = 110.0 + i * .1
                    _, step = flight.step(EstimatedState(pos_i=(0, 0, 2.1), stamp_s=now), .1,
                                          True, armed=True, now_s=now, height_stamp_s=now)
                self.assertEqual(step.phase, CLIMB)
                baseline = flight.sequence.height_reference.value
                source_time = now + clock_jump
                # Odometry callbacks, receipt validity and the heartbeat keep arriving,
                # while the underlying height sample time is frozen or jumps clocks.
                for i in range(1, 81):
                    now = 110.3 + i * .01
                    _, step = flight.step(EstimatedState(pos_i=(0, 0, 2.1), stamp_s=now), .01,
                                          True, armed=True, now_s=now,
                                          height_valid=True, height_stamp_s=source_time)
                    if clock_jump or now - source_time > flight.position_hold.settings.max_sample_age_s:
                        self.assertEqual(step.mode, OFF)
                    self.assertEqual(flight.sequence.height_reference.value, baseline)
                    self.assertTrue(flight.sequence.height_reference.ready)
                    self.assertEqual(flight.sequence.ground_z, baseline)
                self.assertNotEqual(step.phase, CLIMB)


if __name__ == "__main__":
    unittest.main()
