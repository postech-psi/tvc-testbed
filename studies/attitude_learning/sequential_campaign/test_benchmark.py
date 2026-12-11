import numpy as np
import pytest

from . import benchmark as bench, engine as e
from .continuous_campaign import pulses, trajectory
from .mass_loss import MassEstimate
from .tasks import reference


def test_braking_replays_the_snapshot_and_delayed_ring_does_not_move_early():
    trace, reason = bench.run(dict(kind='braking', duration=.09), 'LQR+ESO')
    assert reason == 'window_end'
    first = trace.iloc[0]
    assert first.pitch_deg == pytest.approx(3.)
    assert first.pitch_rate_dps == pytest.approx(-10.)
    assert first.outer_ring_deg-first.outer_trim_deg == pytest.approx(4.)
    assert first.outer_cmd_deg-first.outer_trim_deg == pytest.approx(-.666, abs=.001)
    np.testing.assert_allclose(trace.loc[trace.t_s < .043, 'outer_ring_deg'], first.outer_ring_deg)


def test_payload_updates_mass_cg_and_inertia_together():
    dry = e.archive.static_context()['p']
    wet = bench.mass_properties(dry, .15, [.02, 0., .20])
    assert wet.m == pytest.approx(dry.m+.15)
    assert wet.L > dry.L
    assert wet.dx < dry.dx
    assert wet.Ix > dry.Ix
    assert wet.Ixz < dry.Ixz
    assert bench.mass_properties(dry, 0., [.02, 0., .20]) == dry


def test_schedule_and_plant_mass_are_independent():
    job = dict(kind='hover', duration=.2,
               mass=dict(extra_kg=.12, drain=[0., .2], physical=False))
    trace, reason = bench.run(job, 'PI', mass_control='schedule')
    assert reason == 'window_end'
    assert trace.true_mass_kg.nunique() == 1
    assert trace.assumed_mass_kg.iloc[0]-trace.assumed_mass_kg.iloc[-1] == pytest.approx(.12)


def test_mass_estimator_converges_with_consistent_thrust_and_kinematics():
    estimate = MassEstimate(9.81, 1.17)
    for _ in range(4000):
        estimate.observe(1.29*9.81, 0.)
        mass = estimate.mass(1.17)
    assert mass == pytest.approx(1.29, abs=.004)


def test_complex_references_are_consistent_at_the_dwells():
    for name in ('helix', 'figure8', 'multisine'):
        path = trajectory(name)
        for t in (0., path['duration']):
            state = reference(path, t)
            np.testing.assert_array_equal(state['velocity'], np.zeros(3))
            np.testing.assert_array_equal(state['acceleration'], np.zeros(3))
    assert sorted(p['size'] for p in pulses()) == sorted(p['size'] for p in pulses([1, 4, 0, 6, 2, 7, 3, 5]))
