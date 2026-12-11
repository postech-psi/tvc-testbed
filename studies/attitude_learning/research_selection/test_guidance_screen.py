import math
import numpy as np
import pytest

from . import guidance_screen as g


def test_rest_to_rest_time_bound_triangular_and_speed_limited():
    assert g.necessary_time(1., 1., 2.) == pytest.approx(2.)
    assert g.necessary_time(4., 1., 1.) == pytest.approx(5.)
    assert g.necessary_time(4., 1., .5) == pytest.approx(8.5)
    assert math.isinf(g.necessary_time(1., 0., 1.))


def test_hover_and_constant_force_replay_match_analytic_dynamics():
    mass, gravity, duration = 1.2, 9.81, 2.
    force = np.tile([mass*.4, 0., mass*gravity], (40, 1)).T
    trace = g.replay(force, duration, mass, gravity, .6, .005)
    np.testing.assert_allclose(trace[-1,1:4], [.5*.4*duration**2, 0., .6], atol=1e-12)
    np.testing.assert_allclose(trace[-1,4:7], [.4*duration, 0., 0.], atol=1e-12)


def test_declared_cases_cover_research_and_archived_speed_without_outcome_selection():
    cases = g.cases()
    assert len(cases) == len({c['id'] for c in cases}) == 18
    assert sum(c['speed_limit_mps'] == .5 for c in cases) == 6
    assert sum(c['speed_limit_mps'] == 1. for c in cases) == 12
    assert all(c['distance_m'] in (2.,4.) and c['duration_s'] in (4.,6.,8.) for c in cases)


def test_reported_optima_satisfy_replay_and_infeasibility_is_analytically_explained():
    import json
    protocol = json.loads((g.OUT/'protocol.json').read_text())
    g.verify(protocol)
    result = json.loads((g.OUT/'results.json').read_text())
    assert len(result) == 18
    for row in result:
        if row['status'] == 'optimal':
            assert row['feasible_solution_verified']
            assert row['analytic_time_test_pass']
            assert row['replay_terminal_position_error_m'] < 1e-6
        else:
            assert row['status'] == 'infeasible'
            assert row['duration_s'] < row['analytic_min_duration_s']
