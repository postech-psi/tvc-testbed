"""XZ-plane path tests (2026-12-11): shapes, limits, gating and the held height offset."""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/tvc_control'))

from tvc_control.control.motion import (FLIGHT_TEST_PATTERNS, MotionTest, XZ_PATTERNS,  # noqa: E402
                                        XZ_TALL_PATTERNS, xz_preview, xz_rise)
from tvc_control.control.position import PositionHoldSettings  # noqa: E402


def run(pattern, settings=None, origin=(3.0, -2.0), stop_after_s=None):
    settings = settings or PositionHoldSettings()
    m = MotionTest(settings)
    accepted, _ = m.start(pattern, origin)
    assert accepted
    t, trace = 0.0, []
    while m.active and t < 600:
        before = m.offset_z
        m.update(None, None, 0.01, True)
        t += 0.01
        trace.append((t, m.target_xy, m.offset_z, (before - m.offset_z) / 0.01))
        if stop_after_s is not None and t >= stop_after_s:
            m.stop()
    return m, trace


def test_pattern_codes_are_appended_after_the_archived_codes():
    assert FLIGHT_TEST_PATTERNS[-len(XZ_PATTERNS):] == XZ_PATTERNS
    assert FLIGHT_TEST_PATTERNS.index('alt_step') < FLIGHT_TEST_PATTERNS.index('xz_updown')


@pytest.mark.parametrize('pattern', XZ_PATTERNS)
def test_every_path_stays_in_its_plane_and_band_and_descends_slowly(pattern):
    p = PositionHoldSettings()
    m, trace = run(pattern, p)
    rise = xz_rise(pattern, p)
    assert m.state == 'complete'
    assert all(xy[1] == -2.0 for _, xy, _, _ in trace)            # lateral target unchanged
    assert min(z for *_, z, _ in trace) >= -1e-9                  # never below ALT HOLD target
    assert max(z for *_, z, _ in trace) <= rise + 1e-6
    assert max(v for *_, v in trace) <= p.xz_max_descent_mps + 1e-3
    assert m.offset_z == pytest.approx(0.0, abs=1e-9)             # ends at the ALT HOLD height
    assert m.velocity_xy == (0.0, 0.0) and m.velocity_z == 0.0


def test_tall_paths_reach_four_metres_from_the_default_hold_only():
    p = PositionHoldSettings()
    assert p.xz_max_height_m == 4.0
    for pattern in XZ_TALL_PATTERNS:
        assert xz_rise(pattern, p) == p.xz_tall_rise_m
        assert max(z for _, z in xz_preview(pattern, xz_rise(pattern, p))) <= p.xz_tall_rise_m + 1e-6
    assert 0.8 + p.xz_tall_rise_m <= p.xz_max_height_m < 1.0 + p.xz_tall_rise_m


def test_stop_freezes_height_offset_instead_of_dropping():
    m, trace = run('xz_tall_updown', stop_after_s=10.0)
    assert m.state == 'stopped'
    assert m.offset_z == pytest.approx(trace[-1][2]) and m.offset_z > 0.5
    m.update(None, None, 0.01, True)
    assert m.offset_z == pytest.approx(trace[-1][2])


def test_pause_keeps_the_reference_where_it_was():
    m = MotionTest(PositionHoldSettings())
    m.start('xz_hop_2m', (0.0, 0.0))
    for _ in range(500):
        m.update(None, None, 0.01, True)
    held = (m.target_xy, m.offset_z)
    m.update(None, None, 0.01, False)
    assert (m.target_xy, m.offset_z) == held and m.velocity_z == 0.0


def flight(**kw):
    from tvc_control.flight_sim import FlightConfig, simulate_flight
    base = dict(vertical='stick', t_final=34.0, pilot_height_m=0.8, pilot_fly_s=200,
                gps_hold_at_s=3.0, altitude_hold_at_s=10.0, altitude_hold_m=0.8,
                flight_test_at_s=30.0, flight_test='xz_hop_2m')
    base.update(kw)
    return simulate_flight(FlightConfig(**base))


def test_rehearsal_refuses_xz_without_alt_hold_and_above_the_ceiling():
    np = pytest.importorskip('numpy')  # noqa: F841
    events = [e for _, e in flight(altitude_hold_at_s=None)['events'] if e.startswith('TEST')]
    assert events and 'refused' in events[0] and 'ALT HOLD' in events[0]
    events = [e for _, e in flight(altitude_hold_m=1.0, flight_test='xz_tall_updown')['events']
              if e.startswith('TEST')]
    assert events and 'refused' in events[0] and 'exceeds' in events[0]


def test_rehearsal_tracks_an_xz_hop():
    np = pytest.importorskip('numpy')
    r = flight(t_final=60.0)
    assert any('accepted' in e for _, e in r['events'] if e.startswith('TEST'))
    m = r['t_s'] > 30.0
    ex = r['x_m'][m] - r['target_x_m'][m]
    ez = r['height_est_m'][m] - r['height_target_m'][m]
    assert np.nanmax(abs(ex)) < 0.2 and np.nanmax(abs(ez)) < 0.15
    assert np.nanmax(r['xz_offset_m']) == pytest.approx(0.5, abs=0.01)
    assert math.isclose(r['target_x_m'][-1] - r['target_x_m'][np.argmax(m)], 2.0, abs_tol=1e-3)


def test_a_second_test_starts_after_an_xz_hop_without_reselecting_height():
    """2026-12-11 flight: a 1e-16 m leftover offset blocked every later test."""
    pytest.importorskip('numpy')
    r = flight(t_final=62.0, operator=((52.0, 'test', 'xz_hop_return_2m'),))
    tests = [e for _, e in r['events'] if e.startswith(('TEST', 'TEST '))]
    assert any('xz_hop_return_2m' in e and 'accepted' in e for e in tests), tests


def test_alt_hold_off_in_flight_starts_land_and_on_returns_from_land():
    """2026-12-11 flight: OFF at 1.8 m handed thrust to a low stick and the vehicle fell."""
    np = pytest.importorskip('numpy')
    r = flight(t_final=50.0, flight_test_at_s=None,
               operator=((25.0, 'alt_off', None), (32.0, 'alt_on', 0.8)))
    events = [e for _, e in r['events']]
    assert any(e.startswith('ALT_OFF') and 'LAND' in e and 'accepted' in e for e in events), events
    assert any(e.startswith('ALT_ON') and 'accepted' in e for e in events), events
    t, h = r['t_s'], r['height_est_m']
    descending = (t > 26.0) & (t < 31.5)
    climb = np.diff(h[descending]) / np.diff(t[descending])
    assert np.median(climb) == pytest.approx(-0.10, abs=0.04)     # LAND rate, not a fall
    assert np.min(h[(t > 25.0) & (t < 50.0)]) > 0.1                # never reached the floor
    assert abs(h[-1] - 0.8) < 0.1                                  # back in ALT HOLD
