import pytest

from .timing import PredictiveTiming


class Counter:
    def __init__(self):
        self.diagnostics = {'solves': 0}

    def command(self, state, reference, dt):
        self.diagnostics['solves'] += 1
        return self.diagnostics['solves']


def test_delayed_command_is_held_until_ready_and_solves_do_not_overlap():
    timing = PredictiveTiming(Counter(), .02, .02, 0)
    assert timing.period_ms == pytest.approx(20.)
    assert timing.command(None, None, .01) == 0
    assert timing.attempted
    assert timing.command(None, None, .02) == 0
    assert not timing.attempted
    assert timing.command(None, None, .03) == 1
    assert timing.attempted


def test_zero_latency_applies_the_solution_at_the_same_sample():
    timing = PredictiveTiming(Counter(), .04, 0., 0)
    assert timing.command(None, None, .01) == 1
    assert timing.period_ms == pytest.approx(40.)
