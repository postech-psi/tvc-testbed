import numpy as np

from . import engine as e
from .lqr import HoverLQR


def test_hover_lqr_is_stable_in_its_nominal_model_and_brakes_positive_rate():
    case = e.prepare_case(e.TEST[1], e.LIMITS[0])
    lqr = HoverLQR(case['inner'], use_eso=False)
    assert lqr.queue == 5
    assert 0. < lqr.pole_radius < 1.
    lqr._last_command = np.zeros(2)
    lqr._handoff_start = 0.
    lqr.time = 1.
    diagnostics = {'estimated_rings': np.zeros(2), 'estimated_ring_rates': np.zeros(2)}
    command = lqr.solve((1., 0., 0., 0.), np.array([.1, 0., 0.]), (0., 0.), 0., diagnostics)
    neutral = lqr.solve((1., 0., 0., 0.), np.zeros(3), (0., 0.), 0., diagnostics)
    assert (lqr.effectiveness @ (command - neutral))[0] < 0.
    assert np.all(command >= lqr.p.delta_min)
    assert np.all(command <= lqr.p.delta_max)
