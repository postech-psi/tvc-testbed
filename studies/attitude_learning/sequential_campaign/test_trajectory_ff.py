import copy
import math

import numpy as np
import pytest

from . import engine as e
from .horizontal_ff import HorizontalFeedforward
from .vertical_ff import AltitudeFeedforward


def test_zero_horizontal_feedforward_preserves_the_archived_update():
    case = e.prepare_case(e.TEST[1], e.LIMITS[0])
    original = case['flight'].position_hold
    wrapped = HorizontalFeedforward(copy.deepcopy(original), case['p'].g)
    sample = e.base.nav_sample(case['x'], case['origin'])
    kwargs = dict(now_s=case['origin'], armed=True, controlling=True, dt=.01)
    assert wrapped.update(sample, **kwargs) == original.update(sample, **kwargs)
    assert wrapped.integral_xy == original.integral_xy


def test_combined_command_obeys_slew_and_blocks_outward_integral():
    case = e.prepare_case(e.TEST[1], e.LIMITS[0])
    position = HorizontalFeedforward(case['flight'].position_hold, case['p'].g)
    position.inner.integral_xy = (0., 0.)
    x = case['x'].copy()
    x[:2] = position.reference_xy
    x[3:5] = (0., 0.)
    sample = e.base.nav_sample(x, case['origin'])
    position.velocity = (2., 0.)
    position.acceleration = (2., 0.)
    kwargs = dict(now_s=case['origin'], armed=True, controlling=True, dt=.01,
                  previous_target=(0., 0.))
    pitch, yaw = position.update(sample, **kwargs)
    assert pitch == pytest.approx(0.)
    assert yaw == pytest.approx(math.radians(position.settings.tilt_slew_deg_s) * .01)
    assert position.integral_xy == pytest.approx((0., 0.))
    assert position.update(sample, **kwargs, guidance_enabled=False) == (0., 0.)


def test_vertical_velocity_enters_before_existing_speed_cap():
    case = e.prepare_case(e.TEST[1], e.LIMITS[0])
    inner = case['flight'].controller.altitude
    wrapper = AltitudeFeedforward(inner)
    wrapper.reference_velocity = -.4
    wrapper.update(1., 0., (1.,0.,0.,0.), (0.,0.), 1., .01, vz_limits=(-.2,.25))
    assert inner.vz_des == pytest.approx(-.2)
