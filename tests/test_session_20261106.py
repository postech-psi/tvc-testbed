"""Clock gaps, geometric target recovery and peak retention in flight plots."""
import importlib.util
from pathlib import Path
import sys

import numpy as np
import pandas as pd
import pytest

ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('session_nov6',ROOT/'tools/analysis/session_20261106.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
from tvc_control.control.mathx import attitude_error,euler_to_quat


def test_interpolation_never_extrapolates_or_bridges_navigation_gap():
    t=[0.,.1,2.,2.1];y=[1.,2.,3.,4.];q=[-.01,0.,.05,.1,.3,1.,2.,2.05,2.1,2.2]
    actual=module.interpolate_bounded(t,y,q,max_gap=.5)
    assert np.isnan(actual[[0,4,5,9]]).all()
    assert actual[[1,2,3,6,7,8]]==pytest.approx([1,1.5,2,3,3.5,4])


@pytest.mark.parametrize('body',[(1.,2.,0.),(-8.,3.,90.),(4.,-10.,-125.)])
def test_reconstructed_target_uses_body_tilt_error_with_nonzero_heading(body):
    desired=(3.,-4.,0.)
    err=np.degrees(attitude_error(euler_to_quat(*np.radians(body)),euler_to_quat(*np.radians(desired))))
    row=dict(pitch_deg=body[0],yaw_deg=body[1],roll_deg=body[2],err_x_deg=err[0],err_y_deg=err[1],phase=3,thrust_N=12.)
    result=module.target_tilt(pd.DataFrame([row]))
    assert result[0]==pytest.approx(desired[:2],abs=1e-9)


def test_zero_thrust_in_fly_does_not_reconstruct_cleared_error_as_target():
    # At throttle idle Flight.step clears last_error without leaving FLY.
    row=dict(pitch_deg=30.,yaw_deg=-8.,roll_deg=0.,err_x_deg=0.,err_y_deg=0.,phase=3,armed=1)
    result=module.target_tilt(pd.DataFrame([{**row,'thrust_N':0.},{**row,'thrust_N':12.}]))
    assert np.isnan(result[0]).all()
    assert result[1]==pytest.approx([30.,-8.],abs=1e-9)


def test_display_decimation_keeps_short_peak_and_mode_edges():
    frame=pd.DataFrame(index=range(100))
    tilt=np.zeros(100);tilt[13]=33;tilt[62]=-8
    state=np.zeros(100);state[47:]=1
    indices=module.decimation_indices(frame,{'tilt_deg':tilt,'armed':state})
    assert {13,62,47,99}.issubset(set(indices))
    assert len(indices)<25


@pytest.mark.parametrize('reason,expected',[
    ('holding initial GPS reference',True),
    ('holding GPS ON location',True),
    ('GPS hold attitude priority; holding previous tilt',True),
    ('GPS hold selected; waiting for flight thrust',False),
    ('GPS hold suspended: GPS fix or fusion unavailable',False),
    (None,False),
])
def test_reported_correction_distinguishes_legacy_and_new_active_from_selection(reason,expected):
    assert module.reports_gps_correction(reason) is expected
