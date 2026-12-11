"""Prevent similar quiet tests from being declared the same flight."""
import sys
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools/analysis'))
from ulog_coverage import classify


def match():
    return dict(duration_difference_s=.02,alignment_shift_s=.02,tilt_rmse_deg=.03,
                lateral_rate_rmse_dps=1.,voltage_rmse_V=.06,tilt_correlation=.999,score=.12)


def test_duration_and_small_error_do_not_identify_an_unrelated_quiet_test():
    row=match()
    row['tilt_correlation']=.12
    assert classify([row])=='no matching local ULog established'


def test_indistinguishable_candidates_are_not_accepted():
    assert classify([match(),match()])!='trace-supported association'


def test_aligned_distinctive_trace_is_supported():
    assert classify([match()])=='trace-supported association'
