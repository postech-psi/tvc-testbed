"""Evidence must not count an upright crossing or interrupted record as settling."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools/analysis'))
from flight_evidence import recovery


def series():
    t = np.arange(0.,8.,.01)
    error = np.where((t>=1)&(t<3),8.,1.)
    return t,error,np.zeros(len(t)),np.ones(len(t)),np.ones(len(t),bool)


def test_a_fast_crossing_does_not_start_the_settling_dwell():
    t,e,r,f,m = series()
    r[(t>=3)&(t<4)] = 20.
    event, = recovery(t,e,r,f,m)
    assert abs(event['recovery_s']-3.) < .02
    assert abs(event['confirmed_s']-5.) < .02


def test_repeated_oscillations_are_one_episode_until_a_full_dwell():
    t,e,r,f,m = series()
    e[(t>=3)&(t<5)] = np.where(np.sin(12*t[(t>=3)&(t<5)])>0,8.,1.)
    event, = recovery(t,e,r,f,m)
    assert event['return_s'] > 4.5


def test_short_tail_does_not_establish_settling():
    t,e,r,f,m = series()
    m[t>=3.5] = False
    event, = recovery(t,e,r,f,m)
    assert event['recovery_s'] is None


def test_throttle_change_censors_and_does_not_duplicate_the_event():
    t,e,r,f,m = series()
    f[t>=2] = .92
    event, = recovery(t,e,r,f,m)
    assert event['outcome'] == 'command_changed'
    assert event['recovery_s'] is None


def test_unknown_onset_cannot_produce_a_recovery_duration():
    t,e,r,f,m = series()
    m[t<2] = False
    event, = recovery(t,e,r,f,m)
    assert event['onset_left_censored']
    assert event['return_s'] is not None
    assert event['recovery_s'] is None
