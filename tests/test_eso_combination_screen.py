"""Joint selection must prioritize test regressions and preserve ARM pairing."""
from itertools import product
import math
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools/analysis'))
from eso_combination_screen import record_table,cells,rank_grid,GROUPS,KINDS,HORIZONS,REFERENCE


def test_record_table_does_not_weight_long_tests_as_independent_samples():
    shared=dict(arm='a',group='vertical',kind='height_step',horizon_s=.25,hz=.3)
    result=record_table([dict(shared,conditional_increment_rms=3.,samples=100),
                         dict(shared,conditional_increment_rms=4.,samples=10000)])
    assert result['a','vertical','height_step',.25,.3]==pytest.approx(math.sqrt(12.5))


def test_worst_cell_regression_takes_precedence_over_better_average():
    ratios=np.ones((4,2,9));ratios[0,1]=.8;ratios[0,1,0]=1.05
    result=rank_grid(ratios,[.5,1.])
    assert result['robust']['bandwidths_hz']==[.5,.5,.5,.5]
    assert result['mean_only']['bandwidths_hz']==[1.,.5,.5,.5]
    assert result['mean_only']['worst_cell_ratio']==pytest.approx(1.05)


def test_consistent_single_axis_gain_wins_tie_without_speeding_other_axes():
    ratios=np.ones((4,2,9));ratios[1,1]=.9
    result=rank_grid(ratios,[.5,1.])
    assert result['robust']['bandwidths_hz']==[.5,1.,.5,.5]
    assert result['robust']['worst_cell_ratio']==1.


def test_cells_pair_inside_arm_and_exclude_held_out_record():
    rows=[];bands=[.3,.5,1.,2.]
    for g,group in enumerate(GROUPS):
        for kind,horizon in product(KINDS,HORIZONS):
            for arm,base,changed in [('small',2.,1.),('large',100.,110.)]:
                for band in bands:
                    rows.append(dict(arm=arm,group=group,kind=kind,horizon_s=horizon,hz=band,
                        conditional_increment_rms=base if band==REFERENCE[g]else changed))
    table=record_table(rows);ratio,counts=cells(table,bands)
    assert ratio[:,3,:]==pytest.approx(np.full((4,9),.8))
    excluded,_=cells(table,bands,['small'])
    assert excluded[:,3,:]==pytest.approx(np.full((4,9),1.1))
    assert all(r['arms']==2 for r in counts)
