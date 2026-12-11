"""Frozen-prefix prediction audit checks, independent of real heldout labels."""
import json
import numpy as np
import pytest
from studies.attitude_learning.flight_domain.prediction_audit import (
    support_ranges,fit_head,prediction_versions,coverage,verify_selection_binding,sha)
from studies.attitude_learning.flight_domain.learning import filter_series


def test_prefix_head_does_not_depend_on_query_labels():
    rng=np.random.default_rng(27);phi=rng.normal(size=(60,4));y=rng.normal(size=(60,2));mask=np.arange(60)<35
    a,_=fit_head(phi,y,mask);y[~mask]+=1e6;b,_=fit_head(phi,y,mask)
    assert np.array_equal(a,b)


def test_output_bound_is_applied_before_filter_and_history_crosses_boundary():
    phi=np.r_[np.full(20,4.),np.full(20,-4.)][:,None];dt=np.full(len(phi),.01)
    predictions,info=prediction_versions(phi,dt,np.array([[2.,0.]]))
    expected=filter_series(np.column_stack((np.clip(2*phi[:,0],-6.,6.),np.zeros(len(phi)))),dt)
    assert np.allclose(predictions['head_and_output_bounded'],expected)
    restarted=filter_series(np.column_stack((np.full(20,-6.),np.zeros(20))),dt[:20])
    assert not np.allclose(expected[20:],restarted)
    assert info['instantaneous_output_clipped_fraction']==1.


def test_coverage_limits_use_training_support_only():
    x=np.zeros((20,12));x[12:]=1e9
    low,high,mean,scale=support_ranges([dict(X=x,split='training')])
    assert np.array_equal(low,np.zeros(12)) and np.array_equal(high,np.zeros(12))
    c=coverage(np.ones((5,12)),low,high,scale)
    assert c['outside_any_fraction']==1.


def test_prediction_selection_must_bind_the_exact_protocol_and_representation(tmp_path):
    selection=tmp_path/'selection.json';protocol=tmp_path/'protocol.json';representation=tmp_path/'representation.json'
    protocol.write_text('{"frozen":true}');representation.write_text('{"encoder":"100epochs"}')
    selection.write_text(json.dumps(dict(protocol_sha256=sha(protocol),representation_sha256=sha(representation))))
    binding=verify_selection_binding(selection,protocol,representation)
    verify_selection_binding(selection,protocol,representation,expected=binding)
    representation.write_text('{"encoder":"wrong30epochs"}')
    with pytest.raises(ValueError):verify_selection_binding(selection,protocol,representation)


def test_prediction_guard_catches_a_rebound_selection_after_start(tmp_path):
    selection=tmp_path/'selection.json';protocol=tmp_path/'protocol.json';representation=tmp_path/'representation.json'
    protocol.write_text('{}');representation.write_text('{}')
    selection.write_text(json.dumps(dict(protocol_sha256=sha(protocol),representation_sha256=sha(representation))))
    binding=verify_selection_binding(selection,protocol,representation)
    representation.write_text('{"new":"weights"}')
    selection.write_text(json.dumps(dict(protocol_sha256=sha(protocol),representation_sha256=sha(representation))))
    with pytest.raises(AssertionError):verify_selection_binding(selection,protocol,representation,expected=binding)
