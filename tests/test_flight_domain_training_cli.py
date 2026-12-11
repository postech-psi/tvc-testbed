"""Durable training command guards; no expensive model fit is run here."""
import copy
import pytest
from studies.attitude_learning.flight_domain.train import (
    artifact_paths,assert_new_outputs,first30_identity)


def test_epoch_artifacts_are_separate_and_existing_recipe_cannot_be_overwritten(tmp_path):
    thirty=artifact_paths(tmp_path,30);hundred=artifact_paths(tmp_path,100)
    assert set(thirty.values()).isdisjoint(hundred.values())
    assert_new_outputs(thirty)
    thirty['recipe'].write_text('frozen')
    with pytest.raises(FileExistsError):assert_new_outputs(thirty)
    assert_new_outputs(hundred)


def test_first30_check_requires_history_tasks_and_normalizer_identity():
    reference=dict(epochs=30,training_history=[dict(epoch=i+1,loss=1/(i+1)) for i in range(30)],
        training_tasks=[dict(id='training_only')],input_mean=[0.],input_scale=[1.])
    document=copy.deepcopy(reference);document['epochs']=100
    document['training_history']+=[dict(epoch=i+1,loss=1/(i+1)) for i in range(30,100)]
    assert first30_identity(document,reference)['passed']
    document['training_history'][3]['loss']=99.
    assert not first30_identity(document,reference)['passed']


def test_unsupported_epoch_budget_is_not_an_implicit_search(tmp_path):
    with pytest.raises(ValueError):artifact_paths(tmp_path,31)
