"""Factorial and comparator integrity for the shared-bias mechanism assay."""
import pytest
from studies.attitude_learning.shared_bias_review import (
    METHODS, VERSIONS, jobs, MODEL_NAMES, FOLDER, V2, read_version_trace)


def test_shared_bias_protocol_excludes_duplicate_error_adaptation():
    assert len(METHODS)==7
    assert 'adaptive_tracking' not in METHODS
    assert len(METHODS)*len(jobs())*len(MODEL_NAMES)==189
    assert VERSIONS==('v1_additive','v2_frozen_i','v3_shared_bias')


def test_posthoc_outputs_have_separate_directory_from_frozen_predecessor():
    assert FOLDER==V2/'shared_bias'
    with pytest.raises(ValueError):
        read_version_trace(jobs()[0],MODEL_NAMES[0],'baseline','unknown_version')
