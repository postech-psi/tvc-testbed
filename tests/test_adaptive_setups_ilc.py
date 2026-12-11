"""Math and prior-trial boundary tests; no simulator or hardware required."""
import numpy as np
import pytest
from studies.attitude_learning.adaptive_setups.ilc import (
    NormOptimalILC, make_basis, project_coefficients, regularization_scale,
    stack_axes, unstack_axes,
)


def fixture():
    basis = make_basis(np.linspace(0., 6., 301))
    return basis, .8 * basis


def learner(**kwargs):
    basis, sensitivity = fixture()
    scale = regularization_scale(sensitivity)
    return NormOptimalILC(sensitivity, basis, lambda_=.001 * scale,
                          beta=.1 * scale, **kwargs)


def test_basis_zero_dc_endpoints_axes_and_normalization():
    t = np.linspace(0, 6, 301)
    b = make_basis(t)
    assert b.shape == (602, 8)
    np.testing.assert_allclose(b[[0, 300, 301, 601]], 0., atol=1e-15)
    np.testing.assert_allclose(np.trapezoid(b[:301, :4], t, axis=0), 0., atol=1e-14)
    np.testing.assert_allclose(np.max(np.abs(b), axis=0), 1.)
    assert np.linalg.matrix_rank(b) == 8
    np.testing.assert_array_equal(b[:301, 4:], 0.)
    # Endpoint derivative tends to zero for envelope sin²(pi*s).
    coarse = np.max(np.abs(b[1] / (t[1] - t[0])))
    fine = make_basis(np.linspace(0, 6, 3001))
    assert np.max(np.abs(fine[1] / .002)) < .11 * coarse


def test_nonuniform_grid_has_exact_time_mean_and_stack_roundtrip():
    t = np.linspace(0, 1, 101)**1.2
    b = make_basis(t)
    np.testing.assert_allclose(np.trapezoid(b[:101, :4], t, axis=0), 0., atol=1e-14)
    values = np.arange(14).reshape(7, 2)
    np.testing.assert_array_equal(unstack_axes(stack_axes(values)), values)


def test_quadratic_solution_sign_and_prior_term():
    ilc = learner(eta=1., initial_coefficients=np.arange(8) * .0001)
    before = ilc.coefficients
    e = ilc.S @ np.full(8, .001)
    expected = np.linalg.solve(ilc.S.T @ ilc.S + (ilc.lambda_ + ilc.beta) * np.eye(8),
                               ilc.S.T @ e - ilc.lambda_ * before)
    record = ilc.update(e, trial_id=0, completed=True, coefficients_used=before)
    np.testing.assert_allclose(ilc.coefficients, before + expected)
    assert record['objective_after'] < record['objective_before']
    assert record['predicted_error_rms_rad'] < record['observed_error_rms_rad']


def test_repeated_known_linear_plant_reduces_error():
    ilc = learner(eta=.6)
    target = np.array([.008, -.004, .001, .002, -.005, .006, .002, -.001])
    errors = []
    for trial in range(8):
        used = ilc.coefficients
        error = ilc.S @ (target - used)
        errors.append(np.linalg.norm(error))
        ilc.update(error, trial_id=trial, completed=True, coefficients_used=used)
    assert np.all(np.diff(errors) < 0)
    assert errors[-1] < .03 * errors[0]


def test_same_nominal_feedforward_initialization_and_projection():
    b, s = fixture()
    nominal = project_coefficients(np.ones(8), b, 2.)
    ilc = learner(initial_coefficients=nominal)
    np.testing.assert_array_equal(ilc.coefficients, nominal)
    assert np.max(np.abs(b @ nominal)) <= np.radians(2.) * (1 + 1e-14)
    old = ilc.coefficients
    ilc.update(s @ np.full(8, 10.), trial_id=0, completed=True)
    assert np.max(np.abs(stack_axes(ilc.offsets()))) <= np.radians(2.) * (1 + 1e-14)
    assert not np.array_equal(old, ilc.coefficients)


def test_regularization_normalization_preserves_gain_prior():
    b, s = fixture()
    e = s @ np.arange(8) * .0001
    first = NormOptimalILC(s, b, lambda_=.2 * regularization_scale(s),
                           beta=.4 * regularization_scale(s))
    second = NormOptimalILC(7 * s, b, lambda_=.2 * regularization_scale(7 * s),
                            beta=.4 * regularization_scale(7 * s))
    first.update(e, trial_id=0, completed=True)
    second.update(7 * e, trial_id=0, completed=True)
    np.testing.assert_allclose(first.coefficients, second.coefficients, atol=1e-16)


def test_only_completed_full_prior_trials_and_strict_ids():
    ilc = learner()
    e = np.zeros(ilc.S.shape[0])
    before = ilc.coefficients
    for error, trial, complete in ((e, 0, False), (e[:-1], 0, True), (e, -1, True)):
        with pytest.raises(ValueError):
            ilc.update(error, trial_id=trial, completed=complete)
    with pytest.raises(ValueError):
        ilc.update(e, trial_id=0, completed=True, coefficients_used=np.ones(8))
    np.testing.assert_array_equal(before, ilc.coefficients)
    ilc.update(e, trial_id=2, completed=True)
    for trial in (2, 1):
        with pytest.raises(ValueError):
            ilc.update(e, trial_id=trial, completed=True)


def test_freeze_is_permanent_and_returned_arrays_do_not_mutate_weights():
    ilc = learner()
    final = ilc.freeze()
    final[:] = 8.
    np.testing.assert_array_equal(ilc.coefficients, 0.)
    assert ilc.frozen
    with pytest.raises(RuntimeError):
        ilc.update(np.zeros(ilc.S.shape[0]), trial_id=0, completed=True)


def test_invalid_shapes_and_nonfinite_values_rejected():
    b, s = fixture()
    with pytest.raises(ValueError):
        make_basis([0., 0., 1.])
    with pytest.raises(ValueError):
        NormOptimalILC(s[:, :4], b, lambda_=1., beta=1.)
    with pytest.raises(ValueError):
        regularization_scale(np.zeros_like(s))
    with pytest.raises(ValueError):
        project_coefficients(np.full(8, np.nan), b)
