"""Leakage and model-preservation checks for the real-log prediction audit."""
import copy
import numpy as np

from studies.attitude_learning.data_use_review import fit_head


def test_prefix_fit_does_not_use_query_targets():
    rng = np.random.default_rng(17)
    phi = rng.normal(size=(120,4))
    label = rng.normal(size=(120,2))
    cut = 80
    fit = fit_head(phi[:cut],label[:cut],4.)
    altered = copy.deepcopy(label)
    altered[cut:] = 1e9
    np.testing.assert_array_equal(fit,fit_head(phi[:cut],altered[:cut],4.))
    np.testing.assert_array_equal(label[:cut],altered[:cut])


def test_prefix_fit_matches_ridge_normal_equation_without_mutation():
    rng = np.random.default_rng(7)
    phi = rng.normal(size=(70,7));label = rng.normal(size=(70,2))
    x0,y0=phi.copy(),label.copy()
    weights=fit_head(phi,label,4.)
    np.testing.assert_allclose((phi.T@phi+4*np.eye(7))@weights,phi.T@label,atol=1e-12)
    np.testing.assert_array_equal(phi,x0)
    np.testing.assert_array_equal(label,y0)
