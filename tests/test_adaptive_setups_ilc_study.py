"""Study leakage and protocol semantics without running a plant."""
import numpy as np
import pandas as pd
from studies.attitude_learning.adaptive_setups import ilc_study as study
from studies.attitude_learning.adaptive_setups.ilc import make_basis, stack_axes


def test_frozen_tasks_are_distinct_and_correction_has_no_startup_or_tail():
    dev, final = study.task_definitions()
    assert len(dev) == 2 and len(final) == 4
    assert not {d['seed'] for d in dev} & {d['seed'] for d in final}
    assert not {(d['phase'], d['amplitude_deg']) for d in dev} & {(d['phase'], d['amplitude_deg']) for d in final}
    t, b = study.basis_for(final[0]); n = len(t)
    outside = (t <= 2.) | (t >= 10.)
    np.testing.assert_array_equal(b[:n][outside], 0.)
    np.testing.assert_array_equal(b[n:][outside], 0.)
    assert b.shape == (2402, 8)


def test_support_uses_only_completed_measured_errors_and_four_trials(monkeypatch, tmp_path):
    b = make_basis(np.linspace(0, 1, 21))
    calls, saved = [], []
    goal = np.column_stack((b[:21, 0]*.01, b[21:, 4]*.008))
    def fake_trial(task, method, correction, noise_seed, save):
        calls.append(noise_seed)
        # A huge hidden truth error must not enter the learning update.
        measured = .8*correction
        frame = pd.DataFrame(dict(goal_x_rad=goal[:, 0], goal_y_rad=goal[:, 1],
            measured_x_rad=measured[:, 0], measured_y_rad=measured[:, 1],
            true_x_rad=np.full(21, 999.), true_y_rad=np.full(21, -999.)))
        return frame, dict(stop_reason='window_end', rms_error_deg=999.)
    monkeypatch.setattr(study.setups, 'run_trial', fake_trial)
    monkeypatch.setattr(study, 'dump', lambda path, record: saved.append(record))
    data = dict(S=.8*b, basis=b, w0=np.zeros(8))
    correction, rows, weights = study.support(dict(id='fixture', seed=400),
        dict(id='fixed', eta=.7, beta_ratio=.03, lambda_ratio=.01), data, tmp_path)
    assert calls == [400, 401, 402, 403]
    assert len(rows) == 4 and saved[0]['completed_updates'] == 4
    assert np.linalg.norm(stack_axes(goal-.8*correction)) < .05*np.linalg.norm(stack_axes(goal))
    assert np.max(np.abs(weights)) < .1


def test_stopped_support_is_preserved_but_never_padded_or_updated(monkeypatch, tmp_path):
    b = make_basis(np.linspace(0, 1, 21)); saved = []
    monkeypatch.setattr(study.setups, 'run_trial', lambda *a, **k: (
        pd.DataFrame({'partial': [0., 1.]}), dict(stop_reason='tilt45_domain', rms_error_deg=45.)))
    monkeypatch.setattr(study, 'dump', lambda path, record: saved.append(record))
    _, rows, w = study.support(dict(id='stopped', seed=400),
        dict(id='fixed', eta=.7, beta_ratio=.03, lambda_ratio=.01),
        dict(S=.8*b, basis=b, w0=np.zeros(8)), tmp_path)
    assert len(rows) == 1 and saved[0]['completed_updates'] == 0
    np.testing.assert_array_equal(w, 0.)
