"""Verify the offline learner's information flow and its baseline interfaces."""

from dataclasses import replace

import numpy as np
import pytest

from studies.attitude_learning.adaptive_residual.experiment import SETTINGS, setup
from studies.attitude_learning.adaptive_residual.flight_data import Segment, predict
from studies.attitude_learning.adaptive_residual.models import (
    METHODS, SIGNALS, Compensation, OnlineWeights, basis_from_training,
)
from studies.attitude_learning.adaptive_residual.recovery import physical_command
from tvc_control.config import load_vehicle_params
from tvc_control.control.actuator_observer import ActuatorObserver, RateESO
from tvc_control.control.allocation import Allocation


@pytest.fixture
def episode():
    rng = np.random.default_rng(26)
    steps = np.tile((0.008, 0.012), 20)
    rate = rng.normal(0., 0.01, (len(steps) + 1, 3)).cumsum(axis=0)
    nominal = rng.normal(0., 0.1, rate[:, :2].shape)
    raw = rng.normal(size=(len(rate), len(SIGNALS)))
    segment = Segment("test/arm1", np.r_[0., steps.cumsum()], rate, nominal, raw)
    fit = basis_from_training(raw, 0, 4.)
    return segment, replace(fit, weights=rng.normal(0., 0.1, fit.weights.shape))


@pytest.mark.parametrize("method", METHODS)
def test_perturbing_future_measurements_cannot_change_earlier_forecasts(episode, method):
    config, _, _, settings = setup()
    segment, fit = episode
    start_of_change = 22
    modified = replace(segment, **{
        name: getattr(segment, name) + (np.arange(len(segment.time)) >= start_of_change)[:, None] * 2.
        for name in ("rate", "nominal", "raw")
    })
    estimator = Compensation(method, settings, config["learner"], fit=fit,
                             bias=(0., 0.), online={"memory_s": 3., "strength": 1.})
    expected = predict(segment, estimator)
    actual = predict(modified, estimator)
    np.testing.assert_array_equal(expected[:start_of_change], actual[:start_of_change])


def test_replayed_eso_matches_production_updates(episode):
    config, _, _, settings = setup()
    segment, _ = episode
    replay = Compensation("LQR + ESO", settings, config["learner"])
    production = RateESO(settings.eso_bandwidth_hz, settings.eso_limit_rad_s2)
    production.update(segment.rate[0], segment.nominal[0], segment.dt[0])
    for k, (value, dt) in enumerate(zip(predict(segment, replay), segment.dt)):
        np.testing.assert_array_equal(value, production.disturbance)
        production.update(segment.rate[k + 1], segment.nominal[k + 1], dt)


def test_online_fit_recovers_constant_residual_and_resets_to_prior():
    prior = np.zeros((1, 2))
    learner = OnlineWeights(prior, memory_s=3., strength=0.1, window_s=.1, innovation_clip=8.)
    actual = np.array([0.4, -1.3])
    for _ in range(1500):
        learner.observe(np.ones(1), actual * .01, .01)
    np.testing.assert_allclose(learner.weights[0], actual, atol=.005)
    learner.reset()
    np.testing.assert_array_equal(learner.weights, prior)


@pytest.mark.parametrize("motors", [(0., 0.), (.75, .95)])
def test_simulated_applied_motor_map_matches_observer(motors):
    config, _, _, settings = setup()
    params = load_vehicle_params(SETTINGS / "vehicle.yaml")
    limit = config["motor_limit"]
    rings = (.04, -.02)
    observer = ActuatorObserver(params, settings, limit, True)
    observer.record(Allocation(delta_cmd=rings, u_a=motors[0], u_b=motors[1]))
    _, command = observer.pending[-1]
    assert command[0] == rings
    expected = physical_command(rings, motors, params.surface, limit)
    np.testing.assert_allclose(command[1:], expected[1:], atol=1e-12)
