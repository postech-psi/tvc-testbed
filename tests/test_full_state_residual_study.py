"""Verify causal fitting and the priority and bounds of the research allocator."""

from dataclasses import replace

import numpy as np
import yaml

from studies.attitude_learning.full_state_residual.control import Allocator, acceleration_command
from studies.attitude_learning.full_state_residual.learning import Head, batches, replay
from studies.attitude_learning.full_state_residual.replay import SETTINGS, Segment, setup
from studies.attitude_learning.full_state_residual.signals import FEATURES, PARAMETERS, Nominal, motor_map
from studies.attitude_learning.full_state_residual.simulation import HERE
from tvc_control.config import load_vehicle_params


def test_future_velocity_and_rate_labels_cannot_change_earlier_forecasts():
    t = np.arange(61)/100
    y = np.tile(np.arange(6),(60,1))*.1
    segment = Segment("arm",t,np.zeros((61,len(FEATURES))),
                      np.zeros((61,6,len(PARAMETERS))),y,np.ones((60,6),dtype=bool))
    changed = y.copy()
    changed[30:] += 30.
    model = Head("adaptive_bias")
    kwargs = dict(head=model,scale=np.ones(6),online=(2.,4.))
    left = replay(batches([segment]),**kwargs)
    right = replay(batches([replace(segment,residual=changed)]),**kwargs)
    np.testing.assert_allclose(left[:4],right[:4],atol=0)
    assert np.max(np.abs(left[-1]-right[-1])) > .1


def test_four_actuator_allocator_respects_limits_and_lateral_priority():
    cfg, _, _, settings = setup()
    params = load_vehicle_params(SETTINGS/"vehicle.yaml")
    model = Nominal(params,settings,cfg["motor_limit"])
    config = yaml.safe_load((HERE / "settings.yaml").read_text(encoding="utf-8"))
    allocator = Allocator(model,config)
    yaw = (1.,0.,0.,0.)
    total = params.m*params.g*1.25
    residual = np.array((.1,-.1,-.5,0.,0.,.65))
    base = np.array((.040,-.031,.75,.77))
    actual = allocator.correct(base,yaw,residual,total)
    assert np.all(np.abs(actual-base)>1e-5)
    rng = np.random.default_rng(26)
    for base in rng.uniform(-.9,.9,(80,4))*[.10,.10,.075,.075] + [0.,0.,.76,.76]:
        command = allocator.correct(base,yaw,residual,total)
        assert np.all(command >= allocator.lower-1e-10)
        assert np.all(command <= allocator.upper+1e-10)
        assert np.max(np.abs(command-base)/allocator.span) <= 1.+1e-10
        diff = acceleration_command(model,command)-acceleration_command(model,base)
        assert np.linalg.norm(diff[3:5]) <= config["lateral_tolerance_rad_s2"]+1e-9
        pre_t, pre_q = motor_map(params,base[2:])
        thrust, torque = motor_map(params,command[2:])
        assert thrust <= max(total,pre_t)+1e-8
        assert abs(torque) <= max(params.tau_p_max,abs(pre_q))+1e-8
