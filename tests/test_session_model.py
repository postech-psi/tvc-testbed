"""Physical identities and causal load-state initialization, without flight files."""
import copy
from collections import deque
from dataclasses import replace
import math
from pathlib import Path
import sys
import unittest

import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools/analysis"))
from session_model_20261104 import LoadState, load_state
from r6b_r9_braking import disturbed_interval
from tvc_control.config import load_vehicle_params
from tvc_control.physics.actuators import ActuatorChain


class TestLoadState(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.p=replace(load_vehicle_params(),Ix=.04,Iy=.04,Iz=.04,Ixy=0.,Ixz=0.,Iyz=0.,
                      dx=0.,dy=0.,aero_enabled=False)

    def chain(self):
        return ActuatorChain(self.p,motor_tau_s=0.)

    def test_decaying_torque_matches_analytic_rotation(self):
        # Spherical inertia and a zero-offset axial thrust remove gyroscopic
        # and offset moments. A decaying single-axis torque has a closed form.
        end,tau,bias,pulse=.7,.3,.002,.01
        env=LoadState(0.,(bias,0,0),(pulse,0,0),tau)
        command=(np.zeros(2),self.p.m*self.p.g,0.)
        x=np.r_[[0.,0.,1.],np.zeros(3),[1.,0.,0.,0.],np.zeros(3)]
        x=disturbed_interval(x,self.chain(),deque([(-math.inf,command)]),0.,end,command,0.,self.p,env)
        rate=(bias*end+pulse*tau*(1-math.exp(-end/tau)))/self.p.Ix
        angle=(bias*end**2/2+pulse*(tau*end-tau**2*(1-math.exp(-end/tau))))/self.p.Ix
        np.testing.assert_allclose(x[10:],(rate,0.,0.),atol=2e-10,rtol=0)
        np.testing.assert_allclose(x[6:10],(math.cos(angle/2),math.sin(angle/2),0.,0.),atol=2e-10,rtol=0)

    def synthetic_run(self):
        t=np.arange(61)*.01
        torque=.012
        angle=.5*torque/self.p.Ix*t**2
        command=(np.zeros(2),self.p.m*self.p.g,0.)
        return dict(params=self.p,transport_s=0.,
            log=dict(time=t,armed=np.ones(len(t)),phase=np.full(len(t),3.),thrust_N=np.full(len(t),command[1])),
            q=np.column_stack((np.cos(angle/2),np.sin(angle/2),t*0,t*0)),
            omega=np.column_stack((torque/self.p.Ix*t,t*0,t*0)),
            actuator_snapshots={0:(self.chain(),deque([(-math.inf,command)]))},
            plant_commands=[command]*len(t))

    def test_load_estimate_and_cap_are_causal(self):
        run=self.synthetic_run()
        env,valid=load_state(run,50,"past_constant")
        self.assertTrue(valid["0.5"])
        np.testing.assert_allclose(env.bias,(.012,0.,0.),atol=1e-10,rtol=0)
        bounded,_=load_state(run,50,"bounded_0.005")
        np.testing.assert_allclose(bounded.bias,(.005,0.,0.),atol=1e-10,rtol=0)
        changed=copy.deepcopy(run)
        changed["q"][51:]=np.nan
        changed["omega"][51:]=np.nan
        changed["plant_commands"][51:]=[(np.full(2,np.nan),np.nan,np.nan)]*10
        poisoned,_=load_state(changed,50,"past_constant")
        np.testing.assert_array_equal(env.bias,poisoned.bias)

    def test_inactive_history_does_not_initialize_load(self):
        run=self.synthetic_run()
        run["log"]["armed"][20]=0
        env,valid=load_state(run,50,"past_constant")
        self.assertFalse(valid["0.5"])
        np.testing.assert_array_equal(env.bias,np.zeros(3))


if __name__=="__main__":unittest.main()
