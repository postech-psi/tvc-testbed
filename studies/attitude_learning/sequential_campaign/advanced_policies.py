"""Bounded adaptive NMPC and differentiable residual-policy adaptation."""
import math

import casadi as ca
import numpy as np
from scipy.optimize import minimize

from . import engine as e
from .advanced_models import DelayedObserver
from .benchmark import DT
from .mass_loss import MassEstimate
from .predictive import ActuatorAwareNMPC
from .timing import PredictiveTiming


class NonlinearPolicy:
    """Nonlinear RTI prediction with online effective mass and wrench updates."""
    def __init__(self, case, state, adapt):
        spec = dict(case['spec'], voltage=case['voltage'])
        config = dict(solver='rti', adaptive_mass=True, wrench_observer=adapt, N=8, qp_max_iter=1000)
        self.control = ActuatorAwareNMPC(spec, config)
        self.control.reset(state, case['previous'])
        self.schedule = PredictiveTiming(self.control, .04, .06, case['previous'])
        self.mass = MassEstimate(case['p'].g, case['p'].m)
        self.nominal = case['p'].m
        self.state = state.copy()
        self.adapt = adapt
        self.diagnostics = {}
        self.updates = 0

    def command(self, x, target, baseline, issued, proxy, t):
        self.control.set_previous(issued)
        if t:
            self.control.observe(self.state, x, issued, DT)
        self.state = x.copy()
        self.mass.observe(proxy, x[5])
        estimate = self.nominal
        if self.adapt and t >= .35:
            estimate = self.mass.mass(self.nominal)
            self.control.observer.mass_scale = estimate/self.nominal
            self.updates += 1
        ref = np.r_[target['position'], target['velocity'], 1., np.zeros(6)]
        before = self.control.failures
        output = self.schedule.command(x, ref, t)
        if self.schedule.attempted and self.control.failures > before:
            # Hold the common cascade as the next feasible fallback command.
            self.schedule.pending = (t+self.schedule.latency_s, baseline.copy())
        self.diagnostics = dict(self.control.diagnostics, adaptive_updates=self.updates, estimated_mass_kg=estimate)
        return output


def policy_rollout():
    """Differentiate a bounded residual policy through an explicit delay FIFO."""
    length = 16
    dt = .02
    weights = ca.SX.sym('weights', 15)
    initial = ca.SX.sym('initial', 9)
    context = ca.SX.sym('context', 3)    # mass, lateral effectiveness, extra delay
    bias = ca.SX.sym('bias', 3)
    matrix = ca.reshape(weights, 5, 3).T
    loss = .003*ca.sumsqr(weights)
    state = initial
    past = [ca.SX.zeros(3) for _ in range(4)]
    for _ in range(length):
        errors = ca.vertcat(state[0:2]/.10, state[3:5]/1.0, 1.)
        rings = .035*ca.tanh(matrix[:2, :]@errors)
        vertical = ca.vertcat(state[2]/.20, state[5]/.6, bias[2]/1.8, context[0]-1., 1.)
        correction = ca.vertcat(rings, 1.4*ca.tanh(matrix[2, :]@vertical))
        baseline = ca.vertcat(1.05*state[1]+.48*state[4], 1.05*state[0]+.48*state[3],
                              -4.*state[2]-3.4*state[5])
        issued = ca.fmin(ca.DM([.11,.11,2.7]), ca.fmax(ca.DM([-.11,-.11,-3.2]), baseline+correction))
        mix = ca.fmin(1.,ca.fmax(0.,context[2]/.02))
        applied = (1.-mix)*past[-2] + mix*past[-3]
        lag = state[6:9] + ca.DM([.34,.34,.17])*(applied-state[6:9])
        acceleration = ca.vertcat(-32.*context[1]*lag[1]+bias[0],
                                  -32.*context[1]*lag[0]+bias[1],
                                  lag[2]/(1.174*context[0])+bias[2])
        rate = state[3:6]+dt*acceleration
        state = ca.vertcat(state[:3]+dt*rate,rate,lag)
        past.append(issued)
        loss += dt*(120.*ca.sumsqr(state[:2])+22.*state[2]**2+1.5*ca.sumsqr(rate)+18.*ca.sumsqr(correction))
    loss += 6.*ca.sumsqr(state[:3])
    return ca.Function('policy_rollout_loss',[weights,initial,context,bias],[loss,ca.gradient(loss,weights)])


def train_policy():
    """Pretrain a low-rank residual policy with analytic rollout gradients."""
    rollout = policy_rollout()
    rng = np.random.default_rng(290)
    examples = []
    for _ in range(30):
        initial = rng.normal(size=9)*np.array([.055,.055,.08,.35,.35,.12,.018,.018,.2])
        context = np.array([rng.uniform(.99,1.14),rng.uniform(.75,1.18),rng.uniform(0.,.02)])
        bias = rng.normal(size=3)*np.array([1.35,1.35,.4])
        examples.append((initial,context,bias))
    def objective(weights):
        evaluations = [rollout(weights,*sample) for sample in examples]
        value = np.mean([float(item[0]) for item in evaluations])
        gradient = np.mean([np.asarray(item[1]).ravel() for item in evaluations],axis=0)
        return value, gradient
    initial = np.zeros(15)
    result = minimize(objective, initial, jac=True, method='L-BFGS-B', bounds=[(-1.5,1.5)]*15,
                      options={'maxiter':45})
    return result.x, dict(initial_loss=objective(initial)[0], trained_loss=float(result.fun),
                          training_examples=len(examples), optimizer_iterations=int(result.nit))


class RapidPolicy:
    """Fit local dynamics from innovations and update actual policy weights online."""
    def __init__(self, case, state, weights, adapt):
        self.observer = DelayedObserver(case,state)
        self.mass = MassEstimate(case['p'].g,case['p'].m)
        self.nominal = case['p'].m
        self.weights = np.asarray(weights).copy()
        self.prior = self.weights.copy()
        self.rollout = policy_rollout()
        self.adapt = adapt
        self.bias = np.zeros(3)
        self.effectiveness = 1.
        self.updates = 0
        self.diagnostics = {}

    def command(self,x,target,baseline,issued,proxy,t):
        innovation = self.observer.observe(x,issued,t)
        self.mass.observe(proxy,x[5])
        estimate = self.mass.mass(self.nominal)
        chain = self.observer.chain
        residual = -innovation[[3,4,2]]
        regressor = -32.*chain.gimbal.delta[::-1]
        residual[:2] -= (self.effectiveness-1.)*regressor
        if t:
            self.effectiveness = float(np.clip(self.effectiveness+.002*(regressor@(residual[:2]-self.bias[:2]))/
                                               (1.+regressor@regressor), .65, 1.35))
        self.bias += .045*(np.clip(residual,[-5.,-5.,-2.],[5.,5.,2.])-self.bias)
        qw,qx,qy,qz = x[6:10]
        state = np.r_[2.*(qw*qx-qy*qz),2.*(qw*qy+qx*qz),x[2]-target['position'][2],
                      x[10:12],x[5]-target['velocity'][2],chain.gimbal.delta,
                      chain.motor.T-estimate*self.observer.p.g]
        context = np.array([estimate/self.nominal,self.effectiveness,0.])
        if self.adapt and round(t/DT)%20 == 0 and t >= .4:
            _, derivative = self.rollout(self.weights,state,context,self.bias)
            direction = np.asarray(derivative).ravel()
            change = -.18*(direction+.25*(self.weights-self.prior))
            self.weights = np.clip(self.weights+np.clip(change,-.03,.03), self.prior-.45,self.prior+.45)
            self.updates += 1
        matrix = self.weights.reshape(3,5)
        ring_features = np.r_[state[:2]/.10,state[3:5],1.]
        vertical = np.array([state[2]/.20,state[5]/.6,self.bias[2]/1.8,context[0]-1.,1.])
        output = baseline+np.r_[.035*np.tanh(matrix[:2]@ring_features),
                                  1.4*np.tanh(matrix[2]@vertical),0.]
        self.diagnostics = dict(adaptive_updates=self.updates,estimated_mass_kg=estimate)
        return output
