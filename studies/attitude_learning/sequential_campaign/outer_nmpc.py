"""Nonlinear outer-loop MPC with matched fixed/adaptive mass and force models."""
import casadi as ca
import numpy as np

from .advanced_models import DelayedObserver
from .benchmark import DT
from .mass_loss import MassEstimate


class OuterNMPC:
    """Optimize bounded acceleration corrections around the archived outer loops."""
    def __init__(self, case, state, adapt):
        self.observer = DelayedObserver(case,state)
        self.nominal_mass = case['p'].m
        self.gravity = case['p'].g
        self.thrust_max = case['spec']['thrust_max']
        self.estimator = MassEstimate(self.gravity,self.nominal_mass)
        self.adapt = adapt
        self.disturbance = np.zeros(3)
        self.delta = np.zeros(3)
        self.pending = self.plan = None
        self.next_solve = 0.
        self.last_speed = state[3:6].copy()
        self.acceleration = np.zeros(3)
        self.diagnostics = dict(solves=0,failures=0,adaptive_updates=0)
        self.solver, self.count = self.build()

    def build(self):
        count = 9
        step = .10
        initial = ca.SX.sym('initial',9)
        z = initial
        target = ca.SX.sym('target',9)
        theta = ca.SX.sym('parameters',4)
        correction = ca.SX.sym('correction',3,count)
        cost = 0.
        constraint = []
        previous = ca.SX.zeros(3)
        for i in range(count):
            desired = target[:3]+(i*step)*target[3:6]+.5*(i*step)**2*target[6:9]
            velocity = target[3:6]+(i*step)*target[6:9]
            v_error = velocity-z[3:6]
            position_error = desired-z[:3]
            acceleration = target[6:9]+ca.DM([.45,.45,1.2])*position_error+ca.DM([.75,.75,1.1])*v_error
            acceleration += correction[:,i]
            tilt = acceleration[:2]/self.gravity
            nominal = self.nominal_mass*(self.gravity+acceleration[2])
            delivered = nominal / theta[0]
            acceleration = ca.vertcat(delivered*ca.sin(tilt),delivered*ca.cos(tilt[0])*ca.cos(tilt[1])-self.gravity)
            dynamic = z[6:9]+.38*(acceleration-z[6:9])
            z = ca.vertcat(z[:3]+step*z[3:6]+.5*step**2*(dynamic+theta[1:]),
                           z[3:6]+step*(dynamic+theta[1:]),dynamic)
            constraint.append(nominal)
            cost += ca.dot(ca.DM([8.,8.,16.])*position_error,position_error)
            cost += ca.dot(ca.DM([2.,2.,4.])*v_error,v_error)
            cost += .85*ca.sumsqr(correction[:,i])+.25*ca.sumsqr(correction[:,i]-previous)
            previous = correction[:,i]
        problem = dict(x=ca.vec(correction),p=ca.vertcat(initial,target,theta),f=cost,g=ca.vertcat(*constraint))
        solver = ca.nlpsol('outer_nmpc','ipopt',problem,{'print_time':False,'ipopt.print_level':0,
            'ipopt.sb':'yes','ipopt.max_iter':26,'ipopt.tol':1e-4,'error_on_fail':False})
        return solver,count

    def reference(self,x,target,issued,proxy,t,estimate):
        innovation = self.observer.observe(x,issued,t)
        self.acceleration += .08*((x[3:6]-self.last_speed)/DT-self.acceleration)
        self.last_speed = x[3:6].copy()
        self.estimator.observe(proxy,x[5])
        if self.adapt and t >= .35:
            estimate = self.estimator.mass(self.nominal_mass)
            innovation[2] -= proxy*(1./self.nominal_mass-1./estimate)
            self.disturbance += .022*(np.clip(-innovation[:3],-.9,.9)-self.disturbance)
            self.diagnostics['adaptive_updates'] += 1
        if self.pending is not None and t >= self.pending[0]-1e-9:
            self.delta = self.pending[1]
            self.pending = None
        if t >= self.next_solve-1e-9:
            acceleration = np.clip(self.acceleration-self.disturbance,-1.5,1.5)
            state = np.r_[x[:6],acceleration]
            reference = np.r_[target['position'],target['velocity'],target['acceleration']]
            params = np.r_[state,reference,estimate/self.nominal_mass,self.disturbance]
            bounds = np.tile([.55,.55,.8],self.count)
            initial = np.zeros(len(bounds)) if self.plan is None else np.r_[self.plan[3:],self.plan[-3:]]
            result = self.solver(x0=initial,p=params,lbx=-bounds,ubx=bounds,lbg=0.,ubg=self.thrust_max)
            info = self.solver.stats()
            self.diagnostics['solves'] += 1
            if info['success']:
                self.plan = np.asarray(result['x']).ravel()
                self.pending = (t+.02,self.plan[:3])
            else:
                self.diagnostics['failures'] += 1
                self.pending = (t+.02,np.zeros(3))
            self.next_solve = t+.10
        self.diagnostics['estimated_mass_kg'] = estimate
        return dict(target,acceleration=target['acceleration']+self.delta),estimate
