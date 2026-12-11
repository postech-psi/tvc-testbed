"""Linsen 2022 direct-actuator NMPC, isolated numerical reproduction.

Independent Python implementation of the published formulation, with the
15-state servo-command integrators confirmed in the accessible source copy.
See LINSEN_FIDELITY.md for solver, weighting and source-revision differences.
No ROS or production-controller imports occur in this module.
"""
from __future__ import annotations

import time
import numpy as np
import casadi as ca
from scipy.linalg import solve_continuous_are
from scipy.optimize import least_squares

from .common import rigid_rhs, motor_map, rotation


def cgl(degree=6):
    """Increasing CGL nodes on [0,1], differentiation and integral weights."""
    n = int(degree)
    nodes = .5*(1.-np.cos(np.arange(n+1)*np.pi/n))
    bary = (-1.)**np.arange(n+1)
    bary[[0, -1]] *= .5
    D = np.zeros((n+1, n+1))
    for i in range(n+1):
        for j in range(n+1):
            if i != j:
                D[i, j] = bary[j]/bary[i]/(nodes[i]-nodes[j])
        D[i, i] = -D[i].sum()
    # Exact integrals of the cardinal polynomials. Degree6 is well conditioned.
    powers = np.arange(n+1)
    weights = np.linalg.solve(nodes[None, :]**powers[:, None], 1./(powers+1.))
    return nodes, D, weights


def _numeric_map(a, b, spec):
    return np.asarray(motor_map(a, b, spec), dtype=float).reshape(2)


def inverse_motors(thrust, torque, spec, initial=None):
    """Nominal measured surface inversion; no physical rotor feedback."""
    initial = np.array([.75, .75]) if initial is None else np.asarray(initial)
    lo, hi = float(spec['motor_min']), float(spec['motor_max'])
    scale = np.array([1., 25.])
    result = least_squares(lambda v: (_numeric_map(*v, spec)-[thrust, torque])*scale,
                           np.clip(initial, lo+1e-7, hi-1e-7), bounds=(lo, hi),
                           xtol=1e-10, ftol=1e-10, gtol=1e-10, max_nfev=50)
    return result.x


def tracking_error(x, ref):
    """Eq12; the quaternion is not componentwise subtracted from identity."""
    qw, qx, qy, qz = (x[i] for i in range(6, 10))
    return ca.vertcat(x[:6]-ref[:6], qw*qx-qy*qz, qw*qy+qx*qz, x[10:13])


class LinsenEKF:
    """Continuous model/discrete observation EKF for paper Eq16-17.

    State=[p,v,q,w,alphaT,alphaTau,FextENU,MextENU]. The full observed
    state is the existing estimator's output, not raw IMU or actuator truth.
    Force states are Newtons (as the source model), moment states N m.
    """
    def __init__(self, spec, config=None):
        self.spec = spec
        self.config = config or {}
        z, u = ca.SX.sym('z', 21), ca.SX.sym('u', 4)
        rhs = ca.vertcat(rigid_rhs(z[:13], u, spec, force=z[15:18],
                                  moment=rotation(z[6:10]).T@z[18:21], thrust_scale=z[13],
                                  torque_scale=z[14]), ca.SX.zeros(8))
        self.f = ca.Function('linsen_observer_f', [z, u], [rhs])
        self.jac = ca.Function('linsen_observer_a', [z, u], [ca.jacobian(rhs, z)])
        # Explicit design choices; paper gives no numerical covariance values.
        self.R = np.diag(np.array([.025]*3+[.04]*3+[.001]*4+[.015]*3)**2)
        self.Q = np.diag(np.array([.002]*3+[.015]*3+[.0005]*4+[.03]*3+
                                 [.002, .002]+[.06]*3+[.003]*3)**2)
        self.H = np.eye(21)[:13]
        self.z = None
        self.updates = 0

    def reset(self, x):
        self.z = np.r_[np.asarray(x, dtype=float), 1., 1., np.zeros(6)]
        self.P = np.diag(np.array([.025]*3+[.04]*3+[.002]*4+[.025]*3+
                                 [.03, .1]+[.15]*3+[.012]*3)**2)
        self.updates = 0

    @property
    def parameters(self):
        return np.r_[1., 1., np.zeros(6)] if self.z is None else self.z[13:].copy()

    def observe(self, x_prev, x, previous_u, dt):
        if self.z is None:
            self.reset(x_prev)
        h = float(dt)
        if not 0 < h <= .15:
            return self.parameters
        u = np.asarray(previous_u, dtype=float)
        old = self.z.copy()
        def fun(state):
            return np.asarray(self.f(state, u)).ravel()
        k1 = fun(old); k2 = fun(old+.5*h*k1)
        k3 = fun(old+.5*h*k2); k4 = fun(old+h*k3)
        predicted = old+h*(k1+2*k2+2*k3+k4)/6.
        a = np.asarray(self.jac(old, u))
        phi = np.eye(21)+h*a+.5*h*h*(a@a)
        covariance = phi@self.P@phi.T+h*self.Q
        observed = np.asarray(x, dtype=float).copy()
        if observed[6:10]@predicted[6:10] < 0:
            observed[6:10] *= -1.
        innovation = observed-predicted[:13]
        gain = np.linalg.solve(covariance[:13, :13]+self.R, covariance[:13, :]).T
        self.z = predicted+gain@innovation
        correction = np.eye(21)-gain@self.H
        self.P = correction@covariance@correction.T+gain@self.R@gain.T
        self.P = .5*(self.P+self.P.T)
        self.z[6:10] /= max(np.linalg.norm(self.z[6:10]), 1e-12)
        # Projection prevents a poorly identifiable scale/constant-force pair
        # from becoming unphysical. These bounds are explicitly study choices.
        self.z[13:15] = np.clip(self.z[13:15], [.65, .35], [1.35, 1.65])
        self.z[15:18] = np.clip(self.z[15:18], -2., 2.)
        self.z[18:21] = np.clip(self.z[18:21], -.15, .15)
        self.updates += 1
        return self.parameters


class LinsenController:
    """Degree6 one-segment CGL direct-actuator NMPC with 2 s horizon.

    Public command is [inner rad, outer rad, nominal thrust N, axial torque
    N m]. Internally controls are [angle rates, mean motor, motor difference].
    The coupled measured motor surface and individual motor limits replace
    the paper prototype's separate average-thrust/difference-torque fits.
    """
    def __init__(self, spec, config=None):
        self.spec = spec
        self.config = config = dict(config or {})
        self.period = float(config.get('period', .02))
        self.horizon = float(config.get('horizon', 2.))
        self.nodes, self.D, self.weights = cgl(int(config.get('degree', 6)))
        self.n = len(self.nodes)
        self.observer = LinsenEKF(spec, config)
        self.observer_enabled = bool(config.get('observer', True))
        self.hover_motors = inverse_motors(spec['mass']*spec['gravity'], 0., spec)
        self.hover_md = np.array([self.hover_motors.mean(), np.diff(self.hover_motors)[0]*-1.])
        self.Q = np.array(config.get('Q', [20.,20.,2.,1.,1.,1.,100.,100.,1e-4,1e-4,1.]))
        self.Q[:6] *= float(config.get('position_scale', 1.))
        self.Q[6:8] *= float(config.get('attitude_scale', 1.))
        self.Q[8:10] *= float(config.get('rate_scale', 1.))
        # Original command percent units retained despite normalized variables.
        self.R = np.array(config.get('R', [.01,.01,.005,.001]))
        self.R *= float(config.get('effort_scale', 1.))
        self._build()
        self.previous = np.r_[0., 0., spec['mass']*spec['gravity'], 0.]
        self.elapsed = 0.
        self.force_solve = True
        self.last_solution = None
        self.diagnostics = {}
        self.solves = self.failures = 0

    def _physical(self, z, w):
        a, b = w[2]+.5*w[3], w[2]-.5*w[3]
        thrust, torque = motor_map(a, b, self.spec)
        return ca.vertcat(z[13:15], thrust, torque)

    def _terminal(self):
        # Paper removes quaternion scalar and uncontrolled axial angle.
        x, v = ca.SX.sym('tx', 13), ca.SX.sym('tu', 4)
        rhs = rigid_rhs(x, v, self.spec)
        jac = ca.Function('terminal_lin', [x, v], [ca.jacobian(rhs, x), ca.jacobian(rhs, v)])
        x0 = np.r_[np.zeros(6), 1., np.zeros(6)]
        u0 = np.r_[0.,0.,self.spec['mass']*self.spec['gravity'],0.]
        aa, bb = (np.asarray(t) for t in jac(x0, u0))
        keep = [0,1,2,3,4,5,7,8,10,11,12]
        a, b = aa[np.ix_(keep,keep)], bb[keep]
        # Transform physical thrust/torque increments into paper motor percent.
        m = ca.SX.sym('tm',2)
        ft = ca.vertcat(*motor_map(m[0]+m[1]/2.,m[0]-m[1]/2.,self.spec))
        jf = ca.Function('motor_jac',[m],[ca.jacobian(ft,m)])
        inv = np.linalg.inv(np.asarray(jf(self.hover_md)))
        transform = np.zeros((4,4)); transform[:2,:2] = np.eye(2)
        transform[2:,2:] = 100.*inv
        r = transform.T@np.diag(self.R)@transform
        return solve_continuous_are(a,b,np.diag(self.Q),r)

    def _build(self):
        n, s = self.n, self.spec
        self.terminal = self._terminal()
        # Normalized numerical variables, physical dynamics and physical cost.
        self.sx = np.r_[np.ones(3)*2.,np.ones(3),np.ones(4),np.ones(3),
                        np.maximum(np.abs(s['gimbal_min']),np.abs(s['gimbal_max']))]
        self.su = np.r_[s['gimbal_rate'], 1., .4]
        Z, W = ca.SX.sym('Z',15,n), ca.SX.sym('W',4,n)
        initial = ca.SX.sym('initial',13)
        ref = ca.SX.sym('ref',13,n)
        pars = ca.SX.sym('pars',8)
        previous = ca.SX.sym('previous',2)
        step = ca.SX.sym('step')
        z = ca.diag(ca.DM(self.sx))@Z
        w = ca.diag(ca.DM(self.su))@W
        cost, cons, lows, highs = 0., [], [], []
        def add(expr,lo,hi):
            cons.append(ca.vec(expr)); size=int(expr.numel())
            lows.extend(np.broadcast_to(lo,(size,)).tolist())
            highs.extend(np.broadcast_to(hi,(size,)).tolist())
        add(Z[:13,0]-initial/self.sx[:13],0.,0.)
        add((z[13:15,0]-previous)/(ca.DM(s['gimbal_rate'])*step),-1.,1.)
        for k in range(n):
            physical = self._physical(z[:,k],w[:,k])
            dx = rigid_rhs(z[:13,k],physical,s,force=pars[2:5],moment=rotation(z[6:10,k]).T@pars[5:8],
                           thrust_scale=pars[0],torque_scale=pars[1])
            dz = ca.vertcat(dx,w[:2,k])
            add(Z@ca.DM(self.D[k,:])-self.horizon*dz/ca.DM(self.sx),0.,0.)
            add(w[2,k]+.5*w[3,k],s['motor_min'],s['motor_max'])
            add(w[2,k]-.5*w[3,k],s['motor_min'],s['motor_max'])
            add(physical[2],s['thrust_min'],s['thrust_max'])
            add(physical[3],-s['torque_max'],s['torque_max'])
            e = tracking_error(z[:13,k],ref[:,k])
            ue = ca.vertcat(z[13:15,k],100.*(w[2:4,k]-self.hover_md))
            cost += self.horizon*self.weights[k]*(ca.dot(e,ca.DM(self.Q)*e)+
                                                 ca.dot(ue,ca.DM(self.R)*ue))
        e = tracking_error(z[:13,-1],ref[:,-1])
        cost += ca.mtimes([e.T,ca.DM(self.terminal),e])
        decision = ca.vertcat(ca.vec(Z),ca.vec(W))
        param = ca.vertcat(initial,ca.vec(ref),pars,previous,step)
        g = ca.vertcat(*cons)
        self.solver = ca.nlpsol('linsen_nmpc','ipopt',dict(x=decision,p=param,f=cost,g=g),
            {'print_time':False,'ipopt.print_level':0,'ipopt.sb':'yes',
             'ipopt.max_iter':int(self.config.get('max_iter',120)),
             'ipopt.tol':1e-6,'ipopt.acceptable_tol':1e-4,
             'ipopt.warm_start_init_point':'yes','ipopt.bound_relax_factor':1e-9,
             'error_on_fail':False})
        self.constraint_fun = ca.Function('linsen_constraints',[decision,param],[g])
        self.lbg,self.ubg = np.asarray(lows),np.asarray(highs)
        lx,ux = np.full((15,n),-np.inf),np.full((15,n),np.inf)
        lx[2] = 0.
        lx[13:15] = np.asarray(s['gimbal_min'])[:,None]/self.sx[13:15,None]
        ux[13:15] = np.asarray(s['gimbal_max'])[:,None]/self.sx[13:15,None]
        lu,uu = np.full((4,n),-np.inf),np.full((4,n),np.inf)
        lu[:2] = -1.; uu[:2] = 1.
        lu[2] = s['motor_min']; uu[2] = s['motor_max']
        # Individual motor bounds are coupled; no artificial extra difference cap.
        lu[3] = -(s['motor_max']-s['motor_min'])/.4
        uu[3] = -lu[3]
        self.lbx=np.r_[lx.ravel(order='F'),lu.ravel(order='F')]
        self.ubx=np.r_[ux.ravel(order='F'),uu.ravel(order='F')]

    def reset(self,x,u_previous):
        self.previous = np.asarray(u_previous,dtype=float).copy()
        self.observer.reset(x)
        self.elapsed = 0.
        self.force_solve = True
        self.last_solution = None
        self.solves = self.failures = 0

    def observe(self,x_prev,x,previous_u,dt):
        return self.observer.observe(x_prev,x,previous_u,dt)

    def set_previous(self,u):
        """Synchronize a measured/applied command without resetting the EKF."""
        self.previous = np.asarray(u,dtype=float).copy()

    def _initial_guess(self,x):
        if self.last_solution is not None:
            return self.last_solution.copy()
        z = np.tile(np.r_[x,self.previous[:2]][:,None],(1,self.n))
        # Static initialization; no measured future trajectory enters.
        w = np.tile(np.r_[0.,0.,self.hover_md][:,None],(1,self.n))
        return np.r_[(z/self.sx[:,None]).ravel(order='F'),
                     (w/self.su[:,None]).ravel(order='F')]

    def command(self,x,reference,dt):
        self.elapsed += float(dt)
        if not self.force_solve and self.elapsed+1e-9 < self.period:
            self.diagnostics = dict(self.diagnostics,solved=False,runtime_ms=0.)
            return self.previous.copy()
        step = min(max(self.elapsed,1e-4),.1)
        self.elapsed = 0.
        self.force_solve = False
        x = np.asarray(x,dtype=float).copy()
        ref = np.asarray(reference,dtype=float)
        if ref.ndim == 1:
            ref = np.tile(ref[:,None],(1,self.n))
        if ref.shape != (13,self.n):
            raise ValueError('Reference must be state13 or state13 x CGL-node-count')
        pars = self.observer.parameters if self.observer_enabled else np.r_[1.,1.,np.zeros(6)]
        parameters = np.r_[x,ref.ravel(order='F'),pars,self.previous[:2],step]
        guess = self._initial_guess(x)
        started = time.perf_counter()
        result = self.solver(x0=guess,p=parameters,lbx=self.lbx,ubx=self.ubx,
                             lbg=self.lbg,ubg=self.ubg)
        runtime = (time.perf_counter()-started)*1000.
        stats = self.solver.stats()
        solution = np.asarray(result['x']).ravel()
        constraints = np.asarray(result['g']).ravel()
        violation = max(float(np.max(np.maximum(self.lbg-constraints,0.))),
                        float(np.max(np.maximum(constraints-self.ubg,0.))),
                        float(np.max(np.maximum(self.lbx-solution,0.))),
                        float(np.max(np.maximum(solution-self.ubx,0.))))
        accepted = bool(np.all(np.isfinite(solution)) and violation < 2e-4 and
                        (stats['success'] or stats['return_status']=='Solved_To_Acceptable_Level'))
        self.solves += 1
        if accepted:
            self.last_solution = solution
            z = solution[:15*self.n].reshape((15,self.n),order='F')*self.sx[:,None]
            w = solution[15*self.n:].reshape((4,self.n),order='F')*self.su[:,None]
            ft = _numeric_map(w[2,0]+w[3,0]/2.,w[2,0]-w[3,0]/2.,self.spec)
            self.previous = np.r_[z[13:15,0],ft]
        else:
            self.failures += 1
        self.diagnostics = dict(solved=True,success=accepted,runtime_ms=runtime,
            status=stats['return_status'],iterations=int(stats['iter_count']),
            constraint_violation=violation,cost=float(result['f']),
            fallback=not accepted,solves=self.solves,failures=self.failures,
            observer_parameters=pars.tolist())
        return self.previous.copy()


class LinsenGuidance:
    """Paper Eq9 free-final-time point-mass energy guidance.

    Two degree7 CGL segments; literal spherical thrust variables; NLP rather
    than a claim of lossless convexification. This optional planner is separate
    from stationary-reference disturbance rejection and does not change a
    measured HOLD target into a new target at the origin.
    """
    def __init__(self,spec,config=None):
        self.spec=spec;self.config=c=dict(config or {})
        nodes,D,weights=cgl(7);self.nodes=np.r_[nodes*.5,.5+nodes[1:]*.5]
        x=ca.SX.sym('guide_x',6,15);u=ca.SX.sym('guide_u',3,15)
        tf=ca.SX.sym('guide_tf');eta=ca.SX.sym('guide_eta')
        initial=ca.SX.sym('guide_initial',6);target=ca.SX.sym('guide_target',3)
        cons=[];lo=[];hi=[];cost=float(c.get('terminal_slack_cost',50000.))*eta
        def add(e,a,b):
            cons.append(ca.vec(e));n=int(e.numel())
            lo.extend(np.broadcast_to(a,(n,)).tolist());hi.extend(np.broadcast_to(b,(n,)).tolist())
        add(x[:,0]-initial,0.,0.)
        add(x[2,-1]-target[2],0.,0.)
        add(x[3:,-1],0.,0.)
        add(ca.sumsqr(x[:2,-1]-target[:2])-eta,-np.inf,0.)
        for segment in range(2):
            index=np.arange(8)+segment*7
            for j,k in enumerate(index):
                thrust,phi,psi=u[0,k],u[1,k],u[2,k]
                direction=ca.vertcat(ca.sin(phi)*ca.sin(psi),-ca.cos(phi)*ca.sin(psi),ca.cos(psi))
                rhs=ca.vertcat(x[3:,k],thrust*direction/spec['mass']+ca.DM([0.,0.,-spec['gravity']]))
                add(x[:,index.tolist()]@ca.DM(D[j])-tf*.5*rhs,0.,0.)
                cost += tf*.5*weights[j]*thrust**2
        decision=ca.vertcat(ca.vec(x),ca.vec(u),tf,eta)
        params=ca.vertcat(initial,target)
        self.solver=ca.nlpsol('linsen_guidance','ipopt',dict(x=decision,p=params,f=cost,g=ca.vertcat(*cons)),
            {'print_time':False,'ipopt.print_level':0,'ipopt.sb':'yes','ipopt.max_iter':400,
             'ipopt.tol':1e-6,'ipopt.acceptable_tol':1e-4,'error_on_fail':False})
        lx=np.full((6,15),-np.inf);ux=np.full((6,15),np.inf)
        speed=float(c.get('speed',.5));lx[3:]=-speed;ux[3:]=speed
        lu=np.tile([spec['thrust_min'],-np.pi,-np.radians(float(c.get('tilt_deg',8.)))],(15,1)).T
        uu=np.tile([spec['thrust_max'],np.pi,np.radians(float(c.get('tilt_deg',8.)))],(15,1)).T
        self.lbx=np.r_[lx.ravel(order='F'),lu.ravel(order='F'),.2,0.]
        self.ubx=np.r_[ux.ravel(order='F'),uu.ravel(order='F'),float(c.get('max_time',15.)),np.inf]
        self.lbg=np.array(lo);self.ubg=np.array(hi)

    def plan(self,initial,target):
        initial=np.asarray(initial,dtype=float).reshape(6);target=np.asarray(target,dtype=float).reshape(3)
        distance=np.linalg.norm(target-initial[:3]);speed=float(self.config.get('speed',.5))
        guess_time=np.clip(2.*distance/speed+1.,.5,self.ubx[-2]-.01)
        r=self.nodes;blend=10*r**3-15*r**4+6*r**5
        derivative=(30*r**2-60*r**3+30*r**4)/guess_time
        second=(60*r-180*r**2+120*r**3)/guess_time**2
        delta=target-initial[:3]
        pos=initial[:3,None]+delta[:,None]*blend
        vel=delta[:,None]*derivative;vel[:,0]=initial[3:]
        force=self.spec['mass']*(delta[:,None]*second+np.array([[0],[0],[self.spec['gravity']]]))
        thrust=np.linalg.norm(force,axis=0)
        psi=np.arctan2(np.linalg.norm(force[:2],axis=0),force[2])
        phi=np.arctan2(force[0],-force[1])
        guess=np.r_[np.vstack([pos,vel]).ravel(order='F'),np.vstack([thrust,phi,psi]).ravel(order='F'),guess_time,1e-5]
        start=time.perf_counter()
        result=self.solver(x0=guess,p=np.r_[initial,target],lbx=self.lbx,ubx=self.ubx,lbg=self.lbg,ubg=self.ubg)
        elapsed=1000.*(time.perf_counter()-start);stats=self.solver.stats()
        z=np.asarray(result['x']).ravel();g=np.asarray(result['g']).ravel()
        violation=max(np.maximum(self.lbg-g,0.).max(),np.maximum(g-self.ubg,0.).max(),
                      np.maximum(self.lbx-z,0.).max(),np.maximum(z-self.ubx,0.).max())
        return dict(success=bool(stats['success'] and violation<2e-4),status=stats['return_status'],
            constraint_violation=float(violation),runtime_ms=elapsed,cost=float(result['f']),
            time_s=self.nodes*z[-2],final_time_s=float(z[-2]),terminal_slack_m2=float(z[-1]),
            state=z[:90].reshape((6,15),order='F'),control=z[90:135].reshape((3,15),order='F'))
