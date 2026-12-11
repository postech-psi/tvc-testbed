"""Offline actuator-aware constrained linear attitude MPC.

This is not nonlinear MPC, a recursive-feasibility guarantee, or a flight-rate
implementation. The only state information is attitude/gyro and a causal
past-command actuator observer. A declared reference schedule is optional;
future measured states, external impulses and actual rings are never accepted.
"""
from __future__ import annotations

from collections import deque
import copy
import math
import time

import numpy as np
import osqp
from scipy import sparse
from scipy.linalg import expm

from tvc_control.control.mathx import attitude_error,euler_to_quat
from tvc_control.control.allocation import allocated_body_moment,motor_setpoint,roll_limits
from studies.attitude_learning.flight_domain.controllers import RateESO,ring_effectiveness
from studies.attitude_learning.flight_domain.actuator_integration import RecordingObserver

KINDS=('mpc_nominal','mpc_offset')
DEFAULTS=dict(effort_weight=.05,prediction_dt_s=.01,solve_period_s=.02,
    horizon_s=.60,dob_bandwidth_hz=.5,transfer_s=.20,voltage_model=True)


def configurations():
    return [dict(id=f'{kind}_r{weight:g}',kind=kind,config=dict(effort_weight=weight))
            for kind in KINDS for weight in (.01,.05,.20)]


def continuous_model(params,inertia,thrust,torque=0.):
    """States [local tilt2, body rate2, inner/outer rings2, ring rates2]."""
    wn=2*np.pi*np.asarray(params.delta_natural_hz)
    damping=2*np.asarray(params.delta_damping)*wn
    spring=np.diag(wn**2);damp=np.diag(damping)
    j_inner,j_outer=params.delta_reaction_inertia
    reaction=np.linalg.solve(inertia,np.array(((0.,-j_outer),(-j_inner,0.),(0.,0.))))[:2]
    G=ring_effectiveness(params,np.zeros(2),thrust,torque)
    A=np.zeros((8,8));B=np.zeros((8,2));E=np.zeros((8,2))
    A[:2,2:4]=np.eye(2)
    A[2:4,4:6]=G-reaction@spring;A[2:4,6:8]=-reaction@damp
    A[4:6,6:8]=np.eye(2);A[6:8,4:6]=-spring;A[6:8,6:8]=-damp
    B[2:4]=reaction@spring;B[6:8]=spring;E[2:4]=np.eye(2)
    return A,B,E,G


def zoh(A,B,dt):
    n,m=B.shape;block=np.zeros((n+m,n+m));block[:n,:n]=A;block[:n,n:]=B
    discrete=expm(block*dt)
    return discrete[:n,:n],discrete[:n,n:]


def delay_model(A,B,E,dt,delay):
    """Exact fractional-delay ZOH; queue stores oldest to newest past input.

    At 43 ms delay and 10 ms grid, the first 3 ms uses u[k-5] and
    the remaining 7 ms uses u[k-4]. The queue is populated from commands.
    """
    if dt<=0 or delay<dt:raise ValueError('This fixed model requires delay >= prediction dt')
    whole=int(math.floor(delay/dt+1e-12));fraction=delay-whole*dt
    if fraction<1e-12:fraction=0.
    queue=whole+(fraction>0)
    Ad,Ball=zoh(A,np.c_[B,E],dt);Ed=Ball[:,2:]
    n=len(A);total=n+2*queue
    augmented=np.zeros((total,total));inputs=np.zeros((total,2));disturbance=np.zeros((total,2))
    augmented[:n,:n]=Ad;disturbance[:n]=Ed
    if fraction:
        Anew,Bnew=zoh(A,B,dt-fraction)
        _,Bold=zoh(A,B,fraction)
        augmented[:n,n:n+2]=Anew@Bold
        augmented[:n,n+2:n+4]=Bnew
    else:augmented[:n,n:n+2]=Ball[:,:2]
    if queue>1:augmented[n:-2,n+2:]=np.eye(2*(queue-1))
    inputs[-2:]=np.eye(2)
    return augmented,inputs,disturbance,int(queue)


def prediction_matrices(A,B,steps,move_block=2):
    """Condense linear dynamics with a constant command over each move block."""
    n=len(A);moves=math.ceil(steps/move_block)
    F=np.empty((steps,n,n));G=np.zeros((steps,n,2*moves));D=np.empty((steps,n,n))
    state=np.eye(n);input_map=np.zeros((n,2*moves));affine=np.zeros((n,n))
    for k in range(steps):
        state=A@state;input_map=A@input_map;affine=A@affine+np.eye(n)
        input_map[:,2*(k//move_block):2*(k//move_block)+2]+=B
        F[k]=state;G[k]=input_map;D[k]=affine
    return F,G,D


class AttitudeMPC:
    def __init__(self,attitude,kind,config=None,warmup_s=.5):
        if kind not in KINDS:raise ValueError(kind)
        unknown=set(config or {})-set(DEFAULTS)
        if unknown:raise ValueError(f'Unknown MPC configuration: {unknown}')
        self.config=dict(DEFAULTS,**(config or {}));self.kind=kind
        if any(not np.isfinite(self.config[k]) or self.config[k]<=0 for k in DEFAULTS if k!='voltage_model'):
            raise ValueError('Positive finite MPC configuration required')
        self.inner=copy.deepcopy(attitude);self.p=self.inner.p
        self.observer=RecordingObserver(self.p,voltage_model=self.config['voltage_model'])
        self.eso=RateESO(self.config['dob_bandwidth_hz'])
        self.warmup_s=float(warmup_s);self.time=0.;self.voltage=None;self.thrust=0.
        self.provider=None;self._active=False;self._next_solve=0.;self._handoff_start=None
        self._history=deque([(-math.inf,np.asarray(self.inner.last_alloc.delta_cmd))])
        self._previous=copy.deepcopy(self.inner.last_alloc);self._last_command=np.asarray(self.inner.last_alloc.delta_cmd)
        self._solution=None;self._diagnostics={};self.failures=0;self.solves=0
        self.compute_latency_s=0.
        self._pending_command=None

    def __getattr__(self,name):
        inner=self.__dict__.get('inner')
        if inner is None:raise AttributeError(name)
        return getattr(inner,name)

    @property
    def diagnostics(self):return copy.deepcopy(self._diagnostics)

    def set_context(self,*,thrust=None,voltage=None,dt=None,reference=None):
        if thrust is not None:self.thrust=float(thrust)
        self.voltage=voltage

    def set_reference_provider(self,provider):
        if provider is not None and not callable(provider):raise ValueError('Reference provider must be callable')
        self.provider=provider

    def _past_command(self,when):
        for t,command in reversed(self._history):
            if t<=when+1e-10:return command
        return self._history[0][1]

    def _references(self,q,current,steps,dt,roll):
        result=[]
        for k in range(steps):
            reference=current if self.provider is None else np.asarray(self.provider(self.time+(k+1)*dt),dtype=float)
            if np.asarray(reference).shape!=(2,) or not np.isfinite(reference).all():
                raise ValueError('Planned reference must be two finite angles')
            result.append(attitude_error(q,euler_to_quat(*reference,roll))[:2])
        return np.asarray(result)

    def prediction_residual(self, state, diagnostic):
        """Optional local residual and Jacobian in predicted state coordinates."""
        return np.zeros(2), np.zeros((2,len(state)))

    def solve(self,q,omega,reference,roll,diagnostic):
        started=time.perf_counter();cfg=self.config;dt=cfg['prediction_dt_s']
        steps=round(cfg['horizon_s']/dt);block=round(cfg['solve_period_s']/dt)
        if steps<2 or block<1 or abs(block*dt-cfg['solve_period_s'])>1e-10:raise ValueError('Invalid MPC grid')
        thrust=max(float(diagnostic['estimated_thrust']),1e-3);torque=float(diagnostic['estimated_torque'])
        Ac,Bc,Ec,effectiveness=continuous_model(self.p,self.observer.inertia,thrust,torque)
        A,B,E,queue=delay_model(Ac,Bc,Ec,dt,self.observer.delay+self.p.gimbal_deadtime_s)
        cg=np.cross((self.p.dx,self.p.dy,0.),(0.,0.,thrust))
        drift=np.linalg.solve(self.observer.inertia,cg+np.array((0.,0.,torque))
                              -np.cross(omega,self.observer.inertia@omega))[:2]
        if self.kind=='mpc_offset':drift=drift+self.eso.disturbance
        state=np.r_[np.zeros(2),np.asarray(omega)[:2],diagnostic['estimated_rings'],diagnostic['estimated_ring_rates'],
                    np.concatenate([self._past_command(self.time-(queue-j)*dt) for j in range(queue)])]
        residual,jacobian=self.prediction_residual(state,diagnostic)
        trim_unbounded=np.linalg.solve(effectiveness,-(drift+residual))
        trim=np.clip(trim_unbounded,self.p.delta_min,self.p.delta_max)
        A=A+E@jacobian
        drift=drift+residual-jacobian@state
        F,G,D=prediction_matrices(A,B,steps,block);n=len(A);moves=G.shape[-1]//2
        free=np.einsum('kij,j->ki',F,state)+np.einsum('kij,j->ki',D,E@drift)
        target=np.tile(np.r_[np.zeros(4),trim,np.zeros(2),np.tile(trim,queue)],(steps,1))
        target[:,:2]=self._references(q,np.asarray(reference),steps,dt,roll)
        scale=math.radians(7.)
        weights=np.r_[np.full(2,1/math.radians(5.)**2),np.full(2,.1),
            np.full(2,.01/scale**2),.005/np.square(self.p.delta_rate_max),np.zeros(2*queue)]
        W=np.tile(weights,(steps,1));W[-1]*=10.
        flat=G.reshape(steps*n,-1);w=W.ravel();error=(free-target).ravel()
        R=cfg['effort_weight']/scale**2
        hessian=flat.T@(w[:,None]*flat)+R*np.eye(2*moves)
        gradient=flat.T@(w*error)-R*np.tile(trim,moves)
        difference=np.eye(2*moves)
        for k in range(1,moves):difference[2*k:2*k+2,2*k-2:2*k]=-np.eye(2)
        offset=np.r_[self._last_command,np.zeros(2*moves-2)]
        slew=.02/scale**2
        hessian+=slew*difference.T@difference;gradient-=slew*difference.T@offset
        constrained=G[:,4:8,:].reshape(steps*4,-1)
        predicted_free=free[:,4:8].ravel()
        lower=np.r_[np.tile(self.p.delta_min,moves),
                    np.tile(np.r_[self.p.delta_min,-np.asarray(self.p.delta_rate_max)],steps)-predicted_free]
        upper=np.r_[np.tile(self.p.delta_max,moves),
                    np.tile(np.r_[self.p.delta_max,self.p.delta_rate_max],steps)-predicted_free]
        # Continuity belongs INSIDE the constrained optimization. At the first
        # solve the first move equals the previous command; over the declared
        # handoff interval the first-move allowance grows to the full travel.
        # This temporary software constraint is not a measured servo limit.
        if self._handoff_start is None:self._handoff_start=self.time
        fraction=min(1.,max(0.,(self.time-self._handoff_start)/cfg['transfer_s']))
        allowance=(np.asarray(self.p.delta_max)-np.asarray(self.p.delta_min))*fraction
        lower[:2]=np.maximum(lower[:2],self._last_command-allowance)
        upper[:2]=np.minimum(upper[:2],self._last_command+allowance)
        constraints=np.vstack((np.eye(2*moves),constrained))
        solver=osqp.OSQP()
        solver.setup(P=sparse.csc_matrix(2*(.5*(hessian+hessian.T)+1e-9*np.eye(2*moves))),
            q=2*gradient,A=sparse.csc_matrix(constraints),l=lower,u=upper,
            verbose=False,eps_abs=1e-5,eps_rel=1e-4,max_iter=1500,polishing=False,
            adaptive_rho_interval=50)
        if self._solution is not None and len(self._solution)==2*moves:
            solver.warm_start(x=np.r_[self._solution[2:],self._solution[-2:]])
        answer=solver.solve(raise_error=False);self.solves+=1
        residual=math.inf
        if answer.x is not None and np.isfinite(answer.x).all():
            values=constraints@answer.x
            residual=float(max(0.,np.max(lower-values),np.max(values-upper)))
        success=answer.info.status_val in (1,2) and residual<2e-4
        self._diagnostics.update(mpc_solve_status=answer.info.status,mpc_constraint_residual=residual,
            mpc_solve_ms=(time.perf_counter()-started)*1000,mpc_solve_count=self.solves,
            mpc_equilibrium_ring_rad=trim,mpc_equilibrium_feasible=bool(np.all(np.abs(trim-trim_unbounded)<1e-10)),
            mpc_equilibrium_residual_rad_s2=effectiveness@trim+drift,
            mpc_handoff_fraction=fraction,
            mpc_reference_preview=self.provider is not None,mpc_delay_s=self.observer.delay+self.p.gimbal_deadtime_s,
            mpc_effective_thrust_N=thrust,mpc_offset_acceleration=self.eso.disturbance.copy() if self.kind=='mpc_offset' else np.zeros(2))
        if success:
            self._solution=answer.x.copy()
            return np.clip(answer.x[:2],self.p.delta_min,self.p.delta_max)
        self.failures+=1
        return None

    def update(self,q,omega,pitch_des,yaw_des,T_des,dt,roll_des=0.,roll_hold=True,
               hold_integrators=False,tilt_offset=(0.,0.)):
        diagnostic=self.observer.observe(q,omega,dt,self._previous,thrust=T_des,voltage=self.voltage)
        self.eso.update(omega,diagnostic['interval_nominal_acceleration'],dt)
        warming=self.time<self.warmup_s-1e-12;first=not warming and not self._active
        # PID is only the exact startup and axial-channel computation. Its
        # lateral integral is never added to the MPC decision after engagement.
        baseline=self.inner.update(q,omega,pitch_des,yaw_des,T_des,dt,roll_des,roll_hold,
                                   hold_integrators or self._active,tilt_offset)
        self._diagnostics.update(first_active_sample=first,startup_prefix_active=warming,
            mpc_solve_status=self._diagnostics.get('mpc_solve_status','startup'),mpc_solve_ms=0.,
            mpc_solve_attempted=False)
        if warming or first:
            command=np.asarray(baseline)
            if first:self._active=True;self._next_solve=self.time+dt
        else:
            command=self._last_command.copy()
            if self._pending_command is not None and self.time>=self._pending_command[0]-1e-10:
                _,command=self._pending_command
                self._pending_command=None
            if self._pending_command is None and self.time>=self._next_solve-1e-10:
                self._diagnostics['mpc_solve_attempted']=True
                try:optimal=self.solve(q,np.asarray(omega),np.array((pitch_des,yaw_des))+tilt_offset,roll_des,diagnostic)
                except (ValueError,np.linalg.LinAlgError,osqp.OSQPException) as error:
                    self.failures+=1;optimal=None
                    self._diagnostics.update(mpc_solve_status=f'exception: {type(error).__name__}: {error}')
                self._next_solve=self.time+self.config['solve_period_s']
                if self.compute_latency_s:
                    ready=self.time+self.compute_latency_s
                    self._pending_command=(ready,command if optimal is None else optimal)
                if optimal is not None:
                    if not self.compute_latency_s:command=optimal
            allocation=self.inner.last_alloc
            lo,hi=roll_limits(allocation.T_cmd,self.p)
            wanted=allocation.requested_moment[2]/max(math.cos(command[0])*math.cos(command[1]),1e-6)
            allocation.tau_p=float(np.clip(wanted,lo,hi));allocation.roll_saturated=bool(wanted<lo or wanted>hi)
            allocation.u_a,allocation.u_b,allocation.T1,allocation.T2=motor_setpoint(allocation.T_cmd,allocation.tau_p,self.p)
            allocation.delta_cmd=tuple(command)
            allocation.gimbal_saturated=bool(np.any(command<=np.asarray(self.p.delta_min)+1e-8)
                                              or np.any(command>=np.asarray(self.p.delta_max)-1e-8))
            achieved=allocated_body_moment(command,allocation.T_cmd,allocation.tau_p,self.p)
            allocation.requested_moment=achieved;allocation.achieved_moment=achieved
        self._last_command=command.copy();self._previous=copy.deepcopy(self.inner.last_alloc)
        self._history.append((self.time,command.copy()))
        while len(self._history)>100:self._history.popleft()
        self._diagnostics.update(mpc_solver_failures=self.failures,mpc_total_solves=self.solves,
            mpc_lateral_pid_integral_used=False)
        self.time+=dt
        return tuple(command)


def make_controller(attitude,kind='mpc_nominal',config=None,*,warmup_s=.5):
    return AttitudeMPC(attitude,kind,config,warmup_s)
