"""Research extension: command-history/voltage-aware direct nonlinear MPC.

This is not a paper reproduction. The predictor uses the archived measured
geometry/maps and nominal actuator dynamics, with latent actuators reconstructed
from issued commands. No actual actuator state or true plant wrench is read.
"""
from __future__ import annotations
from collections import deque
import json
import math
from pathlib import Path
import time

import casadi as ca
import numpy as np
import osqp
from scipy import sparse

from studies.attitude_learning.paper_reproduction.common import (
    ROOT,rotation,quat_derivative,thrust_axis,motor_map)
from studies.attitude_learning.paper_reproduction.linsen import inverse_motors


def voltage_motor_map(a,b,spec):
    """Exact cubic map plus the existing bilinear loaded-voltage hypothesis.

    The voltage slope was measured at 1850/1850 us only. Applying that slope
    over the remaining calibrated command grid is an explicitly retained
    physical-model hypothesis, not a new voltage-dependent torque calibration.
    """
    grid=json.loads((ROOT/'out/u139_model_review/propulsion/voltage_grid.json').read_text())
    aa=(np.array(grid['pwm_a_us'])-1000.)/1000.
    bb=(np.array(grid['pwm_b_us'])-1000.)/1000.
    vv=np.array(grid['loaded_voltage_V_rows_A_columns_B'])
    table=ca.interpolant('loaded_voltage','linear',[aa,bb],vv.ravel(order='F'))
    lo,hi=float(spec.get('motor_min',0.)),float(spec.get('motor_max',1.))
    coords=ca.vertcat(ca.fmin(hi,ca.fmax(lo,a)),ca.fmin(hi,ca.fmax(lo,b)))
    voltage=float(spec.get('voltage',spec.get('voltage_V',spec.get('voltageV',11.1))))
    thrust,torque=motor_map(a,b,spec)
    delivered=ca.fmax(0.,thrust+1.8983554222046366*(voltage-table(coords)))
    return delivered,torque


def augmented_rhs(spec):
    """19 states: rigid13, ring2, ring-rate2, delivered thrust/torque2.

    The four-input command is ring setpoints and two motor command fractions.
    Different delayed ring/motor commands are explicit arguments.
    """
    z=ca.SX.sym('z',19);ur=ca.SX.sym('ring_u',2);um=ca.SX.sym('motor_u',2)
    bias=ca.SX.sym('wrench',6)
    inertia=ca.DM(spec['inertia']);inverse=ca.DM(np.linalg.inv(spec['inertia']))
    frequency=np.asarray(spec.get('servo_natural_hz',[12.3,10.3]));wn=2*np.pi*frequency
    damping=np.asarray(spec.get('servo_damping',[.13,.40]))
    reaction=np.asarray(spec.get('reaction_inertia',[.00070,.00071]))
    ring_acc=ca.DM(wn**2)*(ur-z[13:15])-ca.DM(2*damping*wn)*z[15:17]
    direction=thrust_axis(z[13:15]);bodyforce=z[17]*direction
    moment=ca.cross(ca.DM(spec.get('pivot_offset',[0,0,-spec['lever_arm']])),bodyforce)+z[18]*direction
    moment+=ca.vertcat(-reaction[1]*ring_acc[1],-reaction[0]*ring_acc[0],0.)+bias[3:]
    q=z[6:10]/ca.sqrt(ca.sumsqr(z[6:10])+1e-16)
    acceleration=(rotation(q)@bodyforce+bias[:3])/spec['mass']+ca.DM([0,0,-spec['gravity']])
    angular=inverse@(moment-ca.cross(z[10:13],inertia@z[10:13]))
    delivered,tau=voltage_motor_map(um[0],um[1],spec)
    motor_derivative=(ca.vertcat(delivered,tau)-z[17:19])/spec['motor_tau']
    rhs=ca.vertcat(z[3:6],acceleration,quat_derivative(z[6:10],z[10:13]),angular,
                   z[15:17],ring_acc,motor_derivative)
    return ca.Function('actuator_rigid_rhs',[z,ur,um,bias],[rhs])


def _rk4(rhs,z,ring,motor,bias,dt):
    k1=rhs(z,ring,motor,bias);k2=rhs(z+dt*k1/2,ring,motor,bias)
    k3=rhs(z+dt*k2/2,ring,motor,bias);k4=rhs(z+dt*k3,ring,motor,bias)
    result=z+dt*(k1+2*k2+2*k3+k4)/6
    return ca.vertcat(result[:6],result[6:10]/ca.sqrt(ca.sumsqr(result[6:10])+1e-16),result[10:])


def physical_step(spec, *, adaptive_mass=False):
    """Mirror the archived actuator ordering and hard rate/angle stops.

    Each supplied small step updates ring speed then angle, clips the actual
    speed/angle, applies the first-order motor recursion, and RK4-integrates
    the rigid body with those achieved values/reaction accelerations. This
    avoids an optimizer exploiting unphysical servo overshoot beyond a stop.
    """
    z=ca.SX.sym('z',19);ring=ca.SX.sym('ring',2);motor=ca.SX.sym('motor',2)
    bias=ca.SX.sym('bias',6);h=ca.SX.sym('h');mass_scale=ca.SX.sym('mass_scale')
    wn=2*np.pi*np.asarray(spec.get('servo_natural_hz',[12.3,10.3]));damping=np.asarray(spec.get('servo_damping',[.13,.40]))
    reaction=np.asarray(spec.get('reaction_inertia',[.00070,.00071]))
    rate=z[15:17]+(ca.DM(wn**2)*(ring-z[13:15])-ca.DM(2*damping*wn)*z[15:17])*h
    rate=ca.fmin(ca.DM(spec['gimbal_rate']),ca.fmax(-ca.DM(spec['gimbal_rate']),rate))
    angle=ca.fmin(ca.DM(spec['gimbal_max']),ca.fmax(ca.DM(spec['gimbal_min']),z[13:15]+rate*h))
    achieved_rate=(angle-z[13:15])/h;ring_acc=(achieved_rate-z[15:17])/h
    desired_t,desired_tau=voltage_motor_map(motor[0],motor[1],spec)
    achieved=z[17:19]+h/(spec['motor_tau']+h)*(ca.vertcat(desired_t,desired_tau)-z[17:19])
    direction=thrust_axis(angle);force=direction*achieved[0]
    moment=ca.cross(ca.DM(spec.get('pivot_offset',[0,0,-spec['lever_arm']])),force)+direction*achieved[1]+bias[3:]
    moment+=ca.vertcat(-reaction[1]*ring_acc[1],-reaction[0]*ring_acc[0],0.)
    inertia=ca.DM(spec['inertia']);inverse=ca.DM(np.linalg.inv(spec['inertia']))
    x=ca.SX.sym('rigid',13);q=x[6:10]/ca.sqrt(ca.sumsqr(x[6:10])+1e-16)
    rhs=ca.vertcat(x[3:6],(rotation(q)@force+bias[:3])/(spec['mass']*mass_scale)+ca.DM([0,0,-spec['gravity']]),
                   quat_derivative(q,x[10:13]),inverse@(moment-ca.cross(x[10:13],inertia@x[10:13])))
    fun=ca.Function('small_rigid_rhs',[x,z,ring,motor,bias,h,mass_scale],[rhs]);old=z[:13]
    def f(value):return fun(value,z,ring,motor,bias,h,mass_scale)
    k1=f(old);k2=f(old+h*k1/2);k3=f(old+h*k2/2);k4=f(old+h*k3)
    nxt=old+h*(k1+2*k2+2*k3+k4)/6
    nxt=ca.vertcat(nxt[:6],nxt[6:10]/ca.sqrt(ca.sumsqr(nxt[6:10])+1e-16),nxt[10:])
    inputs=[z,ring,motor,bias,h]
    if adaptive_mass:
        inputs.append(mass_scale)
    else:
        nxt=ca.substitute(nxt,mass_scale,1.)
    return ca.Function('archived_style_step',inputs,[ca.vertcat(nxt,angle,achieved_rate,achieved)])


def delayed_transition(spec,prediction_dt=.02, *, adaptive_mass=False):
    """Exact piecewise command ages, continuous-state RK4 <=5ms integration.

    Initial supported nominal timing is .013s transport plus .030s servo
    deadtime. This helper also constructs arbitrary nonnegative delay values
    from the supplied specification; queue length adapts to those values.
    """
    dt=float(prediction_dt);transport=float(spec.get('transport_delay',.013))
    servo=transport+float(spec.get('servo_delay',spec.get('servo_delay_s',.030)))
    count=max(1,math.ceil(max(transport,servo)/dt))
    z=ca.SX.sym('z0',19);current=ca.SX.sym('current',4)
    past=ca.SX.sym('past',4,count);bias=ca.SX.sym('bias',6)
    step=physical_step(spec,adaptive_mass=True);mass_scale=ca.SX.sym('mass_scale') if adaptive_mass else 1.
    cuts=sorted(set([0.,dt]+[value%dt for value in (transport,servo) if 1e-12<value%dt<dt-1e-12]))
    result=z
    for start,end in zip(cuts[:-1],cuts[1:]):
        midpoint=(start+end)/2
        def aged(delay):
            age=max(0,int(math.ceil((delay-midpoint)/dt-1e-12)))
            return current if age==0 else past[:,age-1]
        ring=aged(servo)[:2];motor=aged(transport)[2:]
        steps=max(1,math.ceil((end-start)/.002));h=(end-start)/steps
        for _ in range(steps):result=step(result,ring,motor,bias,h,mass_scale)
    inputs=[z,current,past,bias,mass_scale] if adaptive_mass else [z,current,past,bias]
    return ca.Function('delayed_actuator_step',inputs,[result]),count


class CommandObserver:
    """Causal hidden-actuator reconstruction and slow aggregate wrench estimate."""
    def __init__(self,spec,config=None):
        self.spec=spec;self.config=config or {};self.rhs=augmented_rhs(spec)
        self.step=physical_step(spec,adaptive_mass=True)
        self.bias=np.zeros(6);self.state=None;self.time=0.;self.history=deque();self.updates=0;self.mass_scale=1.
        m=ca.SX.sym('m',2);self.physical_map=ca.Function('voltage_map',[m],[ca.vertcat(*voltage_motor_map(m[0],m[1],spec))])

    def motor_command(self,u):
        return inverse_motors(float(u[2]),float(u[3]),self.spec)

    @property
    def z(self):return self.state

    def reset(self,x,u):
        motors=self.motor_command(u);delivered=np.asarray(self.physical_map(motors)).ravel()
        self.state=np.r_[np.asarray(x,float),np.asarray(u[:2]),np.zeros(2),delivered]
        self.bias=np.zeros(6);self.time=0.;self.updates=0
        self.history=deque([(-math.inf,np.r_[u[:2],motors])])

    def command_at(self,t):
        for stamp,command in reversed(self.history):
            if stamp<=t+1e-10:return command
        return self.history[0][1]

    def update(self,previous,current,u,dt):
        if self.state is None:self.reset(previous,u)
        h=float(dt)
        if not 0.<h<=.2:raise ValueError('Invalid observer interval')
        motors=self.motor_command(u);self.history.append((self.time,np.r_[u[:2],motors]))
        z=self.state.copy();z[:13]=previous
        n=max(1,math.ceil(h/.002));step=h/n
        transport=float(self.spec.get('transport_delay',.013));servo=transport+float(self.spec.get('servo_delay',self.spec.get('servo_delay_s',.030)))
        for k in range(n):
            now=self.time+k*step
            ring=self.command_at(now-servo)[:2];motor=self.command_at(now-transport)[2:]
            z=np.asarray(self.step(z,ring,motor,self.bias,step,self.mass_scale)).ravel()
            z[13:15]=np.clip(z[13:15],self.spec['gimbal_min'],self.spec['gimbal_max'])
            z[15:17]=np.clip(z[15:17],-np.asarray(self.spec['gimbal_rate']),self.spec['gimbal_rate'])
        current=np.asarray(current,float)
        if self.config.get('wrench_observer',True):
            force=self.spec['mass']*self.mass_scale*(current[3:6]-z[3:6])/h
            moment=np.asarray(self.spec['inertia'])@(current[10:13]-z[10:13])/h
            gain=1-math.exp(-h/float(self.config.get('wrench_tau_s',1.)))
            self.bias+=gain*np.r_[force,moment]
            self.bias[:3]=np.clip(self.bias[:3],-2.,2.)
            self.bias[3:]=np.clip(self.bias[3:],-.12,.12)
        self.state=z;self.state[:13]=current;self.time+=h;self.updates+=1
        while len(self.history)>2 and self.history[1][0]<self.time-.5:self.history.popleft()


class ActuatorAwareNMPC:
    """Direct nonlinear MPC exploiting voltage, hidden rings and command delay.

    N=15 at40ms, 600ms horizon, 40ms solve period. IPOPT desktop
    execution is profiled separately; this prototype is not flight software.
    """
    def __init__(self,spec,config=None):
        self.spec=spec;self.config=dict(config or {});self.dt=float(self.config.get('prediction_dt',.04))
        self.N=int(self.config.get('N',15));self.period=.04;self.block=max(1,round(self.period/self.dt));self.moves=math.ceil(self.N/self.block)
        self.observer=CommandObserver(spec,self.config)
        self.adaptive_mass=bool(self.config.get('adaptive_mass',False))
        self.transition,self.queue_count=delayed_transition(spec,self.dt,adaptive_mass=self.adaptive_mass)
        self.elapsed=0.;self.force_solve=True;self.previous=np.array([0.,0.,spec['mass']*spec['gravity'],0.])
        self.warm=None;self.solves=self.failures=0;self.diagnostics={}
        self.solver_kind=self.config.get('solver','nlp')
        if self.solver_kind=='rti':self._build_rti()
        elif self.solver_kind=='nlp':self._build()
        else:raise ValueError('solver must be nlp or rti')

    def _build_rti(self):
        """One condensed Gauss-Newton SQP/QP per update; nonlinear acceptance."""
        z=ca.MX.sym('z',19);u=ca.MX.sym('u',4);p=ca.MX.sym('past',4,self.queue_count);b=ca.MX.sym('bias',6)
        inputs=[z,u,p,b]
        if self.adaptive_mass:inputs.append(ca.MX.sym('mass_scale'))
        nxt=self.transition(*inputs)
        self.step_jac=ca.Function('actuator_step_jac',inputs,[nxt,ca.jacobian(nxt,z),ca.jacobian(nxt,u),ca.jacobian(nxt,ca.vec(p))])
        z=ca.SX.sym('residual_z',19);u=ca.SX.sym('residual_u',4);previous=ca.SX.sym('previous',4);ref=ca.SX.sym('reference',13)
        scale=float(self.config.get('tracking_scale',1.));dt=self.dt
        qw,qx,qy,qz=(z[j] for j in range(6,10))
        residual=ca.vertcat(ca.DM(np.sqrt(dt*scale*np.array([12.,12.,90.])))*(z[:3]-ref[:3]),
            ca.DM(np.sqrt(dt*np.array([6.,6.,18.])))*(z[3:6]-ref[3:6]),
            math.sqrt(dt*160.)*ca.vertcat(qw*qx-qy*qz,qw*qy+qx*qz),
            ca.DM(np.sqrt(dt*np.array([.8,.8,.05])))*z[10:13],
            ca.DM(np.sqrt(dt*np.array([.5,.5,.02,.02])))*(u-ca.DM([0.,0.,.78,.78])),
            ca.DM(np.sqrt(np.array([.12/.1**2,.12/.1**2,.3,.3])))*(u-previous))
        self.stage_residual=ca.Function('actuator_residual',[z,u,previous,ref],
            [residual,ca.jacobian(residual,z),ca.jacobian(residual,u),ca.jacobian(residual,previous)])
        terminal=ca.vertcat(ca.DM(np.sqrt(scale*np.array([30.,30.,150.])))*(z[:3]-ref[:3]),
                           ca.DM(np.sqrt(np.array([12.,12.,30.])))*(z[3:6]-ref[3:6]))
        self.terminal_residual=ca.Function('actuator_terminal',[z,ref],[terminal,ca.jacobian(terminal,z)])
        thrust,torque=motor_map(u[2],u[3],self.spec)
        output=ca.vertcat(thrust,torque)
        self.output_jac=ca.Function('motor_output_jac',[u],[output,ca.jacobian(output,u)])
        self._selectors=[]
        for move in range(self.moves):
            select=np.zeros((4,4*self.moves));select[:,4*move:4*(move+1)]=np.eye(4);self._selectors.append(select)
        self.warm_controls=None

    def _rti_rollout(self,initial,controls,past,bias,ref,previous,*,derivatives):
        """Past inputs are constant parameters; only planned input sensitivities enter."""
        dimension=4*self.moves;state=np.asarray(initial,float).copy();sensitivity=np.zeros((19,dimension))
        states=[state.copy()];sensitivities=[sensitivity.copy()];residuals=[];jacobians=[]
        zero=np.zeros((4,dimension));last=np.asarray(previous,float);last_selection=zero
        for k in range(self.N):
            move=k//self.block;control=controls[:,move];selection=self._selectors[move]
            residual,rz,ru,rp=self.stage_residual(state,control,last,ref)
            residuals.append(np.asarray(residual).ravel())
            if derivatives:jacobians.append(np.asarray(rz)@sensitivity+np.asarray(ru)@selection+np.asarray(rp)@last_selection)
            columns=[];past_sens=[]
            for age in range(1,self.queue_count+1):
                ix=k-age
                columns.append(controls[:,ix//self.block] if ix>=0 else past[:,-ix-1])
                past_sens.append(self._selectors[ix//self.block] if ix>=0 else zero)
            history=np.column_stack(columns)
            inputs=[state,control,history,bias]
            if self.adaptive_mass:inputs.append(self.observer.mass_scale)
            if derivatives:
                result,aa,bb,pp=self.step_jac(*inputs)
                sensitivity=np.asarray(aa)@sensitivity+np.asarray(bb)@selection+np.asarray(pp)@np.vstack(past_sens)
                state=np.asarray(result).ravel()
            else:state=np.asarray(self.transition(*inputs)).ravel()
            states.append(state.copy());sensitivities.append(sensitivity.copy())
            last=control;last_selection=selection
        residual,rz=self.terminal_residual(state,ref);residuals.append(np.asarray(residual).ravel())
        if derivatives:jacobians.append(np.asarray(rz)@sensitivity)
        return np.array(states),np.array(sensitivities),np.concatenate(residuals),np.vstack(jacobians) if derivatives else None

    def _rti_command(self,x,reference,dt):
        self.elapsed+=float(dt)
        if not self.force_solve and self.elapsed<self.period-1e-9:return self.previous.copy()
        elapsed=min(self.period,max(self.elapsed,1e-4));self.elapsed=0.;self.force_solve=False
        if self.observer.state is None:self.observer.reset(x,self.previous)
        initial=self.observer.state.copy();initial[:13]=x;reference=np.asarray(reference,float)
        past=np.column_stack([self.observer.command_at(self.observer.time-(age-.5)*self.dt) for age in range(1,self.queue_count+1)])
        previous=np.r_[self.previous[:2],self.observer.motor_command(self.previous)]
        if self.warm_controls is None:controls=np.tile(previous[:,None],(1,self.moves))
        else:controls=np.column_stack([self.warm_controls[:,1:],self.warm_controls[:,-1]])
        # The nominal plan remains command-bounded before linearization.
        lower=np.r_[self.spec['gimbal_min'],self.spec['motor_min'],self.spec['motor_min']]
        upper=np.r_[self.spec['gimbal_max'],self.spec['motor_max'],self.spec['motor_max']]
        controls=np.clip(controls,lower[:,None],upper[:,None]);base_vector=controls.ravel(order='F')
        start=time.perf_counter();states,sens,residual,jac=self._rti_rollout(initial,controls,past,self.observer.bias,reference,previous,derivatives=True)
        dimension=4*self.moves;regularization=float(self.config.get('qp_regularization',1e-3))
        hessian=2*(jac.T@jac+regularization*np.eye(dimension));gradient=2*jac.T@residual
        trust=np.tile([float(self.config.get('angle_trust_rad',.04))]*2+[float(self.config.get('motor_trust',.08))]*2,self.moves)
        rows=[np.eye(dimension)];lo=[np.maximum(np.tile(lower,self.moves)-base_vector,-trust)];hi=[np.minimum(np.tile(upper,self.moves)-base_vector,trust)]
        for move in range(self.moves):
            control=controls[:,move];sel=self._selectors[move]
            output,derivative=self.output_jac(control);output=np.asarray(output).ravel();derivative=np.asarray(derivative)
            rows.append(derivative@sel);lo.append(np.array([self.spec['thrust_min'],-self.spec['torque_max']])-output)
            hi.append(np.array([self.spec['thrust_max'],self.spec['torque_max']])-output)
            prior=previous if move==0 else controls[:,move-1]
            prior_select=np.zeros_like(sel) if move==0 else self._selectors[move-1]
            period=elapsed if move==0 else self.period
            bound=np.asarray(self.spec['gimbal_rate'])*period
            difference=control[:2]-prior[:2]
            rows.append((sel-prior_select)[:2]);lo.append(-bound-difference);hi.append(bound-difference)
        # Linearized predicted ground/tilt restrictions are checked again in
        # the full nonlinear rollout. They are not real-world safety proofs.
        for k in range(1,self.N+1):
            z=states[k];ss=sens[k]
            tilt_cos=1.-2.*(z[7]**2+z[8]**2)
            tilt_gradient=np.zeros(19);tilt_gradient[7:9]=-4*z[7:9]
            rows.append(np.vstack([ss[2],tilt_gradient@ss]));lo.append(np.array([-z[2],math.cos(math.radians(45.))-tilt_cos]));hi.append(np.full(2,np.inf))
        aa=np.vstack(rows);ll=np.concatenate(lo);uu=np.concatenate(hi)
        solver=osqp.OSQP();solver.setup(P=sparse.csc_matrix(np.triu(hessian)),q=gradient,A=sparse.csc_matrix(aa),l=ll,u=uu,
            verbose=False,eps_abs=1e-5,eps_rel=1e-5,max_iter=int(self.config.get('qp_max_iter',2000)),
            adaptive_rho_interval=25,polishing=False,warm_starting=False)
        result=solver.solve(raise_error=False);self.solves+=1;accepted=False;chosen=None;alpha=0.;violation=math.inf;accepted_cost=None
        initial_cost=float(residual@residual)
        if result.x is not None and result.info.status_val in (1,2):
            delta=np.asarray(result.x);linear_violation=float(max(np.max(ll-aa@delta),np.max(aa@delta-uu),0.))
            for alpha in (1.,.5,.25,.125):
                proposed=(base_vector+alpha*delta).reshape(4,self.moves,order='F')
                predicted,_,rr,_=self._rti_rollout(initial,proposed,past,self.observer.bias,reference,previous,derivatives=False)
                violations=[float(np.max(lower[:,None]-proposed)),float(np.max(proposed-upper[:,None])),
                    float(np.max(-predicted[:,2])),float(np.max(math.cos(math.radians(45.))-(1.-2.*(predicted[:,7]**2+predicted[:,8]**2))))]
                last=previous
                for move in range(self.moves):
                    out=np.asarray(self.output_jac(proposed[:,move])[0]).ravel()
                    violations.extend([self.spec['thrust_min']-out[0],out[0]-self.spec['thrust_max'],abs(out[1])-self.spec['torque_max']])
                    period=elapsed if move==0 else self.period
                    violations.append(float(np.max(np.abs(proposed[:2,move]-last[:2])-np.asarray(self.spec['gimbal_rate'])*period)));last=proposed[:,move]
                violation=max(0.,*violations)
                # A full feasible descent iterate is required. A small numeric
                # relative allowance prevents roundoff at stationary points.
                if np.isfinite(predicted).all() and violation<5e-4 and float(rr@rr)<=initial_cost+1e-5*max(1.,initial_cost):
                    accepted=True;chosen=proposed;accepted_cost=float(rr@rr);break
        else:linear_violation=math.inf
        if accepted:
            self.warm_controls=chosen;first=chosen[:,0];T,tau=motor_map(first[2],first[3],self.spec)
            self.previous=np.r_[first[:2],float(T),float(tau)]
        else:self.failures+=1
        self.diagnostics=dict(status=str(result.info.status),solves=self.solves,failures=self.failures,iterations=int(result.info.iter),
            solve_ms=1000*(time.perf_counter()-start),constraint_violation=violation if np.isfinite(violation) else None,
            qp_constraint_violation=linear_violation if np.isfinite(linear_violation) else None,accepted_feasible_iterate=accepted,
            step_length=float(alpha),converged=False,solver='one_gauss_newton_sqp_qp',objective_before=initial_cost,
            objective_after=accepted_cost,
            estimated_wrench=self.observer.bias.tolist(),hidden_actuators_measured=False)
        return self.previous.copy()

    def _build(self):
        n=self.N;m=self.moves;s=self.spec
        z=ca.MX.sym('Z',19,n+1);u=ca.MX.sym('U',4,m)
        par=ca.MX.sym('parameters',19+4*self.queue_count+6+13+4+1)
        initial=par[:19];past=ca.reshape(par[19:19+4*self.queue_count],4,self.queue_count)
        bias=par[19+4*self.queue_count:25+4*self.queue_count]
        ref=par[25+4*self.queue_count:38+4*self.queue_count]
        previous=par[-5:-1];first_interval=par[-1]
        sx=np.r_[np.ones(3),np.ones(3),np.ones(4),np.ones(3)*3.,np.ones(2)*.15,np.ones(2)*5.,s['mass']*s['gravity'],.04]
        su=np.array([.15,.15,1.,1.]);self.sx=sx;self.su=su
        physical_z=ca.diag(ca.DM(sx))@z;physical_u=ca.diag(ca.DM(su))@u
        cons=[z[:,0]-initial/ca.DM(sx)];lo=[0.]*19;hi=[0.]*19
        objective=0.
        def add(e,lower,upper):
            cons.append(ca.vec(e));size=int(e.numel());lo.extend(np.broadcast_to(lower,(size,)).tolist());hi.extend(np.broadcast_to(upper,(size,)).tolist())
        nominal_scale=float(self.config.get('tracking_scale',1.))
        for k in range(n):
            control=physical_u[:,k//self.block]
            def held(age):
                index=k-age
                return physical_u[:,index//self.block] if index>=0 else past[:,-index-1]
            prior=ca.horzcat(*[held(age) for age in range(1,self.queue_count+1)])
            nxt=self.transition(physical_z[:,k],control,prior,bias)
            add(z[:,k+1]-nxt/ca.DM(sx),0.,0.)
            x=physical_z[:13,k];qw,qx,qy,qz=(x[j] for j in range(6,10))
            pos=x[:3]-ref[:3];vel=x[3:6]-ref[3:6]
            # Height and attitude receive explicit high priority in the cost;
            # this is a weighted objective, not a lexicographic guarantee.
            objective+=self.dt*(nominal_scale*ca.dot(ca.DM([12.,12.,90.])*pos,pos)+ca.dot(ca.DM([6.,6.,18.])*vel,vel)
                +160.*((qw*qx-qy*qz)**2+(qw*qy+qx*qz)**2)+.8*ca.sumsqr(x[10:12])+.05*x[12]**2)
            objective+=self.dt*(.5*ca.sumsqr(control[:2])+.02*ca.sumsqr(control[2:]-ca.DM([.78,.78])))
            nominal_thrust,torque=motor_map(control[2],control[3],s)
            add(nominal_thrust,s['thrust_min'],s['thrust_max']);add(torque,-s['torque_max'],s['torque_max'])
            if k%self.block==0:
                last=previous if k==0 else physical_u[:,k//self.block-1]
                interval=first_interval if k==0 else self.period
                add((control[:2]-last[:2])/(ca.DM(s['gimbal_rate'])*interval),-1.,1.)
                objective+=.12*ca.sumsqr((control[:2]-last[:2])/.1)+.3*ca.sumsqr(control[2:]-last[2:])
        terminal=physical_z[:13,-1]
        objective+=nominal_scale*ca.dot(ca.DM([30.,30.,150.])*(terminal[:3]-ref[:3]),terminal[:3]-ref[:3])
        objective+=ca.dot(ca.DM([12.,12.,30.])*(terminal[3:6]-ref[3:6]),terminal[3:6]-ref[3:6])
        decision=ca.vertcat(ca.vec(z),ca.vec(u))
        lx=np.full((19,n+1),-np.inf);ux=np.full_like(lx,np.inf)
        lx[2]=0.;lx[17]=0.
        # Measured states can begin outside desired limits. Only command
        # constraints are hard; unmeasured ring prediction is not certified.
        lu=np.tile(np.r_[s['gimbal_min'],s['motor_min'],s['motor_min']][:,None],(1,m))/su[:,None]
        uu=np.tile(np.r_[s['gimbal_max'],s['motor_max'],s['motor_max']][:,None],(1,m))/su[:,None]
        self.lbx=np.r_[lx.ravel(order='F'),lu.ravel(order='F')];self.ubx=np.r_[ux.ravel(order='F'),uu.ravel(order='F')]
        self.lbg=np.asarray(lo);self.ubg=np.asarray(hi)
        self.solver=ca.nlpsol('actuator_nmpc','ipopt',dict(x=decision,p=par,f=objective,g=ca.vertcat(*cons)),
            {'print_time':False,'ipopt.print_level':0,'ipopt.sb':'yes','ipopt.max_iter':int(self.config.get('max_iter',30)),
             'ipopt.tol':2e-5,'ipopt.acceptable_tol':2e-4,'ipopt.acceptable_iter':2,
             'ipopt.hessian_approximation':self.config.get('hessian','exact'),'ipopt.warm_start_init_point':'yes','error_on_fail':False})
        self.constraint=ca.Function('actuator_constraints',[decision,par],[ca.vertcat(*cons)])

    def reset(self,x,u):
        self.observer.reset(x,u);self.previous=np.asarray(u,float).copy();self.elapsed=0.;self.force_solve=True
        self.warm=None;self.warm_controls=None;self.solves=self.failures=0

    def observe(self,previous,current,u,dt):self.observer.update(previous,current,u,dt)

    def synchronize(self,x,u):
        if self.observer.state is None:self.observer.reset(x,u)
        self.observer.state[:13]=x;self.set_previous(u);self.elapsed=0.;self.force_solve=True;self.warm=None;self.warm_controls=None

    def set_previous(self,u):self.previous=np.asarray(u,float).copy()

    def command(self,x,reference,dt):
        if self.solver_kind=='rti':return self._rti_command(x,reference,dt)
        self.elapsed+=float(dt)
        if not self.force_solve and self.elapsed<self.period-1e-9:return self.previous.copy()
        first_interval=min(self.period,max(1e-4,self.elapsed));self.elapsed=0.;self.force_solve=False
        if self.observer.state is None:self.observer.reset(x,self.previous)
        initial=self.observer.state.copy();initial[:13]=x
        history=np.column_stack([self.observer.command_at(self.observer.time-(age-.5)*self.dt)
                                 for age in range(1,self.queue_count+1)])
        motors=self.observer.motor_command(self.previous);last=np.r_[self.previous[:2],motors]
        parameters=np.r_[initial,history.ravel(order='F'),self.observer.bias,np.asarray(reference,float),last,first_interval]
        if self.warm is None:
            zz=np.tile(initial[:,None],(1,self.N+1))/self.sx[:,None]
            uu=np.tile(last[:,None],(1,self.moves))/self.su[:,None]
            guess=np.r_[zz.ravel(order='F'),uu.ravel(order='F')]
        else:
            size=19*(self.N+1);states=self.warm[:size].reshape(19,self.N+1,order='F')
            inputs=self.warm[size:].reshape(4,self.moves,order='F')
            states=np.column_stack([initial/self.sx,states[:,2:],states[:,-1]])
            inputs=np.column_stack([inputs[:,1:],inputs[:,-1]])
            guess=np.r_[states.ravel(order='F'),inputs.ravel(order='F')]
        start=time.perf_counter();self.solves+=1
        result=self.solver(x0=guess,p=parameters,lbx=self.lbx,ubx=self.ubx,lbg=self.lbg,ubg=self.ubg)
        runtime=1000*(time.perf_counter()-start);statistics=self.solver.stats()
        values=np.asarray(result['x']).ravel();g=np.asarray(result['g']).ravel()
        violation=float(max(np.max(self.lbg-g),np.max(g-self.ubg),np.max(self.lbx-values),np.max(values-self.ubx),0.))
        # Bounded-iteration feasible-iterate policy is explicit. Convergence
        # and accepted feasibility are logged separately; no optimality claim.
        success=bool(np.isfinite(values).all() and violation<5e-4 and
            (statistics['success'] or statistics['return_status']=='Maximum_Iterations_Exceeded'))
        if success:
            self.warm=values;u=values[19*(self.N+1):].reshape(4,self.moves,order='F')[:,0]*self.su
            thrust,torque=motor_map(u[2],u[3],self.spec)
            self.previous=np.r_[u[:2],float(thrust),float(torque)]
        else:self.failures+=1
        self.diagnostics=dict(status=statistics['return_status'],solves=self.solves,failures=self.failures,
            constraint_violation=violation,solve_ms=runtime,iterations=int(statistics['iter_count']),
            converged=bool(statistics['success']),accepted_feasible_iterate=success,
            estimated_wrench=self.observer.bias.tolist(),hidden_actuators_measured=False)
        return self.previous.copy()
