"""Three-parameter adaptive angular allocation for separate setup experiments.

Only effective lever gain and two thrust-proportional trim coefficients are
estimated. They are not separately identified physical CG/lever measurements
when thrust or servo estimates are wrong. No actuator truth or external torque
is accepted by the ordinary controller API. The explicit oracle is an upper
bound comparator and requires its parameters under an oracle-only key.
"""
from __future__ import annotations

from dataclasses import replace
import copy
import math

import numpy as np

from studies.attitude_learning.flight_domain import controllers as original
from studies.attitude_learning.flight_domain.learning import FilterState
from studies.attitude_learning.flight_domain.actuator_integration import RecordingObserver,BaselinePrefix
from studies.attitude_learning.flight_domain.effective_allocation import (
    EffectiveAllocationController,allocate_with_estimated_thrust,make_controller as corrected_factory)

KINDS=('baseline','dob','composite_constant','param_frozen','param_adaptive','param_oracle')
DEFAULTS=dict(estimator_forgetting_s=8.,measurement_std_Nm=.01,huber_sigma=4.,
    gain_bounds=(.6,1.4),trim_limit_m=.012,prior_gain_std=.25,prior_trim_std_m=.004)


class ParameterObserver(RecordingObserver):
    """Same past-command plant observer, plus matched torque regression terms."""
    def reset(self):
        super().reset()
        self.regressor_filter=FilterState(6,self.cutoff_hz)
        self.torque_filter=FilterState(2,self.cutoff_hz)

    def model_components(self,omega):
        if hasattr(self,'_parameter_samples'):
            n=np.asarray(original.thrust_axis(tuple(self.chain.gimbal.delta)))
            force=float(self.chain.motor.T or 0.)*n
            rotor=float(self.chain.motor.tau_p)*n
            gyro=np.cross(omega,self.inertia@omega)
            self._parameter_samples.append(np.r_[force,rotor,gyro])
        return super().model_components(omega)

    def observe(self,q,omega,dt,allocation,*,thrust,voltage=None):
        previous=None if self.previous_omega is None else self.previous_omega.copy()
        self._parameter_samples=[]
        diagnostic=super().observe(q,omega,dt,allocation,thrust=thrust,voltage=voltage)
        force=rotor=gyro=np.zeros(3)
        raw=np.zeros((2,3));target=np.zeros(2);filtered=raw.copy();filtered_target=target.copy()
        if diagnostic['label_valid']:
            if self._parameter_samples:
                mean=np.mean(self._parameter_samples,axis=0)
                force,rotor,gyro=mean[:3],mean[3:6],mean[6:9]
            else:
                n=np.asarray(original.thrust_axis(tuple(self.chain.gimbal.delta)))
                force=float(self.chain.motor.T or 0.)*n;rotor=float(self.chain.motor.tau_p)*n
                midpoint=.5*(previous+np.asarray(omega));gyro=np.cross(midpoint,self.inertia@midpoint)
            acceleration=(np.asarray(omega)-previous)/dt
            target=(self.inertia@acceleration+gyro-rotor-diagnostic['interval_ring_reaction_moment'])[:2]
            fx,fy,fz=force;L=self.p.L
            # Normalize trim by L: theta = [lever_gain, cx/L, cy/L].
            raw=np.array(((L*fy,0.,L*fz),(-L*fx,-L*fz,0.)))
            filtered=self.regressor_filter.update(raw.ravel(),dt).reshape(2,3)
            filtered_target=self.torque_filter.update(target,dt)
        diagnostic.update(parameter_regressor_raw=raw,parameter_target_raw_Nm=target,
            parameter_regressor=filtered,parameter_target_Nm=filtered_target,
            interval_force_N=force,interval_rotor_moment=rotor,interval_gyro_moment=gyro)
        return diagnostic


class ConstrainedParameters:
    """Projected three-parameter RLS with forgetting and robust innovations.

    Covariance and information eigenvalues diagnose this assumed regression;
    they are not calibrated hardware confidence intervals. Low excitation does
    not create a new flight stop. Unexcited directions remain prior-dependent.
    """
    def __init__(self,params,**config):
        self.p=copy.deepcopy(params)
        self.config=dict(DEFAULTS,**config)
        unknown=set(config)-set(DEFAULTS)
        if unknown:raise ValueError(f'Unknown estimator keys: {unknown}')
        lower,upper=self.config['gain_bounds']
        if (not 0<lower<=1<=upper or self.config['trim_limit_m']<=0 or self.config['measurement_std_Nm']<=0
                or self.config['estimator_forgetting_s']<=0 or self.config['huber_sigma']<=0 or params.L<=0):
            raise ValueError('Invalid estimator scale, bounds or time constant')
        self.lower=np.array((lower,-self.config['trim_limit_m']/params.L,-self.config['trim_limit_m']/params.L))
        self.upper=np.array((upper,self.config['trim_limit_m']/params.L,self.config['trim_limit_m']/params.L))
        self.reset()

    def reset(self):
        self.theta=np.array((1.,self.p.dx/self.p.L,self.p.dy/self.p.L))
        self.covariance=np.diag(np.square((self.config['prior_gain_std'],
            self.config['prior_trim_std_m']/self.p.L,self.config['prior_trim_std_m']/self.p.L)))
        self.information=np.zeros((3,3));self.updates=0;self.last={}

    @property
    def physical_parameters(self):return self.theta*np.array((1.,self.p.L,self.p.L))

    def set_oracle(self,values):
        values=np.asarray(values,dtype=float)
        if values.shape!=(3,) or not np.isfinite(values).all():raise ValueError('Oracle requires [gain,cx_m,cy_m]')
        normalized=values/np.array((1.,self.p.L,self.p.L))
        if np.any(normalized<self.lower) or np.any(normalized>self.upper):raise ValueError('Oracle outside declared parameter domain')
        self.theta=normalized.copy()

    def update(self,regressor,target,dt,*,frozen=False):
        H=np.asarray(regressor,dtype=float);y=np.asarray(target,dtype=float)
        if H.shape!=(2,3) or y.shape!=(2,) or not np.isfinite(H).all() or not np.isfinite(y).all() or not 0<dt<=.25:
            raise ValueError('Finite 2x3 regressor, two torque labels and positive dt required')
        if frozen:
            self.last=dict(frozen=True,robust_weight=1.)
            return False
        forgetting=math.exp(-dt/self.config['estimator_forgetting_s'])
        P=self.covariance/forgetting
        variance=self.config['measurement_std_Nm']**2*.01/dt
        innovation=y-H@self.theta
        S=H@P@H.T+variance*np.eye(2)
        distance=math.sqrt(max(0.,float(innovation@np.linalg.solve(S,innovation))))
        weight=min(1.,self.config['huber_sigma']/max(distance,1e-12))
        R=variance/max(weight*weight,1e-12)*np.eye(2)
        K=np.linalg.solve(H@P@H.T+R,H@P).T
        proposed=self.theta+K@innovation
        self.theta=np.clip(proposed,self.lower,self.upper)
        A=np.eye(3)-K@H
        P=A@P@A.T+K@R@K.T
        values,vectors=np.linalg.eigh(.5*(P+P.T))
        self.covariance=(vectors*np.clip(values,1e-12,1e3))@vectors.T
        self.information=forgetting*self.information+dt*weight*weight*(H.T@H)/self.config['measurement_std_Nm']**2
        self.updates+=1
        self.last=dict(frozen=False,robust_weight=weight,innovation_Nm=innovation,
                       projected=bool(np.any(proposed!=self.theta)))
        return True


class StructuredController(EffectiveAllocationController):
    def __init__(self,attitude,kind,config=None):
        if kind not in ('param_frozen','param_adaptive','param_oracle'):raise ValueError(kind)
        config=dict(config or {})
        estimator_config={key:config.pop(key) for key in list(config) if key in DEFAULTS}
        oracle=config.pop('oracle_parameters',None)
        if (kind=='param_oracle')!=(oracle is not None):
            raise ValueError('Only param_oracle requires and accepts oracle_parameters')
        super().__init__(attitude,'nominal_dynamics',config=config,variant='no_reaction_ff',allocation_effectiveness=False)
        self.method=kind
        self.observer=ParameterObserver(self.inner.p,**self.observer.config)
        self.parameters=ConstrainedParameters(self.inner.p,**estimator_config)
        self.adaptation_enabled=True
        self._oracle=None if oracle is None else tuple(oracle)
        if oracle is not None:self.parameters.set_oracle(oracle)

    def set_adaptation_enabled(self,enabled):
        """Freeze the calibrated parameters; observations/control keep running."""
        self.adaptation_enabled=bool(enabled)

    def observe(self,*args,**kwargs):
        diagnostic=super().observe(*args,**kwargs)
        dt=float(args[2] if len(args)>2 else kwargs['dt'])
        if diagnostic['label_valid']:
            self.parameters.update(diagnostic['parameter_regressor'],diagnostic['parameter_target_Nm'],dt,
                frozen=self.method!='param_adaptive' or not self.adaptation_enabled or diagnostic['adaptation_frozen'])
        diagnostic.update(estimated_effective_parameters=self.parameters.physical_parameters.copy(),
            parameter_estimate=self.parameters.physical_parameters.copy(),
            parameter_covariance_diagonal=np.diag(self.parameters.covariance).copy(),
            parameter_information_eigenvalues=np.linalg.eigvalsh(self.parameters.information),
            parameter_updates=self.parameters.updates,
            parameter_robust_weight=self.parameters.last.get('robust_weight',1.),
            parameter_adaptation_enabled=self.adaptation_enabled,
            oracle_comparator=self.method=='param_oracle')
        self._diagnostics=diagnostic
        return diagnostic

    def _physical_bias(self,diagnostic):
        _,cx,cy=self.parameters.physical_parameters
        correction=np.cross((cx-self.inner.p.dx,cy-self.inner.p.dy,0.),diagnostic['interval_force_N'])
        adjusted=dict(diagnostic,interval_drift_moment=diagnostic['interval_drift_moment']+correction)
        return super()._physical_bias(adjusted)

    def update(self,*args,**kwargs):
        nominal_allocate=original.allocate
        def allocated(moment,thrust,params):
            gain=float(self.parameters.physical_parameters[0])
            private=replace(params,L=params.L*gain)
            estimated=float(self.observer.chain.motor.T or 0.)
            result=allocate_with_estimated_thrust(moment,thrust,private,estimated)
            self._diagnostics['allocation_effective_lever_gain']=gain
            self._diagnostics['allocation_estimated_thrust_N']=estimated
            return result
        original.allocate=allocated
        try:return super().update(*args,**kwargs)
        finally:original.allocate=nominal_allocate

    def reset(self):
        super().reset();self.parameters.reset();self.adaptation_enabled=True
        if self._oracle is not None:self.parameters.set_oracle(self._oracle)


def make_controller(attitude,kind='baseline',model_path=None,config=None,*,warmup_s=.5):
    """Main methods receive observations only; oracle truth has an explicit API."""
    if kind not in KINDS:raise ValueError(f'Unknown adaptive-setup controller {kind}')
    if kind in ('baseline','dob','composite_constant'):
        if 'oracle_parameters' in (config or {}):raise ValueError('Ordinary controller cannot accept oracle parameters')
        return corrected_factory(attitude,kind,model_path,config,warmup_s=warmup_s,
            reaction_feedforward=False,reference_feedforward=True,allocation_effectiveness=True)
    return BaselinePrefix(StructuredController(attitude,kind,config),warmup_s)
