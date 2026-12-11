"""Explicit actuator integration adapters for a separate development protocol.

No changes to the frozen original controller or flight programs.
"""
from __future__ import annotations

import numpy as np
from . import controllers

VARIANTS=('full','no_reaction_ff','no_refdot_ff','no_reaction_no_refdot')


class RecordingObserver(controllers.FlightObserver):
    def model_components(self,omega):
        j1,j2=self.p.delta_reaction_inertia
        if hasattr(self,'_reaction_samples'):
            self._reaction_samples.append(np.array((-j2*self.chain.gimbal.accel[1],
                                                     -j1*self.chain.gimbal.accel[0],0.)))
        return super().model_components(omega)

    def observe(self,*args,**kwargs):
        self._reaction_samples=[]
        diagnostic=super().observe(*args,**kwargs)
        diagnostic['interval_ring_reaction_moment']=(np.mean(self._reaction_samples,axis=0)
                                                    if self._reaction_samples else np.zeros(3))
        return diagnostic


class FeedforwardAblation(controllers.FlightDomainController):
    def __init__(self,*args,variant='full',**kwargs):
        if variant not in VARIANTS:raise ValueError('Unknown diagnostic ablation')
        super().__init__(*args,**kwargs)
        self.variant=variant
        self.observer=RecordingObserver(self.inner.p,**self.observer.config)

    def _physical_bias(self,diagnostic):
        if self.variant in ('no_reaction_ff','no_reaction_no_refdot'):
            diagnostic=dict(diagnostic,interval_drift_moment=
                diagnostic['interval_drift_moment']-diagnostic['interval_ring_reaction_moment'])
        return super()._physical_bias(diagnostic)

    def _reference_feedforward(self,diagnostic):
        if self.variant in ('no_refdot_ff','no_reaction_no_refdot'):
            diagnostic=dict(diagnostic,rate_reference_derivative=np.zeros(2))
        return super()._reference_feedforward(diagnostic)


class BaselinePrefix:
    """Common predetermined startup, not a quality gate or a stop condition."""
    def __init__(self,controller,warm_s=.5):
        self.controller=controller
        self.warm_s=float(warm_s)
        self.elapsed=0.

    def __getattr__(self,name):return getattr(self.controller,name)

    def update(self,q,omega,pitch_des,yaw_des,T_des,dt,roll_des=0.,roll_hold=True,
               hold_integrators=False,tilt_offset=(0.,0.)):
        c=self.controller
        warming=self.elapsed<self.warm_s-1e-12
        if warming:
            c.thrust=float(T_des);c.reference=(float(pitch_des),float(yaw_des))
            c._tracking_roll=float(roll_des);c._tracking_offset=tuple(tilt_offset)
            c.observe(q,omega,dt,allow_adaptation=not hold_integrators)
            result=c.inner.update(q,omega,pitch_des,yaw_des,T_des,dt,roll_des,
                                  roll_hold,hold_integrators,tilt_offset)
            c.set_previous_allocation(c.inner.last_alloc)
        else:
            result=c.update(q,omega,pitch_des,yaw_des,T_des,dt,roll_des,
                            roll_hold,hold_integrators,tilt_offset)
        c._diagnostics.update(startup_prefix_active=warming,startup_elapsed_s=self.elapsed)
        self.elapsed+=dt
        return result



def make_controller(attitude,kind='baseline',model_path=None,config=None,*,warmup_s=.5,
                    reaction_feedforward=True,reference_feedforward=True):
    variant=('full' if reaction_feedforward and reference_feedforward else
             'no_reaction_ff' if reference_feedforward else
             'no_refdot_ff' if reaction_feedforward else 'no_reaction_no_refdot')
    return BaselinePrefix(FeedforwardAblation(attitude,kind,model_path,config,variant=variant),warmup_s)
