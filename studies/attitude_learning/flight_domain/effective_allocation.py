"""Optional research allocation using past estimated thrust effectiveness.

This does not change the requested total thrust or invert the voltage map into
a motor command. Only the private angular allocator's T*L effectiveness is
scheduled from the command-driven thrust estimate. The actual plant and
observer retain their original lever arm and motor dynamics.
"""
from __future__ import annotations

from dataclasses import replace
import math

from . import controllers
from .actuator_integration import FeedforwardAblation,BaselinePrefix

_NOMINAL_ALLOCATE=controllers.allocate


def allocate_with_estimated_thrust(moment,thrust,params,estimated_thrust):
    commanded=max(params.T_min,min(params.T_max,float(thrust)))
    if not math.isfinite(estimated_thrust) or estimated_thrust<=0.:
        # Startup has no delivered-thrust estimate. Retain nominal allocation
        # until the fixed baseline prefix supplies command history; no stop.
        return _NOMINAL_ALLOCATE(moment,thrust,params)
    private=replace(params,L=params.L*float(estimated_thrust)/commanded)
    return _NOMINAL_ALLOCATE(moment,thrust,private)


class EffectiveAllocationController(FeedforwardAblation):
    def __init__(self,*args,allocation_effectiveness=True,**kwargs):
        super().__init__(*args,**kwargs)
        self.allocation_effectiveness=bool(allocation_effectiveness)

    def update(self,*args,**kwargs):
        if not self.allocation_effectiveness or self.kind in ('baseline','actuator_indi'):
            return super().update(*args,**kwargs)
        original=controllers.allocate
        def allocated(moment,thrust,params):
            # Called after this step's observer update. This estimate only sees
            # past commands/voltage; it is not the simulator's hidden thrust.
            estimated=float(self.observer.chain.motor.T or 0.)
            result=allocate_with_estimated_thrust(moment,thrust,params,estimated)
            self._diagnostics['allocation_estimated_thrust_N']=estimated
            self._diagnostics['allocation_effective_lever_scale']=(estimated/result.T_cmd
                if estimated>0. and result.T_cmd>0. else 1.)
            return result
        # Frozen controller source remains untouched. Every simulation worker
        # is a separate process and executes controllers serially; always undo.
        controllers.allocate=allocated
        try:return super().update(*args,**kwargs)
        finally:controllers.allocate=original


def make_controller(attitude,kind='baseline',model_path=None,config=None,*,warmup_s=.5,
                    reaction_feedforward=False,reference_feedforward=True,
                    allocation_effectiveness=True):
    variant=('full' if reaction_feedforward and reference_feedforward else
             'no_reaction_ff' if reference_feedforward else
             'no_refdot_ff' if reaction_feedforward else 'no_reaction_no_refdot')
    controller=EffectiveAllocationController(attitude,kind,model_path,config,variant=variant,
                                             allocation_effectiveness=allocation_effectiveness)
    return BaselinePrefix(controller,warmup_s)
