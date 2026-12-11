"""Force-domain horizontal compensation and a matched change of nominal input.

The physical observer uses R F_gimbal/m - g. The stabilized outer loop commands
body lean, with altitude owning the vertical specific force. Its nominal XY is
therefore f_z * R[:,2]_xy / R[2,2]. A second, zero-measurement observer filters
the difference of these nominal maps with the SAME discrete ESO kernel. Adding
its disturbance to the physical residual changes coordinates without feeding
instantaneous ring motion into the attitude target or inverting TVC's RHP zero.
"""

import math

import numpy as np

from .actuator_observer import RateESO
from .mathx import euler_to_quat, quat_to_rotmat


class NominalMap:
    """Causal model-map translation; not another measurement or physical identifier."""

    def __init__(self, bandwidth_hz):
        self.observer = RateESO(bandwidth_hz, math.inf, channels=3)

    @property
    def disturbance(self):
        return self.observer.disturbance

    def reset(self):
        self.observer.reset()

    def update(self, physical, virtual, dt, valid):
        self.observer.update(np.zeros(3), np.asarray(virtual)-physical, dt, valid=valid)

    def transfer(self, acceleration):
        # Paired with subtraction from the physical ESO. Both predictions and their
        # sum stay unchanged when a constant component moves into the learned model.
        self.observer.disturbance += acceleration


def lean_axis(lean, heading=0.0):
    return np.asarray(quat_to_rotmat(euler_to_quat(*lean, heading)))[:, 2]


def force_lean(force, heading=0.0):
    """Upward force -> existing ZYX pitch/yaw target at the specified heading."""
    x, y, z = force
    c, s = math.cos(heading), math.sin(heading)
    x, y = c*x+s*y, -s*x+c*y
    return (math.atan2(-y, math.hypot(x, z)), math.atan2(x, z))


def horizontal_target(requested, specific_z, correction, heading=0.0):
    """Convert the baseline lean to a force request, subtract XY residual once.

    specific_z is the altitude-prioritized *bounded* vertical thrust/mass request,
    including vertical ESO. The inner attitude loop and allocator remain dynamic;
    rings are never independently inverted here. Zero correction is exact parity.
    """
    if not any(correction):
        return tuple(requested)
    axis = lean_axis(requested, heading)
    force = specific_z * axis / max(axis[2], .1)
    force[:2] -= correction
    return force_lean(force, heading)


def supported_target(applied, specific_z, correction, heading=0.0):
    """Pull a limited force back into the outer integrator's lean coordinates."""
    axis = lean_axis(applied, heading)
    force = specific_z * axis / max(axis[2], .1)
    force[:2] += correction
    return force_lean(force, heading)


def limit_target(target, previous, norm_limit, slew_limit, dt):
    result = np.array(target, float, copy=True)
    length = np.linalg.norm(result)
    if length > norm_limit:
        result *= norm_limit / length
    prior = np.array(previous, float, copy=True)
    # Entry from outside the envelope is handled by the caller's manual filter.
    length = np.linalg.norm(prior)
    if length > norm_limit:
        prior *= norm_limit / length
    change = result-prior
    length = np.linalg.norm(change)
    if length > slew_limit*dt:
        result = prior + change * (slew_limit*dt/length)
    return tuple(float(x) for x in result)
