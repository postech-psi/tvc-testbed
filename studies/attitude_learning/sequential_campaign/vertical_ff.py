"""Research-only altitude FF at the acceleration sum, before saturation/slew.

Adding vertical feedforward after the altitude loop's dynamic thrust clipping
feeds it back into the next slew bounds and can ratchet thrust. This adapter
adds it once before clipping. Zero FF reproduces the frozen altitude law.
"""
from tvc_control.control.mathx import quat_to_rotmat,thrust_axis,clamp,isclose


class AltitudeFeedforward:
    def __init__(self,inner,acceleration=None):
        self.inner=inner;self.acceleration=acceleration;self.time=0.
        self.reference_velocity=0.
        self.reference_acceleration=0.

    def __getattr__(self,name):return getattr(self.inner,name)

    def update(self,z,vz,q,delta,z_des,dt,vz_limits=None,thrust_max=None,thrust_min=None):
        c=self.inner;lo,hi=vz_limits or (-c.gains.vz_max,c.gains.vz_max)
        c.vz_des=clamp(c.gains.kp_alt*(z_des-z)+self.reference_velocity,lo,hi)
        az=c.pid_vz.update(c.vz_des-vz,dt,freeze=c.thrust_saturated)
        if c.tilt_compensation:
            r=quat_to_rotmat(q)[2];n=thrust_axis(delta)
            projection=max(sum(a*b for a,b in zip(r,n)),c.cos_min)
        else:projection=1.
        ff=self.reference_acceleration if self.acceleration is None else float(self.acceleration(self.time))
        self.time+=dt
        requested=c.p.m*(c.p.g+az+ff)/projection
        top=c.p.T_max if thrust_max is None else min(thrust_max,c.p.T_max)
        bottom=c.p.T_min if thrust_min is None else max(thrust_min,c.p.T_min)
        top=max(top,c.p.T_min)
        applied=clamp(requested,min(bottom,top),top)
        c.thrust_saturated=not isclose(applied,requested)
        return applied
