"""Altitude error becomes climb rate and total thrust, with tilt compensation."""

from .params import VehicleParams, ControlGains
from .mathx import quat_to_rotmat, thrust_axis, clamp, isclose
from .pid import PID


class AltitudeController:
    """Cascade P (altitude -> climb rate) + PID (climb rate -> accel) -> thrust.

    Vertical dynamics are

        m*z_ddot = T * (R(q) n_hat) . z_inertial - m*g

    so the useful fraction of thrust is cos(theta), theta being the angle between the thrust
    axis and vertical. Dividing the thrust command by that projection cancels the altitude
    sag from a tilt at the instant the tilt happens, instead of waiting for the altitude
    error to grow. The divisor is floored (cos_min) so a large or briefly bad attitude
    estimate cannot demand unbounded thrust.
    """

    def __init__(self, params: VehicleParams, gains: ControlGains, cos_min=0.7,
                 tilt_compensation=True):
        self.p = params
        self.gains = gains
        self.cos_min = cos_min
        self.tilt_compensation = tilt_compensation
        self.pid_vz = PID(kp=gains.kp_vz, ki=gains.ki_vz, kd=gains.kd_vz,
                          i_limit=gains.i_limit_vz)
        self.thrust_saturated = False
        self.vz_des = 0.0       # last climb-rate target, for logs

    def reset(self):
        """Clear the climb-rate integrator and the saturation flag."""
        self.pid_vz.reset()
        self.thrust_saturated = False
        self.vz_des = 0.0

    def update(self, z, vz, q, delta, z_des, dt, vz_limits=None, thrust_max=None, thrust_min=None,
               vz_target=None, accel_bias=0.0):
        """Altitude state + current gimbal -> total thrust command [N].

        vz_limits   (slowest, fastest) climb rate [m/s]; default +-vz_max of the gains. A
                    far-away target then means a steady climb or descent at the limit.
        thrust_max  the most thrust allowed on this step; default the vehicle's maximum.
        thrust_min  the least thrust allowed on this step, for a smooth mode transfer.
        vz_target   explicit climb-rate target, bypassing the height-error calculation.
        accel_bias  estimated vertical disturbance acceleration to cancel [m/s^2].
        """
        lo, hi = vz_limits or (-self.gains.vz_max, self.gains.vz_max)
        target = self.gains.kp_alt * (z_des - z) if vz_target is None else vz_target
        self.vz_des = clamp(target, lo, hi)
        # Anti-windup: hold the integrator while the previous command was clipped.
        az_des = self.pid_vz.update(self.vz_des - vz, dt, freeze=self.thrust_saturated)

        # Projection of the (gimballed, then rotated) thrust axis onto vertical.
        if self.tilt_compensation:
            r2 = quat_to_rotmat(q)[2]
            n = thrust_axis(delta)
            proj = max(r2[0] * n[0] + r2[1] * n[1] + r2[2] * n[2], self.cos_min)
        else:
            proj = 1.0

        T_cmd = self.p.m * (self.p.g + az_des - accel_bias) / proj
        T_top = self.p.T_max if thrust_max is None else min(thrust_max, self.p.T_max)
        T_bottom = self.p.T_min if thrust_min is None else max(thrust_min, self.p.T_min)
        T_top = max(T_top, self.p.T_min)
        T_clipped = clamp(T_cmd, min(T_bottom, T_top), T_top)
        self.thrust_saturated = not isclose(T_clipped, T_cmd)
        return T_clipped
