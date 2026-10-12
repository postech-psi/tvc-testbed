"""Six-degree-of-freedom rigid-body equations with a full inertia tensor."""

import math
from functools import lru_cache

import numpy as np

from ..control.params import VehicleParams
from ..control.mathx import thrust_axis
from .aero import drag_force_inertial, ground_effect_factor


def quat_kinematics(q, omega):
    """dq/dt = 0.5 * Omega(omega) @ q  -- linear, singularity-free kinematics.

    Lives with the plant, not with the flight-code math: only an integrator
    needs it, and keeping it here is what lets control/mathx.py stay free of numpy.
    """
    qw, qx, qy, qz = q
    wx, wy, wz = omega
    return (0.5 * (-wx * qx - wy * qy - wz * qz),
            0.5 * (wx * qw + wz * qy - wy * qz),
            0.5 * (wy * qw - wz * qx + wx * qz),
            0.5 * (wz * qw + wy * qx - wx * qy))


def rk4_step(f, t, x, dt, *args):
    """One classical Runge-Kutta step of x' = f(t, x, *args)."""
    k1 = f(t, x, *args)
    k2 = f(t + 0.5 * dt, x + 0.5 * dt * k1, *args)
    k3 = f(t + 0.5 * dt, x + 0.5 * dt * k2, *args)
    k4 = f(t + dt, x + dt * k3, *args)
    return x + dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4)


@lru_cache(maxsize=16)
def _inertia(ixx, iyy, izz, ixy, ixz, iyz):
    """(I, I^-1) as tuples of rows. Off-diagonal sign convention follows the SDF's:
    I = [[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]], which is what generate_model.py
    emits from the same YAML fields."""
    tensor = np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]], dtype=float)
    return (tuple(map(tuple, tensor.tolist())),
            tuple(map(tuple, np.linalg.inv(tensor).tolist())))


def dynamics(t, x, T, delta, params: VehicleParams, tau_p=0.0, env=None, delta_accel=None):
    """State derivative for the 6-DOF rigid body. The right-hand side the integrators use.

    x = [r(3), v(3), q(4), omega(3)]  (13 states)
    T:      scalar thrust magnitude [N]
    delta:  [delta1, delta2] gimbal deflection angles [rad]
    tau_p:  net propeller reaction torque about the THRUST AXIS [N*m], from the
            deliberate imbalance between the two counter-rotating coax props.
            Defaults to 0 so every existing caller integrates exactly as before.
    env:    outside forces (floor, tethers, pushes; physics/environment.py), or None.
    delta_accel: [delta1, delta2] angular acceleration of the rings [rad/s^2], or None. The
            motor stack is heavy; swinging it turns the body the other way.

    Written in scalar arithmetic: at 13 states the array overhead of numpy costs far more
    than the arithmetic, and the flight rehearsal calls this four times per millisecond.
    """
    rx, ry, rz, vx, vy, vz, qw, qx, qy, qz, wx, wy, wz = x.tolist()
    n = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
    qw, qx, qy, qz = qw / n, qx / n, qy / n, qz / n

    # Body -> world rotation, rows.
    R = ((1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qw * qz), 2 * (qx * qz + qw * qy)),
         (2 * (qx * qy + qw * qz), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qw * qx)),
         (2 * (qx * qz - qw * qy), 2 * (qy * qz + qw * qx), 1 - 2 * (qx * qx + qy * qy)))

    nx, ny, nz = thrust_axis((float(delta[0]), float(delta[1])))
    fx, fy, fz = T * nx, T * ny, T * nz

    # AERODYNAMICS (opt-in, ESTIMATED -- see physics/aero.py). Off by default, in
    # which case the acceleration is thrust and gravity only. Ground effect boosts
    # only the TRANSLATIONAL thrust (not the moment: the torque below uses the
    # commanded thrust); drag opposes the inertial velocity. The ground-effect
    # height is the propellers' height above the floor, not the CG's.
    m = params.m
    lift = 1.0
    dragx = dragy = dragz = 0.0
    if params.aero_enabled:
        lift = ground_effect_factor(rz - params.rotor_below_cg, params.rotor_radius)
        dragx, dragy, dragz = drag_force_inertial((vx, vy, vz), params.cd, params.ref_area, params.rho)
    ax = (lift * (R[0][0] * fx + R[0][1] * fy + R[0][2] * fz) + dragx) / m
    ay = (lift * (R[1][0] * fx + R[1][1] * fy + R[1][2] * fz) + dragy) / m
    az = (lift * (R[2][0] * fx + R[2][1] * fy + R[2][2] * fz) + dragz) / m - params.g

    # Thrust acts at the gimbal pivot, which sits at d = (dx, dy, -L) from the CG: L below it
    # along the thrust axis and off to the side by the lateral CG offset.
    # tau_P acts along the PROP AXIS, not along body z: the props are mounted on
    # the gimbal, so their reaction torque tilts with the thrust. That is what
    # couples the roll channel into the lateral axes -- expanding gives
    #     M_x = -T*L*sin(d2)cos(d1) + tau_P*sin(d1)
    #     M_y = -T*L*sin(d1)        - tau_P*sin(d2)cos(d1)
    #     M_z =                       tau_P*cos(d1)cos(d2)
    dx, dy, dz = params.dx, params.dy, -params.L
    tx = dy * fz - dz * fy + tau_p * nx
    ty = dz * fx - dx * fz + tau_p * ny
    tz = dx * fy - dy * fx + tau_p * nz

    # The stack's reaction. It has the sign of the thrust's own moment, M = -T*L*delta - J*delta_accel,
    # so for a fast enough swing the gimbal turns the body the wrong way (measured on the hanging
    # vehicle, 2026-10-06; J is that fit, which lumps the stack's inertia about the pivot with
    # the sideways force of its offset centre of mass).
    if delta_accel is not None:
        j1, j2 = params.delta_reaction_inertia
        tx -= j2 * float(delta_accel[1])
        ty -= j1 * float(delta_accel[0])

    if env is not None:
        (ex, ey, ez), (ux, uy, uz) = env.wrench(t, (rx, ry, rz), (vx, vy, vz), R, (wx, wy, wz))
        ax, ay, az = ax + ex / m, ay + ey / m, az + ez / m
        tx, ty, tz = tx + ux, ty + uy, tz + uz

    # Full inertia tensor. Historical products were assumed zero; re-expressing that
    # tensor in the rebuilt vehicle's frame creates nonzero Ixy. This coordinate
    # change is not a new mass-property measurement (docs/vehicle/mass_properties.md).
    I, I_inv = _inertia(params.Ix, params.Iy, params.Iz, params.Ixy, params.Ixz, params.Iyz)
    hx = I[0][0] * wx + I[0][1] * wy + I[0][2] * wz
    hy = I[1][0] * wx + I[1][1] * wy + I[1][2] * wz
    hz = I[2][0] * wx + I[2][1] * wy + I[2][2] * wz
    bx = tx - (wy * hz - wz * hy)
    by = ty - (wz * hx - wx * hz)
    bz = tz - (wx * hy - wy * hx)
    wdx = I_inv[0][0] * bx + I_inv[0][1] * by + I_inv[0][2] * bz
    wdy = I_inv[1][0] * bx + I_inv[1][1] * by + I_inv[1][2] * bz
    wdz = I_inv[2][0] * bx + I_inv[2][1] * by + I_inv[2][2] * bz

    dqw, dqx, dqy, dqz = quat_kinematics((qw, qx, qy, qz), (wx, wy, wz))
    return np.array([vx, vy, vz, ax, ay, az, dqw, dqx, dqy, dqz, wdx, wdy, wdz])
