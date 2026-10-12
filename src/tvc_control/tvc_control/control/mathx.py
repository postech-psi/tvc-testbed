"""Quaternion, rotation and numeric helpers. Quaternion order is w, x, y, z."""

import math


def quat_normalize(q):
    """Renormalize to unit quaternion (mandatory after every integration step;
    truncation error accumulates otherwise -- see Step 1 guide, Prop. on renorm)."""
    qw, qx, qy, qz = q
    n = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
    return (qw / n, qx / n, qy / n, qz / n)


def quat_to_rotmat(q):
    """Body -> inertial rotation matrix R(q), from unit quaternion q=(qw,qx,qy,qz).

    Returned as a tuple of rows. Callers that want to matrix-multiply wrap it in
    np.array -- but only the plant does that, because only the plant integrates.
    """
    qw, qx, qy, qz = q
    return (
        (1 - 2*(qy**2 + qz**2), 2*(qx*qy - qw*qz),     2*(qx*qz + qw*qy)),
        (2*(qx*qy + qw*qz),     1 - 2*(qx**2 + qz**2), 2*(qy*qz - qw*qx)),
        (2*(qx*qz - qw*qy),     2*(qy*qz + qw*qx),     1 - 2*(qx**2 + qy**2)),
    )


def quat_rotate(q, v):
    """Rotate v from BODY into INERTIAL: returns R(q) @ v.

    The same rotation quat_to_rotmat builds, applied without building the
    matrix, because the callers that need it are outside the integrator and may
    not use numpy. It exists because two frames meet at the transport boundary:
    nav_msgs/Odometry and gz.msgs.Odometry both report the twist in the CHILD
    (body) frame per REP-105, while EstimatedState.vel_i is inertial by
    definition. Feeding one as the other is exact only while the vehicle is
    level, which is the one condition a TVC test never holds.
    """
    r = quat_to_rotmat(q)
    return tuple(r[i][0]*v[0] + r[i][1]*v[1] + r[i][2]*v[2] for i in range(3))


def quat_rotate_inv(q, v):
    """Rotate v from INERTIAL into BODY: returns R(q).T @ v."""
    r = quat_to_rotmat(q)
    return tuple(r[0][i]*v[0] + r[1][i]*v[1] + r[2][i]*v[2] for i in range(3))


def quat_to_euler(q):
    """ZYX (roll-yaw-pitch) Euler angles, for readout/plotting ONLY -- never
    used internally for kinematics propagation (that would reintroduce gimbal lock)."""
    qw, qx, qy, qz = q
    pitch = math.atan2(2*(qw*qx + qy*qz), 1 - 2*(qx**2 + qy**2))
    s = 2*(qw*qy - qz*qx)
    s = 1.0 if s > 1.0 else (-1.0 if s < -1.0 else s)
    yaw = math.asin(s)
    roll = math.atan2(2*(qw*qz + qx*qy), 1 - 2*(qy**2 + qz**2))
    return (pitch, yaw, roll)


def euler_to_quat(pitch, yaw, roll):
    """Construct a quaternion from ZYX Euler angles (used only to set up initial
    conditions / disturbances in a human-friendly way)."""
    cr, sr = math.cos(pitch/2), math.sin(pitch/2)
    cp, sp = math.cos(yaw/2), math.sin(yaw/2)
    cy, sy = math.cos(roll/2), math.sin(roll/2)
    return (cr*cp*cy + sr*sp*sy,
            sr*cp*cy - cr*sp*sy,
            cr*sp*cy + sr*cp*sy,
            cr*cp*sy - sr*sp*cy)


def thrust_axis(delta):
    """Unit vector n_hat along the gimballed thrust axis, in the body frame.

    Exact (not small-angle). n_hat = R_x(d2) R_y(d1) [0,0,1], matching the SDF
    joint chain, so the analytic plant and Gazebo tilt the thrust vector the
    same way. d1 is the INNER ring, deflecting in the yaw plane (about body y);
    d2 is the OUTER ring, deflecting in the pitch plane (about body x).
    """
    d1, d2 = delta[0], delta[1]
    return (math.sin(d1),
            -math.sin(d2) * math.cos(d1),
            math.cos(d1) * math.cos(d2))


def clamp(v, lo, hi):
    """The one clamp. numpy's clip is not available in flight code."""
    return lo if v < lo else (hi if v > hi else v)


def isclose(a, b):
    """numpy.isclose's default predicate, reproduced exactly.

    Written out rather than approximated because it decides saturation flags,
    and a flag that fires one step earlier or later changes anti-windup
    behaviour. rtol=1e-5, atol=1e-8, compared against |b|.
    """
    return abs(a - b) <= 1e-8 + 1e-5 * abs(b)


def quat_mul(p, q):
    """Hamilton product p (x) q, both (qw, qx, qy, qz)."""
    pw, px, py, pz = p
    qw, qx, qy, qz = q
    return (pw*qw - px*qx - py*qy - pz*qz,
            pw*qx + px*qw + py*qz - pz*qy,
            pw*qy - px*qz + py*qw + pz*qx,
            pw*qz + px*qy - py*qx + pz*qw)


def quat_conj(q):
    """Conjugate = inverse for a unit quaternion."""
    return (q[0], -q[1], -q[2], -q[3])


def attitude_error(q, q_des):
    """Body-frame attitude error [rad], sign-matched to (desired - actual): (tilt x, tilt y, twist z).

    The error rotation qe = q^-1 (x) q_des is split into a tilt and a twist:

      tilt   the rotation that takes the body thrust axis onto the desired thrust axis. Its
             axis lies in the body x-y plane, so it is the part the gimbal can correct.
      twist  what is left, a rotation about the thrust axis, corrected by the propellers.

    The split matters because the two are not equally trustworthy. The twist depends on the
    heading estimate, which on this vehicle moved by tens of degrees when the motors ran, and
    it is free to wander when the roll angle loop is off. The plain vector part 2*qe_v mixes
    the twist into the lateral components: with a twist error psi, a fraction tan(psi/2) of
    every tilt correction goes to the wrong ring (27 % at 30 degrees). Here the lateral
    components are the true tilt in body axes whatever the twist is.

    For small errors this equals 2*qe_v and the Euler difference. The sign of qe_w picks the
    short way round for the twist.
    """
    w, x, y, z = quat_mul(quat_conj(q), q_des)
    if w < 0.0:
        w, x, y, z = -w, -x, -y, -z
    # Desired thrust axis in body coordinates: the third column of R(qe).
    vx = 2.0 * (x * z + w * y)
    vy = 2.0 * (y * z - w * x)
    vz = 1.0 - 2.0 * (x * x + y * y)
    s = math.hypot(vx, vy)
    scale = math.atan2(s, vz) / s if s > 1e-9 else 1.0
    return (-vy * scale, vx * scale, 2.0 * math.atan2(z, w))


def tilt_angle(q):
    """Angle between the body thrust axis and the world vertical [rad]."""
    return math.acos(clamp(1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]), -1.0, 1.0))
