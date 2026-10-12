"""Forces from outside the vehicle: the floor under the feet, tethers and test pushes.

Everything here is a force on the rigid body of physics/rigidbody.py, whose position is the CG.
Points on the vehicle are given relative to the CG in body axes. Vectors are plain tuples: the
flight rehearsal evaluates this four times per millisecond.
"""

import math
from dataclasses import dataclass

from ..control.mathx import quat_normalize, quat_to_rotmat

ZERO = (0.0, 0.0, 0.0)


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _to_world(R, v):
    return (R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2],
            R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2],
            R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2])


def _to_body(R, v):
    return (R[0][0] * v[0] + R[1][0] * v[1] + R[2][0] * v[2],
            R[0][1] * v[0] + R[1][1] * v[1] + R[2][1] * v[2],
            R[0][2] * v[0] + R[1][2] * v[1] + R[2][2] * v[2])


def _point(pos, vel, R, omega, r_b):
    """World position and velocity of the body point r_b."""
    p = _to_world(R, r_b)
    v = _to_world(R, _cross(omega, r_b))
    return (pos[0] + p[0], pos[1] + p[1], pos[2] + p[2]), (vel[0] + v[0], vel[1] + v[1], vel[2] + v[2])


def unpack(x):
    """State vector of rigidbody.dynamics -> (pos, vel, R, omega) as used by the sources here."""
    x = [float(v) for v in x]
    return tuple(x[0:3]), tuple(x[3:6]), quat_to_rotmat(quat_normalize(x[6:10])), tuple(x[10:13])


@dataclass
class Ground:
    """A flat floor at z = 0 under the feet: a spring and damper per foot, with friction.

    Friction is a spring too. Each foot that touches down gets an anchor on the floor where it
    landed and is held to it by a sideways spring and damper; when that force would exceed
    friction * normal force the foot slides and drags the anchor along. So a foot at rest
    stays at rest (a force law proportional to sliding speed lets the vehicle creep, and
    its stiffness about the thrust axis is more than a 1 ms step can integrate).

    The anchors are the one piece of state outside the integrator: call step(x) once after
    each integration step.
    """

    feet_b: tuple                       # foot positions relative to the CG, body axes [m]
    stiffness: float = 15000.0          # N/m per foot, normal
    damping: float = 120.0              # N s/m per foot, normal
    friction: float = 0.8
    side_stiffness: float = 5000.0      # N/m per foot, holding a foot to its anchor
    side_damping: float = 20.0          # N s/m per foot

    def __post_init__(self):
        self._anchors = [None] * len(self.feet_b)

    def _foot(self, i, pos, vel, R, omega):
        """(force on the foot in world axes, foot position) or (None, position) off the floor."""
        p, v = _point(pos, vel, R, omega, self.feet_b[i])
        if p[2] >= 0.0:
            return None, p
        normal = -self.stiffness * p[2] - self.damping * v[2]
        if normal <= 0.0:
            return None, p
        anchor = self._anchors[i] or (p[0], p[1])
        fx = -self.side_stiffness * (p[0] - anchor[0]) - self.side_damping * v[0]
        fy = -self.side_stiffness * (p[1] - anchor[1]) - self.side_damping * v[1]
        limit, size = self.friction * normal, math.hypot(fx, fy)
        if size > limit:
            fx, fy = fx * limit / size, fy * limit / size
        return (fx, fy, normal), p

    def wrench(self, t, pos, vel, R, omega):
        fx = fy = fz = tx = ty = tz = 0.0
        for i, r_b in enumerate(self.feet_b):
            f, _ = self._foot(i, pos, vel, R, omega)
            if f is None:
                continue
            tau = _cross(r_b, _to_body(R, f))
            fx, fy, fz = fx + f[0], fy + f[1], fz + f[2]
            tx, ty, tz = tx + tau[0], ty + tau[1], tz + tau[2]
        return (fx, fy, fz), (tx, ty, tz)

    def step(self, x):
        """Move the anchors after an integration step: set on touchdown, dragged when sliding,
        dropped when the foot lifts."""
        pos, vel, R, omega = unpack(x)
        for i in range(len(self.feet_b)):
            f, p = self._foot(i, pos, vel, R, omega)
            if f is None:
                self._anchors[i] = None
                continue
            anchor = self._anchors[i] or (p[0], p[1])
            reach = self.friction * f[2] / self.side_stiffness      # the spring's stretch when sliding
            dx, dy = p[0] - anchor[0], p[1] - anchor[1]
            dist = math.hypot(dx, dy)
            if dist > reach > 0.0:
                anchor = (p[0] - dx * reach / dist, p[1] - dy * reach / dist)
            self._anchors[i] = anchor

    def lowest_foot(self, x):
        """Height of the lowest foot above the floor [m], from a state vector."""
        pos, vel, R, omega = unpack(x)
        return min(_point(pos, vel, R, omega, r_b)[0][2] for r_b in self.feet_b)

    def standing_height(self, weight_n):
        """CG height with the vehicle at rest on a level floor [m]."""
        return -min(r[2] for r in self.feet_b) - weight_n / (len(self.feet_b) * self.stiffness)


@dataclass
class Tether:
    """A line that pulls only when stretched beyond its free length."""

    attach_b: tuple                     # where it is tied on the vehicle, relative to the CG
    anchor_i: tuple                     # where the other end is fixed, world axes
    length: float                       # m, free length
    stiffness: float = 2000.0           # N/m
    damping: float = 20.0               # N s/m
    name: str = "tether"

    def _pull(self, pos, vel, R, omega):
        """(tension [N], unit vector from the attach point toward the anchor)."""
        p, v = _point(pos, vel, R, omega, self.attach_b)
        d = (self.anchor_i[0] - p[0], self.anchor_i[1] - p[1], self.anchor_i[2] - p[2])
        dist = math.sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2])
        if dist <= self.length:
            return 0.0, ZERO
        u = (d[0] / dist, d[1] / dist, d[2] / dist)
        closing = v[0] * u[0] + v[1] * u[1] + v[2] * u[2]
        return max(self.stiffness * (dist - self.length) - self.damping * closing, 0.0), u

    def wrench(self, t, pos, vel, R, omega):
        tension, u = self._pull(pos, vel, R, omega)
        if tension == 0.0:
            return ZERO, ZERO
        f = (tension * u[0], tension * u[1], tension * u[2])
        return f, _cross(self.attach_b, _to_body(R, f))

    def tension(self, x):
        """Tension [N] from a state vector."""
        return self._pull(*unpack(x))[0]


@dataclass
class Push:
    """A test disturbance: a world-frame force at a body point and/or a body torque, for a time."""

    start_s: float
    duration_s: float
    force_i: tuple = ZERO               # N, world axes
    at_b: tuple = ZERO                  # where the force acts, relative to the CG
    torque_b: tuple = ZERO              # N m, body axes

    def wrench(self, t, pos, vel, R, omega):
        if not self.start_s <= t < self.start_s + self.duration_s:
            return ZERO, ZERO
        tau = _cross(self.at_b, _to_body(R, self.force_i))
        return self.force_i, (tau[0] + self.torque_b[0], tau[1] + self.torque_b[1],
                              tau[2] + self.torque_b[2])


class Environment:
    """The sum of every outside force on the vehicle."""

    def __init__(self, sources=()):
        self.sources = list(sources)

    def wrench(self, t, pos, vel, R, omega):
        """-> (force in world axes [N], torque about the CG in body axes [N m])."""
        fx = fy = fz = tx = ty = tz = 0.0
        for source in self.sources:
            f, tau = source.wrench(t, pos, vel, R, omega)
            fx, fy, fz = fx + f[0], fy + f[1], fz + f[2]
            tx, ty, tz = tx + tau[0], ty + tau[1], tz + tau[2]
        return (fx, fy, fz), (tx, ty, tz)

    def step(self, x):
        """Advance the sources that keep state between integration steps (the floor's anchors)."""
        for source in self.sources:
            if hasattr(source, "step"):
                source.step(x)


def feet_from_settings(vehicle):
    """Foot positions relative to the CG, body axes [m], from vehicle.yaml gazebo_model.legs."""
    legs = vehicle.raw["gazebo_model"]["legs"]
    splay = math.radians(legs["splay_deg"])
    radius = (legs["hinge_radius_mm"] + legs["length_mm"] * math.sin(splay)) / 1000.0
    z = (legs["hinge_z_mm"] - legs["length_mm"] * math.cos(splay)) / 1000.0
    return tuple((radius * math.cos(math.radians(a)) - vehicle.cg[0],
                  radius * math.sin(math.radians(a)) - vehicle.cg[1], z - vehicle.cg[2])
                 for a in legs["azimuth_deg"])


def ground_from_settings(vehicle):
    """The floor model of vehicle.yaml, section ground, under this vehicle's feet."""
    g = vehicle.raw["ground"]
    return Ground(feet_from_settings(vehicle), stiffness=float(g["stiffness_n_per_m"]),
                  damping=float(g["damping_n_s_per_m"]), friction=float(g["friction"]),
                  side_stiffness=float(g["side_stiffness_n_per_m"]),
                  side_damping=float(g["side_damping_n_s_per_m"]))


def lines_from_settings(vehicle, setup):
    """The safety lines of a room (flight.yaml, setup.lines) as Tether objects. Attach points
    are moved from the gimbal pivot to the CG."""
    lines = []
    for t in setup.get("lines") or []:
        attach = tuple(a / 1000.0 - c for a, c in zip(t["attach_mm"], vehicle.cg))
        lines.append(Tether(attach_b=attach, anchor_i=tuple(float(v) for v in t["anchor_m"]),
                            length=float(t["length_m"]), stiffness=float(t["stiffness_n_per_m"]),
                            damping=float(t["damping_n_s_per_m"]), name=t.get("name", "line")))
    return lines
