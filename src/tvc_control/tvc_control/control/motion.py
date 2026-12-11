"""Slow, finite horizontal reference tests. No clock, ROS or actuator commands."""
import math
from dataclasses import dataclass


MOTION_PATTERNS = ('forward_2m', 'right_2m', 'forward_4m', 'right_4m',
                   'square_2m', 'square_4m', 'circle_2m', 'circle_4m',
                   'figure_eight_2m', 'figure_eight_4m')
FEEDFORWARD_PATTERNS = ('forward_2m_ff', 'right_2m_ff')
LEAN_PATTERNS = ('lean_forward', 'lean_back', 'lean_right', 'lean_left')
LEAN_DIRECTIONS = dict(zip(LEAN_PATTERNS, ((0., 1.), (0., -1.), (1., 0.), (-1., 0.))))
HOVER_PATTERNS = (*LEAN_PATTERNS, 'alt_step')
# Paths in the vertical plane through the bridge-start forward axis (+x) and up.
# Size suffix: forward extent; the vertical extent is navigation.xz_rise_m.
XZ_SHAPES = ('xz_hop', 'xz_hop_return', 'xz_ramp', 'xz_box', 'xz_mission')
XZ_PATTERNS = ('xz_updown', 'xz_circle',
               *('%s_%dm' % (shape, size) for shape in XZ_SHAPES for size in (2, 4)))
# Tall paths (2026-12-11, team: "최대 높이 4m"): vertical extent navigation.xz_tall_rise_m.
XZ_TALL_PATTERNS = ('xz_tall_updown', 'xz_tall_hop_4m', 'xz_tall_hop_return_4m', 'xz_tall_mission_4m')
# Block letters written in the plane (team, 2026-12-11). Letter height xz_text_height_m
# (tall: xz_tall_text_height_m); each letter 0.6 of that wide with 0.3 gaps.
XZ_TEXT_PATTERNS = ('xz_text_ugrp', 'xz_text_psi', 'xz_tall_text_ugrp', 'xz_tall_text_psi')
XZ_PATTERNS = (*XZ_PATTERNS, *XZ_TALL_PATTERNS, *XZ_TEXT_PATTERNS)
_W, _GAP = 0.6, 0.3
# One continuous pen path per word, in letter-height units, from the bottom-left corner.
# Moves between letters run along the baseline (or the top line before I), and every
# word ends on the baseline, i.e. back at the ALT HOLD height.
_TEXT = {
    'ugrp': (
        (0, 0), (0, 1), (0, 0), (_W, 0), (_W, 1), (_W, 0),                       # U
        (_W + _GAP, 0), (_W + _GAP, 1), (2 * _W + _GAP, 1), (_W + _GAP, 1),      # G
        (_W + _GAP, 0), (2 * _W + _GAP, 0), (2 * _W + _GAP, 0.5),
        (1.5 * _W + _GAP, 0.5), (2 * _W + _GAP, 0.5), (2 * _W + _GAP, 0),
        (2 * _W + 2 * _GAP, 0), (2 * _W + 2 * _GAP, 1), (3 * _W + 2 * _GAP, 1),  # R
        (3 * _W + 2 * _GAP, 0.5), (2 * _W + 2 * _GAP, 0.5), (3 * _W + 2 * _GAP, 0),
        (3 * _W + 3 * _GAP, 0), (3 * _W + 3 * _GAP, 1), (4 * _W + 3 * _GAP, 1),  # P
        (4 * _W + 3 * _GAP, 0.5), (3 * _W + 3 * _GAP, 0.5), (3 * _W + 3 * _GAP, 0)),
    'psi': (
        (0, 0), (0, 1), (_W, 1), (_W, 0.5), (0, 0.5), (0, 0),                    # P
        (_W + _GAP, 0), (2 * _W + _GAP, 0), (2 * _W + _GAP, 0.5),                # S, drawn upward
        (_W + _GAP, 0.5), (_W + _GAP, 1), (2 * _W + _GAP, 1),
        (2 * _W + 2 * _GAP, 1), (2 * _W + 2 * _GAP, 0)),                         # I
}
# Append IDs to preserve the original on-disk pattern codes.
FLIGHT_TEST_PATTERNS = (*MOTION_PATTERNS, *FEEDFORWARD_PATTERNS, *HOVER_PATTERNS, *XZ_PATTERNS)
_XZ_SAMPLES = 400


@dataclass(frozen=True)
class HoverTestSettings:
    lean_deg: float = 5.0
    lean_s: float = 0.5
    altitude_step_m: float = 0.5
    altitude_step_s: float = 3.0
    observe_s: float = 4.0
    settled_height_error_m: float = 0.10
    settled_xy_speed_mps: float = 0.20
    max_tilt_deg: float = 12.0

    def __post_init__(self):
        if any(not math.isfinite(v) or v <= 0.0 for v in vars(self).values()):
            raise ValueError('hover test settings must be finite and positive')
        if self.lean_deg > 5.0 or self.max_tilt_deg >= 45.0:
            raise ValueError('hover test angles exceed the bounded experiment range')


class HoverTest:
    """A single pulse and a fixed observation window, using state sample time."""

    def __init__(self, settings=None):
        self.p = HoverTestSettings(**(settings or {}))
        self.reset()

    def reset(self):
        self.pattern = ''
        self.state = 'idle'
        self.reason = ''
        self.elapsed_s = None
        self.lower_height_m = None

    @property
    def active(self):
        return self.state in ('running', 'settling')

    def start(self, pattern, lower_height_m=None):
        self.pattern = pattern
        self.state = 'running'
        self.reason = 'applying programmed reference'
        self.elapsed_s = None
        self.lower_height_m = lower_height_m

    def stop(self, reason):
        if self.active:
            self.state, self.reason = 'stopped', reason

    def advance(self, dt):
        if not self.active:
            return
        self.elapsed_s = 0.0 if self.elapsed_s is None else self.elapsed_s + dt
        pulse_s = self.p.altitude_step_s if self.pattern == 'alt_step' else self.p.lean_s
        if self.elapsed_s + 1e-9 >= pulse_s + self.p.observe_s:
            self.state, self.reason = 'complete', 'reference and observation window complete'
        elif self.elapsed_s + 1e-9 >= pulse_s:
            self.state, self.reason = 'settling', 'observing return to the baseline target'

    def lean(self):
        if not self.active or self.pattern not in LEAN_PATTERNS:
            return None
        if self.state == 'settling':
            return (0.0, 0.0)
        angle = math.radians(self.p.lean_deg)
        pitch, yaw = LEAN_DIRECTIONS[self.pattern]
        return pitch * angle, yaw * angle

    def status(self):
        return dict(pattern=self.pattern, state=self.state, reason=self.reason,
                    active=self.active, ready=False, leg=1 if self.state == 'running' else 2, legs=2)


def waypoints(pattern):
    """Leg endpoints in the start-heading frame: +x forward, -y right.

    A curved path has one continuous leg that ends back at its origin.
    """
    if pattern not in MOTION_PATTERNS:
        raise ValueError('unknown horizontal test pattern')
    distance = float(pattern.rsplit('_', 1)[1][:-1])
    if pattern.startswith('forward_'):
        return ((distance, 0.0), (0.0, 0.0))
    if pattern.startswith('right_'):
        return ((0.0, -distance), (0.0, 0.0))
    if pattern.startswith(('circle_', 'figure_eight_')):
        return ((0.0, 0.0),)
    return ((distance, 0.0), (distance, -distance), (0.0, -distance), (0.0, 0.0))


def _line(start, end):
    return lambda u: tuple(a + (b - a) * u for a, b in zip(start, end))


def xz_rise(pattern, settings):
    """Vertical extent of an XZ pattern under the navigation settings [m]."""
    tall = pattern.startswith('xz_tall_')
    if '_text_' in pattern:
        name = 'xz_tall_text_height_m' if tall else 'xz_text_height_m'
        return float(getattr(settings, name, 2.0 if tall else 1.0))
    return float(getattr(settings, 'xz_tall_rise_m' if tall else 'xz_rise_m', 3.2 if tall else 0.5))


def xz_legs(pattern, rise_m):
    """Legs of an XZ path, each a function u in [0, 1] -> (forward, up) offset in metres.

    Every leg starts and ends at rest; the reference never goes below the start height.
    """
    if pattern not in XZ_PATTERNS:
        raise ValueError('unknown XZ test pattern')
    pattern = pattern.replace('xz_tall_', 'xz_')
    h = float(rise_m)
    if pattern.startswith('xz_text_'):
        points = [(x * h, z * h) for x, z in _TEXT[pattern[len('xz_text_'):]]]
        return tuple(_line(a, b) for a, b in zip(points, points[1:]) if a != b)
    if pattern == 'xz_updown':
        return (_line((0., 0.), (0., h)), _line((0., h), (0., 0.)))
    if pattern == 'xz_circle':
        r = h / 2.0       # vertical circle of diameter rise_m, starting at its bottom
        return (lambda u: (r * math.sin(2 * math.pi * u), r * (1.0 - math.cos(2 * math.pi * u))),)
    shape, size = pattern.rsplit('_', 1)
    d = float(size[:-1])
    hop = lambda u: (d * u, h * math.sin(math.pi * u))
    if shape == 'xz_hop':
        return (hop,)
    if shape == 'xz_hop_return':
        return (hop, lambda u: hop(1.0 - u))
    if shape == 'xz_ramp':
        return (_line((0., 0.), (d, h)), _line((d, h), (0., 0.)))
    if shape == 'xz_box':
        return (_line((0., 0.), (0., h)), _line((0., h), (d, h)),
                _line((d, h), (d, 0.)), _line((d, 0.), (0., 0.)))
    # xz_mission: vertical take-off segment, climbing translation, braking descent.
    return (_line((0., 0.), (0., h / 2.0)),
            lambda u: (d * u, h / 2.0 * (1.0 - u) + 0.7 * h * math.sin(math.pi * u)))


def xz_preview(pattern, rise_m, samples=24):
    """(forward, up) points along the whole path, for the ground station's drawing."""
    points = []
    for leg in xz_legs(pattern, rise_m):
        points.extend(leg(i / samples) for i in range(samples + 1))
    return [(round(x, 3), round(z, 3)) for x, z in points]


class _Leg:
    """Arc-length table of one XZ leg, its length and largest curvature."""

    def __init__(self, function):
        self.f = function
        pts = [function(i / _XZ_SAMPLES) for i in range(_XZ_SAMPLES + 1)]
        self.s = [0.0]
        for a, b in zip(pts, pts[1:]):
            self.s.append(self.s[-1] + math.dist(a, b))
        self.length = self.s[-1]
        self.curvature = 0.0
        # Steepest downward slope |dz/ds|, for the descent-rate cap.
        self.descent_slope = max([0.0] + [(a[1] - b[1]) / math.dist(a, b)
                                          for a, b in zip(pts, pts[1:]) if math.dist(a, b) > 0])
        for a, b, c in zip(pts, pts[1:], pts[2:]):
            ab, bc, ca = math.dist(a, b), math.dist(b, c), math.dist(c, a)
            cross = abs((b[0]-a[0]) * (c[1]-a[1]) - (b[1]-a[1]) * (c[0]-a[0]))
            if ab * bc * ca > 1e-12:
                self.curvature = max(self.curvature, 2.0 * cross / (ab * bc * ca))

    def at(self, s):
        """Point and unit tangent at arc length s."""
        s = max(0.0, min(self.length, s))
        lo, hi = 0, _XZ_SAMPLES
        while hi - lo > 1:
            mid = (lo + hi) // 2
            lo, hi = (mid, hi) if self.s[mid] <= s else (lo, mid)
        span = self.s[hi] - self.s[lo]
        u = (lo + (s - self.s[lo]) / span if span > 0 else lo) / _XZ_SAMPLES
        a, b = self.f(lo / _XZ_SAMPLES), self.f(hi / _XZ_SAMPLES)
        length = math.dist(a, b)
        tangent = ((b[0]-a[0]) / length, (b[1]-a[1]) / length) if length > 0 else (0.0, 0.0)
        return self.f(u), tangent


class MotionTest:
    """Move a bounded time-based target, then return with zero reference speed.

    Straight legs stop at each vertex. Curves run continuously through one circuit.

    A stop freezes the current target; it never commands a return or stops motors.
    PositionHold owns navigation/arming/override checks and the fixed GPS reference.
    """
    def __init__(self, settings):
        self.p = settings
        self.reset()

    def reset(self):
        self.state = 'idle'
        self.reason = 'select GPS HOLD before starting a test'
        self.pattern = ''
        self.target_xy = None
        self.velocity_xy = self.acceleration_xy = (0.0, 0.0)
        self._origin = None
        self.elapsed_s = 0.0
        self._ff_resume_s = None
        self._points = ()
        self._leg = 0
        self._leg_time = 0.0
        self._shape = ''
        self._size = 0.0
        self._xz_legs = ()
        self._xz_curvature = (0.0, (0.0, 0.0))
        self.offset_z = 0.0     # XZ paths: height above the ALT HOLD target [m]
        self.velocity_z = 0.0

    @property
    def xz(self):
        return self.pattern in XZ_PATTERNS

    @property
    def active(self):
        return self.state == 'running'

    def start(self, pattern, target_xy):
        if pattern not in (*MOTION_PATTERNS, *FEEDFORWARD_PATTERNS, *XZ_PATTERNS):
            return False, 'unknown horizontal test pattern'
        if self.active:
            return False, 'stop the current horizontal test before starting another'
        self._origin = tuple(target_xy)
        self.elapsed_s = 0.0
        self._ff_resume_s = None
        self.target_xy = self._origin
        self.offset_z = self.velocity_z = 0.0
        self.velocity_xy = self.acceleration_xy = (0.0, 0.0)
        if pattern in XZ_PATTERNS:
            self.pattern = pattern
            self._xz_legs = tuple(_Leg(f) for f in xz_legs(pattern, xz_rise(pattern, self.p)))
            self._points = tuple((self._origin[0] + leg.f(1.0)[0], self._origin[1])
                                 for leg in self._xz_legs)
            self._shape, self._size = 'xz', 0.0
            self._leg = 0
            self._prepare_leg()
            self.state = 'running'
            self.reason = 'moving the XZ target slowly'
            return True, self.reason
        path = pattern.removesuffix('_ff')
        self._points = tuple((self._origin[0] + x, self._origin[1] + y)
                             for x, y in waypoints(path))
        self.pattern = pattern
        self._shape, size = path.rsplit('_', 1)
        self._size = float(size[:-1])
        self._leg = 0
        self._prepare_leg()
        self.state = 'running'
        self.reason = 'moving the GPS target slowly'
        return True, self.reason

    def stop(self, reason='test stopped; GPS HOLD keeps the last target'):
        if self.active:
            self.state = 'stopped'
            self.reason = reason
        self.velocity_xy = self.acceleration_xy = (0.0, 0.0)
        self.velocity_z = 0.0
        return True, self.reason

    def pause(self, reason):
        """Retain the current pattern, leg time and target until control can resume."""
        if self.active:
            self.reason = reason
            self._ff_resume_s = 0.0
        self.velocity_xy = self.acceleration_xy = (0.0, 0.0)
        self.velocity_z = 0.0
        return self.target_xy

    def _prepare_leg(self):
        self._leg_start = self.target_xy
        self._distance = math.dist(self._leg_start, self._points[self._leg])
        speed, self._acceleration = self.p.test_speed_mps, self.p.test_accel_mps2
        if self._shape == 'xz':
            # Arc length along the XZ curve. Half of the acceleration for the
            # tangential profile, half for v**2 * curvature on the tightest bend.
            leg = self._xz_legs[self._leg]
            self._distance = leg.length
            self._acceleration /= 2.0
            if leg.curvature > 1e-9:
                speed = min(speed, math.sqrt(self._acceleration / leg.curvature))
            descent = getattr(self.p, 'xz_max_descent_mps', None)
            if descent and leg.descent_slope > 1e-9:
                # Never come down faster than this anywhere on the leg (2026-12-11, team:
                # a fall from height ends the vehicle).
                speed = min(speed, descent / leg.descent_slope)
        elif self._shape in ('circle', 'figure_eight'):
            radius = self._size / 2.0
            # For position p(q), ||v|| <= M1*q_dot and
            # ||a|| <= M1*|q_ddot| + M2*q_dot**2. Reserve half the
            # acceleration for each term, including during entry and exit.
            first, second = radius, radius
            if self._shape == 'figure_eight':
                first, second = math.sqrt(2.0) * radius, math.sqrt(5.0) * radius
            speed = min(speed / first, math.sqrt(self._acceleration / (2.0 * second)))
            self._acceleration /= 2.0 * first
            self._distance = 2.0 * math.pi  # phase travel, in radians
        self._peak_speed = min(speed, math.sqrt(self._acceleration * self._distance))
        self._acc_time = self._peak_speed / self._acceleration
        self._cruise_time = max(0.0, self._distance / self._peak_speed - self._acc_time)
        self._duration = 2.0 * self._acc_time + self._cruise_time
        self._leg_time = 0.0

    def update(self, xy, velocity_xy, dt, controlling):
        if not self.active:
            return self.target_xy
        if not controlling:
            return self.pause('test paused: waiting for flight thrust/control')
        if not math.isfinite(dt) or not 0 < dt <= self.p.max_sample_gap_s:
            return self.pause('test paused: invalid control step')
        goal = self._points[self._leg]
        # Exact triangular/trapezoidal progress, in metres for straight legs
        # and radians for curves. The GPS position loop owns vehicle response.
        self._leg_time = min(self._duration, self._leg_time + dt)
        self.elapsed_s += dt
        t, a = self._leg_time, self._acceleration
        if t < self._acc_time:
            distance = 0.5 * a * t * t
            speed, acceleration = a * t, a
        elif t < self._acc_time + self._cruise_time:
            distance = 0.5 * a * self._acc_time ** 2 + self._peak_speed * (t - self._acc_time)
            speed, acceleration = self._peak_speed, 0.0
        else:
            distance = self._distance - 0.5 * a * (self._duration - t) ** 2
            speed, acceleration = a * (self._duration - t), -a
        if self._shape == 'xz':
            leg = self._xz_legs[self._leg]
            (dx, dz), (tx, tz) = leg.at(distance)
            self.target_xy = (self._origin[0] + dx, self._origin[1])
            self.offset_z = dz
            # Reference derivatives along the path; curvature term is centripetal.
            _, (tx2, tz2) = leg.at(min(leg.length, distance + 0.02))
            _, (tx1, tz1) = leg.at(max(0.0, distance - 0.02))
            span = min(leg.length, distance + 0.02) - max(0.0, distance - 0.02)
            kx = (tx2 - tx1) / span if span > 0 else 0.0
            self.velocity_xy = (tx * speed, 0.0)
            self.velocity_z = tz * speed
            self.acceleration_xy = (tx * acceleration + kx * speed * speed, 0.0)
            if self._ff_resume_s is not None:
                self._ff_resume_s += dt
                scale = min(1.0, self._ff_resume_s / self.p.resume_valid_s)
                self.velocity_xy = tuple(v * scale for v in self.velocity_xy)
                self.acceleration_xy = tuple(v * scale for v in self.acceleration_xy)
                if scale == 1.0:
                    self._ff_resume_s = None
        elif self._shape == 'circle':
            radius = self._size / 2.0
            offset = (radius * math.sin(distance), radius * (math.cos(distance) - 1.0))
            self.target_xy = tuple(self._origin[i] + offset[i] for i in (0, 1))
        elif self._shape == 'figure_eight':
            radius = self._size / 2.0
            offset = (radius * math.sin(distance), -radius / 2.0 * math.sin(2.0 * distance))
            self.target_xy = tuple(self._origin[i] + offset[i] for i in (0, 1))
        else:
            fraction = max(0.0, min(1.0, distance / self._distance))
            displacement = tuple(end - start for start, end in zip(self._leg_start, goal))
            self.target_xy = tuple(start + delta * fraction
                                   for start, delta in zip(self._leg_start, displacement))
            if self.pattern in FEEDFORWARD_PATTERNS:
                self.velocity_xy = tuple(delta * speed / self._distance for delta in displacement)
                self.acceleration_xy = tuple(delta * acceleration / self._distance for delta in displacement)
                if self._ff_resume_s is not None:
                    # Restore reference derivatives gradually after a navigation pause.
                    self._ff_resume_s += dt
                    scale = min(1.0, self._ff_resume_s / self.p.resume_valid_s)
                    self.velocity_xy = tuple(value * scale for value in self.velocity_xy)
                    self.acceleration_xy = tuple(value * scale for value in self.acceleration_xy)
                    if scale == 1.0:
                        self._ff_resume_s = None
        self.reason = 'moving to waypoint %d/%d' % (self._leg + 1, len(self._points))
        if self._leg_time >= self._duration:
            self.target_xy = goal
            if self._shape == 'xz':
                self.offset_z = self._xz_legs[self._leg].f(1.0)[1]
            self.velocity_xy = self.acceleration_xy = (0.0, 0.0)
            self.velocity_z = 0.0
            self._leg += 1
            if self._leg == len(self._points):
                self.state = 'complete'
                self.reason = ('reference path complete; holding its end point' if self._shape == 'xz'
                               else 'reference path complete; GPS HOLD keeps the starting target')
            else:
                self._prepare_leg()
        return self.target_xy

    @property
    def origin_xy(self):
        return self._origin

    def status(self, ready=False, target_xy=None):
        return dict(state=self.state, reason=self.reason, pattern=self.pattern,
                    active=self.active, ready=bool(ready), leg=min(self._leg + 1, len(self._points)),
                    legs=len(self._points), target_xy=self.target_xy or target_xy,
                    offset_z=self.offset_z, origin_xy=self._origin)
