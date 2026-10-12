"""The phases of one flight: spool up, climb, fly, land. No clock, no I/O.

    idle   motors stopped, waiting for the autopilot to be armed in Offboard
    spool  both motors at idle_motor, gimbal centred, no lift
    climb  leave the floor and go up to the flight height
    fly    hold it there for hold_s
    land   come down, and let the thrust go once the vehicle stands
    done   motors stopped; `finished` asks for the disarm

How the height is handled is the profile's `vertical` setting:

    height    the altitude loop holds height_m above the floor it took off from
    stick     the pilot's throttle stick sets the thrust; the pilot holds the height
    fraction  a fixed thrust, thrust_fraction of the weight, for a restrained check on the
              bench. The vehicle is not meant to lift off

Disarming at any time returns the sequence to idle, so arming again starts a new flight.
"""

from dataclasses import dataclass

from .mathx import clamp

IDLE, SPOOL, CLIMB, FLY, LAND, DONE = "idle", "spool", "climb", "fly", "land", "done"
PHASES = (IDLE, SPOOL, CLIMB, FLY, LAND, DONE)
OFF, THRUST, HEIGHT = "off", "thrust", "height"     # what the control law is asked to do

STICK_LOW = 0.05        # throttle stick positions below this count as "at the bottom"
CAPTURE_M = 0.05        # this close to the flight height counts as arrived
SINK_M = 1.0            # landing aims this far below the floor, so the descent never levels off
CLIMB_FILTER_S = 0.1    # smoothing of the climb rate that the touchdown is read from
TOUCHDOWN_S = 0.2       # the descent stopped for this long means standing on the floor


@dataclass
class FlightProfile:
    """settings/flight.yaml, section flight. Thrusts are fractions of the vehicle's weight."""

    vertical: str = "height"
    height_m: float = 0.5           # height: feet above the take-off floor
    climb_mps: float = 0.25         # height: fastest climb
    descend_mps: float = 0.20       # height: fastest descent, and the landing speed
    hold_s: float = 15.0            # height, fraction: time flying before the landing starts
    spool_s: float = 2.0            # motors at idle_motor before any lift
    idle_motor: float = 0.08        # motor command, 0 to 1, while spooling
    settle_s: float = 0.5           # after touchdown the motors run down over this time
    cap_fraction: float = 1.25      # the most thrust a flight will ever command
    thrust_fraction: float = 0.5    # fraction: the thrust held
    ramp_s: float = 3.0             # fraction: time to ramp up to it, and down again
    stick_stop_s: float = 3.0       # stick: stick at the bottom this long after flying ends the flight
    stick_knee: float = 0.25        # stick: stick position where the fine range begins
    stick_knee_fraction: float = 0.85   # stick: thrust at that position
    integrate_fraction: float = 0.9     # rate integrators run only above this thrust
    thrust_slew_n_per_s: float = 12.0   # how fast the thrust may rise

    def __post_init__(self):
        if self.vertical not in (HEIGHT, "stick", "fraction"):
            raise ValueError("vertical must be 'height', 'stick' or 'fraction', got %r" % self.vertical)
        if not 0.0 <= self.idle_motor <= 0.2:
            raise ValueError("idle_motor must be between 0 and 0.2")
        if self.thrust_fraction > self.cap_fraction:
            raise ValueError("thrust_fraction must not exceed cap_fraction")
        if not STICK_LOW < self.stick_knee < 1.0:
            raise ValueError("stick_knee must lie between the bottom of the stick and 1")
        if not 0.0 < self.stick_knee_fraction < min(self.cap_fraction, 1.0):
            raise ValueError("stick_knee_fraction must be below the weight and below cap_fraction")
        if min(self.climb_mps, self.descend_mps, self.height_m) <= 0.0:
            raise ValueError("height_m, climb_mps and descend_mps must be positive")


@dataclass
class Step:
    """What the control law does this step."""

    phase: str = IDLE
    mode: str = OFF                 # off: gimbal centred, both motors at `motor`
    motor: float = 0.0
    thrust_n: float = 0.0           # thrust: the thrust to command; height: the most allowed now
    z_des: float = 0.0              # height: target, in the height estimate's own frame [m]
    vz_limits: tuple = (0.0, 0.0)   # height: slowest and fastest climb rate allowed [m/s]
    hold_integrators: bool = True   # the floor decides the attitude: keep the rate integrators still
    finished: bool = False          # the flight is over: ask the autopilot to disarm
    note: str = ""                  # why the sequence is waiting, for the operator


def stick_thrust(stick, hover_n, cap_n, knee=0.25, knee_fraction=0.85):
    """Throttle stick 0..1 -> thrust [N]: 0 at the bottom, knee_fraction of hover_n at `knee`,
    cap_n at the top.

    Below the knee the thrust comes up quickly, where the vehicle still stands. Above it one
    gentle slope covers everything near the weight, so the pilot's hand has the same feel
    climbing and sinking whatever the battery makes of the thrust that day."""
    stick = clamp(stick, 0.0, 1.0)
    low = knee_fraction * hover_n
    if stick <= knee:
        return low * stick / knee
    return low + (stick - knee) / (1.0 - knee) * (cap_n - low)


class FlightSequence:
    """Turns "armed in Offboard", the height estimate and the throttle stick into one Step."""

    def __init__(self, profile: FlightProfile, weight_n, thrust_floor_n, thrust_max_n):
        self.p = profile
        self.weight_n = float(weight_n)
        # Below the floor the attitude loop is off: the allocation needs a thrust to size the
        # gimbal angles with, and at a few newtons the gimbal has no authority anyway.
        self.floor_n = float(thrust_floor_n)
        self.cap_n = min(profile.cap_fraction * self.weight_n, float(thrust_max_n))
        self.reset()

    def reset(self):
        """Back to idle with every timer cleared."""
        self.phase = IDLE
        self.ground_z = 0.0         # height estimate on the floor, before the thrust came up
        self._t = 0.0               # time in the current phase
        self._thrust = 0.0          # thrust mode: last command; height mode: the rising ceiling
        self._settling = False
        self._motor = 0.0
        self._vz = 0.0              # smoothed climb rate
        self._sinking = False       # the landing descent has been seen
        self._still_s = 0.0
        self._stick_low_s = 0.0
        self._has_flown = False

    def _enter(self, phase):
        self.phase = phase
        self._t = 0.0

    def _rise(self, target, dt):
        """Move the thrust toward `target`, upward no faster than the slew limit."""
        self._thrust = min(target, self._thrust + self.p.thrust_slew_n_per_s * dt)
        return self._thrust

    def _thrust_step(self, thrust):
        if thrust < self.floor_n:
            return Step(self.phase, OFF, self.p.idle_motor)
        return Step(self.phase, THRUST, thrust_n=thrust,
                    hold_integrators=thrust < self.p.integrate_fraction * self.weight_n)

    def _height_step(self, z_des, dt, commanded_n):
        ceiling = self._rise(self.cap_n, dt)
        return Step(self.phase, HEIGHT, thrust_n=ceiling, z_des=z_des,
                    vz_limits=(-self.p.descend_mps, self.p.climb_mps),
                    hold_integrators=commanded_n < self.p.integrate_fraction * self.weight_n)

    def _settle(self, dt, commanded_motor):
        """Standing on the floor: gimbal centred, motors run down, then finish.

        The attitude loop goes off at once. On its feet the vehicle pivots about the floor,
        not about its CG, and the gimbal then turns it the opposite way: a loop left on
        pushes it over."""
        if not self._settling:
            self._settling = True
            self._motor = commanded_motor
        rate = 1.0 / self.p.settle_s if self.p.settle_s > 0.0 else 1e9
        self._motor -= rate * dt
        if self._motor > self.p.idle_motor:
            return Step(LAND, OFF, self._motor)
        self._enter(DONE)
        return Step(DONE, finished=True)

    def update(self, dt, engaged, throttle=None, z=None, vz=0.0, commanded_n=0.0, commanded_motor=0.0):
        """One step.

        engaged      the autopilot is armed and applying our commands
        throttle     the pilot's stick, 0 (bottom) to 1 (top), or None without RC
        z, vz        height estimate and climb rate, up positive; z is None when there is none
        commanded_n  the thrust the control law commanded on the previous step
        commanded_motor  and the mean of the two motor commands, 0 to 1
        """
        p = self.p
        if not engaged:
            if self.phase != IDLE:
                self.reset()
        if self.phase in (IDLE, SPOOL) and z is not None:
            # The floor is where the estimate stands until the thrust comes up: taken with
            # the motors already turning, and read as zero height until then.
            self.ground_z = z
        if not engaged:
            return Step(note="waiting for arm in Offboard")
        self._t += dt

        if self.phase == IDLE:
            if p.vertical == "stick" and throttle is None:
                return Step(note="no RC throttle")
            if p.vertical == "stick" and throttle > STICK_LOW:
                return Step(note="throttle stick not at the bottom")
            if p.vertical == HEIGHT and z is None:
                return Step(note="no height estimate from the autopilot")
            self._enter(SPOOL)

        if self.phase == SPOOL:
            if self._t < p.spool_s:
                return Step(SPOOL, OFF, p.idle_motor)
            self._thrust = 0.0 if p.vertical == "stick" else self.floor_n
            self._enter(FLY if p.vertical == "stick" else CLIMB)

        if self.phase == DONE:
            return Step(DONE, finished=True)
        if p.vertical == "stick":
            return self._stick(dt, throttle, commanded_motor)
        if p.vertical == "fraction":
            return self._fraction(dt)
        return self._height(dt, z, vz, commanded_n, commanded_motor)

    # --- height: the altitude loop does the flying ---------------------------------------
    def _height(self, dt, z, vz, commanded_n, commanded_motor):
        p = self.p
        if z is None or self._settling:
            # Standing on the floor, or no height estimate any more: let it down.
            self.phase = LAND
            return self._settle(dt, commanded_motor)
        top = self.ground_z + p.height_m
        if self.phase == CLIMB:
            if z >= top - CAPTURE_M or self._t >= p.height_m / p.climb_mps + 5.0:
                self._enter(FLY)
            else:
                return self._height_step(top, dt, commanded_n)
        if self.phase == FLY:
            if self._t < p.hold_s:
                return self._height_step(top, dt, commanded_n)
            self._enter(LAND)
            self._vz = vz
        # land: sink at descend_mps until the floor stops it. The vehicle stands when the
        # descent, once seen, has stopped, or when the altitude loop has taken the thrust
        # well below the weight because the floor is carrying the vehicle.
        self._vz += dt / (CLIMB_FILTER_S + dt) * (vz - self._vz)
        self._sinking = self._sinking or self._vz < -0.6 * p.descend_mps
        stopped = self._sinking and self._vz > -0.25 * p.descend_mps
        self._still_s = self._still_s + dt if stopped else 0.0
        standing = (self._still_s >= TOUCHDOWN_S
                    or (self._t >= 0.5 and commanded_n < 0.75 * self.weight_n))
        overdue = self._t >= (p.height_m + 0.5) / p.descend_mps + 2.0
        if standing or overdue:
            return self._settle(dt, commanded_motor)
        return self._height_step(self.ground_z - SINK_M, dt, commanded_n)

    # --- stick: the pilot does the flying ----------------------------------------------------
    def _stick(self, dt, throttle, commanded_motor):
        p = self.p
        if throttle is None or self._settling:      # RC lost in flight: come down
            self.phase = LAND
            return self._settle(dt, commanded_motor)
        target = stick_thrust(throttle, self.weight_n, self.cap_n, p.stick_knee, p.stick_knee_fraction)
        thrust = self._rise(target, dt)
        self._has_flown = self._has_flown or thrust >= self.floor_n
        self._stick_low_s = self._stick_low_s + dt if throttle <= STICK_LOW else 0.0
        if self._has_flown and self._stick_low_s >= p.stick_stop_s:
            self._enter(DONE)
            return Step(DONE, finished=True)
        return self._thrust_step(thrust)

    # --- fraction: a fixed thrust for a restrained check ------------------------------------
    def _fraction(self, dt):
        p = self.p
        hold_n = p.thrust_fraction * self.weight_n
        slope = (hold_n - self.floor_n) / p.ramp_s if p.ramp_s > 0.0 else 1e9
        if self.phase == CLIMB:
            if self._t < p.ramp_s:
                return self._thrust_step(self._rise(self.floor_n + slope * self._t, dt))
            self._enter(FLY)
        if self.phase == FLY:
            if self._t < p.hold_s:
                return self._thrust_step(self._rise(hold_n, dt))
            self._enter(LAND)
        self._thrust -= slope * dt
        if self._thrust > self.floor_n:
            return self._thrust_step(self._thrust)
        self._enter(DONE)
        return Step(DONE, finished=True)
