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

from collections import deque
from dataclasses import dataclass
import math

from .mathx import clamp

IDLE, SPOOL, CLIMB, FLY, LAND, DONE = "idle", "spool", "climb", "fly", "land", "done"
PHASES = (IDLE, SPOOL, CLIMB, FLY, LAND, DONE)
OFF, THRUST, HEIGHT = "off", "thrust", "height"     # what the control law is asked to do

STICK_LOW = 0.05        # throttle stick positions below this count as "at the bottom"
CAPTURE_M = 0.05        # this close to the flight height counts as arrived
SINK_M = 1.0            # landing aims this far below the floor, so the descent never levels off
CLIMB_FILTER_S = 0.1    # smoothing of the climb rate that the touchdown is read from
TOUCHDOWN_S = 0.2       # the descent stopped for this long means standing on the floor
ALTITUDE_TARGETS_M = (0.6, 0.8, 1.0, 1.2, 1.4, 1.6, 1.8, 2.0)


@dataclass
class LandingSettings:
    """Operator-requested descent with visual touchdown confirmation."""

    descend_mps: float = 0.10
    throttle_override_delta: float = 0.05

    def __post_init__(self):
        for value in (self.descend_mps, self.throttle_override_delta):
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0.:
                raise ValueError("Landing speed and throttle override must be finite and positive")
        if self.throttle_override_delta > 1.:
            raise ValueError("Landing throttle override must be at most 1")


@dataclass
class AltitudeHoldSettings:
    """Runtime hold after manual takeoff; settings/flight.yaml altitude_hold."""

    height_presets_m: tuple = ALTITUDE_TARGETS_M
    default_height_m: float = 0.8
    throttle_override_delta: float = 0.05

    def __post_init__(self):
        self.height_presets_m = tuple(self.height_presets_m)
        if (not self.height_presets_m or any(
                isinstance(v, bool) or not isinstance(v, (int, float))
                or not math.isfinite(v) or v <= 0.0 for v in self.height_presets_m)
                or len(set(self.height_presets_m)) != len(self.height_presets_m)):
            raise ValueError("height_presets_m must contain distinct finite positive heights")
        if not self.valid_target(self.default_height_m):
            raise ValueError("default_height_m must be one of height_presets_m")
        if (isinstance(self.throttle_override_delta, bool)
                or not math.isfinite(self.throttle_override_delta)
                or not 0.0 < self.throttle_override_delta <= 1.0):
            raise ValueError("throttle_override_delta must be in (0, 1]")

    def valid_target(self, value):
        return (not isinstance(value, bool) and isinstance(value, (int, float))
                and value in self.height_presets_m)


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
    cap_fraction: float | None = None  # optional older-profile cap; None uses vehicle T_max
    thrust_fraction: float = 0.5    # fraction: the thrust held
    ramp_s: float = 3.0             # fraction: time to ramp up to it, and down again
    stick_knee: float = 0.25        # stick: stick position where the fine range begins
    stick_knee_fraction: float = 0.85   # stick: thrust at that position
    integrate_fraction: float = 0.0     # optional older-profile gate; 0 integrates at controlled thrust
    thrust_slew_n_per_s: float = 12.0   # manual rise; both ways in runtime hold/transfers
    # Zero retains the historical sequence API for callers without source timestamps.
    # Vehicle settings request ten disarmed stationary seconds before height mode.
    ground_reference_s: float = 0.0
    ground_reference_max_gap_s: float = 0.25
    ground_reference_max_range_m: float = 0.10

    def __post_init__(self):
        if self.vertical not in (HEIGHT, "stick", "fraction"):
            raise ValueError("vertical must be 'height', 'stick' or 'fraction', got %r" % self.vertical)
        if not 0.0 <= self.idle_motor <= 0.2:
            raise ValueError("idle_motor must be between 0 and 0.2")
        if self.cap_fraction is not None and (not math.isfinite(self.cap_fraction) or self.cap_fraction <= 0.0):
            raise ValueError("cap_fraction must be positive and finite, or None for vehicle T_max")
        if self.cap_fraction is not None and self.thrust_fraction > self.cap_fraction:
            raise ValueError("thrust_fraction must not exceed cap_fraction")
        if not STICK_LOW < self.stick_knee < 1.0:
            raise ValueError("stick_knee must lie between the bottom of the stick and 1")
        if not 0.0 < self.stick_knee_fraction < (1.0 if self.cap_fraction is None else min(self.cap_fraction, 1.0)):
            raise ValueError("stick_knee_fraction must be below the weight and below cap_fraction")
        if min(self.climb_mps, self.descend_mps, self.height_m) <= 0.0:
            raise ValueError("height_m, climb_mps and descend_mps must be positive")
        if not math.isfinite(self.ground_reference_s) or self.ground_reference_s < 0.0:
            raise ValueError("ground_reference_s must be finite and nonnegative")
        if any(not math.isfinite(v) or v <= 0.0 for v in
               (self.ground_reference_max_gap_s, self.ground_reference_max_range_m)):
            raise ValueError("ground reference gap and range limits must be finite and positive")


class HeightReference:
    """A disarmed, stationary relative zero, timed by measurement timestamps.

    This is a reference for the existing fused PX4 height, not a barometer
    correction or an independent ground-clearance measurement. While disarmed,
    the latest full stationary window is averaged; arming freezes that value.
    An estimator reset during flight invalidates it until the next disarm.
    """

    def __init__(self, duration_s, max_gap_s, max_range_m):
        self.duration_s = float(duration_s)
        self.max_gap_s = float(max_gap_s)
        self.max_range_m = float(max_range_m)
        if any(not math.isfinite(v) or v <= 0.0 for v in
               (self.duration_s, self.max_gap_s, self.max_range_m)):
            raise ValueError("height reference limits must be finite and positive")
        self.reset()

    def reset(self):
        self.samples = deque()
        self.value = None
        self.elapsed_s = 0.0
        self._stamp = None
        self._reset_counter = None
        self._disarmed = None
        self._invalid_armed = False

    @property
    def ready(self):
        return self.value is not None and not self._invalid_armed

    def _clear_window(self):
        self.samples.clear()
        self.value = None
        self.elapsed_s = 0.0

    def update(self, stamp_s, z, stationary, disarmed, reset_counter=0):
        """Return the current mean, or None before a usable reference exists.

        `disarmed` is actual autopilot arming state, not Offboard engagement.
        The caller checks motion using rates/vertical velocity and source validity.
        Duplicated timestamps cannot advance the calibration timer.
        """
        if self._disarmed is False and disarmed:
            self.reset()
        reset_changed = (self._reset_counter is not None
                         and reset_counter != self._reset_counter)
        valid_stamp = stamp_s is not None and math.isfinite(stamp_s)
        backwards = valid_stamp and self._stamp is not None and stamp_s < self._stamp
        # Time synchronization can move the transported source clock without
        # changing the estimator's vertical coordinate. Only calibration needs
        # a continuous clock; an armed, frozen reference survives clock changes.
        if reset_changed or (disarmed and backwards):
            self._clear_window()
            self._stamp = None
            self._invalid_armed = not disarmed
        self._reset_counter = reset_counter
        self._disarmed = bool(disarmed)
        if not disarmed:
            if valid_stamp:
                self._stamp = stamp_s
            return self.value if self.ready else None
        if not valid_stamp or z is None or not math.isfinite(z) or not stationary:
            self._clear_window()
            self._stamp = stamp_s if valid_stamp else None
            return None
        if self._stamp is not None:
            if stamp_s == self._stamp:
                return self.value
            if stamp_s - self._stamp > self.max_gap_s:
                self._clear_window()
        self._stamp = stamp_s
        self.samples.append((stamp_s, float(z)))
        # Keep the sample just before the window boundary so readiness requires
        # an actual duration, not a rounded sample count.
        while len(self.samples) > 1 and self.samples[1][0] <= stamp_s - self.duration_s:
            self.samples.popleft()
        heights = [sample[1] for sample in self.samples]
        if max(heights) - min(heights) > self.max_range_m:
            self._clear_window()
            self.samples.append((stamp_s, float(z)))
            return None
        self.elapsed_s = stamp_s - self.samples[0][0]
        if self.elapsed_s + 1e-9 >= self.duration_s:
            self.value = math.fsum(heights) / len(heights)
        return self.value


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
    vz_target: float = None         # explicit climb rate for runtime LAND [m/s]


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
        self.cap_n = float(thrust_max_n)
        if profile.cap_fraction is not None:
            self.cap_n = min(profile.cap_fraction * self.weight_n, self.cap_n)
        self.reset()

    def reset(self):
        """Back to idle with every timer cleared."""
        self.phase = IDLE
        self.ground_z = 0.0         # height estimate on the floor, before the thrust came up
        self.ground_reference_valid = False
        self._ground_reset_counter = None
        self._ground_invalid_until_disarm = False
        self._t = 0.0               # time in the current phase
        self._thrust = 0.0          # thrust mode: last command; height mode: the rising ceiling
        self._settling = False
        self._motor = 0.0
        self._vz = 0.0              # smoothed climb rate
        self._sinking = False       # the landing descent has been seen
        self._still_s = 0.0
        self._manual_transfer = False
        self.height_reference = (HeightReference(self.p.ground_reference_s,
                                 self.p.ground_reference_max_gap_s,
                                 self.p.ground_reference_max_range_m)
                                 if self.p.ground_reference_s > 0.0 else None)

    def _enter(self, phase):
        self.phase = phase
        self._t = 0.0

    def ground_reference_usable(self, reset_counter):
        """The captured stick-mode floor still belongs to this estimator frame."""
        return (self.ground_reference_valid
                and self._ground_reset_counter == reset_counter)

    def _rise(self, target, dt):
        """Move the thrust toward `target`, upward no faster than the slew limit."""
        self._thrust = min(target, self._thrust + self.p.thrust_slew_n_per_s * dt)
        return self._thrust

    def _thrust_step(self, thrust):
        if thrust < self.floor_n:
            return Step(self.phase, OFF, self.p.idle_motor,
                        note="low thrust: %.2f < %.2f N; idle motors, attitude off" %
                             (thrust, self.floor_n))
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

    def update(self, dt, engaged, throttle=None, z=None, vz=0.0, commanded_n=0.0, commanded_motor=0.0,
               *, stamp_s=None, ground_stationary=False, disarmed=None, height_reset_counter=0,
               runtime_height_m=None, runtime_descent_mps=None):
        """One step.

        engaged      the autopilot is armed and applying our commands
        throttle     the pilot's stick, 0 (bottom) to 1 (top), or None without RC
        z, vz        height estimate and climb rate, up positive; z is None when there is none
        commanded_n  the thrust the control law commanded on the previous step
        commanded_motor  and the mean of the two motor commands, 0 to 1
        stamp_s      actual source time, independent of any clamped control dt
        ground_stationary  caller's motion/validity check, only used before arming
        disarmed     actual autopilot state; unknown cannot calibrate a reference
        height_reset_counter  PX4's vertical estimate reset counter
        runtime_height_m  persistent height above ground_z in stick FLY, or None for manual
        runtime_descent_mps  constant operator-requested descent until manual takeover
        """
        p = self.p
        if not engaged:
            if self.phase != IDLE:
                lost_engagement_armed = disarmed is False
                self.reset()
                # Manual sequencing still restarts as before, but an armed
                # Offboard interruption must not turn an airborne z into a
                # usable new ground reference for the runtime height toggle.
                self._ground_invalid_until_disarm = lost_engagement_armed
        if disarmed is True:
            self._ground_invalid_until_disarm = False
        reference = self.height_reference if p.vertical == HEIGHT else None
        if reference is not None:
            ready_z = reference.update(stamp_s, z, ground_stationary,
                                       disarmed is True, height_reset_counter)
            if ready_z is not None:
                self.ground_z = ready_z
            self.ground_reference_valid = reference.ready
            if ready_z is None and self.phase not in (IDLE, SPOOL):
                # An estimator reset cannot silently move the target. Reuse the
                # existing unavailable-height landing behavior, not a new stop.
                z = None
        elif self.phase in (IDLE, SPOOL) and z is not None and math.isfinite(z):
            # The floor is where the estimate stands until the thrust comes up: taken with
            # the motors already turning, and read as zero height until then.
            self.ground_z = z
            self.ground_reference_valid = not self._ground_invalid_until_disarm
            self._ground_reset_counter = height_reset_counter
        elif (self._ground_reset_counter is not None
              and height_reset_counter != self._ground_reset_counter):
            # A reset moves the estimator's frame. Never silently move an armed target.
            self.ground_reference_valid = False
        if not engaged:
            if reference is not None and not reference.ready:
                return Step(note="height reference: stationary %.1f/%.1f s while disarmed" %
                            (reference.elapsed_s, reference.duration_s))
            return Step(note="waiting for arm in Offboard")
        if p.vertical == "stick" and throttle is None and not (
                runtime_descent_mps is not None and self.phase == FLY):
            # Without a transmitter, manual phases stop the motors; an automatic LAND that
            # is already descending continues (flight.py starts it on transmitter loss).
            self._thrust = 0.0
            self._manual_transfer = False
            return Step(self.phase, OFF,
                        note="RC throttle unavailable: motors off; PX4 handles RC loss")
        self._t += dt

        if self.phase == IDLE:
            if reference is not None and not reference.ready:
                return Step(note="disarm and sample stationary height before height mode")
            if p.vertical == "stick" and throttle > STICK_LOW:
                return Step(note="throttle stick not at the bottom")
            if p.vertical == HEIGHT and z is None:
                return Step(note="no height estimate from the autopilot")
            self._enter(SPOOL)

        if self.phase == SPOOL:
            if reference is not None and not reference.ready:
                return Step(SPOOL, OFF, note="height reference changed; disarm and sample again")
            if self._t < p.spool_s:
                return Step(SPOOL, OFF, p.idle_motor)
            if p.vertical == HEIGHT and z is None:
                return Step(SPOOL, OFF, p.idle_motor, note="waiting for a fresh height estimate")
            self._thrust = 0.0 if p.vertical == "stick" else self.floor_n
            self._enter(FLY if p.vertical == "stick" else CLIMB)

        if self.phase == DONE:
            return Step(DONE, finished=True)
        if p.vertical == "stick":
            if runtime_descent_mps is not None and self.phase == FLY and not self._settling:
                return Step(LAND, HEIGHT, thrust_n=self.cap_n,
                            vz_limits=(-runtime_descent_mps, 0.0), vz_target=-runtime_descent_mps,
                            hold_integrators=commanded_n < p.integrate_fraction * self.weight_n,
                            note="LAND: operator confirms contact and disarms")
            if runtime_height_m is not None and self.phase == FLY and not self._settling:
                # Runtime ALT HOLD has no climb/descent cap of its own (2026-11-29, team):
                # the altitude controller's own vz_max applies, so steps show the controller.
                return Step(FLY, HEIGHT, thrust_n=self.cap_n,
                            z_des=self.ground_z + runtime_height_m,
                            vz_limits=None,
                            hold_integrators=commanded_n < p.integrate_fraction * self.weight_n)
            return self._stick(dt, throttle)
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
    def release_altitude_hold(self, commanded_n):
        """Start manual thrust at the achieved hold command; low stick still wins immediately."""
        self._thrust = commanded_n
        self._manual_transfer = True

    def _stick(self, dt, throttle):
        p = self.p
        target = stick_thrust(throttle, self.weight_n, self.cap_n, p.stick_knee, p.stick_knee_fraction)
        if self._manual_transfer and throttle > STICK_LOW:
            change = p.thrust_slew_n_per_s * dt
            self._thrust = clamp(target, self._thrust - change, self._thrust + change)
            thrust = self._thrust
            self._manual_transfer = not math.isclose(thrust, target, abs_tol=1e-9)
        else:
            self._manual_transfer = False
            thrust = self._rise(target, dt)
        return self._thrust_step(thrust)

    # --- fraction: a fixed thrust for a restrained check ------------------------------------
    def _fraction(self, dt):
        p = self.p
        hold_n = min(p.thrust_fraction * self.weight_n, self.cap_n)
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
