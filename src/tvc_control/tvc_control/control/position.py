"""Horizontal position control with a fixed target captured when GPS HOLD is selected.

No ROS, clock or files. Navigation coordinates must already share the attitude's world
frame. Each new ON selection captures the current usable GNSS-aided local position,
never raw latitude/longitude.
"""

import math
from dataclasses import dataclass

from .mathx import clamp
from .motion import MotionTest


class PositionController:
    """Horizontal position + velocity error -> commanded tilt, in radians.

    Returns (pitch_des, yaw_des) in radians -- pitch about body x, yaw about
    body y, per docs/GUIDE.md. Both are clamped to gains.max_tilt.
    """

    def __init__(self, gains):
        self.gains = gains

    def update(self, pos_i, vel_i, pos_des):
        """Horizontal position and velocity error -> (pitch_des, yaw_des) in rad.

        pos_i, vel_i : inertial position [m] and velocity [m/s], (x, y, z)
        pos_des      : inertial target, (x, y, z); z is ignored -- the altitude
                       loop owns it
        """
        ex = pos_i[0] - pos_des[0]
        ey = pos_i[1] - pos_des[1]
        g = self.gains
        lim = g.max_tilt

        # Sign derivation, kept verbatim because both signs were wrong once and
        # this comment is what caught it:
        #
        #   Rotating body +z into the world: +yaw tips thrust toward +x, and
        #   +pitch tips it toward -y. So to come BACK to the origin the demands
        #   carry opposite signs to each other:
        #       x > 0  needs -x force -> negative yaw
        #       y > 0  needs -y force -> positive pitch
        #   Getting either backwards turns this loop into positive feedback and
        #   the vehicle accelerates away instead of returning.
        yaw_des = clamp(-(g.kp_pos * ex + g.kd_pos * vel_i[0]), -lim, lim)
        pitch_des = clamp(+(g.kp_pos * ey + g.kd_pos * vel_i[1]), -lim, lim)
        return pitch_des, yaw_des


@dataclass(frozen=True)
class PositionHoldSettings:
    """Initial conservative settings; these are not qualified GPS-flight gains."""

    max_sample_age_s: float = 0.5
    max_gps_age_s: float = 0.5
    estimator_flags_max_age_s: float = 2.0  # unchanged flags may be published at only 1 Hz
    max_sample_gap_s: float = 0.5
    resume_valid_s: float = 0.5      # fresh, continuously valid source samples before resuming
    max_future_s: float = 0.05
    max_accuracy_m: float = 1.5
    max_heading_std_deg: float = 10.0
    # Used by the separate disarmed height-reference collection, not GPS HOLD.
    stationary_rate_dps: float = 5.0
    stationary_vertical_speed_mps: float = 0.1
    manual_override: float = 0.10
    kp_pos: float = 0.05              # rad / m
    kd_pos: float = 0.10              # rad / (m/s)
    max_velocity_mps: float = 0.5     # None: no return-speed cap (flight.yaml sets null)
    ki_velocity: float = 0.01         # rad / m, integrates horizontal velocity error
    max_integral_tilt_deg: float = 5.0
    integrator_max_attitude_error_deg: float = 2.0
    max_tilt_deg: float = 8.0
    tilt_slew_deg_s: float = 3.0      # None: no tilt-target rate limit (flight.yaml sets null)
    test_speed_mps: float = 0.20
    test_accel_mps2: float = 0.10
    xz_rise_m: float = 0.5            # vertical extent of the XZ paths above the ALT HOLD target
    xz_tall_rise_m: float = 3.2       # vertical extent of the xz_tall_ paths
    xz_max_height_m: float = 4.0      # ALT HOLD target + rise must stay at or below this
    xz_text_height_m: float = 1.0     # letter height of xz_text_ paths
    xz_tall_text_height_m: float = 2.0  # letter height of xz_tall_text_ paths
    xz_max_descent_mps: float = 0.15  # reference never descends faster than this
    xz_start_height_error_m: float = 0.25  # settled height before an XZ path may start

    def __post_init__(self):
        for name, value in vars(self).items():
            if value is None and name in ('max_velocity_mps', 'tilt_slew_deg_s'):
                continue
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError('navigation.%s must be finite and positive' % name)
        if self.manual_override > 1.0:
            raise ValueError('navigation.manual_override must be at most 1')
        if self.max_tilt_deg >= 45.0:
            raise ValueError('navigation.max_tilt_deg must be below 45 degrees')


@dataclass(frozen=True)
class NavigationSample:
    """One GNSS-aided local estimate, in the SAME world frame as EstimatedState.

    Timestamps are sensor sample times, in the caller's now_s timebase. The bridge
    verifies GNSS fusion and heading alignment before asserting the validity fields.
    A GPS timestamp may repeat across several faster local-position messages.
    """

    stamp_s: float
    gps_stamp_s: float
    x: float
    y: float
    vx: float
    vy: float
    position_valid: bool
    heading_valid: bool
    gps_valid: bool
    horizontal_accuracy_m: float
    xy_reset_counter: int = 0
    heading_reset_counter: int = 0
    vxy_reset_counter: int = 0


def _limit_norm(vector, limit):
    length = math.hypot(*vector)
    scale = min(1.0, limit / length) if length else 1.0
    return tuple(value * scale for value in vector)


class PositionHold:
    """Capture the current usable location on each OFF-to-ON request.

    Transient navigation loss pauses corrections while preserving selection and target.
    Manual override, OFF, disarm and frame resets cancel selection; none stop motors.
    """

    def __init__(self, settings=None, *, gravity_mps2=9.80665):
        self.settings = settings or PositionHoldSettings()
        self.gravity_mps2 = gravity_mps2
        if isinstance(self.settings, dict):
            self.settings = PositionHoldSettings(**self.settings)
        self.reset()

    def reset(self):
        self.reference_xy = None
        self.enabled = self.active = self.valid = False
        self.reason = 'waiting for navigation'
        self.error_xy = None
        self.pitch_yaw = (0.0, 0.0)
        self.integral_xy = (0.0, 0.0)  # world-frame horizontal tilt bias, radians
        self._integral_before = self.integral_xy
        self._armed = False
        self._pilot_neutral = True
        self._last_now = self._last_nav_stamp = self._last_gps_stamp = None
        self._last_sample = None
        self._suspended = False
        self._resume_start = None
        self._reset_key = None
        self.motion = MotionTest(self.settings)
        self._last_xy = self._last_velocity_xy = None

    @property
    def commanded_xy(self):
        return self.motion.target_xy or self.reference_xy

    def motion_status(self):
        target = self.commanded_xy
        ready = bool(self.enabled and self.ready and not self._suspended
                     and not self.motion.active and target is not None)
        status = self.motion.status(ready=ready, target_xy=target)
        if not self.motion.active:
            if not self.enabled:
                reason = 'GPS HOLD not selected: ' + self.reason
            elif not self.ready or self._suspended or target is None:
                reason = 'GPS HOLD navigation/target unavailable: ' + self.reason
            else:
                reason = 'ready to start a horizontal test'
            status['reason'] = (self.motion.reason + '; ' + reason
                                if self.motion.state in ('stopped', 'complete') else reason)
        return status

    def request_motion(self, pattern):
        if not (self.motion.active or self.motion_status()['ready']):
            return False, 'Select GPS HOLD with valid navigation before a horizontal test'
        return self.motion.start(pattern, self.commanded_xy)

    def stop_motion(self):
        return self.motion.stop()

    def _release_motion(self, reason):
        self.motion.stop(reason)
        # A cancelled selection has no remaining test target.
        self.motion.target_xy = None

    @property
    def ready(self):
        return self.valid and self._last_xy is not None

    @property
    def target_deg(self):
        return tuple(math.degrees(value) for value in self.pitch_yaw)

    def status(self):
        if self.enabled and self._suspended:
            state = 'suspended'
        elif self.enabled:
            state = 'on'
        elif self.ready:
            state = 'ready'
        else:
            state = 'unavailable'
        return dict(state=state, ready=self.ready, enabled=self.enabled, active=self.active,
                    valid=self.valid, reason=self.reason,
                    reference_xy=list(self.reference_xy) if self.reference_xy is not None else None,
                    error_xy=list(self.error_xy) if self.error_xy is not None else None,
                    target_deg=list(self.target_deg),
                    integral_tilt_deg=[math.degrees(v) for v in self.integral_xy])

    def request(self, enabled, now_s=None):
        """Return (accepted, reason); acceptance is separate from applying a correction."""
        if not enabled:
            self.enabled = self.active = False
            self.reference_xy = self.error_xy = None
            self.integral_xy = (0.0, 0.0)
            self._suspended = False
            self._resume_start = None
            self.reason = 'GPS hold off; pilot lean'
            self._release_motion('test cancelled: GPS HOLD off')
            return True, self.reason
        if self.enabled:
            return True, self.reason  # retries never move a selected target
        if not self.ready:
            return False, self.reason
        reason = self._quality_reason(self._last_sample, self._last_now if now_s is None else now_s)
        if reason:
            return False, reason
        if not self._pilot_neutral:
            return False, 'centre the right stick before enabling GPS hold'
        self.reference_xy = self._last_xy
        self.integral_xy = (0.0, 0.0)
        self.error_xy = (0.0, 0.0)
        self._suspended = False
        self._resume_start = None
        self.enabled = True
        self.reason = 'GPS hold selected at current location'
        return True, self.reason

    def _clear_reference(self):
        self.reference_xy = self.error_xy = None
        self.enabled = self.active = False
        self.integral_xy = (0.0, 0.0)
        self._suspended = False
        self._resume_start = None
        self.motion.reset()

    def _quality_reason(self, sample, now_s):
        if sample is None:
            return 'waiting for navigation'
        values = (now_s, sample.stamp_s, sample.gps_stamp_s, sample.x, sample.y,
                  sample.vx, sample.vy, sample.horizontal_accuracy_m)
        if not all(math.isfinite(value) for value in values):
            return 'navigation contains invalid values'
        p = self.settings
        nav_age, gps_age = now_s - sample.stamp_s, now_s - sample.gps_stamp_s
        if min(nav_age, gps_age) < -p.max_future_s:
            return 'navigation clocks are not aligned'
        if nav_age > p.max_sample_age_s or gps_age > p.max_gps_age_s:
            return 'navigation is stale'
        if not sample.gps_valid:
            return 'GPS fix or fusion unavailable'
        if not sample.position_valid:
            return 'horizontal estimate unavailable'
        if not sample.heading_valid:
            return 'heading is not aligned for GPS control'
        if not 0.0 <= sample.horizontal_accuracy_m <= p.max_accuracy_m:
            return 'GPS horizontal accuracy is insufficient'
        return ''

    def update(self, sample, now_s, armed, controlling, pilot_right=0.0, pilot_forward=0.0,
               dt=0.01, previous_target=None,
               integrator_enabled=True):
        """Return a bounded world (pitch, yaw) target when active, otherwise None.

        `controlling` requires usable commanded thrust, independently of the higher
        threshold that permits integral learning. `armed` is separate from Offboard.
        The caller passes its previous target for continuous switching and freezes
        integral learning while the inner attitude loop is recovering.
        """
        if self._armed and not armed:
            self._clear_reference()
        self._armed = bool(armed)
        self._integral_before = self.integral_xy
        self.active = False
        self._pilot_neutral = (math.isfinite(pilot_right) and math.isfinite(pilot_forward)
                               and max(abs(pilot_right), abs(pilot_forward)) <= self.settings.manual_override)
        # Pilot authority also applies during an outage, before navigation can return.
        overridden = self.enabled and not self._pilot_neutral
        if overridden:
            self.enabled = False
            self.reference_xy = self.error_xy = None
            self.integral_xy = (0.0, 0.0)
            self._suspended = False
            self._resume_start = None
            self.reason = 'right stick override; pilot lean'
            self._release_motion('test cancelled: right stick override')
        self._last_sample = sample
        reason = self._quality_reason(sample, now_s)
        gap = (self._last_now is not None and math.isfinite(now_s)
               and (now_s < self._last_now or now_s - self._last_now > self.settings.max_sample_gap_s))
        self._last_now = now_s if math.isfinite(now_s) else None
        if sample is not None and math.isfinite(sample.stamp_s) and math.isfinite(sample.gps_stamp_s):
            key = (sample.xy_reset_counter, sample.heading_reset_counter, sample.vxy_reset_counter)
            reset = self._reset_key is not None and key[:2] != self._reset_key[:2]
            velocity_reset = self._reset_key is not None and key[2] != self._reset_key[2]
            backwards = ((self._last_nav_stamp is not None and sample.stamp_s < self._last_nav_stamp)
                         or (self._last_gps_stamp is not None and sample.gps_stamp_s < self._last_gps_stamp))
            gap = gap or ((self._last_nav_stamp is not None
                          and sample.stamp_s - self._last_nav_stamp > self.settings.max_sample_gap_s)
                         or (self._last_gps_stamp is not None
                             and sample.gps_stamp_s - self._last_gps_stamp > self.settings.max_sample_gap_s))
            self._reset_key = key
            self._last_nav_stamp, self._last_gps_stamp = sample.stamp_s, sample.gps_stamp_s
            if reset or backwards:
                self._clear_reference()
                reason = reason or 'navigation reset; select GPS HOLD again after navigation recovers'
            elif velocity_reset:
                # The XY target still has the same meaning; wait out the feedback
                # discontinuity instead of discarding the operator's selection.
                reason = reason or 'navigation velocity reset'
        if gap:
            reason = reason or 'navigation sample gap'
        self.valid = not reason
        if reason:
            self._suspended = self.enabled
            self._resume_start = None
            self.motion.pause('test paused: navigation unavailable')
            self.error_xy = None
            self.reason = ('GPS hold suspended: ' + reason) if self.enabled else reason
            self.pitch_yaw = (0.0, 0.0)
            return None

        self._last_xy = (sample.x, sample.y)
        self._last_velocity_xy = (sample.vx, sample.vy)
        if not self.enabled and not overridden:
            self.reason = ('navigation ready; GPS hold off' if self._pilot_neutral
                           else 'centre the right stick before enabling GPS hold')
        if self.enabled and self._suspended:
            if self._resume_start is None:
                self._resume_start = (sample.stamp_s, sample.gps_stamp_s)
            elapsed = min(sample.stamp_s - self._resume_start[0],
                          sample.gps_stamp_s - self._resume_start[1])
            if elapsed + 1e-9 < self.settings.resume_valid_s:
                self.reason = 'GPS hold suspended: valid navigation %.1f / %.1f s' % (
                    elapsed, self.settings.resume_valid_s)
                self.motion.pause('test paused: waiting for valid navigation recovery')
                self.pitch_yaw = (0.0, 0.0)
                return None
            self._suspended = False
            self._resume_start = None
        if not self.enabled or not armed or not controlling:
            self.motion.update(self._last_xy, self._last_velocity_xy, dt, False)
            target = self.commanded_xy
            self.error_xy = ((sample.x - target[0], sample.y - target[1])
                             if target is not None else None)
            if self.enabled:
                self.reason = 'GPS hold selected; waiting for flight thrust'
            self.pitch_yaw = (0.0, 0.0)
            return None

        p = self.settings
        prior = self.pitch_yaw if previous_target is None else previous_target
        if math.hypot(*prior) > math.radians(p.max_tilt_deg) + 1e-12:
            # Manual lean may have had a larger limit. Let the caller's existing manual
            # filter settle rather than jumping directly into the GPS command envelope.
            self.reason = 'GPS hold selected; waiting for pilot lean to settle'
            self.pitch_yaw = (0.0, 0.0)
            self.motion.update(self._last_xy, self._last_velocity_xy, dt, False)
            return None
        self.motion.update(self._last_xy, self._last_velocity_xy, dt, True)
        target = self.commanded_xy
        self.error_xy = (sample.x - target[0], sample.y - target[1])
        ex, ey = self.error_xy
        # Position P -> bounded velocity -> velocity PI. The old kp/kd ratio is
        # the position-to-velocity gain; no gimbal command is treated as feedback.
        vx_ref, vy_ref = self.motion.velocity_xy
        velocity_target = _limit_norm((vx_ref - p.kp_pos / p.kd_pos * ex,
                                       vy_ref - p.kp_pos / p.kd_pos * ey),
                                      math.inf if p.max_velocity_mps is None else p.max_velocity_mps)
        velocity_error = (velocity_target[0] - sample.vx, velocity_target[1] - sample.vy)
        proportional = tuple(p.kd_pos * error + math.atan(accel / self.gravity_mps2)
                             for error, accel in zip(velocity_error, self.motion.acceleration_xy))
        tilt_limit = math.radians(p.max_tilt_deg)
        integral_limit = math.radians(p.max_integral_tilt_deg)
        step_s = dt if math.isfinite(dt) and 0.0 < dt <= p.max_sample_gap_s else 0.0
        prior_xy = _limit_norm((prior[1], -prior[0]), tilt_limit)

        def limited_target(integral):
            raw = tuple(a + b for a, b in zip(proportional, integral))
            desired = _limit_norm(raw, tilt_limit)
            step = _limit_norm(tuple(a - b for a, b in zip(desired, prior_xy)),
                               math.inf if p.tilt_slew_deg_s is None else math.radians(p.tilt_slew_deg_s) * step_s)
            return raw, tuple(a + b for a, b in zip(prior_xy, step))

        candidate = self.integral_xy
        if integrator_enabled and step_s:
            candidate = _limit_norm(tuple(a + p.ki_velocity * error * step_s
                                         for a, error in zip(candidate, velocity_error)), integral_limit)
            raw, applied = limited_target(candidate)
            residual = tuple(a - b for a, b in zip(raw, applied))
            increment = tuple(a - b for a, b in zip(candidate, self.integral_xy))
            outward = sum(a * b for a, b in zip(increment, residual))
            length_sq = sum(value * value for value in residual)
            if outward > 0.0 and length_sq > 1e-20:
                # Remove only integration that worsens angle OR slew saturation;
                # transverse correction and integration that unwinds remain possible.
                candidate = _limit_norm(tuple(a - outward / length_sq * b
                                              for a, b in zip(candidate, residual)), integral_limit)
            self.integral_xy = candidate
        _, applied = limited_target(self.integral_xy)
        # +world x tilt is yaw; +world y tilt is negative pitch in rocket axes.
        self.pitch_yaw = (-applied[1], applied[0])
        self.active = True
        self.reason = ('following horizontal test target' if self.motion.active
                       else 'holding test target' if self.motion.target_xy is not None
                       else 'holding GPS ON location')
        return self.pitch_yaw

    def reconcile_target(self, requested, supported):
        """Reject this step's I increment if the final force boundary cannot apply it.

        The caller pulls the limited target back through its ESO force map first.
        Only outward integration is removed; existing I and unwinding are retained.
        """
        if not self.active:
            return
        residual = (requested[1]-supported[1], supported[0]-requested[0])
        increment = tuple(a-b for a,b in zip(self.integral_xy, self._integral_before))
        outward = sum(a*b for a,b in zip(increment, residual))
        norm_sq = sum(a*a for a in residual)
        if outward > 0.0 and norm_sq > 1e-20:
            self.integral_xy = _limit_norm(tuple(a-outward/norm_sq*b for a,b in zip(self.integral_xy, residual)),
                                          math.radians(self.settings.max_integral_tilt_deg))
