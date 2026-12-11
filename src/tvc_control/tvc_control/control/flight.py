"""One flight as one object: sequence, altitude and attitude control, allocation. No clock, no I/O.

The ROS controller node and the Python rehearsal both call FlightController.step, so the
rehearsal exercises the logic that runs on the vehicle.
"""

import math
from dataclasses import dataclass

from .controller import TvcController
from .mathx import clamp, tilt_angle
from .motion import HOVER_PATTERNS, LEAN_PATTERNS, XZ_PATTERNS, HoverTest, xz_rise
from .position import PositionHold
from .sequence import (FLY, HEIGHT, LAND, OFF, STICK_LOW, AltitudeHoldSettings, LandingSettings,
                       FlightProfile, FlightSequence, Step)
from .types import ActuatorSetpoint, ControlMode, EstimatedState, Setpoint

VERTICAL_TRANSFER_S = 1.0   # thrust slew applies this long after ALT HOLD or LAND takes over


@dataclass
class Pilot:
    """The transmitter's sticks as the autopilot reports them. None: no RC."""

    throttle: float = None      # 0 (bottom) to 1 (top)
    right: float = 0.0          # -1 to 1, stick to the right positive
    forward: float = 0.0        # -1 to 1, stick forward positive


class FlightController:
    """Holds the attitude, and the height, through one flight.

    Height (profile.vertical = height): the altitude loop works on the autopilot's height
    estimate, relative to where that estimate stood on the floor. Optional GPS hold uses
    a fixed target captured on selection after disarmed qualification. Otherwise the pilot's right stick leans
    the vehicle. GPS hold changes only lateral targets, never the vertical mode.

    Settings (flight.yaml, section control):
      roll_hold       hold the angle about the thrust axis, or only damp its rate
      level_thrust    lean the body by the gimbal trim so that the thrust, not the body, is
                      vertical
      lean_from, lean_full                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                   
                      thrust, as a fraction of weight, where that lean starts and where it
                      is complete. Below lean_from the legs carry the vehicle and decide its
                      attitude: leaning against the floor costs gimbal travel for nothing.
      pilot_lean_deg  lean commanded by the right stick at full deflection; 0 ignores it.
                      Forward is world +x, the way body +x pointed when the bridge started.
      pilot_lean_tau_s  smoothing of the stick
      pilot_lean_supported
                      older profiles can request an integral-thrust threshold. This
                      override also permits pilot lean while those profiles hold the
                      integrators. Current defaults allow lean at controlled thrust.
    """

    def __init__(self, params, gains, profile: FlightProfile, roll_hold=False, level_thrust=True,
                 lean_from=0.6, lean_full=0.85, pilot_lean_deg=5.0, pilot_lean_tau_s=0.15,
                 pilot_lean_supported=False, position_hold_settings=None, altitude_hold_settings=None,
                 *, attitude_controller='pi', candidate_settings=None, motor_limit=1.0, motors_enabled=True,
                 landing_settings=None, hover_test_settings=None):
        self.p = params
        self.controller = TvcController(params, gains, ControlMode(
            altitude_hold=False, position_hold=False, roll_hold=roll_hold,
            level_thrust=level_thrust), attitude_controller=attitude_controller,
            candidate_settings=candidate_settings, motor_limit=motor_limit, motors_enabled=motors_enabled)
        self.weight_n = params.m * params.g
        self.sequence = FlightSequence(profile, self.weight_n, params.T_min, params.T_max)
        self.landing_settings = landing_settings or LandingSettings()
        self._reset_landing()
        self.setpoint = Setpoint()
        self.lean_from, self.lean_full = float(lean_from), float(lean_full)
        self.pilot_lean = math.radians(pilot_lean_deg)
        self.pilot_lean_tau_s = float(pilot_lean_tau_s)
        self.pilot_lean_supported = bool(pilot_lean_supported)
        self.position_hold = PositionHold(position_hold_settings, gravity_mps2=params.g)
        self.hover_test = HoverTest(hover_test_settings)
        self._hover_test_ready = False
        self._test_motors_enabled = motors_enabled
        self.altitude_hold_settings = altitude_hold_settings or AltitudeHoldSettings()
        self._reset_altitude_hold()
        self._controlling = False
        self._commanded_n = 0.0
        self._commanded_motor = 0.0
        self._lean = [0.0, 0.0]
        self._vertical_transfer_s = 0.0
        self._xz_offset_m = 0.0
        self._xz_start_reason = 'ALT HOLD required'

    def warm_up(self):
        """Build the allocator's lookup tables before the first real step."""
        self.controller.warm_up()

    def reset(self):
        """Back to idle with every loop cleared."""
        self.sequence.reset()
        self.controller.reset()
        self.position_hold.reset()
        self.hover_test.reset()
        self._hover_test_ready = False
        self._reset_altitude_hold()
        self._reset_landing()
        self._controlling = False
        self._commanded_n = 0.0
        self._commanded_motor = 0.0
        self._lean = [0.0, 0.0]
        self._vertical_transfer_s = 0.0
        self._xz_offset_m = 0.0

    @property
    def xz_offset_m(self):
        """Height added to the ALT HOLD target by an XZ path; held after it stops."""
        return self._xz_offset_m

    @property
    def xz_start_reason(self):
        """Empty when ALT HOLD allows an XZ path; GPS readiness is reported by the test status."""
        return self._xz_start_reason

    def _clear_xz(self, reason):
        motion = self.position_hold.motion
        if motion.active and motion.xz:
            motion.stop(reason)
        # The motion keeps its last offset after it stops; clear both, or the next
        # step copies it back (2026-12-11 flight: a 1e-16 m leftover blocked every test).
        motion.offset_z = 0.0
        self._xz_offset_m = 0.0

    @property
    def height_m(self):
        """Target height above the take-off floor [m]; the floor itself while landing."""
        return max(self.setpoint.z_des - self.sequence.ground_z, 0.0)

    def request_position_hold(self, enabled, now_s=None):
        """Select the GPS outer loop; arming, vertical mode and flight stops are unchanged."""
        return self.position_hold.request(enabled, now_s=now_s)

    def request_test(self, pattern):
        if self.hover_test.active or self.position_hold.motion.active:
            return False, 'stop the active test before starting another'
        if pattern in XZ_PATTERNS:
            if self._xz_start_reason:
                return False, self._xz_start_reason
            p = self.position_hold.settings
            rise = xz_rise(pattern, p)
            if self._altitude_target + rise > p.xz_max_height_m + 1e-9:
                return False, 'ALT HOLD %.1f m + XZ rise %.2f m exceeds %.1f m' % (
                    self._altitude_target, rise, p.xz_max_height_m)
            accepted, reason = self.position_hold.request_motion(pattern)
            if accepted:
                self.hover_test.reset()
            return accepted, reason
        if pattern not in HOVER_PATTERNS:
            accepted, reason = self.position_hold.request_motion(pattern)
            if accepted:
                self.hover_test.reset()
            return accepted, reason
        if not self._hover_test_ready or self._landing_enabled:
            return False, 'establish a settled ALT HOLD in armed Offboard first'
        if pattern in LEAN_PATTERNS and self.position_hold.enabled:
            return False, 'turn GPS HOLD off before a programmed lean'
        lower = None
        if pattern == 'alt_step':
            minimum = min(self.altitude_hold_settings.height_presets_m)
            lower = self._altitude_target - self.hover_test.p.altitude_step_m
            if lower < minimum - 1e-9:
                return False, 'choose a higher ALT HOLD target for this altitude step'
            lower = max(lower, minimum)
        self.hover_test.start(pattern, lower)
        return True, 'programmed test started'

    def test_status(self):
        if self.hover_test.pattern:
            return self.hover_test.status()
        return self.position_hold.motion_status()

    def stop_test(self):
        if self.hover_test.active:
            self.hover_test.stop('operator cancelled; restoring the selected ALT HOLD target')
            return True, self.hover_test.reason
        return self.position_hold.stop_motion()

    def _reset_altitude_hold(self):
        self._altitude_enabled = False
        self._altitude_active = False
        self._altitude_target = self.altitude_hold_settings.default_height_m
        self._altitude_throttle = None
        self._altitude_current_throttle = None
        self._altitude_gate_reason = "armed Offboard after spool required"
        self._altitude_off_reason = "off"
        self._altitude_reference_ready = False
        self._altitude_armed = False

    def _altitude_on_reason(self):
        if self._altitude_gate_reason:
            return self._altitude_gate_reason
        return ""

    def _release_altitude_hold(self, reason):
        self.hover_test.stop(reason)
        self._clear_xz('XZ test cancelled: ' + reason)
        if self._altitude_enabled:
            self.sequence.release_altitude_hold(self._commanded_n)
            # Changing the vertical mode must not disturb attitude or GPS control.
            self.controller.altitude.reset()
        self._altitude_enabled = False
        self._altitude_active = False
        self._altitude_throttle = None
        self._altitude_off_reason = reason

    def request_altitude_hold(self, enabled, target_m=None):
        """Select persistent height hold in controlled FLY; never arm or skip spool."""
        if not isinstance(enabled, bool):
            return False, "enabled must be boolean"
        from_landing = enabled and self._landing_enabled
        if from_landing:
            # Re-engaging height hold from LAND must not pass through manual throttle
            # (2026-12-11: a manual hand-over at 1.8 m fell to the ground in 1 s).
            if not (self._altitude_reference_ready
                    and self._altitude_current_throttle is not None
                    and self._altitude_current_throttle > STICK_LOW):
                return False, "LAND is active; ALT HOLD needs an active LAND with a valid height reference"
        if target_m is not None and not self.altitude_hold_settings.valid_target(target_m):
            return False, "height must be one of the configured presets"
        if enabled and not from_landing and not self._altitude_enabled and self._altitude_on_reason():
            return False, self._altitude_on_reason()
        if target_m is not None:
            if float(target_m) != self._altitude_target:
                self.hover_test.stop('operator selected another height')
            if float(target_m) != self._altitude_target or self._xz_offset_m:
                # Selecting a height, even the same one, returns to it from a held XZ offset.
                self._clear_xz('operator selected a height; XZ height offset cleared')
            self._altitude_target = float(target_m)
        if not enabled:
            if self._altitude_enabled and not self._landing_gate_reason:
                # OFF never hands a flying vehicle to the throttle stick: it descends
                # (team, 2026-12-11). Moving the throttle stick still takes over manually.
                self._release_altitude_hold("off; LAND selected")
                accepted, reason = self.request_landing(True)
                if accepted:
                    return True, "off; LAND " + reason
            self._release_altitude_hold("off")
            return True, "off"
        if from_landing:
            self._release_landing("ALT HOLD selected")
        if not self._altitude_enabled:
            self.controller.altitude.reset()
            self._altitude_throttle = self._altitude_current_throttle
            self._altitude_enabled = True
        return True, "on"

    def change_altitude_target(self, target_m):
        """Change the target of a hold that is still enabled."""
        if not self._altitude_enabled:
            return False, "ALT HOLD is off; press ON to enable it"
        return self.request_altitude_hold(True, target_m)

    def altitude_hold_status(self):
        """Operator state, using exactly the eligibility checked by the ON command."""
        if self._altitude_enabled:
            state, reason = "on", "holding selected height"
        elif not self._altitude_on_reason():
            state, reason = "ready", self._altitude_off_reason
        else:
            state = "unavailable" if self._altitude_armed else "off"
            reason = self._altitude_on_reason()
        return dict(state=state, reason=reason, enabled=self._altitude_enabled,
                    active=self._altitude_active, target_m=self._altitude_target,
                    reference_ready=self._altitude_reference_ready)

    def _reset_landing(self):
        self._landing_enabled = False
        self._landing_active = False
        self._landing_throttle = None
        self._landing_current_throttle = None
        self._landing_reset_counter = 0
        self._landing_current_reset_counter = 0
        self._landing_gate_reason = "armed Offboard after spool required"
        self._landing_reason = "off"
        self._landing_auto = False
        self._auto_land_declined = ''
        self.auto_land_event = ''

    def _release_landing(self, reason):
        if self._landing_enabled:
            self.sequence.release_altitude_hold(self._commanded_n)
            self.controller.altitude.reset()
        self._landing_enabled = self._landing_active = self._landing_auto = False
        self._landing_reason = reason
        self._landing_throttle = None

    def request_landing(self, enabled):
        """Descend until explicit takeover or an existing stop; never infer contact."""
        if not isinstance(enabled, bool):
            return False, "enabled must be boolean"
        if not enabled:
            self._release_landing("returned to manual")
            return True, "returned to manual"
        if self._landing_enabled:
            return True, "already descending"
        if self._landing_gate_reason:
            return False, self._landing_gate_reason
        self._release_altitude_hold("LAND selected")
        self.position_hold.stop_motion()
        self._landing_enabled = True
        self._landing_throttle = self._landing_current_throttle
        self._landing_reset_counter = self._landing_current_reset_counter
        self._landing_reason = "operator confirms contact and disarms"
        return True, "descending at %.2f m/s; operator confirms contact and disarms" % self.landing_settings.descend_mps

    def _auto_land(self, reason):
        """Descend in place on a protection reason instead of cutting the motors.

        Used for transmitter loss (PX4 ignores RC loss in Offboard). Battery warnings no
        longer start it (2026-12-04): the Pixhawk buzzer sounds them and the pilot lands.
        Unlike the operator's LAND it needs no transmitter; a pilot with a working transmitter
        can still take over with the throttle, after which the same reason does not re-engage.
        """
        self._release_altitude_hold("automatic LAND: " + reason)
        self.position_hold.stop_motion()
        self._landing_enabled = self._landing_auto = True
        self._landing_throttle = self._landing_current_throttle
        self._landing_reset_counter = self._landing_current_reset_counter
        self._landing_reason = "automatic LAND: " + reason
        self.auto_land_event = "automatic LAND: %s; descending at %.2f m/s" % (
            reason, self.landing_settings.descend_mps)

    def landing_status(self):
        state, reason = "ready", self._landing_reason
        if self._landing_enabled:
            state = "on"
        elif self._landing_gate_reason:
            state, reason = "unavailable", self._landing_gate_reason
        return dict(state=state, enabled=self._landing_enabled, active=self._landing_active,
                    reason=reason, descend_mps=self.landing_settings.descend_mps)

    def step(self, state: EstimatedState, dt, engaged, pilot: Pilot = None, height_valid=True,
             navigation=None, now_s=None, armed=None, height_reset_counter=0, height_stamp_s=None,
             protect_reason=''):
        """One control step -> (ActuatorSetpoint, Step)."""
        pilot = pilot or Pilot()
        actual_armed = bool(engaged) if armed is None else bool(armed)
        now_s = state.stamp_s if now_s is None else now_s
        height_stamp_s = state.stamp_s if height_stamp_s is None else height_stamp_s
        body_rate = math.hypot(*state.omega_b)
        p = self.position_hold.settings
        # A current heartbeat cannot refresh an old height measurement. This also
        # applies after arming: preserve the ground reference. A runtime toggle
        # falls back to RC; the legacy automatic mission keeps its settling path.
        height_fresh = (math.isfinite(now_s) and math.isfinite(height_stamp_s)
                        and -p.max_future_s <= now_s - height_stamp_s <= p.max_sample_age_s)
        height_available = (height_valid and height_fresh and math.isfinite(state.pos_i[2])
                            and math.isfinite(state.vel_i[2]))
        throttle = pilot.throttle
        if (throttle is not None and (not isinstance(throttle, (int, float))
                or isinstance(throttle, bool) or not math.isfinite(throttle)
                or not 0.0 <= throttle <= 1.0)):
            throttle = None
        self._altitude_current_throttle = throttle
        self._altitude_armed = actual_armed
        self._landing_current_throttle = throttle
        self._landing_current_reset_counter = height_reset_counter
        self.auto_land_event = ''
        if not protect_reason or not actual_armed:
            self._auto_land_declined = ''
        if (protect_reason and protect_reason != self._auto_land_declined and not self._landing_enabled
                and actual_armed and engaged and self._controlling and height_available
                and self.sequence.p.vertical == "stick"):
            self._auto_land(protect_reason)
        if self._landing_enabled:
            reason = ""
            if self._landing_auto and throttle is not None and self._landing_throttle is None:
                self._landing_throttle = throttle     # transmitter back: takeover from here
            if not actual_armed or not engaged:
                reason = "disarmed" if not actual_armed else "not engaged in Offboard"
            elif not height_available:
                reason = "vertical estimate unavailable or stale; manual control"
            elif height_reset_counter != self._landing_reset_counter:
                reason = "vertical estimate reset; manual control"
            elif throttle is None:
                reason = "" if self._landing_auto else "RC throttle unavailable"
            elif (throttle <= STICK_LOW or abs(throttle-self._landing_throttle)
                  >= self.landing_settings.throttle_override_delta-1e-12):
                reason = "throttle override"
                if self._landing_auto:
                    self._auto_land_declined = protect_reason
            if reason:
                self._release_landing(reason)
        if self._altitude_enabled:
            reason = ""
            if not actual_armed or not engaged:
                reason = "disarmed" if not actual_armed else "not engaged in Offboard"
            elif not height_available:
                reason = "height estimate unavailable or stale"
            elif not self.sequence.ground_reference_usable(height_reset_counter):
                reason = "height reference reset; disarm before using height hold again"
            elif throttle is None:
                reason = "RC throttle unavailable"
            elif (throttle <= STICK_LOW or abs(throttle - self._altitude_throttle)
                  >= self.altitude_hold_settings.throttle_override_delta - 1e-12):
                reason = "throttle override"
            if reason:
                self._release_altitude_hold(reason)
        stationary = (math.isfinite(body_rate) and math.isfinite(state.vel_i[2])
                      and body_rate <= math.radians(p.stationary_rate_dps)
                      and abs(state.vel_i[2]) <= p.stationary_vertical_speed_mps
                      and height_fresh)
        angles_neutral = all(math.isfinite(stick) and abs(stick) <= p.manual_override
                             for stick in (pilot.right, pilot.forward))
        test = self.hover_test
        height = state.pos_i[2] - self.sequence.ground_z
        tilt = tilt_angle(state.quat)
        tilt_bounded = math.isfinite(tilt) and tilt < math.radians(test.p.max_tilt_deg)
        if test.active:
            if (not self._altitude_enabled or not angles_neutral or not tilt_bounded or protect_reason
                    or not math.isfinite(dt) or not 0.0 < dt <= min(0.05, p.max_sample_gap_s)
                    or (test.pattern in LEAN_PATTERNS and self.position_hold.enabled)):
                test.stop('takeover or flight/test condition changed')
        test.advance(dt)
        test_height = test.lower_height_m if test.state == 'running' and test.pattern == 'alt_step' else None
        motion = self.position_hold.motion
        if motion.xz and motion.target_xy is not None:
            self._xz_offset_m = motion.offset_z if abs(motion.offset_z) > 1e-6 else 0.0
        if test_height is None and self._xz_offset_m:
            test_height = self._altitude_target + self._xz_offset_m
        seq = self.sequence.update(dt, engaged, throttle,
                                   z=state.pos_i[2] if height_available else None,
                                   vz=state.vel_i[2], commanded_n=self._commanded_n,
                                   commanded_motor=self._commanded_motor, stamp_s=height_stamp_s,
                                   ground_stationary=stationary, disarmed=not actual_armed,
                                   height_reset_counter=height_reset_counter,
                                   runtime_height_m=(test_height if test_height is not None else self._altitude_target)
                                   if self._altitude_enabled else None,
                                   runtime_descent_mps=self.landing_settings.descend_mps if self._landing_enabled else None)
        self._landing_active = self._landing_enabled and seq.mode == HEIGHT and engaged
        if self.sequence.p.vertical != "stick":
            self._landing_gate_reason = "LAND requires manual throttle mode"
        elif not actual_armed or not engaged or seq.phase not in (FLY, LAND):
            self._landing_gate_reason = "armed Offboard after spool required"
        elif not height_available:
            self._landing_gate_reason = "vertical estimate unavailable or stale"
        elif throttle is None or throttle <= STICK_LOW:
            self._landing_gate_reason = "valid transmitter above minimum throttle required"
        elif seq.mode == OFF:
            self._landing_gate_reason = "positive controlled thrust required"
        else:
            self._landing_gate_reason = ""
        self._altitude_reference_ready = self.sequence.ground_reference_usable(height_reset_counter)
        if self.sequence.p.vertical != "stick":
            self._altitude_gate_reason = "runtime height hold requires manual throttle mode"
        elif not actual_armed or not engaged or seq.phase != FLY:
            self._altitude_gate_reason = "armed Offboard after spool required"
        elif not height_available:
            self._altitude_gate_reason = "height estimate unavailable or stale"
        elif not self._altitude_reference_ready:
            self._altitude_gate_reason = "height reference unavailable; disarm before using height hold"
        elif throttle is None:
            self._altitude_gate_reason = "RC throttle unavailable"
        elif throttle <= STICK_LOW:
            self._altitude_gate_reason = "throttle at the bottom"
        elif not self._altitude_enabled and seq.mode == OFF:
            self._altitude_gate_reason = "positive controlled thrust required"
        else:
            self._altitude_gate_reason = ""
        self._altitude_active = self._altitude_enabled and seq.mode == HEIGHT and engaged
        if not self._altitude_active:
            test.stop('ALT HOLD unavailable')
            if motion.active and motion.xz:
                motion.stop('XZ test stopped: ALT HOLD unavailable')
        if motion.active and motion.xz and (not tilt_bounded or protect_reason):
            motion.stop('XZ test stopped: tilt above %.0f deg or protection active' % test.p.max_tilt_deg)
        if not self._altitude_active:
            self._xz_start_reason = 'ALT HOLD must be active before an XZ path'
        elif self._landing_enabled:
            self._xz_start_reason = 'LAND is active'
        elif self._xz_offset_m:
            self._xz_start_reason = 'reselect the ALT HOLD height to clear the held XZ offset first'
        elif not (math.isfinite(height) and abs(height - self._altitude_target)
                  <= self.position_hold.settings.xz_start_height_error_m):
            self._xz_start_reason = 'wait until height is within %.2f m of the ALT HOLD target' % (
                self.position_hold.settings.xz_start_height_error_m)
        else:
            self._xz_start_reason = ''
        self._hover_test_ready = (self._test_motors_enabled and actual_armed and self._altitude_active
                                  and height_available and stationary and tilt_bounded and angles_neutral
                                  and self._altitude_reference_ready and not protect_reason
                                  and abs(height - self._altitude_target) <= test.p.settled_height_error_m
                                  and math.hypot(*state.vel_i[:2]) <= test.p.settled_xy_speed_mps)
        attitude = self.controller.attitude
        tracking_error = math.hypot(*attitude.last_error[:2])
        allocation = attitude.last_alloc
        # Correct position whenever the existing sequence has usable thrust. The
        # floor/rate-integrator threshold still freezes bias learning, not GPS steering.
        position_controlling = (engaged and seq.mode != OFF
                                and math.isfinite(self._commanded_n) and self._commanded_n > 0.0)
        position_integrating = (not seq.hold_integrators
                                and not allocation.gimbal_saturated and not allocation.thrust_saturated
                                and math.isfinite(tracking_error)
                                and tracking_error <= math.radians(p.integrator_max_attitude_error_deg))
        position_target = self.position_hold.update(
            navigation, now_s, actual_armed,
            controlling=position_controlling,
            pilot_right=pilot.right, pilot_forward=pilot.forward,
            dt=dt, previous_target=tuple(self._lean),
            integrator_enabled=position_integrating)
        if seq.mode == OFF:
            # Attitude loop off: clear it, so it starts clean when the thrust comes up.
            if self._controlling:
                self.controller.reset()
                self._controlling = False
            self._commanded_n = 0.0
            self._commanded_motor = seq.motor
            self._lean = [0.0, 0.0]
            self.setpoint.pitch_des = self.setpoint.yaw_des = 0.0
            return ActuatorSetpoint(motor_a=seq.motor, motor_b=seq.motor), seq
        self._controlling = True

        # The pilot's lean, smoothed. Forward tilts the thrust toward world +x (a rotation
        # about y, "yaw" in the rocket convention), right toward -y (about x, "pitch").
        a = dt / (self.pilot_lean_tau_s + dt)
        steered = self.pilot_lean_supported or not seq.hold_integrators
        for i, stick in enumerate((pilot.right, pilot.forward)):
            target = self.pilot_lean * clamp(stick, -1.0, 1.0) if steered else 0.0
            self._lean[i] += a * (target - self._lean[i])
        if position_target is not None:
            # Keep the last applied target so release returns smoothly to manual lean.
            self._lean[:] = position_target
        commanded_lean = test.lean()
        self.setpoint.pitch_des, self.setpoint.yaw_des = (self._lean if commanded_lean is None else commanded_lean)
        self.controller.residual_translation_axes = (position_target is not None,
                                                     position_target is not None,
                                                     seq.mode == HEIGHT)

        mode = self.controller.mode
        mode.altitude_hold = seq.mode == HEIGHT
        if mode.altitude_hold:
            self.setpoint.z_des = seq.z_des
            thrust_ref = self._commanded_n
        else:
            self.setpoint.thrust_n = thrust_ref = seq.thrust_n
        fraction = thrust_ref / self.weight_n
        lean = clamp((fraction - self.lean_from) / (self.lean_full - self.lean_from), 0.0, 1.0)
        thrust_min, thrust_max = None, seq.thrust_n
        vertical_active = self._altitude_active or self._landing_active
        self._vertical_transfer_s = self._vertical_transfer_s + dt if vertical_active else 0.0
        if vertical_active and self._vertical_transfer_s <= VERTICAL_TRANSFER_S:
            # Smooth only the hand-over from the stick; afterwards the altitude controller's
            # own response is not rate-limited (2026-11-29, team).
            change = self.sequence.p.thrust_slew_n_per_s * dt
            thrust_min = self._commanded_n - change
            thrust_max = min(thrust_max, self._commanded_n + change)
        prior_target = self.controller.applied_pitch_yaw
        cmd = self.controller.update(state, self.setpoint, dt,
                                     hold_integrators=seq.hold_integrators, lean=lean,
                                     vz_limits=seq.vz_limits, thrust_max=thrust_max,
                                     thrust_min=thrust_min, vz_target=seq.vz_target,
                                     horizontal_limit=math.radians(p.max_tilt_deg) if position_target is not None else None,
                                     horizontal_slew=(math.radians(p.tilt_slew_deg_s)
                                         if p.tilt_slew_deg_s is not None else None),
                                     previous_target=prior_target)
        if position_target is not None:
            self.position_hold.reconcile_target(position_target, self.controller.horizontal_supported_target)
            # GPS release/manual takeover starts at the actual final request, including ESO.
            self._lean[:] = self.controller.applied_pitch_yaw
        self._commanded_n = cmd.thrust_n
        self._commanded_motor = 0.5 * (cmd.motor_a + cmd.motor_b)
        return cmd, seq
