"""One flight as one object: sequence, altitude and attitude control, allocation. No clock, no I/O.

The ROS controller node and the Python rehearsal both call FlightController.step, so the
rehearsal exercises the logic that runs on the vehicle.
"""

import math
from dataclasses import dataclass

from .controller import TvcController
from .mathx import clamp
from .sequence import HEIGHT, OFF, FlightProfile, FlightSequence, Step
from .types import ActuatorSetpoint, ControlMode, EstimatedState, Setpoint


@dataclass
class Pilot:
    """The transmitter's sticks as the autopilot reports them. None: no RC."""

    throttle: float = None      # 0 (bottom) to 1 (top)
    right: float = 0.0          # -1 to 1, stick to the right positive
    forward: float = 0.0        # -1 to 1, stick forward positive


class FlightController:
    """Holds the attitude, and the height, through one flight.

    Height (profile.vertical = height): the altitude loop works on the autopilot's height
    estimate, relative to where that estimate stood on the floor. There is no horizontal
    position estimate, so the vehicle drifts with every fraction of a degree of tilt error;
    the pilot's right stick leans it back.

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
                      the stick normally leans the vehicle only once it flies: while the
                      floor or a line carries it (the thrust is under integrate_fraction and
                      the integrators are held) the target stays level. true takes the stick
                      there too, for a response test hanging on a line at low thrust. The
                      integrators stay held either way.
    """

    def __init__(self, params, gains, profile: FlightProfile, roll_hold=False, level_thrust=True,
                 lean_from=0.6, lean_full=0.85, pilot_lean_deg=5.0, pilot_lean_tau_s=0.15,
                 pilot_lean_supported=False):
        self.p = params
        self.controller = TvcController(params, gains, ControlMode(
            altitude_hold=False, position_hold=False, roll_hold=roll_hold,
            level_thrust=level_thrust))
        self.weight_n = params.m * params.g
        self.sequence = FlightSequence(profile, self.weight_n, params.T_min, params.T_max)
        self.setpoint = Setpoint()
        self.lean_from, self.lean_full = float(lean_from), float(lean_full)
        self.pilot_lean = math.radians(pilot_lean_deg)
        self.pilot_lean_tau_s = float(pilot_lean_tau_s)
        self.pilot_lean_supported = bool(pilot_lean_supported)
        self._controlling = False
        self._commanded_n = 0.0
        self._commanded_motor = 0.0
        self._lean = [0.0, 0.0]

    def warm_up(self):
        """Build the allocator's lookup tables before the first real step."""
        self.controller.warm_up()

    def reset(self):
        """Back to idle with every loop cleared."""
        self.sequence.reset()
        self.controller.reset()
        self._controlling = False
        self._commanded_n = 0.0
        self._commanded_motor = 0.0
        self._lean = [0.0, 0.0]

    @property
    def height_m(self):
        """Target height above the take-off floor [m]; the floor itself while landing."""
        return max(self.setpoint.z_des - self.sequence.ground_z, 0.0)

    def step(self, state: EstimatedState, dt, engaged, pilot: Pilot = None, height_valid=True):
        """One control step -> (ActuatorSetpoint, Step)."""
        pilot = pilot or Pilot()
        seq = self.sequence.update(dt, engaged, pilot.throttle,
                                   z=state.pos_i[2] if height_valid else None,
                                   vz=state.vel_i[2], commanded_n=self._commanded_n,
                                   commanded_motor=self._commanded_motor)
        if seq.mode == OFF:
            # Attitude loop off: clear it, so it starts clean when the thrust comes up.
            if self._controlling:
                self.controller.reset()
                self._controlling = False
            self._commanded_n = 0.0
            self._commanded_motor = seq.motor
            self._lean = [0.0, 0.0]
            return ActuatorSetpoint(motor_a=seq.motor, motor_b=seq.motor), seq
        self._controlling = True

        # The pilot's lean, smoothed. Forward tilts the thrust toward world +x (a rotation
        # about y, "yaw" in the rocket convention), right toward -y (about x, "pitch").
        a = dt / (self.pilot_lean_tau_s + dt)
        steered = self.pilot_lean_supported or not seq.hold_integrators
        for i, stick in enumerate((pilot.right, pilot.forward)):
            target = self.pilot_lean * clamp(stick, -1.0, 1.0) if steered else 0.0
            self._lean[i] += a * (target - self._lean[i])
        self.setpoint.pitch_des, self.setpoint.yaw_des = self._lean

        mode = self.controller.mode
        mode.altitude_hold = seq.mode == HEIGHT
        if mode.altitude_hold:
            self.setpoint.z_des = seq.z_des
            thrust_ref = self._commanded_n
        else:
            self.setpoint.thrust_n = thrust_ref = seq.thrust_n
        fraction = thrust_ref / self.weight_n
        lean = clamp((fraction - self.lean_from) / (self.lean_full - self.lean_from), 0.0, 1.0)
        cmd = self.controller.update(state, self.setpoint, dt,
                                     hold_integrators=seq.hold_integrators, lean=lean,
                                     vz_limits=seq.vz_limits, thrust_max=seq.thrust_n)
        self._commanded_n = cmd.thrust_n
        self._commanded_motor = 0.5 * (cmd.motor_a + cmd.motor_b)
        return cmd, seq
