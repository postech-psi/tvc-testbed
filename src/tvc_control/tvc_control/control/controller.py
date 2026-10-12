"""The control law: position, altitude, attitude and allocation, in that order."""

from .types import ActuatorSetpoint, ControlMode, EstimatedState, Setpoint
from .mathx import euler_to_quat
from .attitude import AttitudeController
from .experimental import ExperimentalAttitudeController
from .altitude import AltitudeController
from .position import PositionController


class TvcController:
    """Flight code. Owns no clock, no I/O, and no plant."""

    def __init__(self, params, gains, mode=None):
        self.p = params
        self.gains = gains
        self.mode = mode or ControlMode()

        # A gain profile that bounds the integral's contribution asks for the candidate
        # lateral loop; every other profile runs the baseline.
        if gains.i_accel_limit is None:
            self.attitude = AttitudeController(params, gains)
        else:
            self.attitude = ExperimentalAttitudeController(
                params, gains, integral_limit_rad_s2=gains.i_accel_limit)
        self.altitude = AltitudeController(params, gains,
                                           tilt_compensation=self.mode.tilt_compensation)
        self.position = PositionController(gains)

        # Last commanded gimbal deflection. The servos give no position feedback, so this
        # is the flight code's only knowledge of where the gimbal is.
        self._delta_cmd = (0.0, 0.0)

    def static_trim(self):
        """Gimbal angles (inner, outer) [rad] that put the thrust line through the CG the
        allocation believes in. Zero when the CG offset is not compensated."""
        return (self.p.cg_trim_x / self.p.L, -self.p.cg_trim_y / self.p.L)

    def reset(self):
        """Return every loop to its start-of-run state."""
        self.attitude.reset()
        self.altitude.reset()
        self._delta_cmd = (0.0, 0.0)

    def warm_up(self):
        """Run one update on a nominal state, then reset.

        The first update builds the allocator's lookup tables, about 170 ms on a laptop. On a
        clock that is already running that stalls the first control period and the vehicle
        goes without commands. Call this before the clock starts."""
        q = euler_to_quat(0.02, -0.02, 0.02)
        self.update(EstimatedState(pos_i=(0.0, 0.0, 1.0), quat=q), Setpoint(z_des=1.0), 0.01)
        self.reset()

    def update(self, state: EstimatedState, setpoint: Setpoint, dt, gimbal_rad=None,
               hold_integrators=False, lean=1.0, vz_limits=None, thrust_max=None) -> ActuatorSetpoint:
        """One control step. Returns what to send to the actuators.

        gimbal_rad        the achieved gimbal deflection, if the caller knows it (a simulation
                          does, the vehicle does not); otherwise the last command is used
        hold_integrators  freeze the rate integrators for this step. Set while the vehicle
                          stands on its legs: an integrator charging against the floor would
                          release as a hard-over gimbal at lift-off
        lean              how much of the level-thrust lean to apply, 0 to 1
        vz_limits         altitude hold: slowest and fastest climb rate [m/s]
        thrust_max        altitude hold: the most thrust allowed on this step [N]
        """
        pitch_des, yaw_des = setpoint.pitch_des, setpoint.yaw_des

        # --- 1. position -> attitude setpoint --------------------------------
        if self.mode.position_hold:
            pitch_des, yaw_des = self.position.update(
                state.pos_i, state.vel_i, setpoint.pos_des)

        # --- 2. altitude -> thrust -------------------------------------------
        delta = self._delta_cmd if gimbal_rad is None else gimbal_rad
        if self.mode.altitude_hold:
            T_cmd = self.altitude.update(state.pos_i[2], state.vel_i[2], state.quat, delta,
                                         setpoint.z_des, dt, vz_limits=vz_limits,
                                         thrust_max=thrust_max)
        elif setpoint.thrust_n is not None:
            T_cmd = setpoint.thrust_n
        else:
            # No altitude loop and no thrust given: the vehicle's weight. Not zero: the
            # allocator's feasible set depends on the thrust.
            T_cmd = self.p.m * self.p.g

        # --- level thrust ----------------------------------------------------
        # With the CG off the thrust line the gimbal holds a trim angle, and a level BODY
        # then means a tilted THRUST: the vehicle accelerates sideways (0.38 m/s^2 for the
        # measured 3.7 mm). Lean the body by the trim instead, so that a zero tilt target
        # means vertical thrust. The lean belongs to the body, not to the world: it is added
        # to the tilt error in body axes, so it stays right when the vehicle turns about its
        # thrust axis.
        tilt_offset = (0.0, 0.0)
        if self.mode.level_thrust:
            trim = self.static_trim()
            tilt_offset = (-lean * trim[1],     # outer ring tilts the thrust about body x
                           -lean * trim[0])     # inner ring about body y

        # --- 3 & 4. attitude cascade and allocation --------------------------
        delta_cmd = self.attitude.update(state.quat, state.omega_b,
                                         pitch_des, yaw_des, T_cmd, dt,
                                         roll_des=setpoint.roll_des,
                                         roll_hold=self.mode.roll_hold,
                                         hold_integrators=hold_integrators,
                                         tilt_offset=tilt_offset)
        alloc = self.attitude.last_alloc
        self._delta_cmd = (float(delta_cmd[0]), float(delta_cmd[1]))

        return ActuatorSetpoint(
            motor_a=alloc.u_a,
            motor_b=alloc.u_b,
            gimbal_inner_rad=float(delta_cmd[0]),
            gimbal_outer_rad=float(delta_cmd[1]),
            thrust_n=alloc.T_cmd,
            tau_p_nm=alloc.tau_p,
            sat_gimbal=alloc.gimbal_saturated,
            sat_roll=alloc.roll_saturated,
            sat_thrust=alloc.thrust_saturated or self.altitude.thrust_saturated,
        )
