"""Quaternion attitude error becomes desired angular rates, then control moments."""

from .params import VehicleParams, ControlGains
from .mathx import attitude_error, euler_to_quat
from .pid import PID
from .lowpass import LowPass
from .allocation import Allocation, allocate


class AttitudeController:
    """Three-axis cascade: attitude error to actuator commands.

        attitude error -> desired body rate   attitude loop, P
        rate error     -> angular accel       rate loop, PID
        x inertia      -> body moment
        body moment    -> actuator commands   allocation.allocate()

    The lateral pair, pitch (body x) and yaw (body y), is driven by the gimbal. The roll
    channel (body z, the thrust axis) is driven by the difference between the two
    propellers' reaction torques. Axis names follow the rocket convention: docs/GUIDE.md.

    The lateral axes act through a 30 ms servo dead time and the roll channel through a
    motor response of about 100 ms, so roll has plenty of authority and little bandwidth.

    The lateral rate loop's output passes a low-pass (gains.command_lowpass_hz). When a ring
    accelerates the motor stack, over 300 g, the body is pushed the other way, the gyro reads
    that push, and the loaded servo amplifies near its resonance: unfiltered, that loop
    shook the gimbal from limit to limit on the standing vehicle (bring-up log, 2026-10-06).
    The roll rate loop has its own (gains.command_lowpass_hz_roll): with the propellers turning
    the gyro reads a vibration near 30 Hz about the thrust axis, far above anything the motors
    can answer, and unfiltered it only jitters the motor commands (bring-up log, 2026-10-07).
    """

    def __init__(self, params: VehicleParams, gains: ControlGains):
        self.p = params
        self.gains = gains
        self.pid_pitch_angle = PID(kp=gains.kp_angle, ki=0.0, kd=0.0)
        self.pid_yaw_angle = PID(kp=gains.kp_angle, ki=0.0, kd=0.0)
        self.pid_roll_angle = PID(kp=gains.kp_angle_roll, ki=0.0, kd=0.0)
        self.pid_pitch_rate = PID(kp=gains.kp_rate, ki=gains.ki_rate, kd=gains.kd_rate, i_limit=gains.i_limit)
        self.pid_yaw_rate = PID(kp=gains.kp_rate, ki=gains.ki_rate, kd=gains.kd_rate, i_limit=gains.i_limit)
        self.pid_roll_rate = PID(kp=gains.kp_rate_roll, ki=gains.ki_rate_roll,
                                  kd=gains.kd_rate_roll, i_limit=gains.i_limit_roll)
        self.lowpass_x = LowPass(gains.command_lowpass_hz)
        self.lowpass_y = LowPass(gains.command_lowpass_hz)
        self.lowpass_z = LowPass(gains.command_lowpass_hz_roll)
        self.last_alloc = Allocation()              # motor commands and saturation flags
        self.last_error = (0.0, 0.0, 0.0)           # attitude error (x, y, z), for logs
        self.last_rate_des = (0.0, 0.0, 0.0)        # rate setpoint (x, y, z), for logs

    def reset(self):
        """Clear all six PIDs and the cached allocation."""
        for pid in (self.pid_pitch_angle, self.pid_yaw_angle, self.pid_roll_angle,
                    self.pid_pitch_rate, self.pid_yaw_rate, self.pid_roll_rate):
            pid.reset()
        self.lowpass_x.reset()
        self.lowpass_y.reset()
        self.lowpass_z.reset()
        self.last_alloc = Allocation()
        self.last_error = (0.0, 0.0, 0.0)
        self.last_rate_des = (0.0, 0.0, 0.0)

    def desired_moment(self, q, omega, pitch_des, yaw_des, roll_des, dt,
                       roll_hold=True, hold_integrators=False, tilt_offset=(0.0, 0.0)):
        """Attitude + rate cascade -> desired body moment (M_x, M_y, M_z) [N*m].

        The attitude error is the tilt and twist split of mathx.attitude_error, not an Euler
        difference: the lateral pair is the true tilt in body axes whatever the rotation
        about the thrust axis is, and no axis carries a singularity. The targets are Euler
        angles in the world frame because that is what a person types.

        tilt_offset       a lean added to the tilt error in BODY axes (x, y) [rad]
        roll_hold=False   drops the roll angle loop: the roll channel then only damps the
                          rate about the thrust axis
        hold_integrators  freezes all three rate integrators, for the time the vehicle
                          stands on its legs
        """
        e = attitude_error(q, euler_to_quat(pitch_des, yaw_des, roll_des))
        e = (e[0] + tilt_offset[0], e[1] + tilt_offset[1], e[2])
        sat = self.last_alloc
        self.last_error = e

        pitch_rate_des = self.pid_pitch_angle.update(e[0], dt)
        yaw_rate_des = self.pid_yaw_angle.update(e[1], dt)
        roll_rate_des = self.pid_roll_angle.update(e[2], dt) if roll_hold else 0.0
        self.last_rate_des = (pitch_rate_des, yaw_rate_des, roll_rate_des)

        # The rate loop outputs angular acceleration, not torque: the inertia is applied
        # here and nowhere else, so the gains mean the same thing on every axis and a
        # re-measured inertia does not change a loop's bandwidth. The diagonal inertia is
        # used; this is gain scheduling, not a model inversion.
        # Integrators freeze while their actuator is on its limit.
        alpha_x = self.pid_pitch_rate.update(pitch_rate_des - omega[0], dt,
                                            freeze=sat.gimbal_saturated or hold_integrators)
        alpha_y = self.pid_yaw_rate.update(yaw_rate_des - omega[1], dt,
                                             freeze=sat.gimbal_saturated or hold_integrators)
        alpha_z = self.pid_roll_rate.update(roll_rate_des - omega[2], dt,
                                             freeze=sat.roll_saturated or hold_integrators)
        alpha_x = self.lowpass_x.update(alpha_x, dt)
        alpha_y = self.lowpass_y.update(alpha_y, dt)
        alpha_z = self.lowpass_z.update(alpha_z, dt)
        return (self.p.Ix * alpha_x, self.p.Iy * alpha_y, self.p.Iz * alpha_z)

    def update(self, q, omega, pitch_des, yaw_des, T_des, dt, roll_des=0.0,
               roll_hold=True, hold_integrators=False, tilt_offset=(0.0, 0.0)):
        """One step. Returns the gimbal command (inner, outer) [rad]; the motor commands and
        the saturation flags are on self.last_alloc."""
        M = self.desired_moment(q, omega, pitch_des, yaw_des, roll_des, dt, roll_hold=roll_hold,
                                hold_integrators=hold_integrators, tilt_offset=tilt_offset)
        self.last_alloc = allocate(M, T_des, self.p)
        return self.last_alloc.delta_cmd
