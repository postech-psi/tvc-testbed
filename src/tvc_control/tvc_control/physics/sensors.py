"""Convert simulator truth to the state estimate the controller is given."""

import math
from dataclasses import dataclass

import numpy as np

from ..control.mathx import quat_mul, quat_normalize
from ..control.types import EstimatedState


class PerfectEstimator:
    """Ground truth, relabelled as an estimate. The type is the point: a controller that
    takes an EstimatedState cannot quietly depend on something only a simulator knows."""

    def estimate(self, pos_i, vel_i, quat, omega_b, t, **_):
        return EstimatedState(
            pos_i=tuple(float(v) for v in pos_i),
            vel_i=tuple(float(v) for v in vel_i),
            quat=tuple(float(v) for v in quat),
            omega_b=tuple(float(v) for v in omega_b),
            stamp_s=float(t),
        )


@dataclass
class SensorSettings:
    """vehicle.yaml, section sensors, in SI units."""

    rate_hz: float = 100.0
    gyro_noise: tuple = (0.0, 0.0, 0.0)         # rad/s, standard deviation per body axis
    attitude_noise: float = 0.0                 # rad, standard deviation per axis
    vibration_factor: float = 1.0               # noise multiplier while the motors run
    attitude_bias: tuple = (0.0, 0.0)           # rad, constant tilt error about body x, y
    state_delay_s: float = 0.0
    command_delay_s: float = 0.0
    height_wander_m: float = 0.0                # slow barometer error, standard deviation
    height_wander_s: float = 20.0               # its correlation time
    height_thrust_error_m: float = 0.0          # barometer error at hover thrust
    height_follow_s: float = 3.0                # how slowly the estimate follows the barometer
    climb_noise_mps: float = 0.0
    horizontal_velocity_noise_mps: float = 0.0  # white noise on the horizontal velocity estimate

    @classmethod
    def from_yaml(cls, block):
        """Build from the sensors block of vehicle.yaml (degrees there, radians here)."""
        return cls(
            rate_hz=float(block["rate_hz"]),
            gyro_noise=tuple(math.radians(v) for v in block["gyro_noise_dps"]),
            attitude_noise=math.radians(block["attitude_noise_deg"]),
            vibration_factor=float(block["vibration_factor"]),
            attitude_bias=tuple(math.radians(v) for v in block["attitude_bias_deg"]),
            state_delay_s=float(block["state_delay_s"]),
            command_delay_s=float(block["command_delay_s"]),
            height_wander_m=float(block["height_wander_m"]),
            height_wander_s=float(block["height_wander_s"]),
            height_thrust_error_m=float(block["height_thrust_error_m"]),
            height_follow_s=float(block["height_follow_s"]),
            climb_noise_mps=float(block["climb_noise_mps"]),
            horizontal_velocity_noise_mps=float(block.get("horizontal_velocity_noise_mps", 0.0)),
        )


class VehicleEstimator:
    """The state as the vehicle's controller receives it: sampled, noisy, biased.

    Attitude and rates: PX4's estimate with a small constant tilt error (mounting and
    calibration) and noise, more of it while the motors run.

    Height and climb rate: PX4 has only the barometer to tell it where it is, and the
    accelerometer to carry it between barometer corrections. The barometer is wrong by a
    slow wander and by the pressure the propellers' air puts on it, which grows with the
    thrust. The estimate follows the barometer's error with a time constant of a few
    seconds, and its climb rate moves with it. Horizontal position is passed through as the
    truth; horizontal velocity optionally carries white noise (GNSS-aided EKF velocity).

    The noise is seeded, so a run repeats exactly.
    """

    def __init__(self, settings: SensorSettings, seed=0):
        self.s = settings
        self._rng = np.random.default_rng(seed)
        # Separate stream, so adding horizontal noise leaves every other draw unchanged.
        self._rng_horizontal = np.random.default_rng((seed, 1))
        bx, by = settings.attitude_bias
        self._bias = quat_normalize((1.0, 0.5 * bx, 0.5 * by, 0.0))
        self._wander = settings.height_wander_m * float(self._rng.standard_normal())
        self._baro_at_start = None
        self._height_error = 0.0
        self._last_t = None

    def estimate(self, pos_i, vel_i, quat, omega_b, t, motors_on=False, thrust_fraction=0.0):
        """Plant truth -> EstimatedState with the measurement errors of one sample.

        thrust_fraction: the thrust now as a fraction of the vehicle's weight."""
        s = self.s
        k = s.vibration_factor if motors_on else 1.0
        n = self._rng.standard_normal(8)
        half = 0.5 * k * s.attitude_noise
        error = quat_normalize((1.0, half * n[0], half * n[1], half * n[2]))
        q = quat_normalize(quat_mul(quat_mul(tuple(float(v) for v in quat), self._bias), error))
        omega = tuple(float(w) + k * g * float(x)
                      for w, g, x in zip(omega_b, s.gyro_noise, n[3:6]))

        dt = 0.0 if self._last_t is None else t - self._last_t
        self._last_t = t
        if s.height_wander_s > 0.0 and dt > 0.0:
            a = dt / s.height_wander_s
            self._wander += -a * self._wander + s.height_wander_m * math.sqrt(2.0 * a) * float(n[6])
        baro_error = self._wander + s.height_thrust_error_m * thrust_fraction
        if self._baro_at_start is None:
            self._baro_at_start = baro_error        # PX4 zeroes its height where it starts
        drift = (baro_error - self._baro_at_start - self._height_error) / max(s.height_follow_s, 1e-3)
        self._height_error += drift * dt
        pos = (float(pos_i[0]), float(pos_i[1]), float(pos_i[2]) + self._height_error)
        h = (s.horizontal_velocity_noise_mps * self._rng_horizontal.standard_normal(2)
             if s.horizontal_velocity_noise_mps > 0.0 else (0.0, 0.0))
        vel = (float(vel_i[0]) + float(h[0]), float(vel_i[1]) + float(h[1]),
               float(vel_i[2]) + drift + k * s.climb_noise_mps * float(n[7]))
        return EstimatedState(pos_i=pos, vel_i=vel, quat=q, omega_b=omega, stamp_s=float(t))
