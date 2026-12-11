"""Trajectory commands through the archived GPS hold angle and slew bounds."""
import math

from tvc_control.control.position import _limit_norm


class HorizontalFeedforward:
    """Keep the archived mode gates and apply combined PI and FF tilt once."""

    def __init__(self, inner, gravity):
        self.inner = inner
        self.gravity = gravity
        self.velocity = (0., 0.)
        self.acceleration = (0., 0.)

    def __getattr__(self, name):
        return getattr(self.inner, name)

    @property
    def reference_xy(self):
        return self.inner.reference_xy

    @reference_xy.setter
    def reference_xy(self, value):
        self.inner.reference_xy = value

    def update(self, sample, *args, previous_target=None, dt=.01,
               integrator_enabled=True, guidance_enabled=True, **kwargs):
        inner = self.inner
        prior = inner.pitch_yaw if previous_target is None else previous_target
        integral = inner.integral_xy
        has_feedforward = any(self.velocity) or any(self.acceleration)
        result = inner.update(
            sample, *args, previous_target=previous_target, dt=dt,
            integrator_enabled=integrator_enabled and (not has_feedforward or not guidance_enabled),
            guidance_enabled=guidance_enabled, **kwargs,
        )
        if result is None or not guidance_enabled or not has_feedforward:
            return result

        p = inner.settings
        ex, ey = inner.error_xy
        kp = p.kp_pos / p.kd_pos
        vx, vy = _limit_norm((self.velocity[0] - kp * ex, self.velocity[1] - kp * ey),
                             p.max_velocity_mps)
        error = (vx - sample.vx, vy - sample.vy)
        lean = tuple(p.kd_pos * v + a / self.gravity for v, a in zip(error, self.acceleration))
        angle_limit = math.radians(p.max_tilt_deg)
        integral_limit = math.radians(p.max_integral_tilt_deg)
        step_s = dt if math.isfinite(dt) and 0.0 < dt <= p.max_sample_gap_s else 0.
        prior_xy = _limit_norm((prior[1], -prior[0]), angle_limit)

        def limit(bias):
            raw = tuple(a + b for a, b in zip(lean, bias))
            target = _limit_norm(raw, angle_limit)
            step = _limit_norm(tuple(a - b for a, b in zip(target, prior_xy)),
                               math.radians(p.tilt_slew_deg_s) * step_s)
            return raw, tuple(a + b for a, b in zip(prior_xy, step))

        if integrator_enabled and step_s:
            candidate = _limit_norm(tuple(a + p.ki_velocity * v * step_s for a, v in zip(integral, error)),
                                    integral_limit)
            raw, applied = limit(candidate)
            residual = tuple(a - b for a, b in zip(raw, applied))
            outward = sum((a - b) * r for a, b, r in zip(candidate, integral, residual))
            length_sq = sum(r * r for r in residual)
            if outward > 0. and length_sq > 1e-20:
                candidate = _limit_norm(tuple(a - outward / length_sq * r for a, r in zip(candidate, residual)),
                                        integral_limit)
            inner.integral_xy = candidate
        _, applied = limit(inner.integral_xy)
        inner.pitch_yaw = (-applied[1], applied[0])
        return inner.pitch_yaw
