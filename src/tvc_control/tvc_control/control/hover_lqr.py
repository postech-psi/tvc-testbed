"""Fixed hover LQR with fractional command delay in the feedback state."""

import math

import numpy as np


def lowpass_factor(cutoff_hz, dt):
    """Discrete pole of the command low-pass; zero (no filter) for a cutoff of zero."""
    return math.exp(-2.0 * math.pi * cutoff_hz * dt) if cutoff_hz > 0.0 else 0.0


def design_lqr(observer, settings):
    """Solve once, before receiving flight states, using the current vehicle settings."""
    from scipy.linalg import expm, solve_discrete_are

    p = observer.p
    dt = settings.lqr_period_s
    delay = p.gimbal_deadtime_s + settings.transport_delay_s
    whole = int(math.floor(delay / dt + 1e-10))
    fraction = max(0.0, delay - whole * dt)
    fractional = fraction > 1e-10
    queue = whole + int(fractional)
    if whole < 1 or min(p.delta_natural_hz) <= 0.0:
        raise ValueError('Hover LQR requires a loaded servo model and at least one sample of delay')

    wn = 2.0 * math.pi * np.asarray(p.delta_natural_hz)
    spring = np.diag(wn**2)
    damping = np.diag(2.0 * np.asarray(p.delta_damping) * wn)
    j1, j2 = p.delta_reaction_inertia
    reaction = (observer.inverse_inertia @ np.array(((0, -j2), (-j1, 0), (0, 0))))[:2]
    effectiveness = observer.ring_effectiveness((0.0, 0.0), p.m * p.g, 0.0)
    # [body tilt, body rate, rings, ring rates], two coordinates each.
    block = np.zeros((10, 10))
    block[:2, 2:4] = block[4:6, 6:8] = np.eye(2)
    block[2:4, 4:6] = effectiveness - reaction @ spring
    block[2:4, 6:8] = -reaction @ damping
    block[6:8, 4:6] = -spring
    block[6:8, 6:8] = -damping
    block[2:4, 8:] = reaction @ spring
    block[6:8, 8:] = spring

    # Optional integral of the tilt error (LQI), between the plant states and the command queue,
    # so the newest queued command (the low-pass state below) stays last.
    integral = 2 if settings.lqr_tilt_integral_weight > 0.0 else 0
    start = 8 + integral
    size = start + 2 * queue
    A = np.zeros((size, size))
    B = np.zeros((size, 2))
    discrete = expm(block * dt)
    A[:8, :8] = discrete[:8, :8]
    if fractional:
        recent = expm(block * (dt - fraction))
        A[:8, start:start + 2] = recent[:8, :8] @ expm(block * fraction)[:8, 8:]
        A[:8, start + 2:start + 4] = recent[:8, 8:]
    else:
        A[:8, start:start + 2] = discrete[:8, 8:]
    if integral:
        A[8:10, 8:10] = np.eye(2)
        A[8:10, :2] = dt * np.eye(2)
    A[start:-2, start + 2:] = np.eye(2 * (queue - 1))
    # Optional first-order command low-pass inside the controller. Its output is the newest
    # queued command, so the filter adds no state: f[k+1] = a f[k] + (1 - a) u[k].
    hold = lowpass_factor(settings.lqr_command_lowpass_hz, dt)
    A[-2:, -2:] += hold * np.eye(2)
    B[-2:] = (1.0 - hold) * np.eye(2)

    angle_scale = math.radians(settings.lqr_tilt_scale_deg)
    ring_scale = math.radians(settings.lqr_ring_scale_deg)
    Q = np.diag(np.r_[np.full(2, 1.0 / angle_scale**2),
                      np.full(2, settings.lqr_rate_weight),
                      np.full(2, settings.lqr_ring_weight / ring_scale**2),
                      settings.lqr_ring_rate_weight / np.square(p.delta_rate_max),
                      np.full(integral, settings.lqr_tilt_integral_weight / angle_scale**2),
                      np.zeros(2 * queue)])
    R = np.eye(2) * settings.lqr_effort_weight / ring_scale**2
    P = solve_discrete_are(A, B, Q, R)
    gain = np.linalg.solve(R + B.T @ P @ B, B.T @ P @ A)
    radius = max(abs(np.linalg.eigvals(A - B @ gain)))
    if not radius < 1.0:
        raise ValueError('Hover LQR design is not stable at the configured sample period')
    return gain, effectiveness, queue, float(radius)
