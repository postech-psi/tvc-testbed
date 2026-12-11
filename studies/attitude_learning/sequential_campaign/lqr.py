"""Fixed hover LQR using the same nominal delay model as linear MPC."""
import numpy as np
from scipy.linalg import solve_discrete_are

from tvc_control.control.mathx import attitude_error, euler_to_quat
from studies.attitude_learning.adaptive_setups.mpc import AttitudeMPC, continuous_model, delay_model


class HoverLQR(AttitudeMPC):
    """Full estimated-state feedback with the campaign's axial control and allocator."""

    def __init__(self, attitude, use_eso, *, warmup_s=0.):
        super().__init__(attitude, 'mpc_offset' if use_eso else 'mpc_nominal',
                         {'solve_period_s': .01, 'effort_weight': .2}, warmup_s)
        self.use_eso = use_eso
        self.hover_thrust = self.p.m * self.p.g
        Ac, Bc, Ec, self.effectiveness = continuous_model(self.p, self.observer.inertia, self.hover_thrust)
        dt = self.config['prediction_dt_s']
        delay = self.observer.delay + self.p.gimbal_deadtime_s
        A, B, _, self.queue = delay_model(Ac, Bc, Ec, dt, delay)
        scale = np.deg2rad(7.)
        Q = np.diag(np.r_[np.full(2, 1/np.deg2rad(5.)**2), np.full(2, .1),
                          np.full(2, .01/scale**2), .005/np.square(self.p.delta_rate_max),
                          np.zeros(2*self.queue)])
        R = np.eye(2) * self.config['effort_weight']/scale**2
        P = solve_discrete_are(A, B, Q, R)
        self.gain = np.linalg.solve(R + B.T@P@B, B.T@P@A)
        self.pole_radius = float(np.max(np.abs(np.linalg.eigvals(A - B@self.gain))))

    def solve(self, q, omega, reference, roll, diagnostic):
        """One feedback evaluation. The physical plant still enforces ring rate."""
        dt = self.config['prediction_dt_s']
        cg = np.cross((self.p.dx, self.p.dy, 0.), (0., 0., self.hover_thrust))
        drift = np.linalg.solve(self.observer.inertia, cg)[:2]
        if self.use_eso:
            drift = drift + self.eso.disturbance
        trim = np.clip(np.linalg.solve(self.effectiveness, -drift), self.p.delta_min, self.p.delta_max)
        attitude = -np.asarray(attitude_error(q, euler_to_quat(*reference, roll)))[:2]
        history = np.concatenate([self._past_command(self.time-(self.queue-j)*dt) - trim
                                  for j in range(self.queue)])
        error = np.r_[attitude, omega[:2], diagnostic['estimated_rings']-trim,
                      diagnostic['estimated_ring_rates'], history]
        target = np.clip(trim - self.gain @ error, self.p.delta_min, self.p.delta_max)
        # Match the linear MPC comparator's initial handover envelope.
        if self._handoff_start is None:
            self._handoff_start = self.time
        fraction = min(1., (self.time-self._handoff_start)/self.config['transfer_s'])
        allowance = (np.asarray(self.p.delta_max)-self.p.delta_min)*fraction
        return np.clip(target, self._last_command-allowance, self._last_command+allowance)
