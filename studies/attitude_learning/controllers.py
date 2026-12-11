"""Offline, paper-inspired adaptive attitude wrappers; never deployed controls.

Every method retains the flown quaternion cascade and its bounded integral.
The observer sees gyro/quaternion, voltage and OWN PAST COMMANDS only. Estimated
gimbal/motor states are internal nominal command models, not actual feedback.
No position, true torque, true ring angle, rotor RPM or future state is accepted.
"""
from __future__ import annotations

from collections import deque
import copy
import math

import numpy as np

from tvc_control.control.allocation import Allocation, allocate
from tvc_control.control.mathx import attitude_error, euler_to_quat, thrust_axis
from tvc_control.physics.actuators import ActuatorChain
from .learning import FEATURE_DIM, LearnedRepresentation, OnlineHead, physical_features


# The first seven methods belong to the original frozen study. linear_indi is a
# separately recorded post-hoc structure ablation, never a replacement result.
KINDS = ('baseline', 'adaptive_tracking', 'adaptive_physical', 'adaptive_linear',
         'sensorless_indi', 'learned_residual', 'learned_indi', 'linear_indi')


def inertia_tensor(p):
    return np.array([[p.Ix, p.Ixy, p.Ixz], [p.Ixy, p.Iy, p.Iyz], [p.Ixz, p.Iyz, p.Iz]])


def bounded(value, limit=6.):
    value = np.asarray(value, dtype=float)
    return value*min(1., limit/max(float(np.linalg.norm(value)), 1e-12))


class CausalObserver:
    """Matched gyro/nominal-acceleration filters and fixed-step actuator memory.

    The nominal force/torque uses the measured command map and .9 bridge motor
    clamp. Voltage is a feature only: no unavailable voltage calibration or true
    plant gain is smuggled into this model. 13 ms transport plus configured servo
    delay are explicitly nominal assumptions. Both acceleration channels use
    the SAME exponential LPF and zero initialization (default 5 Hz).
    """

    def __init__(self, params, *, cutoff_hz=5., transport_delay_s=.013,
                 actuator_step_s=.002, motor_model='first_order',
                 motor_tau_s=.10, motor_deadtime_s=0., motor_limit=.9):
        self.p = copy.deepcopy(params)
        self.cutoff_hz = float(cutoff_hz)
        self.transport_delay_s = float(transport_delay_s)
        self.step = float(actuator_step_s)
        self.motor_limit = float(motor_limit)
        if (not all(math.isfinite(v) for v in (self.cutoff_hz, self.transport_delay_s, self.step, self.motor_limit))
                or self.cutoff_hz <= 0 or self.transport_delay_s < 0 or self.step <= 0
                or not 0 < self.motor_limit <= 1):
            raise ValueError('Invalid observer settings')
        self.chain = ActuatorChain(self.p, motor_model, motor_tau_s, motor_deadtime_s)
        self.inertia = inertia_tensor(self.p)
        self.inverse_inertia = np.linalg.inv(self.inertia)
        self.reset()

    def reset(self):
        self.chain.reset()
        self.time = self.clock = 0.
        self.previous_omega = None
        self.previous_features = None
        self.pending = deque()
        self.active = None
        self.filtered_measured = np.zeros(3)
        self.filtered_nominal = np.zeros(3)
        self.last_label = np.zeros(2)
        self.last_features = np.zeros(FEATURE_DIM)

    def command(self, allocation):
        T, tau = float(allocation.T_cmd), float(allocation.tau_p)
        if self.p.surface is not None:
            a = float(np.clip(allocation.u_a, 0., self.motor_limit))
            b = float(np.clip(allocation.u_b, 0., self.motor_limit))
            T, tau = self.p.surface.forward_norm(2*a-1, 2*b-1)
        return tuple(allocation.delta_cmd), float(T), float(tau)

    def nominal_acceleration(self, omega):
        d = self.chain.gimbal.delta
        nx, ny, nz = thrust_axis(tuple(d))
        T = float(self.chain.motor.T or 0.)
        tau = float(self.chain.motor.tau_p)
        fx, fy, fz = T*np.array((nx, ny, nz))
        j1, j2 = self.p.delta_reaction_inertia
        dd = self.chain.gimbal.accel
        moment = np.array((self.p.dy*fz+self.p.L*fy+tau*nx-j2*dd[1],
                           -self.p.L*fx-self.p.dx*fz+tau*ny-j1*dd[0],
                           self.p.dx*fy-self.p.dy*fx+tau*nz))
        return self.inverse_inertia @ (moment-np.cross(omega, self.inertia @ omega))

    def features(self, q, omega, thrust, voltage):
        qw, qx, qy, qz = np.asarray(q, dtype=float)/np.linalg.norm(q)
        up_x, up_y = 2*(qx*qz-qw*qy), 2*(qy*qz+qw*qx)
        voltage_feature = float(voltage)/11.1-1 if voltage is not None and math.isfinite(voltage) else 0.
        return np.array([*omega, float(self.chain.motor.T or 0.)/(self.p.m*self.p.g),
            *self.chain.gimbal.delta, *self.chain.gimbal.rate, voltage_feature,
            float(thrust)/(self.p.m*self.p.g), up_x, up_y])

    def observe(self, q, omega, dt, allocation, *, thrust, voltage=None):
        omega, q = np.asarray(omega, dtype=float), np.asarray(q, dtype=float)
        if (omega.shape != (3,) or q.shape != (4,) or not np.isfinite(omega).all()
                or not np.isfinite(q).all() or np.linalg.norm(q) < 1e-12
                or not math.isfinite(dt) or dt <= 0 or dt > .25):
            raise ValueError('Observer needs finite quaternion/gyro and 0 < dt <= .25 s')
        valid = self.previous_omega is not None
        if valid:
            self.pending.append((self.time, self.command(allocation)))
            end = self.time+dt
            nominal = []
            midpoint_omega = .5*(self.previous_omega+omega)
            while self.clock+self.step <= end+1e-10:
                while self.pending and self.pending[0][0] <= self.clock-self.transport_delay_s+1e-10:
                    _, self.active = self.pending.popleft()
                if self.active is None:
                    # Unknown startup history: initialize the model at the first
                    # available command; warmup is required before interpretation.
                    self.active = self.command(allocation)
                self.chain.update(*self.active, self.step)
                nominal.append(self.nominal_acceleration(midpoint_omega))
                self.clock += self.step
            model_accel = np.mean(nominal, axis=0) if nominal else self.nominal_acceleration(midpoint_omega)
            measured_accel = (omega-self.previous_omega)/dt
            alpha = -math.expm1(-2*math.pi*self.cutoff_hz*dt)
            self.filtered_measured += alpha*(measured_accel-self.filtered_measured)
            self.filtered_nominal += alpha*(model_accel-self.filtered_nominal)
            self.last_label = (self.filtered_measured-self.filtered_nominal)[:2].copy()
            self.time = end
        old_features = self.previous_features
        current_features = self.features(q, omega, thrust, voltage)
        self.previous_omega = omega.copy()
        self.previous_features = current_features.copy()
        self.last_features = current_features.copy()
        return dict(label_valid=valid, feature_vector=(old_features if valid else current_features).copy(),
                    current_features=current_features.copy(), residual_label=self.last_label.copy(),
                    measured_acceleration_filtered=self.filtered_measured.copy(),
                    nominal_acceleration_filtered=self.filtered_nominal.copy(),
                    estimated_rings=self.chain.gimbal.delta.copy(),
                    estimated_ring_rates=self.chain.gimbal.rate.copy(),
                    estimated_thrust=float(self.chain.motor.T or 0.))


class ResearchController:
    """Proxy preserving PID/allocator history, with isolated observer/head state.

    sensorless_indi uses M_req = M_cascade - I * (alpha_meas_f-alpha_model_f).
    This is model-assisted incremental inversion with matched filters, not true
    actuator feedback. learned_indi replaces the disturbance estimate with the
    learned present prediction plus a 2 Hz filtered past prediction innovation.
    That explicit predictor/innovation decomposition has no simulator oracle.
    linear_indi is the post-hoc matched-normalizer linear-head ablation, with the
    EXACT same innovation filter, bounds and adaptation as learned_indi.
    """

    def __init__(self, attitude, kind, model_path=None, observer_settings=None):
        if kind not in KINDS:
            raise ValueError(f'Unknown research controller {kind!r}')
        self.inner = copy.deepcopy(attitude)
        self.kind = kind
        self.observer = CausalObserver(self.inner.p, **(observer_settings or {}))
        self.representation = (LearnedRepresentation.from_json(model_path)
                               if kind.startswith('learned') or kind in ('adaptive_linear','linear_indi') else None)
        self.basis = (self.representation.linear_features if kind in ('adaptive_linear','linear_indi')
                      else self.representation or physical_features)
        self.head = OnlineHead(len(self.basis(np.zeros(FEATURE_DIM))))
        self.voltage = None
        self.thrust = 0.
        self.reference = None
        self._tracking_roll = 0.
        self._tracking_offset = (0., 0.)
        self._previous_allocation = copy.deepcopy(self.inner.last_alloc)
        self._innovation = np.zeros(2)
        self._diagnostics = {}

    def __getattr__(self, name):
        # This fallback also tolerates deepcopy's inspection of an unbuilt object.
        inner = self.__dict__.get('inner')
        if inner is None:
            raise AttributeError(name)
        return getattr(inner, name)

    @property
    def diagnostics(self):
        return copy.deepcopy(self._diagnostics)

    def set_context(self, *, thrust=None, voltage=None, dt=None, reference=None):
        if thrust is not None:
            if not math.isfinite(thrust):
                raise ValueError('Nonfinite thrust context')
            self.thrust = float(thrust)
        self.voltage = voltage
        if reference is not None:
            reference = np.asarray(reference,dtype=float)
            if reference.shape != (2,) or not np.isfinite(reference).all():
                raise ValueError('Reference must contain finite lateral target angles')
            self.reference = tuple(reference)

    def set_previous_allocation(self, allocation):
        """Latch the final recorded command after chronological prefix warming."""
        self._previous_allocation = copy.deepcopy(allocation)

    def observe(self, q, omega, dt, previous_allocation=None, voltage=None, allow_adaptation=True):
        allocation = self._previous_allocation if previous_allocation is None else previous_allocation
        if voltage is not None:
            self.voltage = voltage
        diagnostic = self.observer.observe(q, omega, dt, allocation, thrust=self.thrust, voltage=self.voltage)
        motor_clipped = bool(self.inner.p.surface is not None and
                             max(allocation.u_a,allocation.u_b) > self.observer.motor_limit+1e-12)
        freeze = bool(not allow_adaptation or allocation.gimbal_saturated or allocation.thrust_saturated or motor_clipped)
        adapted = False
        if diagnostic['label_valid']:
            old_phi = self.basis(diagnostic['feature_vector'])
            old_prediction = self.head.predict(old_phi)
            if self.kind in ('learned_indi','linear_indi'):
                alpha = -math.expm1(-2*math.pi*2.*dt)
                self._innovation += alpha*(diagnostic['residual_label']-old_prediction-self._innovation)
                self._innovation = bounded(self._innovation)
            if self.kind in ('adaptive_physical', 'adaptive_linear', 'learned_residual', 'learned_indi', 'linear_indi'):
                adapted = self.head.update(old_phi, diagnostic['residual_label'], dt, frozen=freeze)
        if self.kind == 'adaptive_tracking' and self.reference is not None:
            # The existing angle loops have P only. Do not call them here:
            # observer prefix replay must preserve their historical memory.
            error = attitude_error(q,euler_to_quat(*self.reference,self._tracking_roll))
            rate_error = np.array((self.inner.pid_pitch_angle.kp*(error[0]+self._tracking_offset[0])-omega[0],
                                   self.inner.pid_yaw_angle.kp*(error[1]+self._tracking_offset[1])-omega[1]))
            adapted = self.head.tracking_update(self.basis(diagnostic['current_features']),rate_error,dt,
                                               frozen=freeze,gamma=1.)
            diagnostic['tracking_rate_error'] = rate_error.copy()
        prediction = self.head.predict(self.basis(diagnostic['current_features']))
        if self.kind == 'baseline':
            correction = np.zeros(2)
        elif self.kind == 'sensorless_indi':
            correction = bounded(diagnostic['residual_label'])
        elif self.kind in ('learned_indi','linear_indi'):
            correction = bounded(prediction+self._innovation)
        else:
            correction = prediction
        diagnostic.update(adaptation=adapted, adaptation_frozen=freeze,
                          estimated_motor_command_clipped=motor_clipped,
                          predicted_residual=prediction.copy(), applied_residual=correction.copy(),
                          head_updates=self.head.updates, innovation=self._innovation.copy())
        self._diagnostics = diagnostic
        self._previous_allocation = copy.deepcopy(allocation)
        return diagnostic

    def update(self, q, omega, pitch_des, yaw_des, T_des, dt, roll_des=0.,
               roll_hold=True, hold_integrators=False, tilt_offset=(0., 0.)):
        self.thrust = float(T_des)
        self.reference = (float(pitch_des),float(yaw_des))
        self._tracking_roll = float(roll_des)
        self._tracking_offset = tuple(tilt_offset)
        diagnostic = self.observe(q, omega, dt, allow_adaptation=not hold_integrators)
        if self.kind == 'baseline':
            result = self.inner.update(q, omega, pitch_des, yaw_des, T_des, dt, roll_des,
                                      roll_hold, hold_integrators, tilt_offset)
        else:
            moment = np.array(self.inner.desired_moment(q, omega, pitch_des, yaw_des, roll_des,
                             dt, roll_hold, hold_integrators, tilt_offset))
            correction = self.observer.inertia @ np.r_[diagnostic['applied_residual'], 0.]
            moment[:2] -= correction[:2]
            self.inner.last_alloc = allocate(tuple(moment), T_des, self.inner.p)
            result = self.inner.last_alloc.delta_cmd
        self.set_previous_allocation(self.inner.last_alloc)
        return result

    def reset(self):
        self.inner.reset()
        self.observer.reset()
        self.head.reset()
        self._innovation[:] = 0.
        self._diagnostics = {}
        self._previous_allocation = copy.deepcopy(self.inner.last_alloc)
        self.reference = None


def make_controller(attitude, kind='baseline', model_path=None, observer_settings=None):
    """Construct research-only proxy; caller's PID and filters are not mutated."""
    return ResearchController(attitude, kind, model_path, observer_settings)
