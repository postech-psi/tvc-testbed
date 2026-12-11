"""Original-equation controller families adapted to the measured TVC plant.

Research only. Cyclone INDI equations (1)--(5), Neural-Fly composite adaptation
equations (7)--(9), and Herbst's discrete first-order ESO are implemented with
explicit TVC-specific state/actuator conversions. These are not reproductions
of the original aircraft, experiments, learned representation, or guarantees.
All physical states below are estimated from past commands, never plant truth.
"""
from __future__ import annotations

from collections import deque
import copy
import importlib.util
import math
from pathlib import Path

import numpy as np

from tvc_control.control.allocation import (allocate, allocated_body_moment,
                                           motor_setpoint, roll_limits)
from tvc_control.control.mathx import attitude_error, euler_to_quat, thrust_axis
from tvc_control.physics.actuators import ActuatorChain
from studies.attitude_learning.controllers import inertia_tensor, bounded
from studies.attitude_learning.learning import FEATURE_DIM, physical_features
from .learning import FilterState, LearnedRepresentation, OnlineHead

KINDS = ('baseline', 'nominal_dynamics', 'dob', 'actuator_indi',
         'composite_constant', 'composite_physical', 'composite_linear', 'composite_learned')
DEFAULTS = dict(observer_cutoff_hz=5., transport_delay_s=.013, actuator_step_s=.002,
    motor_tau_s=.10, motor_limit=.9, voltage_model=True, transfer_tau_s=.5,
    bias_limit_rad_s2=3., dob_bandwidth_hz=1., indi_gain_scale=1.,
    process_noise=.1, measurement_noise=1., leak_per_s=.02, tracking_gain=1.)


def configurations():
    """Fixed 32-case development grid; no evaluation outcome enters it."""
    result = [dict(id='baseline', kind='baseline', config={}),
              dict(id='nominal_dynamics', kind='nominal_dynamics', config={})]
    for bandwidth in (.5, 1., 2.):
        result.append(dict(id=f'dob_w{bandwidth:g}', kind='dob',
                           config=dict(dob_bandwidth_hz=bandwidth)))
    for gain in (.5, .75, 1.):
        result.append(dict(id=f'actuator_indi_g{gain:g}', kind='actuator_indi',
                           config=dict(indi_gain_scale=gain)))
    for kind in KINDS[4:]:
        for process in (.01, .1, 1.):
            for measurement in (.3, 1.):
                result.append(dict(id=f'{kind}_q{process:g}_r{measurement:g}', kind=kind,
                    config=dict(process_noise=process, measurement_noise=measurement)))
    return result


def skew(vector):
    x, y, z = vector
    return np.array(((0., -z, y), (z, 0., -x), (-y, x, 0.)))


def ring_effectiveness(params, rings, thrust, torque):
    """Full-inertia geometric d(angular acceleration)/d(two ring angles).

    Includes CG and rotor-axis moment changes. Ring inertial reaction is a
    dynamic actuator effect, not silently added to a static derivative. It is
    represented in the command-driven observer and measured acceleration; its
    nonminimum-phase incremental effect remains an INDI modeling limitation.
    """
    inner, outer = rings
    si, ci, so, co = math.sin(inner), math.cos(inner), math.sin(outer), math.cos(outer)
    dn = np.array(((ci, 0.), (so*si, -co*ci), (-co*si, -so*ci)))
    moment_derivative = (thrust*skew((params.dx, params.dy, -params.L))
                         + torque*np.eye(3)) @ dn
    return (np.linalg.solve(inertia_tensor(params), moment_derivative))[:2]


class FlightObserver:
    """Causal nominal actuator model with matched Butterworth sample histories.

    Estimated rings/thrust, gyro derivative and nominal acceleration receive
    the same second-order filter. Expanded learned regressors are filtered by
    the controller with the identical FilterState implementation. Unfiltered
    interval residuals are exposed for independently reset training chunks.
    """
    def __init__(self, params, **settings):
        self.p = copy.deepcopy(params)
        allowed = ('observer_cutoff_hz', 'transport_delay_s', 'actuator_step_s',
                   'motor_tau_s', 'motor_limit', 'voltage_model')
        unknown = set(settings) - set(allowed)
        if unknown:
            raise ValueError(f'Unknown observer setting {unknown}')
        self.config = {key:settings.get(key, DEFAULTS[key]) for key in allowed}
        self.cutoff_hz = float(self.config['observer_cutoff_hz'])
        self.step = float(self.config['actuator_step_s'])
        self.delay = float(self.config['transport_delay_s'])
        self.motor_limit = float(self.config['motor_limit'])
        if self.cutoff_hz <= 0 or self.step <= 0 or self.delay < 0 or not 0 < self.motor_limit <= 1:
            raise ValueError('Invalid observer timing/limit')
        self.inertia = inertia_tensor(self.p)
        self.inverse_inertia = np.linalg.inv(self.inertia)
        self.chain = ActuatorChain(self.p, 'first_order', self.config['motor_tau_s'], 0.)
        self.voltage_correction = None
        if self.config['voltage_model']:
            path = Path(__file__).resolve().parents[3]/'out/u139_model_review/propulsion/voltage_model.py'
            spec = importlib.util.spec_from_file_location('flight_domain_voltage_bench', path)
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            self.voltage_correction = module.VoltageCorrection()
        self.reset()

    def reset(self):
        self.chain.reset()
        self.time = self.clock = 0.
        self.pending = deque()
        self.active = None
        self.previous_omega = self.previous_features = self.previous_voltage = None
        self.measured_filter = FilterState(3, self.cutoff_hz)
        self.nominal_filter = FilterState(3, self.cutoff_hz)
        self.actuator_filter = FilterState(4, self.cutoff_hz)
        self.drift_filter = FilterState(3, self.cutoff_hz)

    def command(self, allocation, voltage=None):
        thrust, torque = float(allocation.T_cmd), float(allocation.tau_p)
        if self.p.surface is not None:
            a, b = np.clip((allocation.u_a, allocation.u_b), 0., self.motor_limit)
            thrust, torque = self.p.surface.forward_norm(2*a-1, 2*b-1)
            if (self.voltage_correction is not None and thrust > 0 and voltage is not None
                    and math.isfinite(voltage)):
                # Thrust only: no voltage-dependent torque data were measured.
                thrust = self.voltage_correction.thrust(thrust, 1000+1000*a,
                                                       1000+1000*b, voltage, anchor='grid')
        return tuple(allocation.delta_cmd), max(float(thrust), 0.), float(torque)

    def model_components(self, omega):
        n = np.asarray(thrust_axis(tuple(self.chain.gimbal.delta)))
        thrust = float(self.chain.motor.T or 0.)
        force = thrust*n
        torque = float(self.chain.motor.tau_p)
        control = np.array((self.p.L*force[1], -self.p.L*force[0], 0.)) + torque*n
        cg = np.cross((self.p.dx, self.p.dy, 0.), force)
        j1, j2 = self.p.delta_reaction_inertia
        reaction = np.array((-j2*self.chain.gimbal.accel[1], -j1*self.chain.gimbal.accel[0], 0.))
        drift = cg + reaction - np.cross(omega, self.inertia @ omega)
        return self.inverse_inertia @ (control+drift), drift

    def features(self, q, omega, thrust, voltage):
        qw, qx, qy, qz = np.asarray(q)/np.linalg.norm(q)
        voltage_feature = voltage/11.1-1 if voltage is not None and math.isfinite(voltage) else 0.
        return np.array([*omega, float(self.chain.motor.T or 0.)/(self.p.m*self.p.g),
            *self.chain.gimbal.delta, *self.chain.gimbal.rate, voltage_feature,
            thrust/(self.p.m*self.p.g), 2*(qx*qz-qw*qy), 2*(qy*qz+qw*qx)])

    def observe(self, q, omega, dt, allocation, *, thrust, voltage=None):
        q, omega = np.asarray(q, dtype=float), np.asarray(omega, dtype=float)
        if (q.shape != (4,) or omega.shape != (3,) or not np.isfinite(q).all()
                or not np.isfinite(omega).all() or np.linalg.norm(q) < 1e-12
                or not math.isfinite(dt) or not 0 < dt <= .25):
            raise ValueError('Observer requires finite q/gyro and 0 < dt <= .25')
        valid = self.previous_omega is not None
        nominal = drift = measured = np.zeros(3)
        filtered_measured = filtered_nominal = filtered_drift = np.zeros(3)
        filtered_actuator = np.zeros(4)
        if valid:
            self.pending.append((self.time, self.command(allocation, self.previous_voltage)))
            end = self.time+dt
            accelerations, drifts, actuators = [], [], []
            midpoint_omega = .5*(self.previous_omega+omega)
            while self.clock+self.step <= end+1e-10:
                while self.pending and self.pending[0][0] <= self.clock-self.delay+1e-10:
                    _, self.active = self.pending.popleft()
                if self.active is None:
                    self.active = self.command(allocation, self.previous_voltage)
                self.chain.update(*self.active, self.step)
                acceleration, drift_sample = self.model_components(midpoint_omega)
                accelerations.append(acceleration); drifts.append(drift_sample)
                actuators.append(np.r_[self.chain.gimbal.delta, self.chain.motor.T, self.chain.motor.tau_p])
                self.clock += self.step
            if accelerations:
                nominal, drift = np.mean(accelerations, axis=0), np.mean(drifts, axis=0)
                actuator = np.mean(actuators, axis=0)
            else:
                nominal, drift = self.model_components(midpoint_omega)
                actuator = np.r_[self.chain.gimbal.delta, self.chain.motor.T or 0., self.chain.motor.tau_p]
            measured = (omega-self.previous_omega)/dt
            filtered_measured = self.measured_filter.update(measured, dt)
            filtered_nominal = self.nominal_filter.update(nominal, dt)
            filtered_drift = self.drift_filter.update(drift, dt)
            filtered_actuator = self.actuator_filter.update(actuator, dt)
            self.time = end
        current_features = self.features(q, omega, thrust, voltage)
        result = dict(label_valid=valid,
            feature_vector=(self.previous_features if valid else current_features).copy(),
            current_features=current_features.copy(), raw_residual_label=(measured-nominal)[:2],
            residual_label=(filtered_measured-filtered_nominal)[:2],
            measured_acceleration_filtered=filtered_measured, nominal_acceleration_filtered=filtered_nominal,
            interval_nominal_acceleration=nominal, interval_drift_moment=drift,
            filtered_drift_moment=filtered_drift, filtered_estimated_rings=filtered_actuator[:2],
            filtered_estimated_thrust=float(filtered_actuator[2]), filtered_estimated_torque=float(filtered_actuator[3]),
            estimated_rings=self.chain.gimbal.delta.copy(), estimated_ring_rates=self.chain.gimbal.rate.copy(),
            estimated_thrust=float(self.chain.motor.T or 0.), estimated_torque=float(self.chain.motor.tau_p))
        self.previous_omega, self.previous_features = omega.copy(), current_features.copy()
        self.previous_voltage = voltage
        return result


class RateESO:
    """Herbst current discrete observer, first-order rate plant + constant bias."""
    def __init__(self, bandwidth_hz):
        self.bandwidth_hz = float(bandwidth_hz)
        if self.bandwidth_hz <= 0:
            raise ValueError('Positive ESO bandwidth required')
        self.reset()

    def reset(self):
        self.rate = None
        self.disturbance = np.zeros(2)

    def update(self, measured_rate, nominal_acceleration, dt):
        rate = np.asarray(measured_rate)[:2]
        if self.rate is None:
            self.rate = rate.copy()
            return self.disturbance.copy()
        z = math.exp(-2*math.pi*self.bandwidth_hz*dt)
        predicted = self.rate + dt*(np.asarray(nominal_acceleration)[:2]+self.disturbance)
        innovation = rate-predicted
        self.rate = predicted + (1-z*z)*innovation
        self.disturbance += (1-z)**2/dt*innovation
        self.disturbance = bounded(self.disturbance)
        return self.disturbance.copy()


class FlightDomainController:
    def __init__(self, attitude, kind, model_path=None, config=None):
        if kind not in KINDS:
            raise ValueError(f'Unknown controller family {kind}')
        self.inner = copy.deepcopy(attitude)
        self.kind = kind
        unknown = set(config or {})-set(DEFAULTS)
        if unknown:
            raise ValueError(f'Unknown configuration keys: {unknown}')
        self.config = dict(DEFAULTS, **(config or {}))
        if (self.config['transfer_tau_s'] <= 0 or self.config['bias_limit_rad_s2'] <= 0
                or self.config['indi_gain_scale'] <= 0):
            raise ValueError('Positive transfer time, bias bound and INDI gain required')
        self.observer = FlightObserver(self.inner.p, **{k:self.config[k] for k in
            ('observer_cutoff_hz','transport_delay_s','actuator_step_s','motor_tau_s','motor_limit','voltage_model')})
        self.representation = (LearnedRepresentation.from_json(model_path)
                               if kind in ('composite_linear','composite_learned') else None)
        if (self.representation is not None and
                abs(self.representation.cutoff_hz-self.config['observer_cutoff_hz']) > 1e-12):
            raise ValueError('Training and online regressor filters must have identical cutoff')
        self.basis = (lambda x:np.ones(1)) if kind == 'composite_constant' else (
            self.representation.linear_features if kind == 'composite_linear' else
            self.representation if kind == 'composite_learned' else physical_features)
        self.head = OnlineHead(len(self.basis(np.zeros(FEATURE_DIM))),
            process_noise=self.config['process_noise'], measurement_noise=self.config['measurement_noise'],
            leak_per_s=self.config['leak_per_s'], tracking_gain=self.config['tracking_gain'])
        self.feature_filter = FilterState(self.head.dimension, self.config['observer_cutoff_hz'])
        self.reference_filter = FilterState(2, self.config['observer_cutoff_hz'])
        self.eso = RateESO(self.config['dob_bandwidth_hz'])
        self.thrust = 0.; self.voltage = None; self.reference = None
        self._tracking_roll = 0.; self._tracking_offset = (0., 0.)
        self._previous_allocation = copy.deepcopy(self.inner.last_alloc)
        self._previous_rate_reference = None
        self._active = False
        self._transfer = np.zeros(2)
        self._ring_transfer = np.zeros(2)
        self._bias = np.zeros(2)
        self._diagnostics = {}

    def __getattr__(self, name):
        inner = self.__dict__.get('inner')
        if inner is None: raise AttributeError(name)
        return getattr(inner, name)

    @property
    def diagnostics(self):
        return copy.deepcopy(self._diagnostics)

    def set_context(self, *, thrust=None, voltage=None, dt=None, reference=None):
        if thrust is not None:self.thrust=float(thrust)
        self.voltage=voltage
        if reference is not None:self.reference=tuple(reference)

    def set_previous_allocation(self, allocation):
        self._previous_allocation=copy.deepcopy(allocation)

    def observe(self, q, omega, dt, previous_allocation=None, voltage=None, allow_adaptation=True):
        allocation=self._previous_allocation if previous_allocation is None else previous_allocation
        if voltage is not None:self.voltage=voltage
        diagnostic=self.observer.observe(q,omega,dt,allocation,thrust=self.thrust,voltage=self.voltage)
        rate_reference=np.zeros(2)
        if self.reference is not None:
            error=attitude_error(q,euler_to_quat(*self.reference,self._tracking_roll))
            rate_reference=np.array([self.inner.pid_pitch_angle.kp*(error[0]+self._tracking_offset[0]),
                                     self.inner.pid_yaw_angle.kp*(error[1]+self._tracking_offset[1])])
        derivative=(np.zeros(2) if self._previous_rate_reference is None else
                    (rate_reference-self._previous_rate_reference)/dt)
        reference_derivative=self.reference_filter.update(derivative,dt)
        self._previous_rate_reference=rate_reference.copy()
        rate_error=rate_reference-np.asarray(omega)[:2]
        clipped=max(allocation.u_a,allocation.u_b)>self.config['motor_limit']+1e-12
        freeze=bool(not allow_adaptation or allocation.gimbal_saturated or allocation.thrust_saturated or clipped)
        current_phi=self.basis(diagnostic['current_features'])
        if diagnostic['label_valid']:
            filtered_phi=self.feature_filter.update(self.basis(diagnostic['feature_vector']),dt)
            if self.kind.startswith('composite'):
                self.head.update(filtered_phi,diagnostic['residual_label'],dt,
                    tracking_features=current_phi,rate_error=rate_error if self._active else np.zeros(2),frozen=freeze)
        else:filtered_phi=np.zeros(self.head.dimension)
        eso=self.eso.update(omega,diagnostic['interval_nominal_acceleration'],dt)
        estimate=(eso if self.kind=='dob' else self.head.predict(current_phi)
                  if self.kind.startswith('composite') else np.zeros(2))
        diagnostic.update(predicted_residual=estimate,applied_residual=estimate,
            filtered_regressor=filtered_phi,rate_reference=rate_reference,rate_reference_derivative=reference_derivative,
            tracking_rate_error=rate_error,tracking_active=bool(self._active and self.kind.startswith('composite')),
            adaptation_frozen=freeze,head_updates=self.head.updates)
        self._diagnostics=diagnostic
        return diagnostic

    def _physical_bias(self, diagnostic):
        # Model drift contains CG, ring reaction and gyroscopic terms. Omitting
        # these while removing PID I would discard the trim it was supplying.
        residual_moment=self.observer.inertia @ np.r_[diagnostic['predicted_residual'],0.]
        drift=diagnostic['interval_drift_moment']+residual_moment
        return -drift[:2]/np.array((self.inner.p.Ix,self.inner.p.Iy))

    def _reference_feedforward(self, diagnostic):
        diagonal=np.array((self.inner.p.Ix,self.inner.p.Iy))
        proportional=np.array((self.inner.pid_pitch_rate.kp,self.inner.pid_yaw_rate.kp))*diagnostic['tracking_rate_error']
        full=self.observer.inertia[:2,:2]
        # D*P + D*b becomes I_xy*(P + reference acceleration) - drift_xy.
        # This study inverts the lateral 2x2 tensor. Axial control stays the
        # baseline; configured Ixz/Iyz are zero, not newly identified values.
        return ((full-np.diag(diagonal))@proportional
                + full@diagnostic['rate_reference_derivative'])/diagonal

    def _indi_target(self, diagnostic):
        rings=diagnostic['filtered_estimated_rings']
        thrust=max(diagnostic['filtered_estimated_thrust'],1e-6)
        G=ring_effectiveness(self.inner.p,rings,thrust,diagnostic['filtered_estimated_torque'])
        virtual=self.config['indi_gain_scale']*np.array((self.inner.pid_pitch_rate.kp,
            self.inner.pid_yaw_rate.kp))*diagnostic['tracking_rate_error']
        increment=np.linalg.pinv(G,rcond=1e-6) @ (virtual-diagnostic['measured_acceleration_filtered'][:2])
        diagnostic.update(indi_effectiveness=G,indi_virtual_acceleration=virtual,
                          indi_unbounded_rings=rings+increment)
        return rings+increment

    def update(self,q,omega,pitch_des,yaw_des,T_des,dt,roll_des=0.,roll_hold=True,
               hold_integrators=False,tilt_offset=(0.,0.)):
        self.thrust=float(T_des);self.reference=(float(pitch_des),float(yaw_des))
        self._tracking_roll=float(roll_des);self._tracking_offset=tuple(tilt_offset)
        diagnostic=self.observe(q,omega,dt,allow_adaptation=not hold_integrators)
        if self.kind=='baseline':
            result=self.inner.update(q,omega,pitch_des,yaw_des,T_des,dt,roll_des,
                                     roll_hold,hold_integrators,tilt_offset)
            self.set_previous_allocation(self.inner.last_alloc)
            return result
        first=not self._active
        physical_bias=self._physical_bias(diagnostic)
        reference_feedforward=self._reference_feedforward(diagnostic)
        target_rings=self._indi_target(diagnostic) if self.kind=='actuator_indi' else None
        if first:
            result=self.inner.update(q,omega,pitch_des,yaw_des,T_des,dt,roll_des,
                                     roll_hold,hold_integrators,tilt_offset)
            self._bias=np.array([pid.ki*pid.integral for pid in
                                (self.inner.pid_pitch_rate,self.inner.pid_yaw_rate)])
            # Reference feedforward shares the baseline filter. Include it in
            # transfer tracking so engaging it cannot create a first-step jump.
            self._transfer=self._bias-physical_bias-reference_feedforward
            if target_rings is not None:self._ring_transfer=np.asarray(result)-target_rings
            self._active=True
        else:
            if not hold_integrators:
                decay=math.exp(-dt/self.config['transfer_tau_s'])
                self._transfer*=decay;self._ring_transfer*=decay
            inner=self.inner
            error=attitude_error(q,euler_to_quat(pitch_des,yaw_des,roll_des))
            error=(error[0]+tilt_offset[0],error[1]+tilt_offset[1],error[2]);inner.last_error=error
            rates=(inner.pid_pitch_angle.update(error[0],dt),inner.pid_yaw_angle.update(error[1],dt),
                   inner.pid_roll_angle.update(error[2],dt) if roll_hold else 0.)
            inner.last_rate_des=rates
            requested_bias=physical_bias+reference_feedforward+self._transfer
            allocation_residual=np.asarray(inner.allocation_residual_rad_s2)
            outward=(np.abs(allocation_residual)>1e-9)&((requested_bias-self._bias)*allocation_residual>0.)
            inhibited=outward|bool(hold_integrators)
            bounded_bias=np.clip(requested_bias,-self.config['bias_limit_rad_s2'],self.config['bias_limit_rad_s2'])
            self._bias=np.where(inhibited,self._bias,bounded_bias)
            # Projection and authority holds track the temporary transfer state.
            # It still decays; this is bumpless/back-calculation memory, not I.
            track=inhibited|(np.abs(bounded_bias-requested_bias)>1e-12)
            self._transfer=np.where(track,self._bias-physical_bias-reference_feedforward,self._transfer)
            alpha=[]
            for axis,pid in enumerate((inner.pid_pitch_rate,inner.pid_yaw_rate)):
                err=rates[axis]-omega[axis]
                derivative=(err-pid.prev_err)/dt;pid.prev_err=err
                alpha.append(pid.kp*err+self._bias[axis]+pid.kd*derivative)
            ax=inner.lowpass_x.update(inner.notch_x.update(alpha[0],dt),dt)
            ay=inner.lowpass_y.update(inner.notch_y.update(alpha[1],dt),dt)
            az=inner.lowpass_z.update(inner.pid_roll_rate.update(rates[2]-omega[2],dt,
                freeze=inner.last_alloc.roll_saturated or hold_integrators),dt)
            moment=(inner.p.Ix*ax,inner.p.Iy*ay,inner.p.Iz*az)
            inner.last_alloc=allocate(moment,T_des,inner.p)
            inner.last_integral_inhibited=(True,True)
            inner.last_requested_moment=moment
            if target_rings is not None:
                # Cyclone Eq3 acts in actuator space; do not mislabel a torque
                # residual addition as INDI. No extra command LPF is inserted.
                wanted=target_rings+self._ring_transfer
                rings=np.clip(wanted,inner.p.delta_min,inner.p.delta_max)
                prior=inner.last_alloc
                # The axial motor split uses the NEW ring cosine loss, rather
                # than the unused lateral PID allocation's ring angles.
                lo,hi=roll_limits(prior.T_cmd,inner.p)
                axial_request=moment[2]/max(math.cos(rings[0])*math.cos(rings[1]),1e-6)
                prior.tau_p=float(np.clip(axial_request,lo,hi))
                prior.roll_saturated=bool(axial_request<lo-1e-12 or axial_request>hi+1e-12)
                prior.u_a,prior.u_b,prior.T1,prior.T2=motor_setpoint(prior.T_cmd,prior.tau_p,inner.p)
                achieved=allocated_body_moment(rings,prior.T_cmd,prior.tau_p,inner.p)
                prior.delta_cmd=tuple(rings)
                prior.gimbal_saturated=bool(np.any(np.abs(wanted-rings)>1e-12))
                prior.requested_moment=allocated_body_moment(wanted,prior.T_cmd,prior.tau_p,inner.p)
                prior.achieved_moment=achieved
            result=inner.last_alloc.delta_cmd
            diagnostic.update(bias_inhibited=inhibited,prefilter_acceleration=np.asarray(alpha))
        diagnostic.update(first_active_sample=first,total_bias_acceleration=self._bias.copy(),
            bias_used_in_lateral_command=self.kind!='actuator_indi',
            physical_feedforward_bias=physical_bias,reference_feedforward_acceleration=reference_feedforward,
            transfer_offset=self._transfer.copy(),
            ring_transfer_offset=self._ring_transfer.copy(),
            old_integral_acceleration=np.array([self.inner.pid_pitch_rate.ki*self.inner.pid_pitch_rate.integral,
                                                self.inner.pid_yaw_rate.ki*self.inner.pid_yaw_rate.integral]))
        self._diagnostics=diagnostic
        self.set_previous_allocation(self.inner.last_alloc)
        return result

    def reset(self):
        self.inner.reset();self.observer.reset();self.head.reset();self.feature_filter.reset()
        self.reference_filter.reset();self.eso.reset();self._active=False
        self._previous_rate_reference=None;self._transfer[:]=0.;self._ring_transfer[:]=0.;self._bias[:]=0.
        self._previous_allocation=copy.deepcopy(self.inner.last_alloc);self._diagnostics={}


def make_controller(attitude,kind='baseline',model_path=None,config=None):
    return FlightDomainController(attitude,kind,model_path,config)
