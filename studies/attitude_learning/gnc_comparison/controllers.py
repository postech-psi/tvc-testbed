"""Published tracking structures adapted to the two coaxial motors and rings."""

import math

import casadi as ca
import numpy as np

from tvc_control.config import load_flight_profile
from tvc_control.control.allocation import Allocation, allocate, allocate_ring_target
from tvc_control.control.controller import TvcController
from tvc_control.control.flight import FlightController, Pilot
from tvc_control.control.mathx import quat_to_euler, quat_to_rotmat, thrust_axis
from tvc_control.control.position import NavigationSample, PositionHoldSettings
from tvc_control.control.sequence import AltitudeHoldSettings, FLY
from studies.attitude_learning.paper_reproduction.linsen import LinsenController
from studies.attitude_learning.paper_reproduction.spannagl import SpannaglMPC
from studies.attitude_learning.sequential_campaign.vertical_ff import AltitudeFeedforward

UP = np.array([0., 0., 1.])


def unit_limit(vector, limit):
    return vector * min(1., limit / max(np.linalg.norm(vector), 1e-12))


def force_to_rings(force):
    """Inverse of this vehicle's sequential inner/outer ring geometry."""
    x, y, z = force
    return np.array([math.atan2(x, math.hypot(y, z)), math.atan2(-y, z)])


def world_direction_angles(axis, heading):
    """ZYX tilt from a world direction with an independently selected heading."""
    c, s = math.cos(heading), math.sin(heading)
    x, y, z = axis
    return math.asin(np.clip(s*x-c*y, -1., 1.)), math.atan2(c*x+s*y, z)


def physical(allocation):
    return np.r_[allocation.delta_cmd, allocation.T_cmd, allocation.tau_p]


class Cascaded:
    """Exercise the vehicle's flight callback in synthetic airborne HOLD."""

    def __init__(self, params, gains, flight, initial_command, denton=None, feedforward=False):
        self.vehicle = params
        self.flight = law = FlightController(
            params, gains, load_flight_profile(flight, vertical='stick'),
            position_hold_settings=PositionHoldSettings(**flight['navigation']),
            altitude_hold_settings=AltitudeHoldSettings(**flight['altitude_hold']),
            **flight['control'])
        self.pilot = Pilot(throttle=.53)
        # Every benchmark starts airborne with valid GPS and a frozen relative
        # height reference. Set that initial phase once, then use the flight callback.
        law.sequence.phase = FLY
        law.sequence.ground_reference_valid = True
        law.sequence._ground_reset_counter = 0
        law._commanded_n = float(initial_command[2])
        law._altitude_throttle = self.pilot.throttle
        law._altitude_enabled = True
        law.position_hold.enabled = True
        if denton is not None:
            law.controller.attitude = denton
        self.feedforward = feedforward
        if feedforward:
            law.controller.altitude = AltitudeFeedforward(law.controller.altitude)

    def step(self, state, previous, goal, dt):
        law = self.flight
        t = state.stamp_s
        xy, vxy = np.asarray(state.pos_i[:2]), np.asarray(state.vel_i[:2])
        if self.feedforward:
            nav = law.position_hold.settings
            # Add v_ff before the position-to-velocity limit and a_ff before
            # the tilt/slew limits. The same PI and anti-windup handle both.
            xy = xy - goal['velocity'][:2] * (nav.kd_pos/nav.kp_pos)
            vxy = vxy - goal['acceleration'][:2] / (nav.kd_pos*self.vehicle.g)
            law.controller.altitude.reference_velocity = goal['velocity'][2]
            law.controller.altitude.reference_acceleration = goal['acceleration'][2]
        sample = NavigationSample(t, t, *xy, *vxy, True, True, True, .2)
        law.position_hold.reference_xy = tuple(goal['position'][:2])
        law._altitude_target = float(goal['position'][2])
        command, _ = law.step(state, dt, engaged=True, pilot=self.pilot, navigation=sample)
        return np.r_[command.gimbal_inner_rad, command.gimbal_outer_rad,
                     command.thrust_n, command.tau_p_nm]


class DentonAttitude:
    """Fig. 16, decimated angle P, lateral rate PID, axial rate PI.

    The original faster inner loop is moved to the available 100 Hz samples.
    The fixed rate-to-ring gain is calibrated at our hover thrust.
    """

    def __init__(self, params, gains, config):
        self.vehicle = params
        self.gains = gains
        self.config = config
        self.reset()

    def reset(self):
        self.elapsed = math.inf
        self.target = np.zeros(3)
        self.integral = np.zeros(3)
        self.filtered_derivative = np.zeros(3)
        self.rate = None
        self.effort = np.zeros(3)
        self.last_error = (0., 0., 0.)
        self.last_alloc = Allocation()

    def update(self, q, omega, pitch, yaw, thrust, dt, roll_des=0., roll_hold=False,
               hold_integrators=False, tilt_offset=(0., 0.)):
        g = self.gains
        w = np.asarray(omega)
        actual_x, actual_y, heading = quat_to_euler(q)
        ex, ey = pitch-actual_x, yaw-actual_y
        c, s = math.cos(heading), math.sin(heading)
        error_xy = np.array([c*ex+s*ey, -s*ex+c*ey])+tilt_offset
        heading_error = math.remainder(roll_des-heading, 2.*math.pi)
        self.last_error = (*error_xy, heading_error)
        self.elapsed += dt
        if self.elapsed + 1e-10 >= self.config['angle_period_s']:
            self.target[:2] = g.kp_angle * error_xy
            self.target[2] = g.kp_angle_roll*heading_error if roll_hold else 0.
            self.elapsed = 0.
        alpha = -math.expm1(-2.*math.pi*g.command_lowpass_hz*dt)
        if self.rate is not None:
            self.filtered_derivative += alpha*((w-self.rate)/dt-self.filtered_derivative)
        self.rate = w
        err = self.target-w
        ki = np.array([g.ki_rate, g.ki_rate, g.ki_rate_roll])
        trial = (self.integral if hold_integrators else
                 np.clip(self.integral + dt*ki*err, -g.i_accel_limit, g.i_accel_limit))
        demand = np.array([g.kp_rate, g.kp_rate, g.kp_rate_roll])*err + trial
        demand[:2] -= self.config['rate_derivative']*self.filtered_derivative[:2]
        self.effort += alpha*(demand-self.effort)
        m = self.vehicle
        rings = -np.array([m.Iy*self.effort[1], m.Ix*self.effort[0]])/(m.L*m.m*m.g)
        action = self.last_alloc = allocate_ring_target(rings, m.Iz*self.effort[2], thrust, m)
        saturated = np.r_[np.abs(action.delta_cmd-rings)[::-1] > 1e-9, action.roll_saturated]
        self.integral = np.where(saturated & (trial*demand > 0.), self.integral, trial)
        return action.delta_cmd


class ERocket:
    """Santos E-Rocket Eqs. 9–18 with world z up and the vehicle allocator."""

    def __init__(self, params, spec, config):
        self.vehicle = params
        self.spec = spec
        self.config = config
        self.inertia = np.asarray(spec['inertia'])
        self.position_i = np.zeros(3)
        self.attitude_i = np.zeros(3)

    def step(self, state, previous, goal, dt):
        c = self.config
        ep = goal['position'] - state.pos_i
        ev = goal['velocity'] - state.vel_i
        self.position_i = np.clip(self.position_i + dt*ep, -2., 2.)
        acceleration = (np.asarray(c['kp'])*ep + np.asarray(c['kd'])*ev +
                        np.asarray(c['ki'])*self.position_i + goal['acceleration'])
        acceleration[:2] = unit_limit(acceleration[:2], self.vehicle.g*math.tan(math.radians(8.)))
        virtual = acceleration + self.vehicle.g*UP
        roll, pitch, heading = quat_to_euler(state.quat)
        desired = world_direction_angles(virtual/np.linalg.norm(virtual), 0.)
        ea = np.r_[np.asarray(desired) - [roll, pitch], -heading]
        self.attitude_i = np.clip(self.attitude_i + dt*ea, -.4, .4)
        moment = self.inertia @ (np.asarray(c['attitude_p'])*ea -
                    np.asarray(c['attitude_d'])*state.omega_b +
                    np.asarray(c['attitude_i'])*self.attitude_i)
        thrust = min(self.spec['thrust_max'], self.vehicle.m*np.linalg.norm(virtual))
        return physical(allocate(moment, thrust, self.vehicle))


class Chen:
    """Chen Eqs. 20–36, force PD, exact ring inversion, body-rate damping."""

    def __init__(self, params, spec, config):
        self.vehicle = params
        self.spec = spec
        self.config = config
        self.inertia = np.asarray(spec['inertia'])
        self.trim = force_to_rings(np.array([-params.dx, -params.dy, params.L]))
        self.height_error_i = 0.

    def step(self, state, previous, goal, dt):
        c = self.config
        rotation = np.asarray(quat_to_rotmat(state.quat))
        w = np.asarray(state.omega_b)
        roll, pitch, heading = quat_to_euler(state.quat)
        # Differentiate ZYX angles for the explicit damping and axial PD terms.
        coupled = math.sin(roll)*w[1] + math.cos(roll)*w[2]
        euler_rate = np.array([w[0]+math.tan(pitch)*coupled,
                               math.cos(roll)*w[1]-math.sin(roll)*w[2],
                               coupled/math.cos(pitch)])
        # In inertial coordinates there is no rotating-frame velocity term.
        ep, ev = goal['position']-state.pos_i, goal['velocity']-state.vel_i
        virtual_accel = c['kp']*ep+c['kd']*ev
        if 'vertical_gains' in c:
            kp_z, kd_z, ki_z = c['vertical_gains']
            self.height_error_i = float(np.clip(self.height_error_i+dt*ep[2], -1., 1.))
            virtual_accel[2] = kp_z*ep[2]+kd_z*ev[2]+ki_z*self.height_error_i
        acceleration = goal['acceleration'] + self.vehicle.g*UP + virtual_accel
        force = self.vehicle.m*(rotation.T @ acceleration)
        rings = force_to_rings(force)
        # Our positive angles produce negative y/x moment, respectively.
        rings += c['ring_damping_s']*euler_rate[[1, 0]]
        if c.get('attitude_stiffness', 0.):
            desired = world_direction_angles(acceleration/np.linalg.norm(acceleration), heading)
            reference = np.asarray(desired)-self.trim[::-1]
            rings += c['attitude_stiffness']*(np.array([roll, pitch])-reference)[::-1]
        yaw_moment = (np.cross(w, self.inertia @ w)[2] -
                      self.vehicle.Iz*(c['yaw_p']*heading + c['yaw_d']*euler_rate[2]))
        # The calibrated pivot has a lateral offset, whose force also contributes axial moment.
        angles = np.clip(rings, self.vehicle.delta_min, self.vehicle.delta_max)
        direction = np.asarray(thrust_axis(tuple(angles)))
        thrust = float(np.clip(force[2]/direction[2], self.vehicle.T_min, self.spec['thrust_max']))
        fx, fy = thrust*direction[:2]
        yaw_moment -= self.vehicle.dx*fy-self.vehicle.dy*fx
        return physical(allocate_ring_target(rings, yaw_moment, thrust, self.vehicle))


def skew(x):
    return ca.vertcat(ca.horzcat(0, -x[2], x[1]), ca.horzcat(x[2], 0, -x[0]),
                      ca.horzcat(-x[1], x[0], 0))


def backstepping(gravity, config):
    """QuadRocket Eqs. 20–63. Differentiate the command with its model dynamics.

    Derivatives and disturbance sensitivities are evaluated analytically using AD.
    The three disturbance states replace the unknown disturbance at each order.
    """
    c = config
    z = ca.SX.sym('backstepping_state', 18)
    z1, z2, axis, b1, b2, a = (z[k:k+3] for k in range(0, 18, 3))
    jerk, snap, omega, b3 = (ca.SX.sym(name, 3) for name in ('jerk', 'snap', 'omega', 'b3'))
    kp, kv = np.asarray(c['kp']), np.asarray(c['kv'])
    kpos, kvel = ca.diag(1.+kp*kv), ca.diag(kp+kv)
    feedback = ca.DM(gravity*UP)
    gain1, gain2, gain3 = c['adaptation']
    error = z2 + ca.DM(kp)*z1
    f = a + feedback - kpos@z1 - kvel@z2 - b1
    norm = ca.sqrt(ca.dot(f, f) + 1e-12)
    desired = f/norm
    project = ca.SX.eye(3)-axis@axis.T
    axial = ca.dot(f, axis)
    reduced_error = ca.cross(desired, axis)
    b1dot = gain1*error
    acceleration_error = axial*axis-feedback-a
    fdot = jerk-kpos@z2-kvel@(acceleration_error+b2)-b1dot
    desired_rate = ca.cross(desired, fdot)/norm
    coupling = -project@skew(desired)@kvel/norm
    b2dot = -c['h_r']*gain2*coupling.T@reduced_error
    omega_command = (-c['k_r_over_h_r']*reduced_error -
                     norm/c['h_r']*ca.cross(axis, error)+project@desired_rate)
    augmented = ca.vertcat(z, jerk)
    augmented_dot = ca.vertcat(z2, acceleration_error+b3, ca.cross(omega, axis),
                               b1dot, b2dot, jerk, snap)
    omega_command_dot = ca.jtimes(omega_command, augmented, augmented_dot)
    sensitivity = ca.jacobian(omega_command_dot, b3)
    rate_error = project@omega-omega_command
    alpha = (project@omega_command_dot-c['k_omega_over_h_omega']*rate_error -
             c['h_r_over_h_omega']*reduced_error)
    b3dot = -c['h_r']/c['h_r_over_h_omega']*gain3*sensitivity.T@rate_error
    return ca.Function('quadrocket_backstepping', [z, jerk, snap, omega, b3],
                       [axial, alpha, ca.vertcat(b1dot, b2dot, b3dot)])


class QuadRocket:
    """Reduced attitude and adaptive virtual force, with our servo position loop."""

    def __init__(self, params, spec, config):
        self.vehicle = params
        self.spec = spec
        self.config = config
        self.inertia = np.asarray(spec['inertia'])
        self.shift = np.mean(np.diag(self.inertia)[:2])/(params.m*params.L)
        self.law = backstepping(params.g, config)
        self.bias = np.zeros(9)
        self.rings = None

    def step(self, state, previous, goal, dt):
        c = self.config
        rotation = np.asarray(quat_to_rotmat(state.quat))
        axis = rotation[:, 2]
        w = np.asarray(state.omega_b)
        omega = rotation @ w
        axis_rate = np.cross(omega, axis)
        # Recenter the reference by the same static shift, so all scores use the CG goal.
        z1 = state.pos_i + self.shift*(axis-UP) - goal['position']
        z2 = state.vel_i + self.shift*axis_rate - goal['velocity']
        axial, alpha, bias_rate = self.law(np.r_[z1, z2, axis, self.bias[:6], goal['acceleration']],
                                          goal['jerk'], goal['snap'], omega, self.bias[6:])
        alpha = np.asarray(alpha).ravel()
        # Map the reduced angular acceleration through our full inertia and axial damping.
        body_alpha = rotation.T@(alpha + w[2]*axis_rate)
        body_alpha[2] = -c['axial_damping']*w[2]
        moment = self.inertia@body_alpha + np.cross(w, self.inertia@w)
        thrust = self.vehicle.m*(float(axial) + self.shift*np.dot(w[:2], w[:2]))
        thrust = float(np.clip(thrust, self.vehicle.T_min, self.spec['thrust_max']))
        alloc = allocate(moment, thrust, self.vehicle)
        if not alloc.gimbal_saturated and thrust < self.spec['thrust_max']-1e-6:
            self.bias = np.clip(self.bias+dt*np.asarray(bias_rate).ravel(), -1.5, 1.5)
        if self.rings is None:
            self.rings = previous[:2].copy()
        # An active quadrotor's inertial rate loop is unavailable on a two-servo gimbal.
        # Use the dynamic-surface filter on its direction, dispatched as bounded ring targets.
        blend = -math.expm1(-dt/c['surface_tau_s'])
        self.rings += blend*(np.asarray(alloc.delta_cmd)-self.rings)
        return np.r_[self.rings, alloc.T_cmd, alloc.tau_p]


class Predictive:
    """Paper NMPC with causal past-command observations and explicit cadence."""

    def __init__(self, name, params, gains, spec, config, state, previous):
        self.direct = name == 'Linsen'
        self.spec = spec
        self.model = (LinsenController(spec, config) if self.direct else SpannaglMPC(spec, config))
        self.period = self.model.period if self.direct else self.model.dt
        self.model.reset(state, previous)
        self.last_state = state
        self.output = previous.copy() if self.direct else self.model.last
        self.inner = None if self.direct else TvcController(params, gains).attitude
        self.elapsed = self.period - spec['control_dt']
        self.solver_call = False
        self.solves = self.failures = 0
        self.runtime_ms = 0.

    def step(self, state, previous, goal, dt, sample):
        x = np.r_[state.pos_i, state.vel_i, state.quat, state.omega_b]
        self.model.observe(self.last_state, x, previous, dt)
        self.last_state = x
        self.elapsed += dt
        self.solver_call = self.elapsed >= self.period-1e-9
        if self.solver_call:
            def reference(t):
                desired = sample(t)
                return np.r_[desired['position'], desired['velocity'], 1., np.zeros(6)]
            ref = (np.column_stack([reference(state.stamp_s+s*self.model.horizon)
                                    for s in self.model.nodes]) if self.direct
                   else reference(state.stamp_s))
            if self.direct:
                self.model.set_previous(previous)
            self.output = self.model.command(x, ref, self.elapsed)
            d = self.model.diagnostics
            self.solves = d.get('solves', d.get('total_solves', 0))
            self.failures = d.get('failures', d.get('solver_failures', 0))
            self.runtime_ms = d.get('runtime_ms', d.get('solve_ms', 0.))
            self.elapsed = 0.
        if self.direct:
            return self.output.copy()
        roll, pitch, heading = quat_to_euler(tuple(self.output['q']))
        self.inner.update(state.quat, state.omega_b, roll, pitch,
                          min(self.output['thrust'], self.spec['thrust_max']), dt,
                          roll_des=heading, roll_hold=False)
        return physical(self.inner.last_alloc)
