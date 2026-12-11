"""Reference sampling for common tasks and both original optimal planners."""

import numpy as np
from numpy.polynomial import Polynomial
from scipy.interpolate import BarycentricInterpolator

from studies.attitude_learning.paper_reproduction.linsen import LinsenGuidance
from studies.attitude_learning.paper_reproduction.spannagl import solve_guidance


_SMOOTH = Polynomial([0., 0., 0., 0., 0., 126., -420., 540., -315., 70.])
_DERIVATIVES = tuple(_SMOOTH.deriv(n) for n in range(1, 5))
_KINEMATICS = ('velocity', 'acceleration', 'jerk', 'snap')


class CommonReference:
    """A ninth-order rest-to-rest polynomial with four continuous derivatives."""

    def __init__(self, task):
        self.start = np.asarray(task['start'], dtype=float)
        self.goal = np.asarray(task['goal'], dtype=float)
        self.span = self.goal-self.start
        self.lead = task['lead_s']
        self.move = task['move_s']
        self.duration = self.lead + self.move + task['settle_s']

    def __call__(self, t):
        s = float(np.clip((t-self.lead)/self.move, 0., 1.))
        result = {'position': self.start+self.span*_SMOOTH(s)}
        for index, (name, derivative) in enumerate(zip(_KINEMATICS, _DERIVATIVES), 1):
            result[name] = self.span*derivative(s)/self.move**index
        return result


def native_plan(name, task, spec, config):
    speed, time_max = config['speed_mps'], config['max_time_s']
    if name == 'Linsen':
        output = LinsenGuidance(spec, {'speed': speed, 'max_time': time_max}).plan(
            np.r_[task['start'], np.zeros(3)], task['goal'])
        return dict(name=name, success=output['success'], status=output['status'],
                    residual=output['constraint_violation'], solve_ms=output['runtime_ms'],
                    time=output['time_s'].tolist(), state=output['state'].T.tolist(),
                    control=output['control'].T.tolist())
    output = solve_guidance(spec, task['start'], np.zeros(3), task['goal'],
                            phase='descent' if task['goal'][2] < task['start'][2] else 'transfer',
                            config={'speed_max': speed, 'max_time': time_max,
                                    'velocity_tolerance': 0.005, 'position_tolerance': 0.015,
                                    'slack_weight': config['spannagl_slack_weight']})
    return dict(name=name, success=output['success'], status=output['status'],
                residual=output['constraint_violation'], solve_ms=output['solve_ms'],
                time=np.linspace(0., output['duration'], len(output['position'])).tolist(),
                state=np.column_stack([output['position'], output['velocity']]).tolist(),
                control=output['thrust'].tolist())


class PlannedReference:
    """Sample CGL segment polynomials or the Euler planner's linear output."""

    def __init__(self, task, plan):
        if not plan['success']:
            raise ValueError(f"{plan['name']} guidance failed: {plan['status']}")
        self.lead = task['lead_s']
        self.time = np.asarray(plan['time'])
        self.state = np.asarray(plan['state'])
        self.duration = self.lead + self.time[-1] + task['settle_s']
        self.polynomials = None
        if plan['name'] == 'Linsen':
            self.polynomials = [BarycentricInterpolator(self.time[s], self.state[s], axis=0)
                                for s in (slice(0, 8), slice(7, 15))]

    def __call__(self, t):
        elapsed = t - self.lead
        zero = np.zeros(3)
        if elapsed <= 0.:
            return dict(position=self.state[0, :3], velocity=zero, acceleration=zero,
                        jerk=zero, snap=zero)
        if elapsed >= self.time[-1]:
            return dict(position=self.state[-1, :3], velocity=zero, acceleration=zero,
                        jerk=zero, snap=zero)
        if self.polynomials:
            poly = self.polynomials[int(elapsed > self.time[7])]
            state = poly(elapsed)
            accel = poly.derivative(elapsed)[3:]
        else:
            index = np.searchsorted(self.time, elapsed)-1
            interval = self.time[index+1]-self.time[index]
            fraction = (elapsed-self.time[index])/interval
            difference = self.state[index+1]-self.state[index]
            state = self.state[index]+fraction*difference
            accel = difference[3:]/interval
        return dict(position=state[:3], velocity=state[3:], acceleration=accel,
                    jerk=zero, snap=zero)
