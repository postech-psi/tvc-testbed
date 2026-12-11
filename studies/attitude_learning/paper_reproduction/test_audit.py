"""Independent frame, physical-limit and collocation audit of both paper ports."""
import math

import casadi as ca
import numpy as np
import pandas as pd
import pytest

from . import common
from .linsen import LinsenEKF, cgl, tracking_error
from .spannagl import body_thrust, symbolic_dynamics, thrust_polytope


@pytest.fixture(scope='module')
def archived():
    from .bootstrap import static_context
    context = static_context()
    return context, common.make_spec(context)


def _state():
    x = np.r_[.1, -.2, 1., .2, -.1, .03, .91, .13, -.22, .31, .2, -.3, .1]
    x[6:10] /= np.linalg.norm(x[6:10])
    return x


def test_symbolic_calibrated_nominal_matches_archived_rigid_body(archived):
    """A controller cannot silently swap the two sequential ring rotations."""
    from .bootstrap import base
    context, spec = archived
    x = _state()
    for delta in ([0., 0.], [.09, -.07], [-.1, .06]):
        u = np.r_[delta, spec['mass']*spec['gravity'], .013]
        expected = base.dynamics(0., x, u[2], u[:2], context['p'], u[3])
        actual = np.asarray(common.rigid_rhs(ca.DM(x), ca.DM(u), spec)).ravel()
        np.testing.assert_allclose(actual, expected, rtol=1e-11, atol=1e-11)


def test_pure_paper_axial_cg_assumption_has_identifiable_known_residual(archived):
    from .bootstrap import base
    context, spec = archived
    spec = dict(spec)
    spec.pop('pivot_offset', None)
    p = context['p']; x = _state()
    command = [.07, -.08, spec['mass']*spec['gravity'], .013]
    actual = base.dynamics(0., x, command[2], command[:2], p, command[3])
    nominal = np.asarray(common.rigid_rhs(ca.DM(x), ca.DM(command), spec)).ravel()
    force = command[2]*np.asarray(common.thrust_axis(command)).ravel()
    residual = np.cross([p.dx, p.dy, 0.], force)
    np.testing.assert_allclose(actual[10:13]-nominal[10:13],
                               np.linalg.solve(spec['inertia'], residual), atol=1e-12)


def test_spannagl_and_direct_model_agree_for_zero_axial_torque(archived):
    _, spec = archived
    x = _state()
    command = [.09, -.075, spec['mass']*spec['gravity'], 0.]
    expected = np.asarray(common.rigid_rhs(ca.DM(x), ca.DM(command), spec)).ravel()
    thrust = body_thrust(command)
    np.testing.assert_allclose(thrust, command[2]*np.asarray(common.thrust_axis(command)).ravel(), atol=1e-13)
    actual = np.asarray(symbolic_dynamics(spec)(np.r_[x, thrust], thrust, np.zeros(9))).ravel()
    np.testing.assert_allclose(actual[:13], expected, rtol=1e-11, atol=1e-11)
    np.testing.assert_allclose(actual[13:], 0., atol=1e-13)


def test_linsen_external_moment_is_world_fixed(archived):
    _, spec = archived
    x = _state()
    command = np.array([.04, -.03, spec['mass']*spec['gravity'], 0.])
    moment_world = np.array([.02, -.03, .01])
    z = np.r_[x, 1., 1., np.zeros(3), moment_world]
    expected = np.asarray(common.rigid_rhs(ca.DM(x), ca.DM(command), spec,
        moment=common.rotation(x[6:10]).T@ca.DM(moment_world))).ravel()
    actual = np.asarray(LinsenEKF(spec).f(z, command)).ravel()
    np.testing.assert_allclose(actual[:13], expected, atol=1e-12)


def test_cgl_differentiates_and_integrates_all_representable_polynomials():
    nodes, derivative, weights = cgl(6)
    assert np.all(np.diff(nodes) > 0.)
    assert np.all(weights > 0.)
    for power in range(7):
        expected = power*nodes**max(0, power-1) if power else np.zeros_like(nodes)
        np.testing.assert_allclose(derivative@nodes**power, expected, atol=3e-12)
        assert weights@nodes**power == pytest.approx(1/(power+1), abs=3e-12)


def test_linsen_tilt_cost_is_quaternion_sign_invariant_and_heading_independent():
    tilt = .23
    reference = np.r_[np.zeros(6), 1., np.zeros(6)]
    values = []
    for heading in (0., .8, -1.9):
        # World yaw times a body-x tilt; both are quaternion rotations.
        c, s = math.cos(heading/2), math.sin(heading/2)
        ct, st = math.cos(tilt/2), math.sin(tilt/2)
        q = np.array([c*ct, c*st, s*st, s*ct])
        for sign in (1., -1.):
            x = reference.copy(); x[6:10] = sign*q
            error = np.asarray(tracking_error(ca.DM(x), ca.DM(reference))).ravel()
            values.append(float(error[6:8]@error[6:8]))
    np.testing.assert_allclose(values, .25*math.sin(tilt)**2, atol=1e-14)


def test_spannagl_polytope_vertices_respect_true_motor_and_ring_geometry(archived):
    _, spec = archived
    a, b = thrust_polytope(spec)
    axial = float(b[4])
    inner = min(abs(spec['gimbal_min'][0]), spec['gimbal_max'][0])
    outer = min(abs(spec['gimbal_min'][1]), spec['gimbal_max'][1])
    for sx in (-1., 1.):
        for sy in (-1., 1.):
            force = np.array([sx*math.tan(inner)*axial, sy*math.tan(outer)*axial, axial])
            assert np.max(a@force-b) < 1e-12
            assert np.linalg.norm(force) <= spec['thrust_max']+1e-12
            required_inner = math.asin(force[0]/np.linalg.norm(force))
            required_outer = math.atan2(-force[1], force[2])
            assert spec['gimbal_min'][0]-1e-12 <= required_inner <= spec['gimbal_max'][0]+1e-12
            assert spec['gimbal_min'][1]-1e-12 <= required_outer <= spec['gimbal_max'][1]+1e-12


def test_pid_adapter_must_preserve_quaternion_heading(archived):
    from tvc_control.control.mathx import euler_to_quat, quat_to_euler, quat_to_rotmat
    q = euler_to_quat(.14, -.11, 1.2)
    angles = quat_to_euler(q)
    reconstructed = euler_to_quat(*angles)
    np.testing.assert_allclose(np.asarray(quat_to_rotmat(q))[:, 2],
                               np.asarray(quat_to_rotmat(reconstructed))[:, 2], atol=1e-13)
    dropped_heading = euler_to_quat(angles[0], angles[1], 0.)
    assert np.linalg.norm(np.asarray(quat_to_rotmat(q))[:, 2]-
                          np.asarray(quat_to_rotmat(dropped_heading))[:, 2]) > .1


def test_failure_cannot_benefit_from_shorter_scoring_window():
    from .runner import score
    def trace(times):
        n = len(times)
        values = {key: np.zeros(n) for key in ('xy_error_m', 'height_error_m',
            'tilt_deg', 'speed_mps', 'sat_gimbal', 'sat_thrust', 'solver_failures',
            'solves', 'update_ms', 'deadline_miss', 'command_step_deg')}
        return pd.DataFrame(dict(t_s=times, clearance_m=np.ones(n), **values))
    complete = score(trace([0., 1., 2., 3.]), 3., 'window_end')
    crash = score(trace([0., .2]), 3., 'ground_proxy_domain')
    assert complete['objective'] == 0.
    assert crash['objective'] > 100.
    assert crash['planned_s'] == complete['planned_s'] == 3.
    assert crash['tilt_rms_deg'] > 40.


def test_development_prepare_cannot_read_u139_response(monkeypatch):
    from . import runner
    def forbidden(*args, **kwargs):
        raise AssertionError('U139 response must not be loaded by development')
    monkeypatch.setattr(runner, 'validation_context', forbidden)
    monkeypatch.setattr(runner.api, 'load_run', forbidden)
    case = runner.prepare_case(runner.DEV[0])
    assert case['prefix_t'][-1] < case['origin']
    np.testing.assert_allclose(case['x'][:6], [0., 0., .8, 0., 0., 0.])
    assert {job['run'] for job in runner.DEV}.isdisjoint({job['run'] for job in runner.TEST})


def test_post_origin_measurements_do_not_change_a_forecast(monkeypatch):
    from . import runner
    job = dict(runner.DEV[0], duration=.04)
    method = dict(id='audit_pid', kind='pid')
    reference, _ = runner.run_case(job, method, runner.MODELS[0])
    context = runner.development_context()
    poisoned = dict(context, x=context['x'].copy(), d=context['d'].copy())
    a = int(np.argmin(np.abs(poisoned['d'].arm_s.to_numpy()-job['origin'])))
    poisoned['x'][a+1:] = np.nan
    for name in ('thrust_N', 'motor_a', 'motor_b', 'gimbal_inner_deg',
                 'gimbal_outer_deg', 'battery_V', 'throttle'):
        poisoned['d'].loc[poisoned['d'].index[a+1:], name] = np.nan
    monkeypatch.setattr(runner, 'TRAINING', poisoned)
    candidate, _ = runner.run_case(job, method, runner.MODELS[0])
    columns = [name for name in reference if name not in ('update_ms', 'deadline_miss')]
    # Iterative motor-map inversion can differ at roundoff after its cache is
    # warmed; that is unrelated to the deliberately corrupted future records.
    pd.testing.assert_frame_equal(reference[columns], candidate[columns],
                                  check_exact=False, atol=1e-11, rtol=0.)


def test_loaded_production_modules_belong_to_archived_snapshot(archived):
    import sys
    from pathlib import Path
    from .bootstrap import FROZEN
    loaded = [module for name, module in sys.modules.items()
              if name.startswith('tvc_control.') and getattr(module, '__file__', None)]
    assert loaded
    assert all(Path(module.__file__).resolve().is_relative_to(FROZEN) for module in loaded)


def test_prefix_warmup_synchronizes_origin_without_erasing_estimated_offsets():
    from . import runner
    case = runner.prepare_case(runner.DEV[0])
    for kind in ('linsen', 'spannagl'):
        controller = runner.factory(dict(kind=kind), case['spec'])
        runner.warm(controller, case)
        if kind == 'linsen':
            np.testing.assert_allclose(controller.previous, case['previous'], atol=1e-12)
            np.testing.assert_allclose(controller.observer.z[:13], case['x'], atol=1e-12)
            assert controller.observer.updates > 200
        else:
            np.testing.assert_allclose(controller.filter.mean[:13], case['x'], atol=1e-12)
            assert abs(np.dot(controller.last['q'], case['x'][6:10])) > 1-1e-10
            assert controller.last['thrust'] == pytest.approx(case['previous'][2], abs=1e-12)
            assert np.linalg.norm(controller.filter.mean[16:]) > 1e-5


def test_common_first_move_and_linsen_first_controlled_slew_bound():
    from . import runner
    job = dict(runner.DEV[0], duration=.02)
    traces = {}
    for kind in ('pid', 'linsen', 'spannagl'):
        traces[kind] = runner.run_case(job, dict(id='audit_'+kind, kind=kind), runner.MODELS[0])[0]
    columns = ['inner_deg', 'outer_deg', 'thrust_N', 'tau_Nm', 'motor_a', 'motor_b']
    for kind in ('linsen', 'spannagl'):
        np.testing.assert_allclose(traces[kind].iloc[0][columns].to_numpy(float),
                                   traces['pid'].iloc[0][columns].to_numpy(float), atol=1e-10)
    rings = traces['linsen'][['inner_deg', 'outer_deg']].to_numpy()
    limits = np.degrees(runner.prepare_case(job)['spec']['gimbal_rate'])*.01
    assert np.all(np.abs(rings[1]-rings[0]) <= limits+1e-3)
