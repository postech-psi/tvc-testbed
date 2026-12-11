"""GPS target capture, manual takeover and the unchanged pilot-throttle path, without ROS."""
import math
from dataclasses import replace
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/tvc_control'))
from tvc_control.config import load_flight, load_gains, load_vehicle_params
from tvc_control.control.flight import FlightController, Pilot
from tvc_control.control.position import NavigationSample, PositionHold, PositionHoldSettings
from tvc_control.control.sequence import FlightProfile, OFF
from tvc_control.control.types import EstimatedState


def sample(t, **changes):
    return replace(NavigationSample(t, t, 3.0, -2.0, 0.0, 0.0, True, True, True, 0.4), **changes)


def update(hold, t, *, armed=False, controlling=False, **changes):
    return hold.update(sample(t, **changes), t, armed, controlling, dt=0.1)


def ready(hold=None):
    hold = hold or PositionHold()
    update(hold, 10.0)
    assert hold.ready
    return hold


def active():
    hold = ready()
    assert hold.request(True)[0]
    update(hold, 10.1, armed=True, controlling=True)
    assert hold.active
    return hold


@pytest.mark.parametrize('armed', [False, True])
def test_first_usable_sample_is_ready_without_a_stationary_or_disarmed_baseline(armed):
    hold = PositionHold()
    update(hold, 2.0, armed=armed, x=40.0, y=15.0, vx=1.0, vy=-0.5)
    assert hold.ready and hold.reference_xy is None
    assert hold.status()['state'] == 'ready'
    assert not hold.enabled
    assert hold.request(True, now_s=2.0)[0]
    assert hold.reference_xy == (40.0, 15.0)
    assert not hold.active


@pytest.mark.parametrize('frozen', ['gps_stamp_s', 'stamp_s'])
def test_repeated_source_sample_remains_usable_only_until_its_source_age_limit(frozen):
    hold = PositionHold()
    for k in range(6):
        update(hold, k / 10, **{frozen: 0.0})
        assert hold.ready
    update(hold, 0.51, **{frozen: 0.0})
    assert not hold.ready
    assert not hold.request(True)[0]


@pytest.mark.parametrize('gap_kind', ['receive', 'local', 'gps'])
def test_navigation_gap_blocks_selection_until_a_current_continuous_sample(gap_kind):
    hold = PositionHold(PositionHoldSettings(max_sample_gap_s=0.2,
                                             max_sample_age_s=1.0, max_gps_age_s=1.0,
                                             max_future_s=1.0))
    for k in range(10):
        update(hold, k / 10)
    now, nav, gps = 1.0, 1.0, 1.0
    if gap_kind == 'receive':
        now = 1.3
    elif gap_kind == 'local':
        nav = 1.3
    else:
        gps = 1.3
    hold.update(sample(nav, gps_stamp_s=gps), now, False, False)
    assert not hold.ready
    assert not hold.valid
    assert not hold.request(True)[0]
    update(hold, 1.4)
    update(hold, 1.5)
    assert hold.ready and not hold.enabled
    assert hold.request(True)[0]


@pytest.mark.parametrize('change', [dict(gps_valid=False), dict(position_valid=False),
                                   dict(heading_valid=False), dict(horizontal_accuracy_m=2.0),
                                   dict(x=float('nan')), dict(stamp_s=1.0),
                                   dict(gps_stamp_s=1.0)])
def test_immediate_readiness_does_not_allow_invalid_or_stale_navigation(change):
    hold = PositionHold()
    hold.update(sample(2.0, **change), 2.0, False, False)
    assert not hold.ready and not hold.request(True, now_s=2.0)[0]
    assert hold.reference_xy is None and not hold.active


@pytest.mark.parametrize('change', [dict(gps_valid=False), dict(position_valid=False),
                                   dict(heading_valid=False), dict(horizontal_accuracy_m=2.0),
                                   dict(horizontal_accuracy_m=-1.0), dict(x=float('nan')),
                                   dict(vx=float('inf'))])
def test_invalid_navigation_pauses_then_resumes_same_selected_target(change):
    hold = active()
    anchor = hold.reference_xy
    assert update(hold, 10.2, armed=True, controlling=True, **change) is None
    assert hold.enabled and not hold.active and not hold.valid
    assert hold.status()['state'] == 'suspended'
    for k in range(103, 108):
        assert update(hold, k / 10, armed=True, controlling=True) is None
    assert update(hold, 10.8, armed=True, controlling=True) is not None
    assert hold.ready and hold.enabled and hold.active
    assert hold.reference_xy == anchor


@pytest.mark.parametrize('source', ['stamp_s', 'gps_stamp_s'])
def test_stale_samples_pause_hold_without_using_old_measurements(source):
    hold = active()
    for t in (10.2, 10.3, 10.4, 10.5, 10.6, 10.7):
        update(hold, t, armed=True, controlling=True, **{source: 10.1})
    assert hold.enabled and not hold.active and not hold.valid
    assert 'stale' in hold.reason


def test_future_source_clock_is_rejected():
    hold = active()
    hold.update(sample(10.3), 10.2, True, True)
    assert hold.enabled and not hold.active
    assert 'clocks' in hold.reason


@pytest.mark.parametrize('change', [dict(xy_reset_counter=1), dict(heading_reset_counter=1)])
def test_estimator_reset_cancels_target_and_requires_a_new_explicit_on(change):
    hold = active()
    update(hold, 10.2, armed=True, controlling=True, **change)
    assert hold.reference_xy is None and not hold.enabled
    assert not hold.ready and not hold.request(True)[0]
    for k in range(103, 106):
        update(hold, k / 10, armed=True, controlling=True, **change)
    assert hold.ready and not hold.enabled
    assert hold.reference_xy is None and not hold.active
    assert hold.request(True)[0]


def test_velocity_only_reset_pauses_feedback_then_resumes_the_same_target_and_bias():
    hold = active()
    anchor = hold.reference_xy
    hold.integral_xy = (.01, -.02)
    assert update(hold, 10.2, armed=True, controlling=True, vxy_reset_counter=1) is None
    assert hold.enabled and not hold.active and hold.reference_xy == anchor
    assert hold.integral_xy == (.01, -.02)
    for k in range(103, 108):
        assert hold.update(sample(k / 10, vxy_reset_counter=1), k / 10, True, True,
                           integrator_enabled=False) is None
    result = hold.update(sample(10.8, vxy_reset_counter=1), 10.8, True, True,
                         integrator_enabled=False)
    assert result is not None and hold.active and hold.reference_xy == anchor
    assert hold.integral_xy == (.01, -.02)


def test_backward_time_invalidates_reference():
    hold = active()
    update(hold, 9.9, armed=True, controlling=True)
    assert hold.reference_xy is None and not hold.enabled


def test_disarmed_movement_needs_no_requalification_and_on_captures_latest_location():
    hold = ready()
    update(hold, 10.1, x=20.0, vx=0.3)
    assert hold.ready and hold.reference_xy is None
    assert hold.request(True)[0]
    assert hold.reference_xy == (20.0, -2.0)


def test_off_to_on_captures_current_location_and_duplicate_on_never_chases_position():
    hold = active()
    anchor = hold.reference_xy
    update(hold, 10.2, armed=True, controlling=True, x=8.0)
    assert hold.request(False)[0]
    update(hold, 10.3, armed=True, controlling=True, x=8.0)
    assert hold.request(True)[0]
    update(hold, 10.4, armed=True, controlling=True, x=8.0)
    assert hold.reference_xy == (8.0, -2.0) and hold.reference_xy != anchor
    assert hold.error_xy == (0.0, 0.0)
    update(hold, 10.5, armed=True, controlling=True, x=9.0)
    assert hold.request(True)[0]
    assert hold.reference_xy == (8.0, -2.0)
    update(hold, 10.6, armed=True, controlling=True, x=9.0)
    assert hold.error_xy == (1.0, 0.0)
    assert hold.pitch_yaw[1] < 0.0


def test_disarm_cancels_target_and_does_not_reenable():
    hold = active()
    update(hold, 10.2, x=20.0, y=30.0)
    assert hold.reference_xy is None and not hold.enabled
    for k in range(103, 106):
        update(hold, k / 10, x=20.0, y=30.0)
    assert hold.ready and hold.reference_xy is None and not hold.enabled
    assert hold.request(True)[0]
    assert hold.reference_xy == (20.0, 30.0)


def test_ready_without_offboard_can_select_but_cannot_apply_a_correction():
    hold = PositionHold()
    update(hold, 10.0, armed=True, controlling=False)
    assert hold.ready
    assert hold.reference_xy is None
    assert hold.request(True)[0]
    assert update(hold, 10.1, armed=True, controlling=False, x=4.0) is None
    assert hold.enabled and not hold.active


def test_selected_while_disarmed_or_spooling_does_not_lean():
    hold = ready()
    assert hold.request(True)[0]
    assert update(hold, 10.1) is None
    assert hold.status()['state'] == 'on' and not hold.active
    assert update(hold, 10.2, armed=True, controlling=False, x=5.0) is None
    assert hold.enabled and not hold.active
    assert update(hold, 10.3, armed=True, controlling=True, x=5.0) is not None


def test_right_stick_overrides_and_centre_does_not_reenable():
    hold = active()
    hold.update(sample(10.2), 10.2, True, True, pilot_right=0.2)
    assert not hold.enabled and hold.ready
    assert not hold.request(True)[0]
    update(hold, 10.3, armed=True, controlling=True)
    assert not hold.enabled
    assert hold.request(True)[0]


def test_on_captures_current_sample_and_rejects_a_request_after_that_sample_aged():
    hold = ready()
    update(hold, 10.1, armed=True, x=18.0, y=4.0)
    assert not hold.request(True, now_s=10.7)[0]
    assert not hold.enabled and hold.reference_xy is None
    assert hold.request(True, now_s=10.2)[0]
    assert hold.reference_xy == (18.0, 4.0)
    assert update(hold, 10.2, armed=True, controlling=True, x=18.0, y=4.0) == (0.0, 0.0)


@pytest.mark.parametrize('cancel', ['stick', 'off', 'disarm'])
def test_cancellation_during_suspension_never_automatically_resumes(cancel):
    hold = active()
    update(hold, 10.2, armed=True, controlling=True, gps_valid=False)
    assert hold.enabled
    if cancel == 'stick':
        hold.update(sample(10.3, gps_valid=False), 10.3, True, True, pilot_right=0.2)
    elif cancel == 'off':
        assert hold.request(False)[0]
    else:
        update(hold, 10.3, gps_valid=False)
    assert not hold.enabled
    for k in range(104, 115):
        update(hold, k / 10, armed=cancel != 'disarm', controlling=True)
        assert not hold.enabled and not hold.active


def test_gap_and_repeated_samples_do_not_skip_recovery_or_reanchor():
    hold = active()
    anchor = hold.reference_xy
    assert update(hold, 10.8, armed=True, controlling=True, x=9.0) is None
    assert hold.status()['state'] == 'suspended'
    assert hold.request(True)[0] and hold.reference_xy == anchor
    for k in range(109, 114):
        assert update(hold, k / 10, armed=True, controlling=True, x=9.0,
                      gps_stamp_s=10.9) is None
    # Repeated GNSS samples accumulated no recovery time; a fresh sample can finish it.
    previous = (math.radians(1.0), math.radians(-1.0))
    target = hold.update(sample(11.4, x=9.0), 11.4, True, True, dt=0.1, previous_target=previous)
    assert hold.active and hold.reference_xy == anchor
    assert math.dist(previous, target) <= math.radians(0.3) + 1e-12


def test_new_invalid_sample_restarts_continuous_recovery():
    hold = active()
    update(hold, 10.2, armed=True, controlling=True, gps_valid=False)
    for k in range(103, 107):
        assert update(hold, k / 10, armed=True, controlling=True) is None
    update(hold, 10.7, armed=True, controlling=True, heading_valid=False)
    for k in range(108, 113):
        assert update(hold, k / 10, armed=True, controlling=True) is None
    assert update(hold, 11.3, armed=True, controlling=True) is not None
    assert hold.active


def test_position_and_velocity_command_return_toward_reference():
    hold = active()
    pitch, yaw = update(hold, 10.2, armed=True, controlling=True, x=4.0, y=-1.0,
                        vx=0.2, vy=0.2)
    assert pitch > 0 and yaw < 0


def test_total_tilt_and_vector_slew_are_bounded():
    hold = active()
    previous = hold.pitch_yaw
    for k in range(102, 132):
        result = update(hold, k / 10, armed=True, controlling=True,
                        x=1000.0, y=1000.0, vx=5.0, vy=5.0)
        assert math.hypot(*result) <= math.radians(hold.settings.max_tilt_deg) + 1e-12
        assert math.hypot(*(a - b for a, b in zip(result, previous))) <= math.radians(0.3) + 1e-12
        previous = result
    assert math.hypot(*previous) == pytest.approx(math.radians(hold.settings.max_tilt_deg))


def test_large_previous_manual_target_settles_without_a_jump_into_gps_limit():
    hold = active()
    result = hold.update(sample(10.2), 10.2, True, True, dt=0.1,
                         previous_target=(math.radians(9.0), 0.0))
    assert result is None and hold.enabled and not hold.active
    previous = (math.radians(7.9), 0.0)
    result = hold.update(sample(10.3), 10.3, True, True, dt=0.1, previous_target=previous)
    assert hold.active
    assert math.hypot(*(a - b for a, b in zip(result, previous))) <= math.radians(0.3) + 1e-12


def test_navigation_and_target_rotate_together_in_the_world_frame():
    # Heading conversion belongs to the bridge. Rotating all world vectors must preserve
    # the restoring force direction; body-frame velocity must never be passed here.
    vectors = []
    for angle in (0.0, math.pi / 2):
        hold = active()
        dx, dy = math.cos(angle), math.sin(angle)
        pitch, yaw = update(hold, 10.2, armed=True, controlling=True, x=3.0 + dx, y=-2.0 + dy)
        vectors.append((yaw, -pitch))
    assert vectors[1] == pytest.approx((-vectors[0][1], vectors[0][0]), abs=1e-12)


def test_bounded_velocity_target_and_integral_reject_persistent_velocity_error():
    hold = active()
    # Position distance alone cannot demand an unbounded velocity or tilt step.
    for k in range(102, 122):
        hold.update(sample(k / 10, x=1000), k / 10, True, True, dt=.1,
                    integrator_enabled=False)
    assert hold.pitch_yaw[1] == pytest.approx(-hold.settings.kd_pos * hold.settings.max_velocity_mps)
    for k in range(122, 2122):
        hold.update(sample(k / 10, vx=.2), k / 10, True, True, dt=.1)
    assert hold.integral_xy[0] == pytest.approx(-math.radians(hold.settings.max_integral_tilt_deg))
    assert hold.integral_xy[1] == 0.0
    assert hold.pitch_yaw[1] < -.01  # Bias correction survives after proportional demand.


def test_angle_and_slew_antiwindup_allow_transverse_correction_and_unwind():
    hold = active()
    # A demand beyond the slew envelope must not build an integral before the target catches up.
    hold.update(sample(10.2, vx=-1), 10.2, True, True, dt=.1)
    assert hold.integral_xy == pytest.approx((0, 0), abs=1e-15)
    assert hold.pitch_yaw[1] == pytest.approx(math.radians(.3))
    # Large speed also saturates the angle envelope: no runaway integral over time.
    for k in range(103, 143):
        hold.update(sample(k / 10, vx=-10), k / 10, True, True, dt=.1)
    assert hold.integral_xy == pytest.approx((0, 0), abs=1e-14)
    # A pre-existing x bias must not prevent correction in the transverse y direction.
    hold.integral_xy = (.08, 0.0)
    raw = (.08 + 2 * hold.settings.kd_pos, -.2 * hold.settings.kd_pos)
    scale = math.radians(hold.settings.max_tilt_deg) / math.hypot(*raw)
    prior = (-raw[1] * scale, raw[0] * scale)
    hold.update(sample(14.3, vx=-2, vy=.2), 14.3, True, True, dt=.1, previous_target=prior)
    assert hold.integral_xy[1] < 0.0
    assert hold.integral_xy[0] <= .08 + 1e-12
    # Opposite velocity error is allowed to unwind the stored bias.
    hold.integral_xy = (.08, 0.0)
    hold.update(sample(14.4, vx=1), 14.4, True, True, dt=.1,
                previous_target=(0, .08 - hold.settings.kd_pos))
    assert hold.integral_xy[0] == pytest.approx(.08 - .1 * hold.settings.ki_velocity)


@pytest.mark.parametrize('dt', [0.0, -1.0, 100.0, float('nan'), float('inf')])
def test_bad_control_dt_cannot_accumulate_bias_or_jump_target(dt):
    hold = active()
    prior = (.01, -.01)
    hold.integral_xy = (.005, -.005)
    target = hold.update(sample(10.2, vx=1), 10.2, True, True, dt=dt, previous_target=prior)
    assert hold.integral_xy == (.005, -.005)
    assert target == pytest.approx(prior)


def test_quality_pause_preserves_bias_and_duplicate_on_but_cancellation_clears_it():
    hold = active()
    hold.integral_xy = (.01, -.02)
    assert hold.request(True)[0]
    assert hold.integral_xy == (.01, -.02)
    update(hold, 10.2, armed=True, controlling=True, gps_valid=False)
    for k in range(103, 109):
        hold.update(sample(k / 10), k / 10, True, True, dt=.1, integrator_enabled=False)
        assert hold.integral_xy == (.01, -.02)
    assert hold.active
    assert hold.request(False)[0]
    assert hold.integral_xy == (0.0, 0.0)
    assert hold.request(True)[0]
    assert hold.integral_xy == (0.0, 0.0)


@pytest.mark.parametrize('cancel', ['manual', 'disarm', 'reset'])
def test_cancelled_hold_never_reuses_learned_bias(cancel):
    hold = active()
    hold.integral_xy = (.01, -.02)
    hold.update(sample(10.2, xy_reset_counter=1 if cancel == 'reset' else 0),
                10.2, cancel != 'disarm', True, pilot_right=.2 if cancel == 'manual' else 0)
    assert not hold.enabled and hold.integral_xy == (0.0, 0.0)


def flight_controller(**changes):
    return FlightController(load_vehicle_params(), load_gains(),
                            FlightProfile(vertical='stick', spool_s=0.1,
                                          thrust_slew_n_per_s=1000.0),
                            level_thrust=False, **changes)


def prepare_flight(flight):
    flight.step(EstimatedState(stamp_s=10.0), 0.1, False, Pilot(throttle=0.0),
                navigation=sample(10.0), now_s=10.0, armed=False)
    assert flight.position_hold.ready


def test_flight_preserves_transmitter_thrust_and_has_no_new_stop():
    held, manual = flight_controller(), flight_controller()
    for flight in (held, manual):
        prepare_flight(flight)
    assert held.request_position_hold(True)[0]
    saw_active = False
    for k in range(1, 151):
        t = 10.0 + k / 100
        throttle = 0.0 if k < 20 else 0.6
        state = EstimatedState(pos_i=(4.0, -1.0, 0.5), stamp_s=t)
        outcomes = [flight.step(state, 0.01, True, Pilot(throttle=throttle),
                                navigation=sample(t, x=4.0, y=-1.0), now_s=t, armed=True)
                    for flight in (held, manual)]
        (_, a), (_, b) = outcomes
        assert a.thrust_n == pytest.approx(b.thrust_n)
        assert a.phase == b.phase and a.finished == b.finished
        assert not held.controller.mode.altitude_hold
        if a.mode != OFF:
            assert held.setpoint.thrust_n == pytest.approx(manual.setpoint.thrust_n)
        saw_active |= held.position_hold.active
    assert saw_active
    held.step(state, 0.01, True, Pilot(throttle=0.6), navigation=None, now_s=t + 0.01, armed=True)
    assert held.position_hold.enabled and not held.position_hold.active
    assert held.sequence.phase == manual.sequence.phase


def test_supported_lean_does_not_enable_gps_correction_on_floor():
    flight = flight_controller(pilot_lean_supported=True)
    prepare_flight(flight)
    assert flight.request_position_hold(True)[0]
    for k in range(1, 40):
        t = 10.0 + k / 100
        flight.step(EstimatedState(stamp_s=t), 0.01, True, Pilot(throttle=0.0),
                    navigation=sample(t, x=5.0), now_s=t, armed=True)
        assert not flight.position_hold.active
        assert flight.setpoint.pitch_des == 0.0 and flight.setpoint.yaw_des == 0.0


def test_low_positive_thrust_steers_gps_but_does_not_learn_integral():
    flight = flight_controller()
    # Replay the older threshold policy explicitly; current defaults permit integration.
    flight.sequence.p = replace(flight.sequence.p, integrate_fraction=.9)
    prepare_flight(flight)
    assert flight.request_position_hold(True)[0]
    for k in range(1, 100):
        t = 10 + k / 100
        _, seq = flight.step(EstimatedState(stamp_s=t), .01, True, Pilot(throttle=0 if k < 20 else .3),
                            navigation=sample(t, x=3.2), now_s=t, armed=True)
    assert seq.mode != OFF and seq.hold_integrators
    assert flight.position_hold.active and flight.setpoint.yaw_des < 0
    assert flight.position_hold.integral_xy == (0.0, 0.0)


@pytest.mark.parametrize('guard', ['tracking', 'gimbal', 'thrust'])
def test_attitude_recovery_freezes_bias_but_bounded_gps_correction_continues(guard):
    flight = flight_controller()
    prepare_flight(flight)
    assert flight.request_position_hold(True)[0]
    for k in range(1, 50):
        t = 10 + k / 100
        flight.step(EstimatedState(stamp_s=t), .01, True, Pilot(throttle=0 if k < 20 else .6),
                    navigation=sample(t), now_s=t, armed=True)
    assert flight.position_hold.active
    flight.position_hold.integral_xy = (.01, -.01)
    prior = tuple(flight._lean)
    attitude = flight.controller.attitude
    attitude.last_error = (math.radians(3) if guard == 'tracking' else 0, 0, 0)
    attitude.last_alloc = replace(attitude.last_alloc, gimbal_saturated=guard == 'gimbal',
                                 thrust_saturated=guard == 'thrust')
    flight.step(EstimatedState(stamp_s=10.5), .01, True, Pilot(throttle=.6),
                navigation=sample(10.5, x=8), now_s=10.5, armed=True)
    assert flight.position_hold.active and tuple(flight._lean) != prior
    assert math.dist(flight._lean, prior) <= math.radians(.03) + 1e-12
    assert flight.position_hold.integral_xy == (.01, -.01)
    attitude.last_error = (0, 0, 0)
    attitude.last_alloc = replace(attitude.last_alloc, gimbal_saturated=False, thrust_saturated=False)
    flight.step(EstimatedState(stamp_s=10.51), .01, True, Pilot(throttle=.6),
                navigation=sample(10.51, x=8), now_s=10.51, armed=True)
    assert tuple(flight._lean) != prior
    assert math.dist(flight._lean, prior) <= math.radians(.06) + 1e-12


def test_runtime_navigation_settings_load_as_the_explicit_contract():
    flight = load_flight()
    settings = PositionHoldSettings(**flight['navigation'])
    assert not {'reference_s', 'stationary_speed_mps', 'stationary_radius_m'} & flight['navigation'].keys()
    assert flight['flight']['ground_reference_s'] == 10.0
    assert settings.max_tilt_deg == 8.0
    # 2026-11-29 team: no return-speed cap and no tilt-target rate limit in flight.
    assert settings.max_velocity_mps is None and settings.tilt_slew_deg_s is None
    assert settings.ki_velocity == 0.01


@pytest.mark.parametrize('name,value', [('max_sample_age_s', 0.0), ('kp_pos', float('nan')),
                                       ('max_accuracy_m', -1.0), ('manual_override', 2.0)])
def test_invalid_settings_fail_before_control(name, value):
    with pytest.raises(ValueError):
        PositionHoldSettings(**{name: value})
