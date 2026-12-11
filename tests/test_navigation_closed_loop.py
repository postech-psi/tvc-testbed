"""Synthetic GPS feedback check, not a vehicle model or a flight qualification.

The planar point mass has constant weight thrust, no wind/drag, perfect sampled
position/velocity, and a stipulated 0.2 s first-order tilt response. Motor, gimbal,
attitude-control dynamics, GPS errors and vertical motion are deliberately absent.
This checks restoring direction, sampled feedback, frames and command bounds using
the actual outer loop; it cannot predict the real vehicle's hover error.
"""
import math
from dataclasses import replace
from pathlib import Path
import sys
from types import SimpleNamespace as NS

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/tvc_control'))
from tvc_control.config import load_flight
from tvc_control.control.mathx import euler_to_quat, quat_rotate
from tvc_control.control.position import NavigationSample, PositionHold, PositionHoldSettings
from tvc_control.ros.px4_convert import frame_matrix, navigation_from_px4


DT = 0.01
TILT_LAG_S = 0.2  # Assumed for this synthetic check; not a fitted vehicle response.


def navigation(now, sampled_at, position, velocity, heading, settings):
    """Ten-hertz NED measurements, with native GPS sample time deliberately zero."""
    local = NS(timestamp_sample=round(sampled_at * 1e6), xy_reset_counter=0,
               vxy_reset_counter=0, heading_reset_counter=0, eph=0.4,
               heading_good_for_control=False, heading_var=math.radians(3) ** 2,
               xy_valid=True, v_xy_valid=True, xy_global=True, dead_reckoning=False,
               x=position[0], y=position[1], vx=velocity[0], vy=velocity[1])
    gps = NS(timestamp_sample=0, timestamp=round(sampled_at * 1e6), eph=0.5,
             fix_type=3, vel_ned_valid=True)
    flags_at = math.floor(sampled_at)
    flags = NS(timestamp=round(flags_at * 1e6), cs_gnss_fault=False,
               cs_tilt_align=True, cs_yaw_align=True, cs_mag_fault=False,
               cs_mag_field_disturbed=False, fs_bad_hdg=False, reject_yaw=False,
               cs_gnss_pos=True, reject_hor_pos=False, reject_hor_vel=False,
               cs_mag_hdg=True, cs_mag_3d=False, cs_mag_heading_consistent=True)
    fields = navigation_from_px4(local, gps, flags, frame_matrix(heading), now,
                                 settings, sampled_at, sampled_at, flags_at)
    return NavigationSample(
        fields['navigation_stamp_s'], fields['gps_stamp_s'],
        fields['navigation_x_m'], fields['navigation_y_m'],
        fields['navigation_vx_mps'], fields['navigation_vy_mps'],
        fields['position_valid'], fields['heading_valid'], fields['gps_valid'],
        fields['horizontal_accuracy_m'])


def synthetic_run(heading, enabled=True):
    settings = PositionHoldSettings(**load_flight()['navigation'])
    hold = PositionHold(settings)
    sampled_at = 100.0
    zero = np.zeros(2)
    # Current ten-hertz measurements qualify immediately and remain usable between
    # source updates; there is no stationary GPS averaging interval.
    for i in range(11):
        now = 100.0 + i * DT
        if i % 10 == 0:
            sampled_at = now
        hold.update(navigation(now, sampled_at, zero, zero, heading, settings),
                    now, armed=False, controlling=False, dt=DT)
        assert hold.ready and hold.reference_xy is None
    if enabled:
        assert hold.request(True)[0]

    # A one-metre NED offset and 0.3 m/s outward velocity, applied after arming.
    to_world = frame_matrix(heading)[:2, :2]
    position = to_world @ np.array((0.8, -0.6))
    velocity = to_world @ np.array((0.24, -0.18))
    sampled_position, sampled_velocity = zero.copy(), zero.copy()
    command, tilt = np.zeros(2), np.zeros(2)
    peak_position, peak_tilt, peak_slew = 1.0, 0.0, 0.0
    final_window = []
    lag_alpha = 1.0 - math.exp(-DT / TILT_LAG_S)
    for i in range(1, 6001):
        now = 100.1 + i * DT
        if i % 10 == 0:
            sampled_at = now
            sampled_position = to_world.T @ position
            sampled_velocity = to_world.T @ velocity
        target = hold.update(navigation(now, sampled_at, sampled_position,
                                        sampled_velocity, heading, settings),
                             now, armed=True, controlling=True, dt=DT,
                             previous_target=command)
        previous = command.copy()
        command = np.array(target if target is not None else (0.0, 0.0))
        peak_tilt = max(peak_tilt, float(np.linalg.norm(command)))
        peak_slew = max(peak_slew, float(np.linalg.norm(command - previous)) / DT)
        assert hold.valid and hold.ready
        assert hold.active == enabled

        tilt += lag_alpha * (command - tilt)
        # Use the production quaternion convention, rather than assuming the
        # controller's pitch/yaw names imply an acceleration sign.
        axis = quat_rotate(euler_to_quat(tilt[0], tilt[1], 0.0), (0.0, 0.0, 1.0))
        acceleration = 9.80665 * np.array(axis[:2])
        position += velocity * DT + 0.5 * acceleration * DT ** 2
        velocity += acceleration * DT
        peak_position = max(peak_position, float(np.linalg.norm(position)))
        if i > 5500:
            final_window.append((np.linalg.norm(position), np.linalg.norm(velocity)))
    return dict(position_m=float(np.linalg.norm(position)),
                speed_mps=float(np.linalg.norm(velocity)),
                tail_max_m=max(p for p, _ in final_window),
                tail_max_mps=max(v for _, v in final_window),
                peak_position_m=peak_position, peak_tilt_deg=math.degrees(peak_tilt),
                peak_slew_deg_s=math.degrees(peak_slew),
                settings=settings)


@pytest.mark.parametrize('heading', [0.0, math.pi / 2, -0.7])
def test_sampled_position_hold_converges_in_all_start_frames(heading):
    result = synthetic_run(heading)
    assert result['tail_max_m'] < 0.02
    assert result['tail_max_mps'] < 0.02
    assert result['peak_position_m'] < 1.5
    assert result['peak_tilt_deg'] <= result['settings'].max_tilt_deg + 1e-10
    if result['settings'].tilt_slew_deg_s is not None:
        assert result['peak_slew_deg_s'] <= result['settings'].tilt_slew_deg_s + 1e-10


def test_same_disturbance_without_hold_keeps_drifting():
    result = synthetic_run(0.0, enabled=False)
    assert result['position_m'] == pytest.approx(19.0)
    assert result['speed_mps'] == pytest.approx(0.3)
    assert result['peak_tilt_deg'] == 0.0


def test_inflight_on_brakes_to_selected_location_and_recovers_after_quality_pause():
    """Current-location target survives a dropout; it never returns to the old floor zero."""
    settings = PositionHoldSettings(**load_flight()['navigation'])
    hold = PositionHold(settings)
    heading = -.7
    zero = np.zeros(2)
    to_world = frame_matrix(heading)[:2, :2]
    anchor = np.array((14.0, -3.0))
    position, velocity, tilt, command = anchor.copy(), np.array((1.8, .2)), zero.copy(), zero.copy()
    sampled_at = 110.1
    sample = navigation(sampled_at, sampled_at, to_world.T @ position,
                        to_world.T @ velocity, heading, settings)
    hold.update(sample, sampled_at, True, True, dt=DT)
    assert hold.request(True, now_s=sampled_at)[0]
    assert hold.commanded_xy == pytest.approx(anchor)
    saw_suspended = saw_resumed = False
    lag_alpha = 1.0 - math.exp(-DT / TILT_LAG_S)
    for i in range(1, 6001):
        t = 110.1 + i * DT
        if i % 10 == 0:
            sampled_at = t
            sample = navigation(t, sampled_at, to_world.T @ position,
                                to_world.T @ velocity, heading, settings)
        quality_lost = 200 <= i < 300
        target = hold.update(replace(sample, gps_valid=False) if quality_lost else sample,
                             t, True, True, dt=DT, previous_target=command)
        assert hold.enabled
        assert hold.commanded_xy == pytest.approx(anchor)
        if quality_lost:
            assert target is None and hold.status()['state'] == 'suspended'
            saw_suspended = True
        elif saw_suspended and hold.active:
            saw_resumed = True
        command = np.array(target if target is not None else (0.0, 0.0))
        assert np.linalg.norm(command) <= math.radians(settings.max_tilt_deg) + 1e-12
        tilt += lag_alpha * (command - tilt)
        axis = quat_rotate(euler_to_quat(tilt[0], tilt[1], 0.0), (0.0, 0.0, 1.0))
        acceleration = 9.80665 * np.array(axis[:2])
        position += velocity * DT + .5 * acceleration * DT ** 2
        velocity += acceleration * DT
    assert saw_suspended and saw_resumed
    assert np.linalg.norm(position - anchor) < .05
    assert np.linalg.norm(velocity) < .02
    assert np.linalg.norm(position) > 10.0
