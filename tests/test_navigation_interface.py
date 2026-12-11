"""PX4 navigation validity and frames, using independent receiver/EKF snapshots."""
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/tvc_control'))
from tvc_control.control.position import NavigationSample, PositionHold, PositionHoldSettings
from tvc_control.ros.px4_convert import frame_matrix, navigation_from_px4, state_from_px4


def snapshots(t=20.0):
    local = NS(timestamp_sample=int(t * 1e6), xy_reset_counter=0, vxy_reset_counter=0, heading_reset_counter=0,
               eph=0.4, heading_good_for_control=True, heading_var=0.005,
               xy_valid=True, v_xy_valid=True,
               xy_global=True, dead_reckoning=False, x=0.0, y=0.0, vx=0.0, vy=0.0)
    gps = NS(timestamp_sample=int(t * 1e6), timestamp=int(t * 1e6), eph=0.5,
             fix_type=3, vel_ned_valid=True)
    flags = NS(timestamp=int(t * 1e6), cs_gnss_fault=False, cs_tilt_align=True,
               cs_yaw_align=True, cs_mag_fault=False, cs_mag_field_disturbed=False,
               fs_bad_hdg=False, reject_yaw=False, cs_gnss_pos=True,
               reject_hor_pos=False, reject_hor_vel=False, cs_mag_hdg=False,
               cs_mag_3d=False, cs_mag_heading_consistent=False)
    return local, gps, flags


def convert(local, gps, flags, now=20.0, heading=0.0, **kw):
    receipt = dict(local_received_s=now, gps_received_s=now, flags_received_s=now)
    receipt.update(kw)
    return navigation_from_px4(local, gps, flags, frame_matrix(heading), now,
                               PositionHoldSettings(), **receipt)


def nav(fields):
    return NavigationSample(
        stamp_s=fields['navigation_stamp_s'], gps_stamp_s=fields['gps_stamp_s'],
        x=fields['navigation_x_m'], y=fields['navigation_y_m'],
        vx=fields['navigation_vx_mps'], vy=fields['navigation_vy_mps'],
        position_valid=fields['position_valid'], heading_valid=fields['heading_valid'],
        gps_valid=fields['gps_valid'], horizontal_accuracy_m=fields['horizontal_accuracy_m'],
        xy_reset_counter=fields['xy_reset_counter'], vxy_reset_counter=fields['vxy_reset_counter'],
        heading_reset_counter=fields['heading_reset_counter'])


def test_one_hz_unchanged_estimator_flags_keep_current_navigation_ready():
    hold = PositionHold()
    for i in range(111):
        t = 20.0 + i / 10
        local, gps, flags = snapshots(t)
        flags.timestamp = int(math.floor(t) * 1e6)
        fields = convert(local, gps, flags, now=t, flags_received_s=math.floor(t))
        assert fields['position_valid'] and fields['heading_valid']
        hold.update(nav(fields), t, armed=False, controlling=False)
        assert hold.ready and hold.reference_xy is None


@pytest.mark.parametrize('which,field,value', [
    (0, 'xy_valid', False), (0, 'v_xy_valid', False), (0, 'xy_global', False),
    (0, 'dead_reckoning', True), (0, 'x', float('nan')),
    (2, 'cs_gnss_pos', False), (2, 'reject_hor_pos', True)])
def test_raw_fix_does_not_override_invalid_ekf(which, field, value):
    inputs = snapshots()
    setattr(inputs[which], field, value)
    assert not convert(*inputs)['position_valid']


@pytest.mark.parametrize('which,field,value', [
    (0, 'heading_good_for_control', False), (2, 'cs_yaw_align', False),
    (2, 'cs_mag_field_disturbed', True), (2, 'cs_mag_fault', True), (2, 'reject_yaw', True)])
def test_bad_heading_cannot_enable_horizontal_control(which, field, value):
    inputs = snapshots()
    setattr(inputs[which], field, value)
    assert not convert(*inputs)['heading_valid']


def test_bridge_heartbeat_does_not_refresh_old_sensor_samples():
    local, gps, flags = snapshots()
    fields = convert(local, gps, flags, now=21.0)
    assert not fields['position_valid'] and not fields['gps_valid']
    fields = convert(*snapshots(), flags_received_s=17.0)
    assert not fields['position_valid'] and not fields['heading_valid']


def test_initial_compass_heading_qualifies_without_high_altitude_final_alignment():
    local, gps, flags = snapshots()
    local.heading_good_for_control = False
    flags.cs_mag_hdg = flags.cs_mag_heading_consistent = True
    assert convert(local, gps, flags)['heading_valid']
    local.heading_var = math.radians(20) ** 2
    assert not convert(local, gps, flags)['heading_valid']


def test_gps_driver_report_time_not_zero_sample_shifted_by_dds():
    local, gps, flags = snapshots()
    for empty_sample in (0, 1000000):
        gps.timestamp_sample = empty_sample
        fields = convert(local, gps, flags)
        assert fields['gps_valid'] and fields['gps_stamp_s'] == 20.0


def test_reset_counters_and_east_heading_reach_controller_frame():
    local, gps, flags = snapshots()
    local.x, local.y, local.vx, local.vy = 2.0, 3.0, 0.4, 0.5
    local.xy_reset_counter, local.heading_reset_counter = 7, 4
    fields = convert(local, gps, flags, heading=math.pi / 2)
    np.testing.assert_allclose([fields['navigation_x_m'], fields['navigation_y_m']], [3.0, 2.0])
    np.testing.assert_allclose([fields['navigation_vx_mps'], fields['navigation_vy_mps']], [0.5, 0.4])
    assert (fields['xy_reset_counter'], fields['heading_reset_counter']) == (7, 4)


def test_gps_nan_does_not_erase_barometric_height_or_climb():
    nan = float('nan')
    position, velocity, _, _, valid = state_from_px4(
        (1, 0, 0, 0), (0, 0, 0), (nan, nan, -0.75), (nan, nan, -0.12),
        False, frame_matrix(), frame_matrix(math.pi / 3))
    assert not valid
    np.testing.assert_allclose(position, [0, 0, 0.75])
    np.testing.assert_allclose(velocity, [0, 0, 0.12])


def test_vertical_nan_does_not_erase_valid_horizontal_state():
    nan = float('nan')
    position, velocity, _, _, valid = state_from_px4(
        (1, 0, 0, 0), (0, 0, 0), (1, 2, nan), (0.2, 0.3, nan),
        False, frame_matrix(), frame_matrix())
    assert not valid
    np.testing.assert_allclose(position, [1, -2, 0])
    np.testing.assert_allclose(velocity, [0.2, -0.3, 0])
