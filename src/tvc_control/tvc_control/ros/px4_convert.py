"""Conversions between PX4's frames and units and this project's. No ROS imports.

PX4 reports the body in FRD (x forward, y right, z down) and the world in NED. This
project uses body +z as the thrust axis and a z-up world (docs/GUIDE.md). With zero
mounting and heading offsets the two differ by a half turn about x, so PX4 roll is our
pitch, PX4 pitch is our yaw negated, and PX4 yaw is our roll negated.
"""
import math

import numpy as np

from tvc_control.control.mathx import quat_normalize, quat_to_rotmat

_HALF_TURN_X = np.diag([1.0, -1.0, -1.0])


def valid_stamp(stamp):
    """A ROS timestamp that can be used in this stack's nonnegative time domain."""
    return stamp.sec >= 0 and 0 <= stamp.nanosec < 1_000_000_000


def frame_matrix(yaw_rad=0.0):
    """Matrix taking PX4 coordinates (FRD body or NED world) into ours.

    yaw_rad is an offset removed first, measured the PX4 way: about the down axis,
    positive clockwise seen from above.
    """
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return _HALF_TURN_X @ rz.T


def px4_heading(q):
    """Yaw of a PX4 attitude quaternion (w, x, y, z), radians from north toward east."""
    w, x, y, z = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def rotmat_to_quat(r):
    """Rotation matrix -> unit quaternion (w, x, y, z) with w >= 0."""
    trace = r[0][0] + r[1][1] + r[2][2]
    if trace > 0.0:
        s = 2.0 * math.sqrt(trace + 1.0)
        q = (0.25 * s, (r[2][1] - r[1][2]) / s, (r[0][2] - r[2][0]) / s, (r[1][0] - r[0][1]) / s)
    elif r[0][0] > r[1][1] and r[0][0] > r[2][2]:
        s = 2.0 * math.sqrt(1.0 + r[0][0] - r[1][1] - r[2][2])
        q = ((r[2][1] - r[1][2]) / s, 0.25 * s, (r[0][1] + r[1][0]) / s, (r[0][2] + r[2][0]) / s)
    elif r[1][1] > r[2][2]:
        s = 2.0 * math.sqrt(1.0 + r[1][1] - r[0][0] - r[2][2])
        q = ((r[0][2] - r[2][0]) / s, (r[0][1] + r[1][0]) / s, 0.25 * s, (r[1][2] + r[2][1]) / s)
    else:
        s = 2.0 * math.sqrt(1.0 + r[2][2] - r[0][0] - r[1][1])
        q = ((r[1][0] - r[0][1]) / s, (r[0][2] + r[2][0]) / s, (r[1][2] + r[2][1]) / s, 0.25 * s)
    q = quat_normalize(q)
    return q if q[0] >= 0.0 else tuple(-v for v in q)


def state_from_px4(q, angular_velocity, position, velocity, velocity_in_body,
                   body_from_px4, world_from_px4):
    """PX4 odometry fields -> (pos_i, vel_i, quat, omega_b, position_valid) in our frames.

    PX4 sends NaN for position and velocity it cannot estimate (no GPS or other aiding).
    Invalid horizontal and vertical groups are zeroed independently. Missing GPS must
    not erase valid barometric height. The final flag still means all axes are valid;
    navigation validity is carried separately by the bridge.
    """
    r = world_from_px4 @ np.array(quat_to_rotmat(quat_normalize(q))) @ body_from_px4.T
    omega_b = body_from_px4 @ np.asarray(angular_velocity, dtype=float)

    position = np.asarray(position, dtype=float)
    velocity = np.asarray(velocity, dtype=float)
    if velocity_in_body:
        # A rotated body velocity needs all three components. Never rotate NaNs.
        velocity = (np.array(quat_to_rotmat(quat_normalize(q))) @ velocity
                    if np.isfinite(velocity).all() else np.full(3, np.nan))
    horizontal = bool(np.isfinite(position[:2]).all() and np.isfinite(velocity[:2]).all())
    vertical = bool(np.isfinite(position[2]) and np.isfinite(velocity[2]))
    safe_pos, safe_vel = np.zeros(3), np.zeros(3)
    if horizontal:
        safe_pos[:2], safe_vel[:2] = position[:2], velocity[:2]
    if vertical:
        safe_pos[2], safe_vel[2] = position[2], velocity[2]
    pos_i, vel_i = world_from_px4 @ safe_pos, world_from_px4 @ safe_vel
    valid = horizontal and vertical
    return tuple(pos_i), tuple(vel_i), rotmat_to_quat(r), tuple(omega_b), valid


def heading_usable_from_px4(local, flags, settings):
    """Healthy initial compass heading is usable below PX4's final yaw-align height.

    v1.17 heading_good_for_control requires final in-flight mag alignment (>1.5 m),
    so it alone cannot qualify a stationary reference or this 0.5--1 m hover.
    Retain yaw alignment, an actual aiding source, variance and all fault checks.
    """
    if local is None or flags is None:
        return False
    mag_heading = (flags.cs_mag_hdg or flags.cs_mag_3d) and flags.cs_mag_heading_consistent
    return bool(flags.cs_tilt_align and flags.cs_yaw_align
                and (local.heading_good_for_control or mag_heading)
                and math.isfinite(local.heading_var)
                and 0 <= local.heading_var <= math.radians(settings.max_heading_std_deg) ** 2
                and not (flags.cs_mag_fault or flags.cs_mag_field_disturbed
                         or flags.fs_bad_hdg or flags.reject_yaw))


def navigation_from_px4(local, gps, flags, world_from_px4, now_s, settings,
                        local_received_s=None, gps_received_s=None, flags_received_s=None,
                        frame_ready=True):
    """Version-1.17 navigation metadata, independent of ROS for replay/tests.

    A raw fix does not establish EKF position validity. Check receiver, estimator,
    source timestamps AND receipt age; a fresh bridge heartbeat cannot refresh them.
    Only globally referenced NED coordinates are rotated into the controller world.
    """
    nan = float('nan')
    result = dict(navigation_stamp_s=0.0, gps_stamp_s=0.0, position_valid=False,
                  heading_valid=False, gps_valid=False, horizontal_accuracy_m=nan,
                  navigation_x_m=nan, navigation_y_m=nan,
                  navigation_vx_mps=nan, navigation_vy_mps=nan,
                  xy_reset_counter=0, vxy_reset_counter=0, heading_reset_counter=0)

    def fresh(stamp, received, maximum):
        return (stamp > 0 and received is not None
                and -settings.max_future_s <= now_s - stamp <= maximum
                and 0 <= now_s - received <= maximum)

    if local is not None:
        result['navigation_stamp_s'] = local.timestamp_sample * 1e-6
        result['xy_reset_counter'] = int(local.xy_reset_counter)
        result['vxy_reset_counter'] = int(local.vxy_reset_counter)
        result['heading_reset_counter'] = int(local.heading_reset_counter)
    if gps is not None:
        # v1.17's driver leaves timestamp_sample zero and EKF2 uses timestamp.
        # DDS offsets even a zero timestamp_sample, so a nonzero fallback is unsafe.
        result['gps_stamp_s'] = gps.timestamp * 1e-6
    if local is None or gps is None or flags is None or world_from_px4 is None:
        return result
    local_fresh = fresh(result['navigation_stamp_s'], local_received_s, settings.max_sample_age_s)
    gps_fresh = fresh(result['gps_stamp_s'], gps_received_s, settings.max_gps_age_s)
    # Unchanged EKF flags publish at 1 Hz; DDS's 5 Hz limit is only a ceiling.
    flags_fresh = fresh(flags.timestamp * 1e-6, flags_received_s, settings.estimator_flags_max_age_s)
    accuracies = (float(local.eph), float(gps.eph))
    accuracy_ok = all(math.isfinite(a) and 0 < a <= settings.max_accuracy_m for a in accuracies)
    if all(math.isfinite(a) for a in accuracies):
        result['horizontal_accuracy_m'] = max(accuracies)
    result['gps_valid'] = bool(gps_fresh and 3 <= gps.fix_type <= 6 and gps.vel_ned_valid
                               and accuracy_ok and not flags.cs_gnss_fault)
    result['heading_valid'] = bool(frame_ready and local_fresh and flags_fresh
                                   and heading_usable_from_px4(local, flags, settings))
    values = (local.x, local.y, local.vx, local.vy)
    result['position_valid'] = bool(local_fresh and flags_fresh and local.xy_valid
                                    and local.v_xy_valid and local.xy_global
                                    and not local.dead_reckoning and flags.cs_gnss_pos
                                    and not (flags.reject_hor_pos or flags.reject_hor_vel)
                                    and all(math.isfinite(v) for v in values))
    if all(math.isfinite(v) for v in values):
        position = world_from_px4 @ np.array((local.x, local.y, 0.0))
        velocity = world_from_px4 @ np.array((local.vx, local.vy, 0.0))
        result.update(navigation_x_m=float(position[0]), navigation_y_m=float(position[1]),
                      navigation_vx_mps=float(velocity[0]), navigation_vy_mps=float(velocity[1]))
    return result


def servo_value(angle_rad, axis_map, pwm_min, pwm_center, pwm_max):
    """Gimbal ring angle -> PX4 servo value in [-1, 1].

    The angle is clamped to the ring's measured travel, converted to microseconds with
    the ring's calibration, then expressed on PX4's two-segment scale around the center.
    """
    pwm = min(max(axis_map.deg_to_pwm(math.degrees(angle_rad)), pwm_min), pwm_max)
    if pwm >= pwm_center:
        return (pwm - pwm_center) / (pwm_max - pwm_center)
    return (pwm - pwm_center) / (pwm_center - pwm_min)


def motor_value(command, limit=1.0):
    """Motor command -> PX4 motor value in [0, limit]; 0 is PWM min, 1 is PWM max."""
    return min(max(float(command), 0.0), float(limit))


def stick_to_throttle(stick):
    """PX4's throttle stick, -1 (bottom) to 1 (top), -> 0 to 1. NaN stays NaN."""
    stick = float(stick)
    if not math.isfinite(stick):
        return float('nan')
    return min(max(0.5 * (stick + 1.0), 0.0), 1.0)


# --- directions on the vehicle, seen from above -------------------------------------------
# Degrees counter-clockwise from leg 1. The board arrow is a separate physical
# reference: along leg 1 in the old layout, opposite it after 2026-10-10.
LEG_AZIMUTH_DEG = {1: 0.0, 2: 120.0, 3: 240.0}


def wrap_deg(deg):
    """Angle in (-180, 180]."""
    return (deg + 180.0) % 360.0 - 180.0


def body_x_azimuth(forward_to_body_x_deg, forward_azimuth_from_leg1_deg=0.0):
    """Body +x counter-clockwise from leg 1, with a separately located board.

    The mount offset is clockwise from the board arrow. The second angle is
    counter-clockwise from leg 1; zero preserves archived pre-change settings.
    This drawing reference does not belong in the sensor-to-body matrix.
    """
    return (forward_azimuth_from_leg1_deg - forward_to_body_x_deg) % 360.0


def lean_azimuth(quat, body_x_azimuth_deg):
    """Direction the top of the vehicle leans toward.

    The world's up vector, seen from the body, points away from the lean."""
    up = quat_to_rotmat(quat_normalize(quat))[2]
    return (body_x_azimuth_deg + math.degrees(math.atan2(-up[1], -up[0]))) % 360.0


def stack_azimuth(inner_rad, outer_rad, body_x_azimuth_deg):
    """Direction the bottom of the motor stack swings toward for these ring angles.

    The thrust axis tilts toward (sin d1, -sin d2) in body x, y (control/mathx.thrust_axis);
    the bottom of the stack is on the other side of the pivot."""
    return (body_x_azimuth_deg
            + math.degrees(math.atan2(math.sin(outer_rad), -math.sin(inner_rad)))) % 360.0


def nearest_leg(azimuth_deg):
    """(leg number, degrees past that leg) for a direction."""
    leg = min(LEG_AZIMUTH_DEG, key=lambda k: abs(wrap_deg(azimuth_deg - LEG_AZIMUTH_DEG[k])))
    return leg, wrap_deg(azimuth_deg - LEG_AZIMUTH_DEG[leg])
