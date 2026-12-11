"""Matched lateral-force recovery on the measured TVC geometry and command model."""

from collections import deque
from dataclasses import replace
import math
import time

import numpy as np
import pandas as pd

from .flight_data import runs
from .models import Compensation
from tvc_control.config import load, load_flight, load_gains, load_vehicle_params
from tvc_control.control.allocation import allocate_ring_target
from tvc_control.control.attitude_candidates import CandidateSettings
from tvc_control.control.controller import TvcController
from tvc_control.control.mathx import quat_normalize, tilt_angle
from tvc_control.control.position import NavigationSample, PositionHold
from tvc_control.control.types import ControlMode, Setpoint
from tvc_control.physics.actuators import ActuatorChain
from tvc_control.physics.environment import Environment, Push, ground_from_settings
from tvc_control.physics.rigidbody import dynamics, rk4_step
from tvc_control.physics.sensors import SensorSettings, VehicleEstimator


def scenarios(simulation):
    return [dict(family, direction_deg=angle, id=f"{family['name']}_{angle}", seed=1873 + j)
            for j, (family, angle) in enumerate((f, a) for f in simulation["families"]
                                                for a in simulation["directions_deg"])]


def physical_command(rings, motors, surface, limit):
    """Same PWM-to-force map as ActuatorObserver.record()."""
    applied = np.clip(motors, 0., limit)
    if max(applied) == 0:
        return tuple(rings), 0., 0.
    span = surface.pwm_max - surface.pwm_min
    pwm = surface.pwm_min + span * applied
    thrust, torque = surface.forward_norm(*((pwm - surface.offset) / surface.scale))
    return tuple(rings), max(0., float(thrust)), float(torque)


def score(trace, case, method, config, stop):
    start = config["onset_s"]
    release = start + config["pulse_duration_s"]
    band = config["recovery_band"]
    t = trace.t_s.to_numpy()
    position = trace.xy_m.to_numpy()
    height = trace.height_m.to_numpy()
    tilt = trace.tilt_deg.to_numpy()
    pre = (t >= start - 1. - 1e-9) & (t < start - 1e-9)
    loaded_or_after = t >= start - 1e-9
    post = t >= release - 1e-9
    in_band = ((position <= band["xy_m"]) & (np.abs(height - config["hover_height_m"]) <= band["height_m"])
               & (trace.xy_speed_mps.to_numpy() <= band["xy_speed_mps"])
               & (np.abs(trace.vz_mps.to_numpy()) <= band["vertical_speed_mps"])
               & (tilt <= band["tilt_deg"]))
    recovery_time = np.nan
    for a, b in runs(post & in_band):
        if t[b - 1] - t[a] >= band["dwell_s"] - 1e-9:
            recovery_time = t[a] + band["dwell_s"] - release
            break
    qualifies_before = bool(pre.any() and in_band[pre].all() and t[-1] >= start)
    scoring = loaded_or_after & (t <= release + recovery_time + 1e-9) if np.isfinite(recovery_time) else loaded_or_after
    height_loss = (max(0., float(height[pre].mean() - height[scoring].min()))
                   if pre.any() and scoring.any() else np.nan)
    inside = (scoring.any() and position[scoring].max() <= config["containment_xy_m"]
              and height_loss <= config["max_height_loss_m"])
    completed = stop == "window_end"
    runtime = trace.update_ms.dropna()
    time_at_limit = trace.sat_gimbal.to_numpy()[:-1] * np.diff(t)
    return dict(
        case=case["id"], family=case["name"], direction_deg=case["direction_deg"],
        method=method, stop=stop, completed=completed, test_s=float(t[-1]),
        precondition=qualifies_before, recovered_in_band=bool(np.isfinite(recovery_time)),
        contained_and_recovered=bool(completed and qualifies_before and inside and np.isfinite(recovery_time)),
        recovery_s=float(recovery_time), height_loss_m=height_loss,
        xy_peak_m=float(position[loaded_or_after].max()) if loaded_or_after.any() else np.nan,
        xy_rms_m=float(np.sqrt(np.mean(position[loaded_or_after]**2))) if completed else np.nan,
        tilt_post_rms_deg=float(np.sqrt(np.mean(tilt[post]**2))) if completed else np.nan,
        gimbal_limit_before_s=float(time_at_limit[~loaded_or_after[:-1]].sum()),
        gimbal_limit_after_s=float(time_at_limit[loaded_or_after[:-1]].sum()),
        desktop_update_p99_ms=float(runtime.quantile(.99)),
    )


def run_case(job, *, baseline_pi=False, make_augmentation=None, research_trace=False,
             method_override=None, candidate_overrides=None, gains_override=None,
             realistic_sensors=False):
    case, method, config, fit, bias, online, paths = job
    flight = load_flight(paths / "flight.yaml")
    flight['attitude_candidates'].update(candidate_overrides or {})
    if candidate_overrides:
        flight['attitude_candidates'].pop('method_overrides', None)
    vehicle = load(paths / "vehicle.yaml")
    params = load_vehicle_params(paths / "vehicle.yaml")
    settings = CandidateSettings(**flight["attitude_candidates"])
    gains = gains_override or load_gains(config["gains"], paths / "gains.yaml")
    motor_limit = config["motor_limit"]
    study = config["simulation"]
    control_dt, step = settings.lqr_period_s, study["physics_step_s"]
    steps_per_update = round(control_dt / step)
    if not np.isclose(steps_per_update * step, control_dt):
        raise ValueError("The integration step must divide the controller period")

    heading = math.radians(case["direction_deg"])
    direction = np.array([math.cos(heading), math.sin(heading)])
    shift = case.get("cg_offset_m", 0.) * direction
    plant = replace(params, dx=params.dx + shift[0], dy=params.dy + shift[1],
                    L=params.L * case.get("lever_scale", 1.),
                    gimbal_deadtime_s=params.gimbal_deadtime_s + case.get("extra_delay_s", 0.),
                    m=params.m + case.get("mass_shift_kg", 0.),
                    Ix=params.Ix * case.get("inertia_scale", 1.),
                    Iy=params.Iy * case.get("inertia_scale", 1.),
                    Iz=params.Iz * case.get("inertia_scale", 1.))
    weight = params.m * params.g
    p = flight["control"]
    controller = TvcController(params, gains,
                               ControlMode(altitude_hold=True, roll_hold=p["roll_hold"],
                                           level_thrust=p["level_thrust"]),
                               attitude_controller=method_override or ("pi" if baseline_pi else "lqr_eso"),
                               candidate_settings=flight["attitude_candidates"],
                               motor_limit=motor_limit)
    controller.battery_voltage = case['voltage_v']
    if method_override is None and method != "LQR + ESO" and not baseline_pi and make_augmentation is None:
        # Use exactly the production allocation, gain, model and handover.
        # Only the observer that supplies the lateral trim correction changes.
        controller.attitude.eso = Compensation(method, settings, config["learner"],
                                                fit=fit, bias=bias, online=online,
                                                observer=controller.attitude.model)
        controller.attitude.eso.voltage = case["voltage_v"]

    height = study["hover_height_m"]
    ground = ground_from_settings(vehicle)
    datum = ground.standing_height(weight)
    x = np.r_[0., 0., datum + height, np.zeros(3), 1., np.zeros(6)]
    target = Setpoint(z_des=height)
    position_hold = PositionHold(flight["navigation"])
    tracking_limit = math.radians(position_hold.settings.integrator_max_attitude_error_deg)
    trim = tuple(controller.static_trim())
    alloc = allocate_ring_target(trim, 0., weight, params)
    active = physical_command(alloc.delta_cmd, (alloc.u_a, alloc.u_b), plant.surface, motor_limit)
    controller._delta_cmd = trim
    if not baseline_pi:
        observer = controller.attitude.model
        observer.chain.gimbal.delta[:] = trim
        observer.chain.motor.T, observer.chain.motor.tau_p = active[1:]
        observer.active = active
        observer.history.append((-observer.history_s, trim))
    initial_command = np.r_[trim, np.clip((alloc.u_a, alloc.u_b), 0., motor_limit)]
    augmentation = (make_augmentation(controller, settings, initial_command)
                    if make_augmentation is not None else None)

    chain = ActuatorChain(plant, motor_tau_s=settings.motor_tau_s * case.get("motor_lag_scale", 1.))
    chain.gimbal.delta[:] = trim
    thrust_scale = case.get("thrust_scale", 1.)
    chain.motor.T = active[1] * thrust_scale
    torque_scale = case.get("torque_scale", 1.)
    chain.motor.tau_p = active[2] * torque_scale
    force = tuple(case["force_n"] * direction) + (float(case.get("vertical_force_n", 0.)),)
    env = Environment([Push(study["onset_s"], study["pulse_duration_s"], force,
                            (0., 0., study["force_height_above_cg_m"]),
                            (0., 0., float(case.get("axial_torque_nm", 0.))))])
    pending = deque()
    sensor = SensorSettings.from_yaml(vehicle.raw["sensors"])
    # Isolate attitude compensation while keeping common closed altitude/XY loops.
    # Retain gyro/attitude error, use exact navigation state apart from sample delay.
    if not realistic_sensors:
        sensor = replace(sensor, height_wander_m=0., height_thrust_error_m=0., climb_noise_mps=0.,
                         horizontal_velocity_noise_mps=0.)
    estimator = VehicleEstimator(sensor, case["seed"])
    history_len = round(sensor.state_delay_s / step) + 1
    history = deque([x.copy()] * history_len, maxlen=history_len)
    total = study["onset_s"] + study["pulse_duration_s"] + study["recovery_s"]
    count = round(total / control_dt)
    cap = flight["flight"].get("cap_fraction")
    thrust_max = params.T_max if cap is None else min(params.T_max, weight * cap)
    rows = []
    stop = "window_end"
    sent = initial_command
    for k in range(count + 1):
        t = k * control_dt
        state = history[0]
        tilt = math.degrees(tilt_angle(tuple(x[6:10])))
        clearance = ground.lowest_foot(x)
        if not np.all(np.isfinite(x)):
            stop = "nonfinite"
        elif tilt >= flight["stops"]["max_tilt_deg"]:
            stop = "tilt_limit"
        elif clearance <= 0.:
            stop = "ground_intersection"

        update_ms, saturated = np.nan, False
        if stop == "window_end" and k < count:
            estimate = estimator.estimate(state[:3] - (0., 0., datum), state[3:6], state[6:10],
                                           state[10:13], t, motors_on=True,
                                           thrust_fraction=chain.motor.T / weight)
            nav = NavigationSample(t, t, *estimate.pos_i[:2], *estimate.vel_i[:2],
                                   position_valid=True, heading_valid=True, gps_valid=True,
                                   horizontal_accuracy_m=0.)
            if k == 0:
                position_hold.update(nav, t, armed=True, controlling=False)
                accepted, reason = position_hold.request(True, t)
                if not accepted:
                    raise RuntimeError(reason)
            attitude = controller.attitude
            error = math.hypot(*attitude.last_error[:2])
            alloc = attitude.last_alloc
            integrating = (not alloc.gimbal_saturated and not alloc.thrust_saturated
                           and error <= tracking_limit)
            tilt_target = position_hold.update(nav, t, armed=True, controlling=True, dt=control_dt,
                                              integrator_enabled=integrating)
            target.pitch_des, target.yaw_des = tilt_target
            started = time.perf_counter_ns()
            if augmentation is not None:
                augmentation.observe(estimate, t, control_dt)
            command = controller.update(estimate, target, control_dt, thrust_max=thrust_max)
            if augmentation is not None:
                command = augmentation.apply(command, estimate, thrust_max)
            update_ms = (time.perf_counter_ns() - started) / 1e6
            rings = (command.gimbal_inner_rad, command.gimbal_outer_rad)
            requested = physical_command(rings, (command.motor_a, command.motor_b), plant.surface, motor_limit)
            pending.append((t + settings.transport_delay_s, requested))
            saturated = command.sat_gimbal
            if research_trace:
                sent = np.r_[rings, np.clip((command.motor_a, command.motor_b), 0., motor_limit)]
        dx, dy = (0., 0.) if baseline_pi else controller.attitude.eso.disturbance
        rows.append(dict(t_s=t, x_m=x[0], y_m=x[1],
                         xy_m=float(np.linalg.norm(x[:2])), height_m=x[2]-datum,
                         xy_speed_mps=float(np.linalg.norm(x[3:5])), vz_mps=x[5],
                         tilt_deg=tilt, clearance_m=clearance, sat_gimbal=saturated,
                         compensation_x=dx, compensation_y=dy, update_ms=update_ms))
        if research_trace:
            rows[-1].update(inner_deg=math.degrees(sent[0]), outer_deg=math.degrees(sent[1]),
                            motor_a=sent[2], motor_b=sent[3], applied_thrust_n=chain.motor.T,
                            axial_rate_dps=math.degrees(x[12]))
            if augmentation is not None:
                rows[-1].update(augmentation.diagnostics())
        if stop != "window_end" or k == count:
            break

        for j in range(steps_per_update):
            now = t + j * step
            while pending and pending[0][0] <= now + 1e-10:
                _, active = pending.popleft()
            delta, thrust, torque = chain.update(active[0], active[1] * thrust_scale,
                                                active[2] * torque_scale, step)
            x = rk4_step(dynamics, now, x, step, thrust, delta, plant, torque, env, chain.gimbal.accel)
            x[6:10] = quat_normalize(tuple(x[6:10]))
            history.append(x.copy())
    trace = pd.DataFrame(rows)
    return score(trace, case, method, study, stop), trace
