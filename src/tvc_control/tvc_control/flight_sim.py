"""Rehearsal of the flight test in Python.

The vehicle's own flight logic (control/flight.py, control/stops.py) runs against a plant that
has what the quick simulation (simulation.py) leaves out: the floor under the feet, the body's
reaction to the swinging motor stack, the state as PX4 delivers it (100 Hz, noisy, biased, late, with a barometer's idea of height), the delay
to the outputs, battery sag, ground effect, a thrust that is not quite what the model says,
and an autopilot that has to be armed and that disarms when told to or when the commands
stop. The plant advances in 1 ms steps, the step Gazebo uses.

What it is not: PX4. The autopilot here only arms, applies commands and disarms. The PX4
firmware itself is exercised by tools/sim/px4_sitl_tests.sh.
"""

import math
from collections import deque
from dataclasses import dataclass, replace

import numpy as np

from .config import load, load_flight, load_flight_profile, load_gains, load_stop_limits, load_vehicle_params
from .control.flight import FlightController, Pilot
from .control.mathx import quat_normalize, quat_to_euler, quat_to_rotmat, thrust_axis, tilt_angle
from .control.position import NavigationSample, PositionHoldSettings
from .control.sequence import FLY, IDLE, PHASES, LandingSettings
from .control.stops import LANDED, Stops
from .physics.actuators import ActuatorChain
from .physics.battery import BatteryState
from .physics.environment import Environment, Push, ground_from_settings, lines_from_settings
from .physics.rigidbody import dynamics, rk4_step
from .physics.sensors import PerfectEstimator, SensorSettings, VehicleEstimator

OFFBOARD_LOSS_S = 0.5       # COM_OF_LOSS_T on the Pixhawk
AIRBORNE_M = 0.005          # lowest foot this far above the floor counts as flying


@dataclass
class FlightConfig:
    """One rehearsal. None means "as in the settings files"."""

    t_final: float = 45.0
    dt: float = 0.001                   # plant step
    arm_at_s: float = 1.0
    vertical: str = None                # height, stick or fraction
    height_m: float = None
    hold_s: float = None
    thrust_fraction: float = None
    ground_reference_s: float = None   # None: real preflight setting; 0: explicit legacy fixture
    pilot_height_m: float = 0.5         # stick: height the virtual pilot holds
    pilot_fly_s: float = 20.0           # stick: and for how long, before coming down
    pilot_holds_position: bool = False  # a virtual pilot leans the vehicle back over the start
    pushes: tuple = ()
    stop_at_s: float = None             # situation 1: someone stops it
    controller_dies_at_s: float = None  # situation 3: no more commands reach the bridge
    controller_pause: tuple = None      # (at_s, for_s): the commands pause and come back
    pi_dies_at_s: float = None          # situation 3: the whole computer is gone; PX4 is on its own
    freeze_state_at_s: float = None     # situation 3: PX4's state stops arriving
    ideal_sensors: bool = False
    battery: bool = True
    battery_start_v: float = None       # pack voltage at the start; None: the fit's full voltage
    ground_effect: bool = True
    thrust_scale: float = 1.0           # real thrust as a multiple of what the thrust map says
    roll_torque_nm: float = 0.0         # constant torque about the thrust axis (unequal propellers)
    height_thrust_error_m: float = None     # barometer error at hover thrust
    setup: dict = None                  # the room; None: flight.yaml, section setup
    seed: int = 0
    extra_state_delay_s: float = 0.0
    extra_command_delay_s: float = 0.0
    cg_belief: float = 1.0              # the controller's CG offset as a multiple of the plant's
    gimbal_offset_deg: tuple = (0.0, 0.0)   # real ring = command + this (inner, outer): a shifted
                                            # neutral the controller does not know (12-04 gimbal)
    gps_hold_at_s: float = None         # select GPS HOLD at this time, with ideal GNSS navigation
    altitude_hold_at_s: float = None    # stick: select ALT HOLD (altitude_hold_m) and freeze the stick
    altitude_hold_m: float = 0.8
    flight_test_at_s: float = None      # request flight_test (e.g. an XZ path) at this time
    flight_test: str = ''
    operator: tuple = ()                # ((t_s, action, arg), ...): alt_on/alt_off/land/test/stop_test
    control: dict = None                # overrides of flight.yaml, section control


class _Delayed:
    """What a person saw `reaction_s` ago."""

    def __init__(self, reaction_s):
        self._seen, self._reaction_s = deque(), reaction_s

    def __call__(self, t, value):
        self._seen.append((t, value))
        while len(self._seen) > 1 and self._seen[1][0] <= t - self._reaction_s:
            self._seen.popleft()
        return self._seen[0][1]


class ThrottlePilot:
    """A stand-in for the person on the throttle stick: holds a height, late and slowly.

    The stick is the centre position plus proportional, integral and derivative action on
    the height of the feet as it was `reaction_s` ago, and it moves no faster than
    `stick_rate` per second. Nothing here is a measurement of a pilot; it is a way to ask
    whether a slow, delayed hand can hold the height at all.
    """

    def __init__(self, height_m, start_s, fly_s=20.0, reaction_s=0.25, kp=0.25, ki=0.15, kd=0.25,
                 stick_rate=1.5, climb_mps=0.10, descend_mps=0.08):
        self.height_m, self.start_s, self.fly_s = height_m, start_s, fly_s
        self.kp, self.ki, self.kd, self.stick_rate = kp, ki, kd, stick_rate
        self.climb, self.descend = climb_mps, descend_mps
        self._eye = _Delayed(reaction_s)
        self._stick = self._integral = 0.0
        self._last_t = None

    def reference(self, t):
        """Height the pilot aims for at time t [m]; negative means "put it down"."""
        if t < self.start_s:
            return -1.0
        up = min(self.height_m, self.climb * (t - self.start_s) + 0.02)
        down = self.height_m - self.descend * (t - self.start_s - self.fly_s)
        return min(up, down)

    def __call__(self, t, height, climb):
        h, v = self._eye(t, (height, climb))
        dt = 0.0 if self._last_t is None else t - self._last_t
        self._last_t = t
        ref = self.reference(t)
        if ref < -0.02:
            target = 0.0
        else:
            self._integral += (ref - h) * dt
            target = 0.5 + self.kp * (ref - h) + self.ki * self._integral - self.kd * v
        step = self.stick_rate * dt
        self._stick = min(max(min(max(target, 0.0), 1.0), self._stick - step), self._stick + step)
        return self._stick


class LeanPilot:
    """A stand-in for the person on the right stick: leans the vehicle back toward where it
    took off, on what the eye saw `reaction_s` ago. Returns (right, forward), -1 to 1."""

    def __init__(self, reaction_s=0.3, kp=0.4, kd=1.0, stick_rate=3.0):
        self.kp, self.kd, self.stick_rate = kp, kd, stick_rate
        self._eye = _Delayed(reaction_s)
        self._stick = [0.0, 0.0]
        self._last_t = None

    def __call__(self, t, x, y, vx, vy):
        x, y, vx, vy = self._eye(t, (x, y, vx, vy))
        dt = 0.0 if self._last_t is None else t - self._last_t
        self._last_t = t
        # Forward is world +x, right is world -y.
        targets = (self.kp * y + self.kd * vy, -(self.kp * x + self.kd * vx))
        for i, target in enumerate(targets):
            step = self.stick_rate * dt
            self._stick[i] = min(max(min(max(target, -1.0), 1.0), self._stick[i] - step),
                                 self._stick[i] + step)
        return tuple(self._stick)


def simulate_flight(cfg: FlightConfig = None, vparams=None, gains=None):
    """Run one rehearsal. Returns a dict of arrays sampled at the control rate, the list of
    events (time, text) and scalar metrics under 'metrics'."""
    cfg = cfg or FlightConfig()
    vehicle, flight = load(), load_flight()
    plant = vparams or load_vehicle_params()
    plant = replace(plant, aero_enabled=cfg.ground_effect or plant.aero_enabled,
                    cd=plant.cd if plant.aero_enabled else 0.0)
    gains = gains or load_gains()
    weight = plant.m * plant.g

    profile = load_flight_profile(
        flight, **{key: getattr(cfg, key) for key in ("vertical", "height_m", "hold_s", "thrust_fraction",
                                                    "ground_reference_s")
                   if getattr(cfg, key) is not None})
    # The controller's model of the vehicle: the plant, except for what it believes about the CG.
    believed = replace(plant, cg_trim_x=plant.cg_trim_x * cfg.cg_belief,
                       cg_trim_y=plant.cg_trim_y * cfg.cg_belief)
    controller = FlightController(believed, gains, profile,
        position_hold_settings=PositionHoldSettings(**flight.get("navigation", {})),
        landing_settings=LandingSettings(**flight.get("landing", {})),
        **{**flight["control"], **(cfg.control or {})})
    controller.warm_up()
    stops = Stops(load_stop_limits(flight))

    sensors = SensorSettings.from_yaml(vehicle.raw["sensors"])
    if cfg.height_thrust_error_m is not None:
        sensors = replace(sensors, height_thrust_error_m=cfg.height_thrust_error_m)
    estimator = PerfectEstimator() if cfg.ideal_sensors else VehicleEstimator(sensors, cfg.seed)
    state_delay = sensors.state_delay_s + cfg.extra_state_delay_s
    command_delay = sensors.command_delay_s + cfg.extra_command_delay_s
    sample_every = max(int(round(1.0 / (sensors.rate_hz * cfg.dt))), 1)
    dt_ctrl = sample_every * cfg.dt

    setup = flight["setup"] if cfg.setup is None else cfg.setup
    ground = ground_from_settings(vehicle)
    tethers = lines_from_settings(vehicle, setup)
    env = Environment([ground] + tethers + list(cfg.pushes))

    md = vehicle.motor_dynamics
    battery = None
    if cfg.battery:
        b = md["battery"]
        battery = BatteryState(v_full=cfg.battery_start_v or b["v_full_v"], v_per_mah=b["v_per_mah"],
                               capacity_mah=b["capacity_mah"],
                               thrust_sensitivity_n_per_v=b["thrust_sensitivity_n_per_v"],
                               v_ref=b["v_full_v"])
    chain = ActuatorChain(plant, motor_model=md["model"], motor_tau_s=md["tau_s"],
                          motor_deadtime_s=md["deadtime_s"], battery=battery,
                          current_per_n=md.get("peak_current_a", 34.7) / plant.T_max)

    throttle_pilot = None
    if profile.vertical == "stick":
        throttle_pilot = ThrottlePilot(cfg.pilot_height_m, cfg.arm_at_s + profile.spool_s + 1.0,
                                       fly_s=cfg.pilot_fly_s)
    lean_pilot = LeanPilot() if cfg.pilot_holds_position else None

    x = np.concatenate([(0.0, 0.0, ground.standing_height(weight)), np.zeros(3),
                        [1.0, 0.0, 0.0, 0.0], np.zeros(3)])

    states, commands = deque(), deque()         # (arrival time, payload) in transit
    applied = None                              # the command the autopilot is applying
    armed = arm_sent = False
    last_command_rx = last_bridge_rx = None
    last_state_stamp = None
    events, rows = [], []
    delta, thrust, tau_p = np.zeros(2), 0.0, 0.0
    feet_z = 0.0
    seq = None
    pilot = Pilot()
    height_est = 0.0
    altitude_requested = test_requested = False
    operator_queue = sorted(cfg.operator)
    held_throttle = None

    def event(t, text):
        events.append((round(t, 3), text))

    n_steps = int(round(cfg.t_final / cfg.dt))
    for k in range(n_steps):
        t = k * cfg.dt
        sample = k % sample_every == 0
        pi_alive = cfg.pi_dies_at_s is None or t < cfg.pi_dies_at_s
        if sample:
            feet_z = ground.lowest_foot(x)

        # --- PX4 samples the state; the sample travels to the Pi ------------------------
        if sample and (cfg.freeze_state_at_s is None or t < cfg.freeze_state_at_s):
            est = estimator.estimate(x[0:3], x[3:6], quat_normalize(x[6:10]), x[10:13], t,
                                     motors_on=thrust > 0.3, thrust_fraction=thrust / weight)
            states.append((t + state_delay, est))

        # --- the Pi: the bridge checks each state, the controller answers it -----------------
        stops.set_armed(armed)
        while pi_alive and states and states[0][0] <= t + 1e-9:
            _, est = states.popleft()
            step_dt = dt_ctrl if last_state_stamp is None else est.stamp_s - last_state_stamp
            last_state_stamp = est.stamp_s
            if stops.check_tilt(est.quat):
                event(t, "stop: " + stops.reason)
            if cfg.controller_dies_at_s is not None and t >= cfg.controller_dies_at_s:
                continue
            if cfg.controller_pause and 0.0 <= t - cfg.controller_pause[0] < cfg.controller_pause[1]:
                continue
            if throttle_pilot is not None:
                pilot.throttle = throttle_pilot(t, feet_z, float(x[5]))
            if lean_pilot is not None:
                pilot.right, pilot.forward = lean_pilot(t, x[0], x[1], x[3], x[4])
            navigation = None
            if cfg.gps_hold_at_s is not None:
                navigation = NavigationSample(t, t, est.pos_i[0], est.pos_i[1], est.vel_i[0], est.vel_i[1],
                                              True, True, True, 0.5)
                if t >= cfg.gps_hold_at_s and not controller.position_hold.enabled:
                    controller.request_position_hold(True, now_s=t)
                    event(t, "GPS HOLD selected")
            if throttle_pilot is not None and cfg.altitude_hold_at_s is not None and t >= cfg.altitude_hold_at_s:
                if controller.altitude_hold_status()['enabled'] or controller.landing_status()['enabled'] or altitude_requested:
                    if held_throttle is not None:
                        pilot.throttle = held_throttle  # hands still on the stick: no override
                elif not altitude_requested:
                    altitude_requested = True
                    held_throttle = pilot.throttle
                    accepted, reason = controller.request_altitude_hold(True, cfg.altitude_hold_m)
                    event(t, "ALT HOLD %s: %s" % ('on' if accepted else 'refused', reason))
            while operator_queue and t >= operator_queue[0][0]:
                _, action, arg = operator_queue.pop(0)
                if action == 'alt_on':
                    accepted, reason = controller.request_altitude_hold(True, arg)
                elif action == 'alt_off':
                    accepted, reason = controller.request_altitude_hold(False)
                elif action == 'land':
                    accepted, reason = controller.request_landing(True)
                elif action == 'stop_test':
                    accepted, reason = controller.stop_test()
                else:
                    accepted, reason = controller.request_test(arg)
                event(t, "%s %s: %s %s" % (action.upper(), arg or '', 'accepted' if accepted else 'refused', reason))
            if cfg.flight_test_at_s is not None and t >= cfg.flight_test_at_s and not test_requested:
                test_requested = True
                accepted, reason = controller.request_test(cfg.flight_test)
                event(t, "TEST %s %s: %s" % (cfg.flight_test, 'accepted' if accepted else 'refused', reason))
            cmd, seq = controller.step(est, step_dt, engaged=armed and not stops.active, pilot=pilot,
                                       armed=armed, now_s=t, navigation=navigation)
            height_est = est.pos_i[2] - controller.sequence.ground_z
            if seq.finished and stops.stop(LANDED):
                event(t, "landed")
            last_bridge_rx = t
            commands.append((t + command_delay, cmd))
        if pi_alive:
            if cfg.stop_at_s is not None and t >= cfg.stop_at_s and stops.stop("operator stop"):
                event(t, "stop: " + stops.reason)
            if last_bridge_rx is not None and stops.check_link(t - last_bridge_rx):
                event(t, "stop: " + stops.reason)

        # --- the autopilot: arm, apply, disarm ---------------------------------------------
        while pi_alive and commands and commands[0][0] <= t + 1e-9:
            applied = commands.popleft()[1]
        if pi_alive and last_bridge_rx is not None:
            # The bridge keeps PX4's offboard signal up while it waits for the controller, and
            # PX4 goes on applying the last command: only a dead Pi makes PX4 itself give up.
            last_command_rx = t
        offboard = last_command_rx is not None and t - last_command_rx < OFFBOARD_LOSS_S
        height_reference = controller.sequence.height_reference
        reference_ready = (profile.vertical != "height" or height_reference is None
                           or height_reference.ready)
        if not armed and not arm_sent and t >= cfg.arm_at_s and offboard and reference_ready:
            armed = arm_sent = True
            event(t, "armed")
        if armed and pi_alive and stops.active:
            armed = False
            event(t, "disarmed: " + stops.reason)
        elif armed and not offboard:
            armed = False
            event(t, "disarmed by PX4: no setpoints for %.1f s" % OFFBOARD_LOSS_S)

        # --- actuators and plant ---------------------------------------------------------
        if armed and applied is not None:
            t_cmd, q_cmd = plant.surface.forward_norm(2.0 * applied.motor_a - 1.0,
                                                      2.0 * applied.motor_b - 1.0)
            delta_cmd = (applied.gimbal_inner_rad, applied.gimbal_outer_rad)
        else:
            t_cmd, q_cmd, delta_cmd = 0.0, 0.0, (0.0, 0.0)
        delta_cmd = (delta_cmd[0] + math.radians(cfg.gimbal_offset_deg[0]),
                     delta_cmd[1] + math.radians(cfg.gimbal_offset_deg[1]))
        delta, thrust, tau_p = chain.update(delta_cmd, max(t_cmd, 0.0) * cfg.thrust_scale, q_cmd, cfg.dt)
        disturbance = cfg.roll_torque_nm if thrust > 0.5 * weight else 0.0
        x = rk4_step(dynamics, t, x, cfg.dt, thrust, delta, plant, tau_p + disturbance, env,
                     chain.gimbal.accel)
        x[6:10] = quat_normalize(x[6:10])
        env.step(x)

        if sample:
            pitch, yaw, roll = (math.degrees(a) for a in quat_to_euler(x[6:10]))
            c = applied if (armed and applied is not None) else None
            flying = seq is not None and seq.mode != "off"
            rows.append((
                t, x[2], x[0], x[1], pitch, yaw, roll,
                math.degrees(delta[1]), math.degrees(delta[0]), thrust, tau_p,
                math.degrees(x[10]), math.degrees(x[11]), math.degrees(x[12]),
                c.motor_a if c else 0.0, c.motor_b if c else 0.0,
                math.degrees(c.gimbal_outer_rad) if c else 0.0,
                math.degrees(c.gimbal_inner_rad) if c else 0.0,
                feet_z, height_est, controller.height_m if flying and seq.mode == "height" else float("nan"),
                x[5], math.degrees(tilt_angle(x[6:10])), thrust_tilt_deg(x[6:10], delta),
                max((tether.tension(x) for tether in tethers), default=0.0),
                battery.voltage if battery else float("nan"),
                pilot.throttle if pilot.throttle is not None else float("nan"),
                pilot.right, pilot.forward,
                float(armed), float(bool(c and c.sat_gimbal)),
                PHASES.index(seq.phase if seq is not None else IDLE),
                (controller.position_hold.commanded_xy or (float("nan"),))[0],
                controller.xz_offset_m,
            ))
        if not np.isfinite(x).all():
            raise RuntimeError("rehearsal diverged at t=%.3f s" % t)

    names = ("t_s", "z_m", "x_m", "y_m", "pitch_deg", "yaw_deg", "roll_deg",
             "gimbal_outer_deg", "gimbal_inner_deg", "thrust_N", "tau_p_Nm",
             "rate_x_dps", "rate_y_dps", "rate_z_dps", "motor_a", "motor_b",
             "gimbal_outer_cmd_deg", "gimbal_inner_cmd_deg", "feet_m", "height_est_m", "height_target_m",
             "climb_mps", "tilt_deg", "thrust_tilt_deg", "tether_N", "battery_V", "throttle",
             "stick_right", "stick_forward", "armed", "sat_gimbal", "phase",
             "target_x_m", "xz_offset_m")
    data = np.array(rows, dtype=float)
    result = {name: data[:, i] for i, name in enumerate(names)}
    result["events"] = events
    result["metrics"] = _metrics(result, events, stops, weight)
    result["profile"] = profile
    return result


def thrust_tilt_deg(quat, delta):
    """Angle between the gimballed thrust axis and the world vertical [deg]."""
    n = thrust_axis((float(delta[0]), float(delta[1])))
    row = quat_to_rotmat(quat_normalize(quat))[2]
    return math.degrees(math.acos(max(-1.0, min(1.0, row[0] * n[0] + row[1] * n[1] + row[2] * n[2]))))


def _metrics(r, events, stops, weight):
    t, feet, tilt = r["t_s"], r["feet_m"], r["tilt_deg"]
    airborne = feet > AIRBORNE_M
    flying = airborne & (r["phase"] == PHASES.index(FLY))
    m = {
        "armed_s": next((e[0] for e in events if e[1] == "armed"), None),
        "liftoff_s": float(t[airborne][0]) if airborne.any() else None,
        "touchdown_s": float(t[airborne][-1]) if airborne.any() else None,
        "airborne_s": float(airborne.sum() * (t[1] - t[0])),
        "max_feet_m": float(feet.max()),
        "end": stops.reason,
        "end_s": next((e[0] for e in events if e[1].startswith(("stop", "landed", "disarmed"))), None),
        "max_tilt_deg": float(tilt.max()),
        "drift_max_m": float(np.hypot(r["x_m"], r["y_m"]).max()),
        "final_tilt_deg": float(tilt[-1]),
        "battery_end_V": float(r["battery_V"][-1]),
    }
    if airborne.any():
        last = np.nonzero(airborne)[0][-1]
        m["touchdown_speed_mps"] = float(-r["climb_mps"][max(last - 10, 0):last + 1].min())
        m["heading_change_deg"] = float(np.ptp(np.unwrap(np.radians(r["roll_deg"][airborne]))) * 180 / math.pi)
    if flying.any():
        m.update(
            fly_feet_mean_m=float(feet[flying].mean()),
            fly_feet_std_m=float(feet[flying].std()),
            fly_feet_min_m=float(feet[flying].min()),
            fly_feet_max_m=float(feet[flying].max()),
            fly_tilt_rms_deg=float(np.sqrt(np.mean(tilt[flying] ** 2))),
            fly_tilt_max_deg=float(tilt[flying].max()),
            fly_thrust_tilt_rms_deg=float(np.sqrt(np.mean(r["thrust_tilt_deg"][flying] ** 2))),
            fly_thrust_fraction=float(r["thrust_N"][flying].mean() / weight),
            fly_drift_max_m=float(np.hypot(r["x_m"][flying], r["y_m"][flying]).max()),
            gimbal_sat_frac=float(r["sat_gimbal"][flying].mean()),
        )
    return m


def push(start_s, duration_s, newtons, azimuth_deg=0.0, height_above_cg_m=0.3):
    """A sideways push on the body: `newtons` toward `azimuth_deg` (world, from +x toward +y),
    applied `height_above_cg_m` up the thrust axis from the CG."""
    a = math.radians(azimuth_deg)
    return Push(start_s, duration_s, force_i=(newtons * math.cos(a), newtons * math.sin(a), 0.0),
                at_b=(0.0, 0.0, height_above_cg_m))
