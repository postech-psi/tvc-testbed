"""Load manually maintained vehicle settings and controller gains. Units become SI here."""
import os
import math
from pathlib import Path
from dataclasses import dataclass

import yaml

_DEFAULT_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                             "settings", "vehicle.yaml")

# The axis convention the YAML (and therefore every consumer) is written in.
# See docs/GUIDE.md. Loading a file that predates or postdates the rename
# must fail loudly rather than reinterpret its numbers under the wrong names.
SUPPORTED_AXIS_CONVENTIONS = ("rocket_v2",)


def gazebo_directory():
    """Find Gazebo assets in a source checkout or a colcon installation."""
    source = Path(__file__).resolve().parents[1] / "gazebo"
    if source.is_dir():
        return source
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory("tvc_control")) / "gazebo"


@dataclass
class Vehicle:
    """Flattened, unit-normalized view of settings/vehicle.yaml.

    Lengths are METERS, masses kg, inertia kg*m^2, angles as noted. The raw
    nested dict is kept on .raw for fields without a convenience accessor
    (PWM maps, rotor drag coefficients, etc.)."""
    mass: float
    cg: tuple            # (x, y, z) meters
    Ix: float
    Iy: float
    Iz: float
    Ixy: float
    Ixz: float
    Iyz: float
    rotor_z: float       # meters
    lever_arm_mode: str
    L: float             # meters, derived from mode
    gimbal_max_deg: float
    gimbal_rate_max_deg: float
    gimbal_deadtime_s: float
    max_rot_velocity: float
    motor_constant: float
    moment_constant: float
    thrust_at_max_n: float
    tau_p_max_nm: float  # N.m, optional hard cap on roll torque, or None
    surface: dict        # measured (PWM A, PWM B) -> (thrust, torque) cubic fit
    gimbal_axes: dict    # per-axis measured gimbal data ('inner' / 'outer')
    motor_dynamics: dict # measured motor lag / sag / derating
    g: float
    raw: dict

    @property
    def weight_n(self):
        """Vehicle weight in newtons, mass * gravity."""
        return self.mass * self.g


def load(path=None):
    """Parse settings/vehicle.yaml into a Vehicle. Raises on a missing/invalid
    lever_arm_mode rather than silently guessing a lever arm."""
    path = path or _DEFAULT_PATH
    if not os.path.isfile(path):
        raise FileNotFoundError(
            "Vehicle settings not found: %s" % path)
    with open(path, encoding="utf-8") as f:
        d = yaml.safe_load(f)

    conv = d.get("axis_convention", "rocket_v2")
    if conv not in SUPPORTED_AXIS_CONVENTIONS:
        raise ValueError(
            "unknown axis_convention %r in %s -- see docs/GUIDE.md"
            % (conv, path))

    mp = d["mass_properties"]
    cg_m = tuple(v / 1000.0 for v in mp["cg_mm"])
    I = mp["inertia_kg_m2"]

    geom = d["geometry"]
    rotor_z = geom["rotor_z_mm"] / 1000.0
    mode = geom["lever_arm_mode"]
    if mode == "pivot":
        L = cg_m[2]
    elif mode == "rotor_plane":
        L = cg_m[2] - rotor_z
    else:
        raise ValueError(
            "geometry.lever_arm_mode must be 'pivot' or 'rotor_plane', got %r"
            % mode)

    gim = d["gimbal"]
    rot = d["rotors"]

    return Vehicle(
        mass=mp["mass_kg"],
        cg=cg_m,
        Ix=I["ixx"], Iy=I["iyy"], Iz=I["izz"],
        Ixy=I["ixy"], Ixz=I["ixz"], Iyz=I["iyz"],
        rotor_z=rotor_z,
        lever_arm_mode=mode,
        L=L,
        gimbal_max_deg=gim["max_deg"],
        gimbal_rate_max_deg=gim["rate_max_deg"],
        gimbal_deadtime_s=gim.get("deadtime_s", 0.0) + gim.get("flight_extra_deadtime_s", 0.0),
        max_rot_velocity=rot["max_rot_velocity"],
        motor_constant=rot["motor_constant"],
        moment_constant=rot["moment_constant"],
        thrust_at_max_n=rot["thrust_at_max_n"],
        tau_p_max_nm=rot.get("tau_p_max_nm"),
        surface=d.get("thrust_torque_surface") or {},
        gimbal_axes=gim.get("axes") or {},
        motor_dynamics=d.get("motor_dynamics") or {},
        g=d["env"]["gravity"],
        raw=d,
    )


def load_vehicle_params(path=None):
    """Build the flight code's VehicleParams from the YAML. Call once, at startup.

    This is the ONLY supported way to obtain a VehicleParams. The dataclass has
    no defaults for physical quantities on purpose -- constructing one without
    numbers is a TypeError rather than a silently wrong vehicle.
    """
    from .control.params import VehicleParams
    from .control.effectiveness import ThrustTorqueSurface, GimbalAxisMap

    v = load(path)

    surface = None
    spec = v.surface or {}
    if spec.get("type") == "cubic_ab":
        surface = ThrustTorqueSurface(
            spec["thrust_n"], spec["torque_nm"],
            pwm_offset=spec.get("pwm_offset", 1500.0),
            pwm_scale=spec.get("pwm_scale", 500.0),
            pwm_min=spec.get("pwm_min", 1000.0),
            pwm_max=spec.get("pwm_max", 2000.0),
        )

    axes = {k: GimbalAxisMap(
        a["gain_deg_per_us"], a["neutral_pwm"], a["min_deg"], a["max_deg"],
        a.get("rate_max_deg", 180.0), a.get("natural_hz", 0.0), a.get("damping", 1.0),
        a.get("reaction_inertia_kg_m2", 0.0),
        high_pwm_extension=(None if a.get("high_pwm_extension") is None else
                            (a["high_pwm_extension"]["start_us"], a["high_pwm_extension"]["end_us"],
                             a["high_pwm_extension"]["end_deg"])),
    ) for k, a in (v.gimbal_axes or {}).items()} or None

    aero = v.raw.get("aero") or {}
    # The measured lateral CG offset is part of the plant (as in the Gazebo model), and the
    # allocation compensates the same offset unless geometry.compensate_cg_offset is false.
    compensate = bool(v.raw["geometry"].get("compensate_cg_offset", True))

    return VehicleParams(
        m=v.mass, Ix=v.Ix, Iy=v.Iy, Iz=v.Iz,
        Ixy=v.Ixy, Ixz=v.Ixz, Iyz=v.Iyz,
        L=v.L,
        aero_enabled=bool(aero.get("enabled", False)),
        cd=float(aero.get("cd", 0.0)),
        ref_area=float(aero.get("ref_area_m2", 0.0)),
        rho=float(aero.get("air_density", 1.225)),
        rotor_radius=float(aero.get("rotor_radius_m", 0.0)),
        rotor_below_cg=v.cg[2] - v.rotor_z,
        dx=-v.cg[0], dy=-v.cg[1],
        cg_trim_x=v.cg[0] if compensate else 0.0,
        cg_trim_y=v.cg[1] if compensate else 0.0,
        T_max=v.thrust_at_max_n,
        gimbal_max_deg=v.gimbal_max_deg,
        gimbal_rate_max_deg=v.gimbal_rate_max_deg,
        gimbal_deadtime_s=v.gimbal_deadtime_s,
        k_moment=v.moment_constant,
        tau_p_max=v.tau_p_max_nm,
        surface=surface,
        gimbal_axes=axes,
        lateral_moment_response=(v.raw.get("allocation") or {}).get(
            "lateral_moment_response", ((1.0, 0.0), (0.0, 1.0))),
        g=v.g,
    )


_PX4_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                         "settings", "px4.yaml")


def load_px4(path=None):
    """Read settings/px4.yaml: mounting, heading reference and PX4 output assignments."""
    with open(path or _PX4_PATH, encoding="utf-8") as f:
        d = yaml.safe_load(f)
    mounting = d["mounting"]
    for key in ("forward_to_body_x_deg", "forward_azimuth_from_leg1_deg",
                "gps_forward_azimuth_from_leg1_deg"):
        if key in mounting and not math.isfinite(float(mounting[key])):
            raise ValueError("mounting.%s must be finite" % key)
    if d["heading_reference"] not in ("start", "north"):
        raise ValueError("heading_reference must be 'start' or 'north', got %r"
                         % d["heading_reference"])
    for name, s in d["servos"].items():
        if not s["pwm_min"] < s["pwm_center"] < s["pwm_max"]:
            raise ValueError("servo %r needs pwm_min < pwm_center < pwm_max" % name)
    if not 0 <= int(d.get("rc", {}).get("kill_aux", 0)) <= 6:
        raise ValueError("rc.kill_aux must be 0 (not mapped) or 1 to 6")
    return d


_FLIGHT_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                            "settings", "flight.yaml")


def load_flight(path=None):
    """Read settings/flight.yaml: the stops, the flight profile, the control settings and
    the simulated room."""
    filename = path or _FLIGHT_PATH
    with open(filename, encoding="utf-8") as f:
        settings = yaml.safe_load(f)
    model_file = settings.get('residual_model_file')
    if model_file:
        if os.path.basename(model_file) != model_file:
            raise ValueError('residual_model_file must name a file beside flight.yaml')
        with open(os.path.join(os.path.dirname(filename), model_file), encoding='utf-8') as source:
            settings['attitude_candidates']['residual'] = yaml.safe_load(source)
    return settings


def load_flight_profile(flight=None, **overrides):
    """FlightProfile from the flight section of flight.yaml.

    overrides replace single settings, for a rehearsal or a launch argument."""
    from .control.sequence import FlightProfile

    profile = dict((flight or load_flight())["flight"])
    profile.update(overrides)
    return FlightProfile(**profile)


def load_stop_limits(flight=None):
    """StopLimits from the stops section of flight.yaml."""
    from .control.stops import StopLimits

    return StopLimits(**(flight or load_flight())["stops"])


_GAINS_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           "settings", "gains.yaml")


def load_gains(profile=None, path=None):
    """Build ControlGains from a named profile in settings/gains.yaml.

    profile=None takes the file's own default_profile, so switching the whole
    project between gain sets is a one-line edit in one file rather than a
    search for constructor call sites.
    """
    from .control.params import ControlGains

    path = path or _GAINS_PATH
    if not os.path.isfile(path):
        raise FileNotFoundError("settings/gains.yaml not found at %s" % path)
    with open(path, encoding="utf-8") as f:
        d = yaml.safe_load(f)

    name = profile or d.get("default_profile")
    profiles = d.get("profiles") or {}
    if name not in profiles:
        raise ValueError("unknown gain profile %r; have %s"
                         % (name, sorted(profiles)))
    p = profiles[name]
    att, ax = p["attitude"], p["roll"]
    alt, pos = p["altitude"], p["position"]
    return ControlGains(
        kp_angle=att["kp_angle"], kp_rate=att["kp_rate"],
        ki_rate=att["ki_rate"], kd_rate=att["kd_rate"], i_limit=att["i_limit"],
        command_lowpass_hz=att.get("command_lowpass_hz", 0.0),
        kp_angle_roll=ax["kp_angle"], kp_rate_roll=ax["kp_rate"],
        ki_rate_roll=ax["ki_rate"], kd_rate_roll=ax["kd_rate"],
        i_limit_roll=ax["i_limit"],
        command_lowpass_hz_roll=ax.get("command_lowpass_hz", 0.0),
        kp_alt=alt["kp_alt"], kp_vz=alt["kp_vz"], ki_vz=alt["ki_vz"],
        kd_vz=alt["kd_vz"], i_limit_vz=alt["i_limit_vz"], vz_max=alt["vz_max"],
        kp_pos=pos["kp_pos"], kd_pos=pos["kd_pos"],
        max_tilt_deg=pos["max_tilt_deg"],
        i_accel_limit=att.get("i_accel_limit"),
    )
