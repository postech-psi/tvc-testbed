"""Build Gazebo XML from manually entered vehicle settings. Never reads CAD geometry."""
import re
import xml.etree.ElementTree as ET

import numpy as np

from tvc_control import config as vp

# --- stand-in parts (small; subtracted from base_link) -----------------------
# base_link carries the WHOLE vehicle. The parts below are split off only because they must
# move on their own (the two gimbal rings, the two propellers) or touch the ground (the legs).
# Their heights, the leg geometry and the masses come from settings/vehicle.yaml, section
# gazebo_model. The own inertias here are NOT measured: nominal placeholders [kg m^2]. (The
# legs' own inertia is computed from their geometry and mass instead.)
RING_OWN = {"outer_gimbal": (1.0e-5, 1.0e-5, 1.5e-5), "inner_gimbal": (1.2e-5, 1.2e-5, 1.4e-5)}
ROTOR_OWN = (9.0e-6, 9.0e-6, 1.7e-5)    # spin inertia keeps the motor model well behaved


# Gimbal plugin gains: d*dt/I = 2*zeta*wn*0.001 = 0.64.
# These differ from the analytic servo delay/slew model; see docs/GUIDE.md.
WORLD_STEP_S = 0.001
SERVO_WN_RAD_S = 400.0      # 64 Hz; settles in 12.5 ms vs the modelled 30 ms
SERVO_ZETA = 0.8            # 2*zeta*wn*dt = 0.64, inside 1
SERVO_CMD_MAX_NM = 5.0      # matches the joint effort limit; never reached now


def leg_geometry(spec):
    """Collision geometry and mass properties of the legs, from the gazebo_model.legs settings.

    Each leg is a thin tube from its hinge pin (radius r_h, height z_h above the pivot) outward
    and downward to the foot, at the splay angle from the vehicle axis. The tube axis points up
    and toward the vehicle axis, so with the SDF pose convention (rotation = Rz(yaw) Ry(pitch),
    cylinder axis = local z) the pitch is -splay and the yaw is the leg's azimuth. Metres, radians.
    """
    length = spec["length_mm"] / 1000.0
    splay = np.deg2rad(spec["splay_deg"])
    r_h, z_h = spec["hinge_radius_mm"] / 1000.0, spec["hinge_z_mm"] / 1000.0
    r_f, z_f = r_h + length * np.sin(splay), z_h - length * np.cos(splay)
    azimuth = np.deg2rad(spec["azimuth_deg"])
    r_c, z_c = (r_h + r_f) / 2, (z_h + z_f) / 2
    centres = [np.array([r_c * np.cos(a), r_c * np.sin(a), z_c]) for a in azimuth]
    origin = np.mean(centres, axis=0)                  # the legs link sits at their centroid
    m_leg = spec["mass_kg"] / len(azimuth)
    inertia = np.zeros((3, 3))
    rods = []
    for a, c in zip(azimuth, centres):
        d = np.array([-np.sin(splay) * np.cos(a), -np.sin(splay) * np.sin(a), np.cos(splay)])
        rel = c - origin
        inertia += (m_leg * length ** 2 / 12.0 * (np.eye(3) - np.outer(d, d))
                    + m_leg * (rel @ rel * np.eye(3) - np.outer(rel, rel)))
        rods.append((rel, -splay, a))                  # pose in the legs link: position, pitch, yaw
    return dict(pos=origin, inertia=inertia, rods=rods, length=length,
                radius=spec["tube_radius_mm"] / 1000.0, foot_radius=r_f, foot_z=z_f,
                hinge_radius=r_h, hinge_z=z_h)


def parts(v):
    """The stand-in parts as (name, mass [kg], position [m], own inertia 3x3 [kg m^2]).

    Positions are in the model frame (origin at the gimbal pivot, +z along the thrust axis)."""
    g = v.raw["gazebo_model"]
    legs = leg_geometry(g["legs"])

    def on_axis(z_mm):
        return np.array([0.0, 0.0, z_mm / 1000.0])

    return [
        ("legs_link", g["legs"]["mass_kg"], legs["pos"], legs["inertia"]),
        ("outer_gimbal", g["outer_ring"]["mass_kg"], on_axis(0.0), np.diag(RING_OWN["outer_gimbal"])),
        ("inner_gimbal", g["inner_ring"]["mass_kg"], on_axis(0.0), np.diag(RING_OWN["inner_gimbal"])),
        ("rotor_a", g["rotor_a"]["mass_kg"], on_axis(g["rotor_a"]["z_mm"]), np.diag(ROTOR_OWN)),
        ("rotor_b", g["rotor_b"]["mass_kg"], on_axis(g["rotor_b"]["z_mm"]), np.diag(ROTOR_OWN)),
    ]


def ring_inertia(axis, ring, tokens):
    """Inertia [kg.m^2] the named gimbal ring must swing, about its own axis.

    Every part outboard of the joint, each with its parallel-axis term. Both joint axes pass
    through the pivot, which is the origin.
    """
    outboard = {"outer": ("outer_gimbal", "inner_gimbal", "rotor_a", "rotor_b"),
                "inner": ("inner_gimbal", "rotor_a", "rotor_b")}[ring]
    k = 0 if axis == "x" else 1
    unit = np.eye(3)[k]
    i = 0.0
    for name, mass, pos, own in tokens:
        if name in outboard:
            perp = pos - np.dot(pos, unit) * unit
            i += own[k, k] + mass * np.dot(perp, perp)
    return i


def servo_gains(ring, tokens):
    """(p_gain, d_gain) for one ring: critically-ish damped, step-stable."""
    inertia = ring_inertia("x" if ring == "outer" else "y", ring, tokens)
    return (inertia * SERVO_WN_RAD_S ** 2,
            2.0 * SERVO_ZETA * inertia * SERVO_WN_RAD_S)


def _parallel(m, r):
    """Parallel-axis contribution m*((r.r)I - r x r) for a point/body at offset r."""
    r = np.asarray(r, float)
    return m * (np.dot(r, r) * np.eye(3) - np.outer(r, r))


def solve_base_link(v, tokens=None):
    """Solve base_link (mass, position, inertia-about-itself) so the composite of
    base_link + the stand-in parts equals the target (v.mass, v.cg, full I tensor)."""
    tokens = parts(v) if tokens is None else tokens
    C = np.array(v.cg, float)
    I_full = np.array([
        [v.Ix,  v.Ixy, v.Ixz],
        [v.Ixy, v.Iy,  v.Iyz],
        [v.Ixz, v.Iyz, v.Iz],
    ])

    tok_mass = sum(t[1] for t in tokens)
    base_mass = v.mass - tok_mass
    if base_mass <= 0:
        raise ValueError("stand-in part masses (%.3f) exceed total (%.3f)"
                         % (tok_mass, v.mass))

    # First moment: M*C = base_mass*base_pos + sum(tok_mass*tok_pos)
    tok_moment = sum(t[1] * np.asarray(t[2], float) for t in tokens)
    base_pos = (v.mass * C - tok_moment) / base_mass

    # Inertia about the true CG: I_full = I_base_own + base parallel term
    #   + sum(tok_own + tok parallel term).  Solve for I_base_own.
    I_base_own = I_full.copy()
    I_base_own -= _parallel(base_mass, base_pos - C)
    for _name, m, pos, own in tokens:
        I_base_own -= own + _parallel(m, np.asarray(pos, float) - C)
    return base_mass, base_pos, I_base_own


def _xml_safe(text):
    """Make the document well-formed, then prove it.

    XML forbids `--` inside a comment. This project writes `--` as an em dash
    in prose, the prose goes into SDF comments, and gz-sim's parser (TinyXML2)
    accepts it -- so the model loaded fine while being invalid XML that
    ElementTree refuses outright. That is a trap for every future tool that
    wants to read the SDF as XML rather than by regex, which is how the existing
    checks read it and how they missed this.

    Authors keep writing `--`; this collapses it to a single dash inside
    comments only, and parses the result so the artefact can never ship broken.
    """
    out, i = [], 0
    while True:
        a = text.find("<!--", i)
        if a < 0:
            out.append(text[i:])
            break
        b = text.index("-->", a)
        out.append(text[i:a + 4])
        out.append(text[a + 4:b].replace("--", "-"))
        out.append("-->")
        i = b + 3
    doc = "".join(out)
    ET.fromstring(doc)          # raises if anything else is malformed too
    return doc


def _inertia_xml(I):
    return ("        <inertia>\n"
            "          <ixx>%.6e</ixx><iyy>%.6e</iyy><izz>%.6e</izz>\n"
            "          <ixy>%.6e</ixy><ixz>%.6e</ixz><iyz>%.6e</iyz>\n"
            "        </inertia>" % (I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]))


def _inertial_xml(mass, I):
    return ("      <inertial>\n        <mass>%.7f</mass>\n%s\n      </inertial>"
            % (mass, _inertia_xml(I)))


def _pose_xml(pos, rpy=(0.0, 0.0, 0.0)):
    return "<pose>%.7f %.7f %.7f %.7f %.7f %.7f</pose>" % (tuple(pos) + tuple(rpy))


def foot_depth(v):
    """How far the feet are below the gimbal pivot [m]."""
    legs = v.raw["gazebo_model"]["legs"]
    return (legs["length_mm"] * np.cos(np.deg2rad(legs["splay_deg"])) - legs["hinge_z_mm"]) / 1000.0


def render(v, base_mass, base_pos, I_base_own):
    r = v.raw
    rot = r["rotors"]
    gm = r["gazebo_model"]
    gmax = np.deg2rad(v.gimbal_max_deg)
    # The joint velocity limit of each ring is its MEASURED slew rate (vehicle.yaml gimbal.axes).
    # It used to be 10x the measured rate. That let the servo whip the gimbaled parts at about
    # 50 Hz, and with their real inertia (the propellers sit below the pivot) the reaction
    # torque on the body drove a gimbal limit cycle that no real servo could follow. The servo
    # dead time and the motor lag are applied before Gazebo, in ros/gazebo_bridge.py.
    slew = {ring: np.deg2rad((v.gimbal_axes.get(ring) or {}).get("rate_max_deg", v.gimbal_rate_max_deg))
            for ring in ("inner", "outer")}
    mtc = (r.get("motor_dynamics") or {}).get("gazebo_time_constant_s", 0.001)
    base_pos = np.asarray(base_pos, float)
    tokens = parts(v)
    tok = {t[0]: t for t in tokens}
    legs = leg_geometry(gm["legs"])
    rotor_radius = gm["rotor_radius_mm"] / 1000.0
    body = gm["body"]
    body_centre = np.array([0.0, 0.0, (body["bottom_z_mm"] + body["top_z_mm"]) / 2000.0])
    body_length = (body["top_z_mm"] - body["bottom_z_mm"]) / 1000.0
    to_pivot = -base_pos        # base_link's frame sits at its own CG: this maps the pivot into it

    def token_link(name):
        _n, mass, pos, own = tok[name]
        return f"      {_pose_xml(pos)}\n{_inertial_xml(mass, own)}"

    def motor_plugin(joint, link, turn, num):
        return f"""    <plugin filename="gz-sim-multicopter-motor-model-system"
            name="gz::sim::systems::MulticopterMotorModel">
      <robotNamespace>tvc_vehicle</robotNamespace>
      <jointName>{joint}</jointName>
      <linkName>{link}</linkName>
      <turningDirection>{turn}</turningDirection>
      <!-- This plugin filters rotor VELOCITY, with a 1 ms time constant: it is
           meant to be instant. The measured 100 ms thrust and torque response
           is applied to the command before it gets here (ros/gazebo_bridge.py),
           because a lag on rotor speed is not a first-order lag in thrust. -->
      <timeConstantUp>{mtc:.4f}</timeConstantUp>
      <timeConstantDown>{mtc:.4f}</timeConstantDown>
      <maxRotVelocity>{rot['max_rot_velocity']:.1f}</maxRotVelocity>
      <motorConstant>{rot['motor_constant']:.3e}</motorConstant>
      <momentConstant>{rot['moment_constant']:.4g}</momentConstant>
      <commandSubTopic>command/motor_speed</commandSubTopic>
      <motorNumber>{num}</motorNumber>
      <rotorDragCoefficient>{rot['rotor_drag_coefficient']:.3e}</rotorDragCoefficient>
      <rollingMomentCoefficient>{rot['rolling_moment_coefficient']:.3e}</rollingMomentCoefficient>
      <motorType>velocity</motorType>
    </plugin>"""

    def servo_plugin(joint, topic, ring):
        kp, kd = servo_gains(ring, tokens)
        inertia = ring_inertia("x" if ring == "outer" else "y", ring, tokens)
        return f"""    <plugin filename="gz-sim-joint-position-controller-system"
            name="gz::sim::systems::JointPositionController">
      <joint_name>{joint}</joint_name>
      <topic>{topic}</topic>
      <!-- DERIVED, not chosen. The {ring} ring swings {inertia:.3e} kg.m^2 about its
           own axis, and these are the critically-damped gains for that inertia
           at wn={SERVO_WN_RAD_S:.0f} rad/s, zeta={SERVO_ZETA}. The explicit integrator needs
           d*dt/I = {kd / inertia * WORLD_STEP_S:.2f} to stay below 1; at p=60, d=1.0 it was 11.8
           and the joint chattered hard enough to tumble the airframe. The real
           gimbal dynamics live in physics/actuators.py, not here -- this servo
           only has to be quick enough to disappear next to them.
           See generate_model.py's SERVO_* block. -->
      <p_gain>{kp:.4f}</p_gain>
      <i_gain>0.0</i_gain>
      <d_gain>{kd:.5f}</d_gain>
      <cmd_max>{SERVO_CMD_MAX_NM:.1f}</cmd_max>
      <cmd_min>-{SERVO_CMD_MAX_NM:.1f}</cmd_min>
    </plugin>"""

    leg_collisions = "\n".join(
        f"""      <collision name="leg_{i + 1}">
        {_pose_xml(rel, (0.0, pitch, yaw))}
        <geometry><cylinder><radius>{legs['radius']:.4f}</radius><length>{legs['length']:.4f}</length></cylinder></geometry>
      </collision>""" for i, (rel, pitch, yaw) in enumerate(legs["rods"]))

    return f"""<?xml version="1.0"?>
<!--
  GENERATED FILE. Do not edit by hand.
  Regenerate with:  python gazebo/generate_model.py
  Source of truth:  tvc_control/settings/vehicle.yaml

  Coaxial TVC VTVL vehicle for Gazebo Harmonic (gz-sim 8). base_link carries the
  WHOLE-vehicle mass properties solved so the composite of all links reproduces
  the settings' (mass, CG, inertia) exactly: mass {v.mass:.4f} kg,
  CG ({v.cg[0]*1000:.1f}, {v.cg[1]*1000:.1f}, {v.cg[2]*1000:.1f}) mm from the pivot, Ix={v.Ix:.6f}.
  The gimbal, rotor and leg links are small stand-in parts (see generate_model.py parts() and
  vehicle.yaml gazebo_model) subtracted from base_link, so this model no longer silently
  drifts from the controller's assumptions. Legs: feet at radius {legs['foot_radius']*1000:.1f} mm,
  {-legs['foot_z']*1000:.1f} mm below the pivot.

  Body +z is the thrust axis. rotor_a spins CCW, rotor_b CW: their reaction
  torques oppose, so a differential between them is the ONLY roll authority (the
  2-axis gimbal has none about z).
-->
<sdf version="1.9">
  <model name="tvc_vehicle">
    <pose>0 0 0 0 0 0</pose>

    <!-- ================= body (whole-vehicle mass properties) ============= -->
    <link name="base_link">
      {_pose_xml(base_pos)}
{_inertial_xml(base_mass, I_base_own)}

      <collision name="body_collision">
        {_pose_xml(body_centre + to_pivot)}
        <geometry>
          <cylinder><radius>{body['radius_mm'] / 1000.0:.4f}</radius><length>{body_length:.4f}</length></cylinder>
        </geometry>
      </collision>
      <visual name="body_visual">
        {_pose_xml(to_pivot + np.array([0.0, 0.0, gm.get('mesh_origin_z_mm', 0.0) / 1000.0]))}
        <geometry>
          <mesh>
            <uri>model://tvc_vehicle/meshes/tvc_vehicle.stl</uri>
            <scale>0.001 0.001 0.001</scale>
          </mesh>
        </geometry>
        <material>
          <ambient>0.25 0.27 0.32 1</ambient>
          <diffuse>0.45 0.5 0.58 1</diffuse>
          <specular>0.3 0.3 0.3 1</specular>
        </material>
      </visual>

      <sensor name="imu_sensor" type="imu">
        <always_on>1</always_on>
        <update_rate>250</update_rate>
        <topic>/tvc_vehicle/imu</topic>
      </sensor>
    </link>

    <!-- Legs: placeholder mass, real collision geometry for touchdown. -->
    <link name="legs_link">
{token_link("legs_link")}
{leg_collisions}
    </link>
    <joint name="legs_joint" type="fixed">
      <parent>base_link</parent>
      <child>legs_link</child>
    </joint>

    <!-- ================= gimbal ================= -->
    <link name="outer_gimbal">
{token_link("outer_gimbal")}
    </link>
    <joint name="gimbal_outer_joint" type="revolute">
      <parent>base_link</parent>
      <child>outer_gimbal</child>
      <axis>
        <xyz>1 0 0</xyz>
        <limit>
          <lower>{-gmax:.4f}</lower>
          <upper>{gmax:.4f}</upper>
          <effort>5.0</effort>
          <velocity>{slew['outer']:.4f}</velocity>
        </limit>
        <dynamics><damping>0.01</damping></dynamics>
      </axis>
    </joint>

    <link name="inner_gimbal">
{token_link("inner_gimbal")}
    </link>
    <joint name="gimbal_inner_joint" type="revolute">
      <parent>outer_gimbal</parent>
      <child>inner_gimbal</child>
      <axis>
        <xyz>0 1 0</xyz>
        <limit>
          <lower>{-gmax:.4f}</lower>
          <upper>{gmax:.4f}</upper>
          <effort>5.0</effort>
          <velocity>{slew['inner']:.4f}</velocity>
        </limit>
        <dynamics><damping>0.01</damping></dynamics>
      </axis>
    </joint>

    <!-- ================= coax rotors ================= -->
    <link name="rotor_a">
{token_link("rotor_a")}
      <visual name="rotor_a_v">
        <geometry><cylinder><radius>{rotor_radius:.4f}</radius><length>0.004</length></cylinder></geometry>
        <material><diffuse>0.1 0.6 0.9 0.6</diffuse></material>
      </visual>
    </link>
    <joint name="rotor_a_joint" type="revolute">
      <parent>inner_gimbal</parent>
      <child>rotor_a</child>
      <axis>
        <xyz>0 0 1</xyz>
        <limit><lower>-1e16</lower><upper>1e16</upper></limit>
        <dynamics><damping>0.004</damping></dynamics>
      </axis>
    </joint>

    <link name="rotor_b">
{token_link("rotor_b")}
      <visual name="rotor_b_v">
        <geometry><cylinder><radius>{rotor_radius:.4f}</radius><length>0.004</length></cylinder></geometry>
        <material><diffuse>0.9 0.3 0.1 0.6</diffuse></material>
      </visual>
    </link>
    <joint name="rotor_b_joint" type="revolute">
      <parent>inner_gimbal</parent>
      <child>rotor_b</child>
      <axis>
        <xyz>0 0 1</xyz>
        <limit><lower>-1e16</lower><upper>1e16</upper></limit>
        <dynamics><damping>0.004</damping></dynamics>
      </axis>
    </joint>

    <!-- ============ plugins (constants from settings/vehicle.yaml) ========= -->
{motor_plugin('rotor_a_joint', 'rotor_a', 'ccw', 0)}

{motor_plugin('rotor_b_joint', 'rotor_b', 'cw', 1)}

{servo_plugin('gimbal_inner_joint', '/tvc_vehicle/gimbal_inner_cmd', 'inner')}
{servo_plugin('gimbal_outer_joint', '/tvc_vehicle/gimbal_outer_cmd', 'outer')}

    <plugin filename="gz-sim-odometry-publisher-system"
            name="gz::sim::systems::OdometryPublisher">
      <odom_frame>world</odom_frame>
      <robot_base_frame>base_link</robot_base_frame>
      <odom_publish_frequency>250</odom_publish_frequency>
      <!-- MUST be 3: the default 2D mode drops z/vz and the altitude loop then
           reads z=0 forever and commands full thrust into the ground. -->
      <dimensions>3</dimensions>
    </plugin>
  </model>
</sdf>
"""


def model_xml(mesh_uri):
    """Create the model for a launch, using the configured mass and inertia."""
    v = vp.load()
    base_mass, base_pos, inertia = solve_base_link(v)
    model = _xml_safe(render(v, base_mass, base_pos, inertia))
    return model.replace("model://tvc_vehicle/meshes/tvc_vehicle.stl", mesh_uri)


def world_xml(world_text, scenario="recover"):
    """The world file with the vehicle placed for the scenario.

    recover  as the world file has it: airborne at 2 m and tilted.
    flight   upright over the origin with its feet 5 mm above the floor (it settles onto them).
    """
    if scenario == "recover":
        return world_text
    if scenario != "flight":
        raise ValueError("scenario must be 'recover' or 'flight', got %r" % scenario)
    height = foot_depth(vp.load()) + 0.005
    placed, count = re.subn(r"(<uri>model://tvc_vehicle</uri>\s*<pose>)[^<]*(</pose>)",
                            r"\g<1>0 0 %.4f 0 0 0\g<2>" % height, world_text)
    if count != 1:
        raise ValueError("could not find the vehicle's pose in the world file")
    return placed
