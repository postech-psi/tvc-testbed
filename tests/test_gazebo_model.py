"""The generated Gazebo model must describe the vehicle in vehicle.yaml: no Gazebo needed."""
import copy
from pathlib import Path
import runpy
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/tvc_control"))
from tvc_control import config

GEN = runpy.run_path(str(ROOT / "src/tvc_control/gazebo/generate_model.py"))
SETTINGS = ROOT / "src/tvc_control/tvc_control/settings/vehicle.yaml"


def _floats(text):
    return np.array([float(x) for x in text.split()])


def _rotation(roll, pitch, yaw):
    """SDF rotation: Rz(yaw) Ry(pitch) Rx(roll)."""
    cx, sx, cy, sy, cz, sz = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return rz @ ry @ rx


def build(vehicle):
    """Render the model for a Vehicle and return the parsed XML root."""
    base_mass, base_pos, inertia = GEN["solve_base_link"](vehicle)
    return ET.fromstring(GEN["_xml_safe"](GEN["render"](vehicle, base_mass, base_pos, inertia)))


def links(root):
    """name -> (position, mass, own inertia 3x3, element); every link pose here has zero rotation."""
    out = {}
    for link in root.iter("link"):
        pose = _floats(link.find("pose").text)
        assert np.allclose(pose[3:], 0.0)
        inertial = link.find("inertial")
        i = inertial.find("inertia")
        ixx, iyy, izz, ixy, ixz, iyz = (float(i.find(k).text) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz"))
        out[link.get("name")] = (pose[:3], float(inertial.find("mass").text),
                                 np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]]), link)
    return out


def composite(table):
    mass = sum(m for _, m, _, _ in table.values())
    cg = sum(m * p for p, m, _, _ in table.values()) / mass
    inertia = np.zeros((3, 3))
    for p, m, own, _ in table.values():
        d = p - cg
        inertia += own + m * (d @ d * np.eye(3) - np.outer(d, d))
    return mass, cg, inertia


def tensor(v):
    return np.array([[v.Ix, v.Ixy, v.Ixz], [v.Ixy, v.Iy, v.Iyz], [v.Ixz, v.Iyz, v.Iz]])


class GeneratedModel(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.v = config.load()
        cls.root = build(cls.v)
        cls.table = links(cls.root)

    def test_composite_reproduces_mass_cg_and_inertia_of_the_settings(self):
        mass, cg, inertia = composite(self.table)
        self.assertAlmostEqual(mass, self.v.mass, places=6)
        np.testing.assert_allclose(cg, self.v.cg, atol=1e-6)           # 1 um, including the lateral offset
        np.testing.assert_allclose(inertia, tensor(self.v), atol=1e-7)

    def test_composite_holds_for_a_different_configuration(self):
        """Nonzero products and a different CG, so the check is not satisfied by coincidence."""
        settings = yaml.safe_load(open(SETTINGS, encoding="utf-8"))
        settings["mass_properties"]["cg_mm"] = [4.0, -2.5, 120.0]
        settings["mass_properties"]["inertia_kg_m2"].update(ixy=0.0004, ixz=-0.0007, iyz=0.0009)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "vehicle.yaml"
            path.write_text(yaml.safe_dump(settings), encoding="utf-8")
            v = config.load(str(path))
        mass, cg, inertia = composite(links(build(v)))
        np.testing.assert_allclose(cg, v.cg, atol=1e-6)
        np.testing.assert_allclose(inertia, tensor(v), atol=1e-7)

    def test_base_link_inertia_is_physical(self):
        _, _, own, _ = self.table["base_link"]
        self.assertGreater(np.linalg.eigvalsh(own).min(), 0.0)

    def test_legs_splay_outward_with_the_measured_stance(self):
        spec = self.v.raw["gazebo_model"]["legs"]
        legs_pos, _, _, legs = self.table["legs_link"]
        feet, hinges = [], []
        for collision in legs.findall("collision"):
            pose = _floats(collision.find("pose").text)
            length = float(collision.find("geometry/cylinder/length").text)
            axis = _rotation(*pose[3:]) @ np.array([0.0, 0.0, 1.0])
            centre = legs_pos + pose[:3]
            ends = sorted([centre + 0.5 * length * axis, centre - 0.5 * length * axis], key=lambda p: p[2])
            feet.append(ends[0])
            hinges.append(ends[1])
        feet, hinges = np.array(feet), np.array(hinges)
        np.testing.assert_allclose(np.hypot(feet[:, 0], feet[:, 1]) * 1000, spec["hinge_radius_mm"]
                                   + spec["length_mm"] * np.sin(np.deg2rad(spec["splay_deg"])), atol=0.01)
        np.testing.assert_allclose(feet[:, 2] * 1000, spec["hinge_z_mm"]
                                   - spec["length_mm"] * np.cos(np.deg2rad(spec["splay_deg"])), atol=0.01)
        np.testing.assert_allclose(np.hypot(hinges[:, 0], hinges[:, 1]) * 1000, spec["hinge_radius_mm"], atol=0.01)
        np.testing.assert_allclose(hinges[:, 2] * 1000, spec["hinge_z_mm"], atol=0.01)
        self.assertTrue((np.hypot(feet[:, 0], feet[:, 1]) > np.hypot(hinges[:, 0], hinges[:, 1])).all())
        azimuth = np.degrees(np.arctan2(feet[:, 1], feet[:, 0]))
        # Each collision follows its configured leg; +180 and -180 are the same direction.
        error = (azimuth - np.array(spec["azimuth_deg"]) + 180.0) % 360.0 - 180.0
        np.testing.assert_allclose(error, 0.0, atol=0.01)

    def test_feet_are_the_lowest_collision_geometry(self):
        spec = self.v.raw["gazebo_model"]
        foot_z = (spec["legs"]["hinge_z_mm"]
                  - spec["legs"]["length_mm"] * np.cos(np.deg2rad(spec["legs"]["splay_deg"])))
        self.assertLess(foot_z, spec["body"]["bottom_z_mm"])

    def test_rotors_sit_at_the_configured_heights(self):
        spec = self.v.raw["gazebo_model"]
        for name in ("rotor_a", "rotor_b"):
            np.testing.assert_allclose(self.table[name][0], [0.0, 0.0, spec[name]["z_mm"] / 1000.0], atol=1e-9)

    def test_servo_gains_follow_the_ring_inertia(self):
        tokens = GEN["parts"](self.v)
        for ring in ("inner", "outer"):
            kp, kd = GEN["servo_gains"](ring, tokens)
            inertia = GEN["ring_inertia"]("x" if ring == "outer" else "y", ring, tokens)
            self.assertAlmostEqual(kd * GEN["WORLD_STEP_S"] / inertia, 2 * GEN["SERVO_ZETA"] * GEN["SERVO_WN_RAD_S"] * GEN["WORLD_STEP_S"], places=9)
            self.assertAlmostEqual(kp, inertia * GEN["SERVO_WN_RAD_S"] ** 2, places=9)

    def test_gimbal_joint_speed_limits_are_the_measured_slew_rates(self):
        axes = self.v.raw["gimbal"]["axes"]
        for joint, ring in (("gimbal_outer_joint", "outer"), ("gimbal_inner_joint", "inner")):
            element = next(j for j in self.root.iter("joint") if j.get("name") == joint)
            limit = float(element.find("axis/limit/velocity").text)
            self.assertAlmostEqual(limit, np.deg2rad(axes[ring]["rate_max_deg"]), places=3)

    def test_model_xml_builds_for_a_launch(self):
        text = GEN["model_xml"]("file:///tvc_vehicle.stl")
        self.assertEqual(ET.fromstring(text).tag, "sdf")


if __name__ == "__main__":
    unittest.main()
