# Copyright (c) 2026, Flexiv Ltd. All rights reserved.
"""Tests of flexiv_mujoco.calibration against flexiv_sim_assets' calibration examples."""

import glob
import os
import sys
import tempfile
import unittest

import mujoco
import numpy as np
import yaml

REPO_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, REPO_DIR)
sys.path.insert(0, os.path.join(REPO_DIR, "tools", "calibration"))

from flexiv_mujoco import calibration
from flexiv_mujoco.kinematics_sync import asset_name_for_mjcf, load_kinematics
from flexiv_mujoco.scene import SceneBuilder

ASSETS = os.path.join(REPO_DIR, "assets")
EXAMPLES = os.path.join(ASSETS, "calibration_examples")
# The expected poses have 9 decimals
POSITION_TOLERANCE = 1e-6
QUAT_TOLERANCE = 1e-6


def mjcf_of(asset):
    return os.path.join(ASSETS, "mjcf", f"flexiv_{asset}", f"flexiv_{asset}.xml")


def flange_poses(model, data, q, prefix=""):
    """{arm key in expected_fk.yaml: (pos, quat)} of each flange in the robot's base frame at q."""
    for key, value in q.items():
        section, _, joint = key.rpartition(".")
        data.joint(prefix + calibration.ARM_PREFIXES.get(section, "") + joint).qpos = value
    mujoco.mj_kinematics(model, data)
    poses = {}
    for arm in ["flange", "ARM_1", "ARM_2"]:
        name = prefix + calibration.ARM_PREFIXES.get(arm, "") + "flange"
        flange = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
        if flange < 0:
            continue
        # The robot's base: the root of its tree, base_link or a body's base
        base = model.body_rootid[flange]
        base_inv = (np.zeros(3), np.zeros(4))
        mujoco.mju_negPose(base_inv[0], base_inv[1], data.xpos[base], data.xquat[base])
        pos, quat = np.zeros(3), np.zeros(4)
        mujoco.mju_mulPose(pos, quat, base_inv[0], base_inv[1], data.xpos[flange], data.xquat[flange])
        poses[arm] = (pos, quat)
    return poses


class NominalTemplateTest(unittest.TestCase):
    """Every model's nominal template describes its MJCF: applying it changes nothing."""

    def test_every_template(self):
        tested = 0
        for path in sorted(glob.glob(os.path.join(ASSETS, "mjcf", "flexiv_*", "flexiv_*.xml"))):
            template = os.path.join(ASSETS, "kinematics", asset_name_for_mjcf(path) + ".yaml")
            if not os.path.isfile(template):
                continue
            with self.subTest(asset=asset_name_for_mjcf(path)):
                model = mujoco.MjModel.from_xml_path(path)
                pos, quat = model.body_pos.copy(), model.body_quat.copy()
                calibration.apply(calibration.ModelFrames(model), load_kinematics(template))
                np.testing.assert_allclose(model.body_pos, pos, atol=1e-9)
                for new, old in zip(model.body_quat, quat):
                    self.assertLess(min(abs(new - old).max(), abs(new + old).max()), 1e-9)
                tested += 1
        self.assertGreaterEqual(tested, 13)


class ExpectedFlangePosesTest(unittest.TestCase):
    """The calibrated examples put each flange where expected_fk.yaml says."""

    def setUp(self):
        with open(os.path.join(EXAMPLES, "expected_fk.yaml")) as f:
            self.expected = yaml.safe_load(f)

    def check(self, model, data, asset, prefix=""):
        for case in self.expected[asset]["cases"]:
            poses = flange_poses(model, data, case["q"], prefix)
            for arm, pose in case["flange"].items():
                pos, quat = poses[arm]
                np.testing.assert_allclose(pos, pose["xyz"], atol=POSITION_TOLERANCE)
                exp = np.array(pose["quat_wxyz"])
                self.assertLess(min(abs(quat - exp).max(), abs(quat + exp).max()), QUAT_TOLERANCE)

    def test_model(self):
        for asset, case in self.expected.items():
            with self.subTest(asset=asset):
                model = mujoco.MjModel.from_xml_path(mjcf_of(asset))
                data = mujoco.MjData(model)
                calibration.apply_to_model(model, data, "", load_kinematics(os.path.join(EXAMPLES, case["kinematics"])))
                self.check(model, data, asset)

    def test_one_robot_of_a_scene(self):
        """Calibrating one of two robots of a scene leaves the other nominal, and the joints where
        they are."""
        for asset, case in self.expected.items():
            with self.subTest(asset=asset):
                builder = SceneBuilder()
                builder.add_robot("a", mjcf_of(asset), (0.0, -1.0, 0.0))
                builder.add_robot("b", mjcf_of(asset), (0.0, 1.0, 0.0), (0.0, 0.0, 0.0, 1.0))
                model, data = builder.compile()
                nominal = mujoco.MjModel.from_xml_path(mjcf_of(asset))
                data.qpos[:] = np.linspace(-0.3, 0.3, model.nq)
                qpos = data.qpos.copy()
                calibration.apply_to_model(model, data, "b/", load_kinematics(os.path.join(EXAMPLES, case["kinematics"])))
                np.testing.assert_array_equal(data.qpos, qpos)
                self.check(model, data, asset, "b/")
                # Body 1 is the root, which the scene places
                for body in range(2, nominal.nbody):
                    np.testing.assert_array_equal(model.body("a/" + nominal.body(body).name).pos, nominal.body_pos[body])

    def test_export(self):
        from export_calibrated_mjcf import export

        for asset, case in self.expected.items():
            with self.subTest(asset=asset), tempfile.TemporaryDirectory() as out:
                path = export(mjcf_of(asset), os.path.join(EXAMPLES, case["kinematics"]), out, "robot")
                model = mujoco.MjModel.from_xml_path(path)
                self.check(model, mujoco.MjData(model), asset)
                mujoco.MjModel.from_xml_path(os.path.join(out, "robot", "scene.xml"))


class MappingTest(unittest.TestCase):
    def test_unknown_entry_raises(self):
        model = mujoco.MjModel.from_xml_path(mjcf_of("rizon_4"))
        kine = load_kinematics(os.path.join(ASSETS, "kinematics", "rizon_4.yaml"))
        kine["joint9"] = kine["joint1"]
        pos = model.body_pos.copy()
        with self.assertRaises(KeyError):
            calibration.apply(calibration.ModelFrames(model), kine)
        np.testing.assert_array_equal(model.body_pos, pos)

    def test_rpy(self):
        quat = calibration.rpy_to_quat(0.3, -0.2, 1.1)
        mat = np.zeros(9)
        mujoco.mju_quat2Mat(mat, quat)
        cr, sr, cp, sp, cy, sy = np.cos(0.3), np.sin(0.3), np.cos(-0.2), np.sin(-0.2), np.cos(1.1), np.sin(1.1)
        rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
        ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
        rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
        np.testing.assert_allclose(mat.reshape(3, 3), rz @ ry @ rx, atol=1e-12)


if __name__ == "__main__":
    unittest.main()
