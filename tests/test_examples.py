# Copyright (c) 2026, Flexiv Ltd. All rights reserved.
"""Tests of the examples: follow_target.py headless, and the bridge app's scene of each config."""

import glob
import importlib.util
import os
import re
import subprocess
import sys
import unittest

import yaml

REPO_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
EXAMPLES = os.path.join(REPO_DIR, "examples")


class FollowTargetTest(unittest.TestCase):
    def test_headless(self):
        """The flange reaches each default target."""
        result = subprocess.run(
            [sys.executable, os.path.join(EXAMPLES, "follow_target.py"), "--headless", "--settle", "2"],
            capture_output=True, text=True, timeout=300, check=True,
        )
        worst = re.search(r"RESULT worst ([0-9.]+) mm", result.stdout)
        self.assertIsNotNone(worst, result.stdout + result.stderr)
        self.assertLess(float(worst.group(1)), 1.0)


@unittest.skipUnless(importlib.util.find_spec("flexivsimplugin"), "needs flexivsimplugin")
class PluginVersionTest(unittest.TestCase):
    """The bridge app takes COMPATIBLE_SIM_PLUGIN_VER or a later patch release in its line."""

    def test_versions(self):
        sys.path.insert(0, EXAMPLES)
        import flexiv_mujoco_bridge_app as app

        major, minor, patch = app.release_numbers(app.COMPATIBLE_SIM_PLUGIN_VER)
        line = f"{major}.{minor}"
        for version, compatible in [
            (app.COMPATIBLE_SIM_PLUGIN_VER, True),
            (f"{app.COMPATIBLE_SIM_PLUGIN_VER}.1", True),  # a candidate on the PyPI test server
            (f"{line}.{patch + 1}", True),
            (f"{line}.{patch + 10}", True),
            (f"{line}.{patch - 1}", False),
            (f"{line}.{patch - 1}.9", False),
            (f"{major}.{minor + 1}.0", False),
            (f"{major + 1}.{minor}.{patch}", False),
        ]:
            with self.subTest(version=version):
                self.assertEqual(app.is_compatible_plugin(version), compatible)


@unittest.skipUnless(importlib.util.find_spec("flexivsimplugin"), "needs flexivsimplugin")
class BridgeConfigTest(unittest.TestCase):
    """Each shipped config builds its scene, which holds still while no controller connects."""

    def test_every_config(self):
        sys.path.insert(0, EXAMPLES)
        import flexiv_mujoco_bridge_app as app

        configs = sorted(glob.glob(os.path.join(EXAMPLES, "*_app_config.yaml")))
        self.assertGreaterEqual(len(configs), 3)
        for path in configs:
            with self.subTest(config=os.path.basename(path)):
                with open(path) as f:
                    config = app.resolve_paths(yaml.safe_load(f))
                runner = app.BridgeRunner(config)
                robots = [r.instance for r in runner._robots]
                self.assertEqual(len(robots), len(config["robots"]))
                start = [list(r.q) for r in robots]
                for _ in range(2000):
                    runner.step()
                for robot, q in zip(robots, start):
                    self.assertLess(max(abs(a - b) for a, b in zip(robot.q, q)), 1e-3)

    def test_controller_motor_joints(self):
        """Every joint the controller drives by torque has no armature, but those of
        `keep_armature_joints`, which must be joints of the robot."""
        sys.path.insert(0, EXAMPLES)
        import flexiv_mujoco_bridge_app as app

        with open(os.path.join(EXAMPLES, "single_arm_app_config.yaml")) as f:
            config = app.resolve_paths(yaml.safe_load(f))
        runner = app.BridgeRunner(config)
        robot = runner._robots[0]
        self.assertEqual(robot.instance.controller_motor_joints, robot.controllers[0].torque_drives)
        self.assertEqual(len(robot.instance.controller_motor_joints), 7)
        model = runner.model
        dofs = [model.joint(n).dofadr[0] for n in robot.instance.controller_motor_joints]
        self.assertEqual(model.dof_armature[dofs].tolist(), [0.0] * 7)

        config["robots"][0]["keep_armature_joints"] = ["joint7"]
        runner = app.BridgeRunner(config)
        robot = runner._robots[0]
        self.assertEqual(robot.instance.short_joint_names[:6],
                         [n.split("/", 1)[-1] for n in robot.instance.controller_motor_joints])
        joint7 = runner.model.joint(robot.instance.joint_names[6]).dofadr[0]
        self.assertGreater(runner.model.dof_armature[joint7], 0.0)

        config["robots"][0]["keep_armature_joints"] = ["joint8"]
        with self.assertRaises(ValueError):
            app.BridgeRunner(config)

    def test_aico2_torso_keeps_its_armature(self):
        """The AICO2's torso, driven by velocity, keeps its armature; both arms drop theirs."""
        sys.path.insert(0, EXAMPLES)
        import flexiv_mujoco_bridge_app as app

        with open(os.path.join(EXAMPLES, "aico2_app_config.yaml")) as f:
            config = app.resolve_paths(yaml.safe_load(f))
        runner = app.BridgeRunner(config)
        robot = runner._robots[0].instance
        motor = [n.split("/", 1)[-1] for n in robot.controller_motor_joints]
        self.assertEqual(len(motor), 14)
        self.assertFalse([n for n in motor if n.startswith("body_")])
        model = runner.model
        torso = [model.dof_armature[model.joint(n).dofadr[0]]
                 for n, s in zip(robot.joint_names, robot.short_joint_names) if s.startswith("body_")]
        self.assertTrue(torso and all(a > 0 for a in torso))


if __name__ == "__main__":
    unittest.main()
