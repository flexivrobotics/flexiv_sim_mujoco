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
class BridgeConfigTest(unittest.TestCase):
    """Each shipped config builds its scene, which holds still while no controller connects."""

    def test_every_config(self):
        sys.path.insert(0, EXAMPLES)
        import flexiv_mujoco_bridge_app as app

        configs = sorted(glob.glob(os.path.join(EXAMPLES, "*_app_config.yaml")))
        self.assertGreaterEqual(len(configs), 4)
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


if __name__ == "__main__":
    unittest.main()
