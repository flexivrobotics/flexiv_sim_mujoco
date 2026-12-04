#!/usr/bin/env python3
# Copyright (c) 2026, Flexiv Ltd. All rights reserved.
#
# Follow-target example, without Elements Studio: an Enlight L's flange follows a
# target cube, with the flange pointing down. Drag the cube in the viewer:
# double-click it to select it, then hold Ctrl and drag with the right mouse
# button to move it. The robot moves by differential inverse kinematics and its
# position servos, with gravity compensation.
#
#   python examples/follow_target.py
#   python examples/follow_target.py --headless

import argparse
import logging
import os
import sys
import time

import mujoco
import mujoco.viewer
import numpy as np

# Root of this repo, which holds the flexiv_mujoco package and, in assets/, the
# robot MJCFs (the flexiv_sim_assets submodule)
REPO_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, REPO_DIR)

from flexiv_mujoco.ik import DifferentialIK
from flexiv_mujoco.robot import FlexivRobot
from flexiv_mujoco.scene import SceneBuilder

ROBOT_MJCF = os.path.join(REPO_DIR, "assets", "mjcf", "flexiv_enlight_l", "flexiv_enlight_l.xml")
ENV_MJCF = os.path.join(REPO_DIR, "examples", "assets", "empty_env.xml")
ROBOT_NAME = "flexiv_robot"
TARGET = "TargetCube"
# The flange points straight down, as at the robot's home pose: a half turn about
# the world's y axis
FLANGE_DOWN = np.array([0.0, 0.0, 1.0, 0.0])
# Where the target starts: in front of the robot, which reaches it with the flange
# pointing down
START_POSITION = [0.4, 0.0, 0.4]
# The targets of a headless run: poses an Enlight L reaches with the flange pointing
# down, with joint 6 clear of its limit. Higher ones, e.g. (0.45, -0.15, 0.5),
# stop at that limit, short of the target.
HEADLESS_TARGETS = [[0.4, 0.0, 0.4], [0.35, 0.2, 0.3], [0.35, -0.2, 0.3]]
RENDER_FREQ = 60.0


def build():
    """The scene: the robot, and the target cube as a mocap body, which the viewer can drag."""
    builder = SceneBuilder(env_path=ENV_MJCF)
    robot = builder.add_robot(ROBOT_NAME, ROBOT_MJCF)
    target = builder.spec.worldbody.add_body(name=TARGET, mocap=True, pos=START_POSITION, quat=FLANGE_DOWN)
    target.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.025] * 3, rgba=[0.1, 0.4, 0.9, 0.6],
                    contype=0, conaffinity=0)
    model, data = builder.compile()
    return model, data, robot


def main() -> int:
    parser = argparse.ArgumentParser(description="An Enlight L's flange follows a target cube.")
    parser.add_argument("--headless", action="store_true",
                        help="Run without the viewer: move the target through each --target, then report")
    parser.add_argument("--target", type=float, nargs=3, action="append", metavar=("X", "Y", "Z"),
                        help="With --headless, a target position [m]; repeat for several (default: three an "
                             "Enlight L reaches)")
    parser.add_argument("--settle", type=float, default=3.0, help="With --headless, seconds per target")
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="[%(name)s] [%(levelname)s] %(message)s")

    model, data, robot_in_scene = build()
    robot = FlexivRobot(model, data, ROBOT_NAME, robot_in_scene.joint_names)
    robot.teleport_to([robot_in_scene.home[n] for n in robot_in_scene.joint_names])
    ik = DifferentialIK(model, robot_in_scene.prefix + "flange", robot_in_scene.joint_names)
    mocap = model.body(TARGET).mocapid[0]
    steps_per_frame = max(1, round(1.0 / (model.opt.timestep * RENDER_FREQ)))

    def frame():
        """One frame: the joint positions that put the flange at the target, then the physics."""
        robot.hold_position(ik.solve(data, data.mocap_pos[mocap], data.mocap_quat[mocap]))
        for _ in range(steps_per_frame):
            robot.before_step()
            mujoco.mj_step(model, data)

    if args.headless:
        worst = 0.0
        for target in args.target or HEADLESS_TARGETS:
            data.mocap_pos[mocap] = target
            for _ in range(int(args.settle * RENDER_FREQ)):
                frame()
            err = ik.error(data, data.mocap_pos[mocap], data.mocap_quat[mocap])
            distance = np.linalg.norm(err[:3])
            worst = max(worst, distance)
            print(f"RESULT target {np.round(target, 3).tolist()} m: the flange settles {distance * 1000:.1f} mm "
                  f"and {np.degrees(np.linalg.norm(err[3:])):.2f} deg from it; joints [rad] "
                  f"{np.round(robot.q, 3).tolist()}")
        print(f"RESULT worst {worst * 1000:.1f} mm")
        return 0

    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            start = time.monotonic()
            with viewer.lock():
                frame()
            viewer.sync()
            time.sleep(max(0.0, 1.0 / RENDER_FREQ - (time.monotonic() - start)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
