#!/usr/bin/env python3
# Copyright (c) 2026, Flexiv Ltd. All rights reserved.
#
# Flexiv-MuJoCo Bridge App: simulates Flexiv robots in MuJoCo, driven by their
# controllers in Flexiv Elements Studio through Flexiv Sim Plugin. Every physics
# step, it sends each robot's joint states to its controller, and applies the
# joint torques the controller sends back.
#
#   python examples/flexiv_mujoco_bridge_app.py --config examples/single_arm_app_config.yaml

# App version
APP_VERSION = "2.2.0"

# Compatible flexivsimplugin release line: any patch release in it works, e.g.
# 2.2.0 or 2.2.1, so plugin fixes need no new release of this app
COMPATIBLE_SIM_PLUGIN_VER = "2.2"

# Compatible flexivrdk release line, for pulling each robot's calibration
COMPATIBLE_RDK_VER = "2.2"

import logging
import os
import sys
import time
from argparse import ArgumentParser
from dataclasses import dataclass, field
from enum import Enum
from typing import Dict, List, Optional

import mujoco
import mujoco.viewer
import numpy as np
import yaml

# Root of this repo, which holds the flexiv_mujoco package, the robot and gripper
# MJCFs in assets/ (the flexiv_sim_assets submodule) and the examples' scenes in
# examples/assets/.
REPO_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, REPO_DIR)

# Middleware plugin for connecting to Flexiv Elements Studio
import flexivsimplugin

from flexiv_mujoco.calibration import apply_to_model
from flexiv_mujoco.kinematics_sync import (
    KinematicsSync,
    asset_name_for_mjcf,
    model_from_serial,
    robot_name_from_serial,
    template_path,
)
from flexiv_mujoco.robot import ControlMode, FlexivRobot, Gripper
from flexiv_mujoco.scene import SceneBuilder, position_from_config, quat_from_config

# Physics and render loop frequencies [Hz]
PHYSICS_FREQ = 2000.0
RENDER_FREQ = 60.0

# Number of digital output ports in a sim command (sim_plugin::kIOPorts, not exposed in Python)
SIM_PLUGIN_IO_PORTS = 16

# Models whose controller reads a wrist force-torque sensor: the "s" variants
FT_SENSOR_MODELS = ("rizon4s", "rizon10s")

# How long the simulation may fall behind the wall clock, e.g. while a robot's
# controller is slow to answer, before it stops catching up [s]
MAX_LAG = 0.2


# Gripper status
class GripperStatus(Enum):
    INIT = 0
    OPENED = 1
    CLOSED = 2


# Built-in gripper profiles, keyed by the `profile` in a robot's `tool` config
# block. A tool MJCF, a gripper of flexiv_sim_assets' mjcf/grippers/, is attached
# at a flange of the robot. Each profile says how to drive it:
#   actuator      : the gripper's one actuator; the fingers' joints follow it
#   opened/closed : its targets for the open / closed states. The Grav's
#                   finger_width_joint is the opening between its fingers [m].
# Add a new gripper by adding an entry here for a gripper of flexiv_sim_assets.
GRIPPER_PROFILES = {
    "grav": {
        "actuator": "finger_width_joint",
        "opened": 0.1,
        "closed": 0.0,
    },
}


class BridgeRunner:
    """
    Set up the scene and run joint torque control.

    Params:
        config (Dict): Configurations parsed from the config file, with resolved paths.
        physics_freq (float): Physics frequency [Hz].

    Each robot starts at its `initial_q`, else at the home pose of its MJCF, with the nominal
    kinematics of its MJCF, and is calibrated once it connects, in three steps:
      1. Connect to the robot in Elements Studio with the nominal kinematics. The robot's RDK
         server is only reachable while it is connected.
      2. Pull the robot's calibrated kinematics through RDK, in a child process, while the
         physics loop keeps running (KinematicsSync).
      3. Write them into the robot's link poses in the model. The joint positions stay, so the
         simulation runs on without a reset.
    Nothing is written to disk. If the calibration cannot be pulled, a warning is logged and the
    robot keeps the nominal kinematics.
    """

    # Data struct for a gripper driven by two digital outputs of the robot
    @dataclass
    class GripperData:
        instance: Gripper
        dout_open: int
        dout_close: int
        status: GripperStatus = GripperStatus.INIT

    # Data struct for a single robot
    @dataclass
    class SingleRobotData:
        name: str
        serial_number: str
        prefix: str
        mjcf_path: str
        instance: FlexivRobot
        sim_plugin: flexivsimplugin.UserNode
        initial_q: List[float]
        grippers: List["BridgeRunner.GripperData"] = field(default_factory=list)
        last_connected: bool = False
        size_error_logged: bool = False
        # Calibration: the RDK sync while it runs, and whether it has been tried
        kinematics_sync: Optional[KinematicsSync] = None
        calibration_tried: bool = False

    def __init__(self, config: Dict, physics_freq: float = PHYSICS_FREQ) -> None:
        self._logger = logging.getLogger("Flexiv-MuJoCo Bridge App")

        # fmt: off
        self._logger.info("——————————————————————————————————————————————————————————")
        self._logger.info(f"———           Flexiv-MuJoCo Bridge App v{APP_VERSION}           ———")
        self._logger.info("——————————————————————————————————————————————————————————")
        # fmt: on
        self._logger.info(f"Using flexivsimplugin v{flexivsimplugin.__version__}, MuJoCo v{mujoco.__version__}")

        # The environment: a user-provided one, or an empty one with a floor
        builder = SceneBuilder(env_path=config.get("env_mjcf") or None, timestep=1.0 / physics_freq)

        # Add each robot, with its tools, to the scene
        robot_configs = []
        for r in config.get("robots", []):
            serial_num = r["serial_number"]
            # Sanitize the serial number for use as a name in MuJoCo, the same way the plugin
            # derives its own topic suffix, so both sides stay in agreement
            name = robot_name_from_serial(serial_num)
            mjcf_path = r["mjcf"]
            position = position_from_config(r["position"])
            orientation = quat_from_config(r["orientation"])

            # Tools (grippers): a single `tool`, or a `tools` list, e.g. one per arm of a dual-arm
            # robot. Each tool MJCF is attached at a flange of the robot at load time.
            tools = r.get("tools") or ([r["tool"]] if r.get("tool") else [])
            tool_specs = []
            for i, tool in enumerate(tools):
                profile = tool["profile"]
                if profile not in GRIPPER_PROFILES:
                    raise ValueError(
                        f"No gripper profile [{profile}] for robot [{serial_num}] tool {i}. "
                        f"Known: {sorted(GRIPPER_PROFILES)}"
                    )
                mount_name = tool.get("mount_name", profile)
                tool_specs.append(
                    {"mjcf": tool["mjcf"], "prefix": mount_name + "_", "flange": tool.get("flange", "flange")}
                )
            if not tools:
                self._logger.info(f"Robot [{serial_num}] has no tool configured; gripper control is not enabled")

            self._logger.info(f"Adding robot MJCF [{mjcf_path}] to the scene as [{name}]")
            in_scene = builder.add_robot(name, mjcf_path, position, orientation, tool_specs)
            robot_configs.append((r, name, in_scene, tools))
            self._logger.info(
                f"Added robot [{name}] located at {position.tolist()} {orientation.tolist()} in world"
            )

        # Add cameras
        for c in config.get("cameras", []) or []:
            position = position_from_config(c["position"])
            orientation = quat_from_config(c["orientation"])
            builder.add_camera(
                c["name"], position, orientation, fovy=c.get("fovy", 45.0), resolution=c.get("resolution", (1280, 720))
            )
            self._logger.info(f"Added camera [{c['name']}] located at {position.tolist()} {orientation.tolist()} in world")

        self._model, self._data = builder.compile()

        # Create data struct for all robots
        self._robots: List[BridgeRunner.SingleRobotData] = []
        for r, name, in_scene, tools in robot_configs:
            serial_num = r["serial_number"]

            # Robot joints in controller order. The sim messages carry joint values without names,
            # so this order must match the controller's. flexiv_sim_assets writes each robot MJCF's
            # joints in that order.
            joint_names = in_scene.joint_names
            if r.get("joint_order"):
                joint_names = [in_scene.prefix + n for n in r["joint_order"]]

            # The wrist force-torque sensor of an "s" variant, e.g. "Rizon 4s-123456"
            has_ft_sensor = model_from_serial(serial_num).lower() in FT_SENSOR_MODELS
            if has_ft_sensor:
                self._logger.info(f"Robot [{serial_num}] is an 's' variant; wrist force-torque sensor enabled")

            grippers = []
            for i, (tool, tool_in_scene) in enumerate(zip(tools, in_scene.tools)):
                profile = GRIPPER_PROFILES[tool["profile"]]
                actuator = tool_in_scene.prefix + profile["actuator"]
                gripper = Gripper(self._model, self._data, actuator, profile["opened"], profile["closed"])
                gripper.hold(tool_in_scene.home.get(actuator, profile["opened"]))
                grippers.append(
                    self.GripperData(
                        instance=gripper,
                        dout_open=int(tool.get("dout_open", 2 * i)),
                        dout_close=int(tool.get("dout_close", 2 * i + 1)),
                    )
                )
                ports = (grippers[-1].dout_open, grippers[-1].dout_close)
                if not all(0 <= port < SIM_PLUGIN_IO_PORTS for port in ports):
                    raise ValueError(
                        f"Robot [{serial_num}] tool {i} digital outputs {ports} out of range "
                        f"[0, {SIM_PLUGIN_IO_PORTS})"
                    )
                self._logger.info(
                    f"Tool [{tool['profile']}] attached to [{tool_in_scene.flange}] as "
                    f"[{tool_in_scene.prefix.rstrip('_')}]; gripper control enabled"
                )

            robot = FlexivRobot(
                self._model,
                self._data,
                name,
                joint_names,
                ft_sensor_prefix=in_scene.prefix if has_ft_sensor else None,
                grippers=[g.instance for g in grippers],
            )

            # Initial joint positions [rad] in controller order. Without `initial_q`, start at the
            # home pose of the MJCF, the SRDF home pose the controller starts from. Where the
            # controller starts elsewhere, e.g. a MICO on Elements Studio v3E.2, the config sets it.
            initial_q = r.get("initial_q")
            if initial_q is None:
                initial_q = [in_scene.home[n] for n in joint_names]
            initial_q = [float(q) for q in initial_q]
            if len(initial_q) != robot.arm_dof:
                raise ValueError(
                    f"Robot [{serial_num}] initial_q has {len(initial_q)} values, but the robot "
                    f"has {robot.arm_dof} joints: {robot.short_joint_names}"
                )
            self._logger.info(
                f"Robot [{name}] initial joint positions [rad]: {np.round(initial_q, 4).tolist()}"
            )
            robot.teleport_to(initial_q)

            self._robots.append(
                self.SingleRobotData(
                    name=name,
                    serial_number=serial_num,
                    prefix=in_scene.prefix,
                    mjcf_path=in_scene.mjcf_path,
                    instance=robot,
                    sim_plugin=flexivsimplugin.UserNode(name),
                    initial_q=initial_q,
                    grippers=grippers,
                )
            )

        self._servo_cycle = 0

    @property
    def model(self):
        return self._model

    @property
    def data(self):
        return self._data

    def step(self) -> None:
        """One physics step: exchange states and commands with every robot's controller, then
        step the physics."""
        for robot in self._robots:
            # Publish fresh robot states to all Flexiv Nodes before doing anything else
            if robot.instance.has_ft_sensor:
                # "s" variants also report a simulated wrist 6-DoF force-torque sensor reading
                wrist_force, wrist_torque = robot.instance.wrist_wrench
                robot_states = flexivsimplugin.SimRobotStates(
                    self._servo_cycle, robot.instance.q, robot.instance.dq, wrist_force, wrist_torque
                )
            else:
                robot_states = flexivsimplugin.SimRobotStates(
                    self._servo_cycle, robot.instance.q, robot.instance.dq
                )
            robot.sim_plugin.SendRobotStates(robot_states)

        for robot in self._robots:
            if robot.sim_plugin.connected():
                # Upon reconnection, set joint torque control mode
                if not robot.last_connected:
                    self._logger.info(f"Connected to robot [{robot.name}]")
                    robot.instance.switch_control_mode(ControlMode.EFFORT)

                # Wait for new commands to arrive before proceeding current cycle
                timeout_ms = 100
                if robot.sim_plugin.WaitForRobotCommands(timeout_ms):
                    # Apply joint torques. The command carries one value per robot joint, in
                    # controller order; a size mismatch means the controller's robot model does
                    # not match this MJCF, so apply nothing rather than drive the wrong joints.
                    target_drives = robot.sim_plugin.robot_commands().target_drives
                    if len(target_drives) == robot.instance.arm_dof:
                        robot.instance.apply_torques(target_drives)
                    elif not robot.size_error_logged:
                        self._logger.error(
                            f"Robot [{robot.name}] received {len(target_drives)} joint commands, "
                            f"but its MJCF has {robot.instance.arm_dof} joints "
                            f"{robot.instance.short_joint_names}; check that the robot model in Elements "
                            f"Studio matches the configured MJCF. Commands are ignored."
                        )
                        robot.size_error_logged = True
                else:
                    self._logger.warning(f"Missed 1 message from [{robot.name}]")

                # Gripper control based on digital output signals. Each gripper has its own pair
                # of ports, DOUT[0] / DOUT[1] for the first gripper by default: open / close.
                dout_list = list(robot.sim_plugin.robot_commands().digital_outputs)
                for i, gripper in enumerate(robot.grippers):
                    if not dout_list:
                        break
                    if dout_list[gripper.dout_open] and gripper.status != GripperStatus.OPENED:
                        self._logger.info(f"Opening gripper {i} of [{robot.name}]")
                        gripper.instance.open()
                        gripper.status = GripperStatus.OPENED
                    if dout_list[gripper.dout_close] and gripper.status != GripperStatus.CLOSED:
                        self._logger.info(f"Closing gripper {i} of [{robot.name}]")
                        gripper.instance.close()
                        gripper.status = GripperStatus.CLOSED

                robot.last_connected = True

            else:
                if robot.last_connected:
                    # Upon disconnection, hold the robot's current pose with the position servos
                    self._logger.error(f"Disconnected from robot [{robot.name}]")
                    robot.instance.switch_control_mode(ControlMode.POSITION)
                    for gripper in robot.grippers:
                        gripper.status = GripperStatus.INIT
                robot.last_connected = False

            robot.instance.before_step()

        mujoco.mj_step(self._model, self._data)
        self._servo_cycle += 1

    def run(self, headless: bool = False, duration: Optional[float] = None) -> None:
        """
        Step the physics and render, never faster than real time, until the viewer is closed or
        the duration is over.

        Params:
            headless (bool): Run without the viewer.
            duration (Optional[float]): Stop after this many seconds [s]; None runs until the
                viewer is closed, or forever when headless.
        """
        viewer = None
        if not headless:
                    viewer = mujoco.viewer.launch_passive(self._model, self._data)
        steps_per_frame = max(1, round(self._model.opt.timestep ** -1 / RENDER_FREQ))
        start = time.monotonic()
        anchor_wall, anchor_sim = start, self._data.time
        try:
            while viewer is None or viewer.is_running():
                if duration is not None and time.monotonic() - start >= duration:
                    break
                if viewer is None:
                    for _ in range(steps_per_frame):
                        self.step()
                else:
                    with viewer.lock():
                        for _ in range(steps_per_frame):
                            self.step()
                for robot in self._robots:
                    self._update_calibration(robot, viewer)
                if viewer is not None:
                    viewer.sync()

                # Never faster than real time; when the controllers hold the physics back,
                # follow the wall clock from there instead of rushing to catch up
                ahead = (self._data.time - anchor_sim) - (time.monotonic() - anchor_wall)
                if ahead > 0:
                    time.sleep(ahead)
                elif ahead < -MAX_LAG:
                    anchor_wall, anchor_sim = time.monotonic(), self._data.time
        finally:
            for robot in self._robots:
                if robot.kinematics_sync is not None:
                    robot.kinematics_sync.cancel()
                    robot.kinematics_sync = None
            if viewer is not None:
                viewer.close()

    def _update_calibration(self, robot: "BridgeRunner.SingleRobotData", viewer=None) -> None:
        """
        Calibrate a robot once it is connected, see the BridgeRunner docstring: start the RDK
        sync, then apply its result once it arrives.
        """
        if robot.kinematics_sync is None:
            if robot.calibration_tried or not robot.last_connected:
                return
            robot.calibration_tried = True
            try:
                template = template_path(asset_name_for_mjcf(robot.mjcf_path), robot.mjcf_path)
            except FileNotFoundError as e:
                self._logger.warning(f"Robot [{robot.name}] is not calibrated: {e}")
                return
            self._logger.info(f"Pulling the calibration of robot [{robot.serial_number}] through RDK")
            robot.kinematics_sync = KinematicsSync(robot.serial_number, template)
            return

        try:
            kine = robot.kinematics_sync.poll()
        except Exception as e:  # noqa: BLE001 -- any failure leaves the nominal kinematics
            robot.kinematics_sync = None
            self._logger.warning(
                f"Could not pull the calibration of robot [{robot.serial_number}] through RDK, so "
                f"it keeps the nominal kinematics of its MJCF. Check that Remote Mode is on in "
                f"Elements Studio. {e}"
            )
            return
        if kine is None:
            return
        robot.kinematics_sync = None

        try:
            if viewer is None:
                n = apply_to_model(self._model, self._data, robot.prefix, kine)
            else:
                with viewer.lock():
                    n = apply_to_model(self._model, self._data, robot.prefix, kine)
        except (KeyError, ValueError) as e:
            self._logger.warning(
                f"Could not apply the calibration of robot [{robot.serial_number}], so it keeps "
                f"the nominal kinematics of its MJCF: {e}"
            )
            return
        self._logger.info(f"Calibrated robot [{robot.name}]: {n} link poses of its MJCF overridden")


def resolve_paths(config: Dict) -> Dict:
    """Resolve relative `mjcf` / `env_mjcf` paths in the config.

    Relative paths are resolved against the root of this repo, so the shipped
    configs point at the robot MJCFs under `assets/` and the scenes under
    `examples/assets/` from any working directory. Absolute paths are left
    unchanged.
    """

    def resolve(path):
        if path and not os.path.isabs(path):
            return os.path.join(REPO_DIR, path)
        return path

    if config.get("env_mjcf"):
        config["env_mjcf"] = resolve(config["env_mjcf"])
    for robot in config.get("robots", []):
        if robot.get("mjcf"):
            robot["mjcf"] = resolve(robot["mjcf"])
        for tool in robot.get("tools") or ([robot["tool"]] if robot.get("tool") else []):
            if tool.get("mjcf"):
                tool["mjcf"] = resolve(tool["mjcf"])
    return config


def main() -> int:
    argparser = ArgumentParser(description="Simulate Flexiv robots in MuJoCo, driven by Flexiv Elements Studio.")
    argparser.add_argument("--config", required=True, help="Path to YAML config file")
    argparser.add_argument("--headless", action="store_true", help="Run without the viewer")
    argparser.add_argument("--duration", type=float, help="Stop after this many seconds")
    args = argparser.parse_args()

    # Send this app's log messages to the console
    logging.basicConfig(level=logging.INFO, format="[%(name)s] [%(levelname)s] %(message)s")

    # Check version. A plugin outside the COMPATIBLE_SIM_PLUGIN_VER line is warned
    # about rather than fatal so the app can run against in-development plugin
    # builds.
    if flexivsimplugin.__version__.split(".")[:2] != COMPATIBLE_SIM_PLUGIN_VER.split("."):
        print(
            f"WARNING: this app targets flexivsimplugin {COMPATIBLE_SIM_PLUGIN_VER}.x, "
            f"but found {flexivsimplugin.__version__}. Continuing anyway; behavior may "
            f"differ if the plugin API has changed.",
            file=sys.stderr,
        )

    with open(args.config) as f:
        config = resolve_paths(yaml.safe_load(f))
    runner = BridgeRunner(config)
    try:
        runner.run(headless=args.headless, duration=args.duration)
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
