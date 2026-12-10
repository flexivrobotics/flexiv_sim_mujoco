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
APP_VERSION = "1.5.1"

# Oldest compatible flexivsimplugin release. Any later patch release in its line
# works too, e.g. 1.4.1, so plugin fixes need no new release of this app. 1.4.0
# keeps each robot in step with Elements Studio after this app restarts.
COMPATIBLE_SIM_PLUGIN_VER = "1.4.0"

# Compatible flexivrdk release line, for pulling each robot's calibration
COMPATIBLE_RDK_VER = "1.9"

import logging
import os
import re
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

# Velocity loop gain [Nm*s/rad] of a joint the controller commands by velocity, like a servo drive
# in cyclic synchronous velocity mode, e.g. an external axis on Elements Studio v3.11.x. A drive's
# velocity loop is stiff: the external axis holds its pose under load within a fraction of a degree.
VELOCITY_DRIVE_DAMPING = 1.0e4

# Damper [Nm*s/rad] that the bridge applies implicitly to the joints whose motor and spring
# Elements Studio simulates, see FlexivRobot.before_step(): the damping of the joint spring
# Elements Studio simulates.
MOTOR_LINK_DAMPING = 2.0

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

    A robot is driven by one controller, its `serial_number`, or by several, its `controllers`:
    one simulated robot in Elements Studio each, like an AICO2 on Elements Studio v3.11.x, one per
    arm. Each joint is driven by the first controller that lists it; the others only read it.

    Each robot starts at its `initial_q`, else at the home pose of its MJCF, with the nominal
    kinematics of its MJCF, and a robot of one controller is calibrated once it connects, in
    three steps:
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
        # The index of the robot's controller whose digital outputs drive it
        controller: int = 0
        status: GripperStatus = GripperStatus.INIT

    # Data struct for one controller, i.e. one simulated robot in Elements Studio, driving some or
    # all joints of a robot in MuJoCo
    @dataclass
    class ControllerData:
        name: str
        serial_number: str
        sim_plugin: flexivsimplugin.UserNode
        # Its joints, full names, in its controller order, and their positions in the robot's
        # joint list
        joints: List[str]
        positions: List[int]
        # The joints it drives, those no earlier controller of the robot drives. The others it
        # only reads, e.g. the torso of an AICO2 for the auxiliary arm's controller.
        drives: List[str]
        # Of the joints it drives, those it commands by velocity [rad/s] and those by torque [Nm],
        # and their positions in its own joint list
        velocity_drives: List[str]
        velocity_positions: List[int]
        torque_drives: List[str]
        torque_positions: List[int]
        has_ft_sensor: bool
        last_connected: bool = False
        size_error_logged: bool = False
        # Calibration: the RDK sync while it runs, and whether it has been tried
        kinematics_sync: Optional[KinematicsSync] = None
        calibration_tried: bool = False

    # Data struct for a single robot
    @dataclass
    class SingleRobotData:
        name: str
        prefix: str
        mjcf_path: str
        instance: FlexivRobot
        controllers: List["BridgeRunner.ControllerData"]
        initial_q: List[float]
        grippers: List["BridgeRunner.GripperData"] = field(default_factory=list)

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
            # A robot is driven by one controller, `serial_number`, or, like an AICO2 on Elements
            # Studio v3.11.x, by several, `controllers`: one simulated robot in Elements Studio per
            # arm, each listing its joints in its controller order, and in `velocity_joints` those
            # it commands by velocity, as v3.11.x does its external axes.
            if "controllers" in r:
                controllers_cfg = [dict(c) for c in r["controllers"]]
                if not controllers_cfg or any(not c.get("serial_number") or not c.get("joints")
                                              for c in controllers_cfg):
                    raise ValueError("Each of a robot's `controllers` needs its `serial_number` and `joints`")
            else:
                controllers_cfg = [{"serial_number": r["serial_number"], "joints": r.get("joint_order")}]
            serial_num = controllers_cfg[0]["serial_number"]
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
            robot_configs.append((r, name, in_scene, tools, controllers_cfg))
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
        for r, name, in_scene, tools, controllers_cfg in robot_configs:
            self._robots.append(self._add_robot(r, name, in_scene, tools, controllers_cfg))

        self._servo_cycle = 0

    def _add_robot(self, r, name, in_scene, tools, controllers_cfg) -> "BridgeRunner.SingleRobotData":
        """The data struct of one robot of the compiled scene, at its initial pose."""
        serial_num = controllers_cfg[0]["serial_number"]

        # Robot joints in controller order. The sim messages carry joint values without names, so
        # this order must match the controller's. flexiv_sim_assets writes each robot MJCF's joints
        # in that order. With several controllers, the robot's joints are theirs, each once, in the
        # order they are listed.
        for c in controllers_cfg:
            c["joints"] = [in_scene.prefix + j for j in c["joints"]] if c["joints"] else in_scene.joint_names
        joint_names = []
        for c in controllers_cfg:
            joint_names += [j for j in c["joints"] if j not in joint_names]

        # The wrist force-torque sensor of an "s" variant, e.g. "Rizon 4s-123456". The simulated
        # sensor is that of a single-arm robot, driven by one controller.
        def ft_sensor(serial_number):
            return model_from_serial(serial_number).lower() in FT_SENSOR_MODELS and len(controllers_cfg) == 1

        has_ft_sensor = ft_sensor(serial_num)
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
                    controller=int(tool.get("controller", 0)),
                )
            )
            ports = (grippers[-1].dout_open, grippers[-1].dout_close)
            if not all(0 <= port < SIM_PLUGIN_IO_PORTS for port in ports):
                raise ValueError(
                    f"Robot [{serial_num}] tool {i} digital outputs {ports} out of range "
                    f"[0, {SIM_PLUGIN_IO_PORTS})"
                )
            if not 0 <= grippers[-1].controller < len(controllers_cfg):
                raise ValueError(
                    f"Robot [{serial_num}] tool {i} names controller {grippers[-1].controller}, "
                    f"but the robot has {len(controllers_cfg)}"
                )
            self._logger.info(
                f"Tool [{tool['profile']}] attached to [{tool_in_scene.flange}] as "
                f"[{tool_in_scene.prefix.rstrip('_')}]; gripper control enabled"
            )

        # Each joint is driven by the first controller that lists it
        controllers = []
        driven = set()
        for c in controllers_cfg:
            joints = c["joints"]
            drives = [j for j in joints if j not in driven]
            driven.update(drives)
            velocity_joints = [in_scene.prefix + j for j in c.get("velocity_joints") or []]
            velocity = [j for j in drives if j in velocity_joints]
            torque = [j for j in drives if j not in velocity]
            controller_name = robot_name_from_serial(c["serial_number"])
            controllers.append(
                self.ControllerData(
                    name=controller_name,
                    serial_number=c["serial_number"],
                    sim_plugin=flexivsimplugin.UserNode(controller_name),
                    joints=joints,
                    positions=[joint_names.index(j) for j in joints],
                    drives=drives,
                    velocity_drives=velocity,
                    velocity_positions=[joints.index(j) for j in velocity],
                    torque_drives=torque,
                    torque_positions=[joints.index(j) for j in torque],
                    has_ft_sensor=ft_sensor(c["serial_number"]),
                )
            )
            if len(controllers_cfg) > 1:
                short = lambda names: [n.split("/", 1)[-1] for n in names]  # noqa: E731
                self._logger.info(
                    f"Controller [{controller_name}]: joints {short(joints)}, drives {short(drives)}, "
                    f"by velocity {short(velocity)}"
                )

        robot = FlexivRobot(
            self._model,
            self._data,
            name,
            joint_names,
            ft_sensor_prefix=in_scene.prefix if has_ft_sensor else None,
            grippers=[g.instance for g in grippers],
            controller_motor_joints=self._controller_motor_joints(r, in_scene.prefix, joint_names, controllers),
            motor_link_damping=MOTOR_LINK_DAMPING,
        )
        self._logger.info(
            f"Robot [{name}] joints whose motor Elements Studio simulates, with no armature and an "
            f"implicit damper of {MOTOR_LINK_DAMPING} Nm*s/rad: "
            f"{[n.split('/', 1)[-1] for n in robot.controller_motor_joints]}"
        )

        # Initial joint positions [rad] in the robot's joint order. Without `initial_q`, start at
        # the home pose of the MJCF, the SRDF home pose the controller starts from. Where the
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
        self._logger.info(f"Robot [{name}] initial joint positions [rad]: {np.round(initial_q, 4).tolist()}")
        robot.teleport_to(initial_q)

        return self.SingleRobotData(
            name=name,
            prefix=in_scene.prefix,
            mjcf_path=in_scene.mjcf_path,
            instance=robot,
            controllers=controllers,
            initial_q=initial_q,
            grippers=grippers,
        )

    def _controller_motor_joints(self, r: Dict, prefix: str, joint_names: List[str],
                                 controllers: List["BridgeRunner.ControllerData"]) -> List[str]:
        """The joints whose motor and spring Elements Studio simulates: those its controllers drive
        by torque, except the robot's `keep_armature_joints`.

        Elements Studio simulates each Flexiv joint as a motor and a spring: it integrates the
        motor, the motor's reflected inertia included, and sends the torque of the spring and its
        damper. The robot models carry that inertia too, as each joint's armature, for simulations
        without Elements Studio, so FlexivRobot sets it to 0, and applies the damper implicitly.
        Studio commands every Flexiv joint by torque, and a joint on a servo drive, which it
        simulates no motor for, by velocity, as `velocity_joints` says. `keep_armature_joints`
        lists any other joint it simulates no motor for, e.g. an external axis on a servo drive in
        cyclic synchronous torque mode.

        Params:
            r: The robot's configuration.
            prefix: The robot's prefix in the model.
            joint_names: Full names of the robot's joints.
            controllers: The robot's controllers.

        Return:
            List[str]: Full names of the joints.
        """
        keep = [prefix + j for j in r.get("keep_armature_joints") or []]
        unknown = [j for j in keep if j not in joint_names]
        if unknown:
            raise ValueError(
                f"Robot [{controllers[0].serial_number}] keep_armature_joints names joints it does "
                f"not have: {[j[len(prefix):] for j in unknown]}"
            )
        torque = [j for c in controllers for j in c.torque_drives]
        return [j for j in joint_names if j in torque and j not in keep]

    @property
    def model(self):
        return self._model

    @property
    def data(self):
        return self._data

    def step(self) -> None:
        """One physics step: exchange states and commands with every robot's controllers, then
        step the physics."""
        for robot in self._robots:
            # Publish fresh robot states to all Flexiv Nodes before doing anything else: to each
            # controller, its own joints
            q, dq = robot.instance.q, robot.instance.dq
            for controller in robot.controllers:
                controller_q = [q[i] for i in controller.positions]
                controller_dq = [dq[i] for i in controller.positions]
                if controller.has_ft_sensor:
                    # "s" variants also report a simulated wrist 6-DoF force-torque sensor reading
                    wrist_force, wrist_torque = robot.instance.wrist_wrench
                    robot_states = flexivsimplugin.SimRobotStates(
                        self._servo_cycle, controller_q, controller_dq, wrist_force, wrist_torque
                    )
                else:
                    robot_states = flexivsimplugin.SimRobotStates(self._servo_cycle, controller_q, controller_dq)
                controller.sim_plugin.SendRobotStates(robot_states)

        for robot in self._robots:
            for index, controller in enumerate(robot.controllers):
                self._step_controller(robot, index, controller)
            robot.instance.before_step()

        mujoco.mj_step(self._model, self._data)
        self._servo_cycle += 1

    def _step_controller(self, robot: "BridgeRunner.SingleRobotData", index: int,
                         controller: "BridgeRunner.ControllerData") -> None:
        """Apply one controller's commands to the joints it drives, and its digital outputs to its
        grippers, or hold those joints while it is disconnected."""
        if controller.sim_plugin.connected():
            # Upon reconnection, hand the joints it drives to its commands: torques, or velocities
            if not controller.last_connected:
                self._logger.info(f"Connected to robot [{controller.name}]")
                if controller.torque_drives:
                    robot.instance.switch_control_mode(ControlMode.EFFORT, controller.torque_drives)
                if controller.velocity_drives:
                    robot.instance.drive_velocities(controller.velocity_drives, VELOCITY_DRIVE_DAMPING)

            # Wait for new commands to arrive before proceeding current cycle
            timeout_ms = 100
            if controller.sim_plugin.WaitForRobotCommands(timeout_ms):
                # Apply the commands. They carry one value per controller joint, in controller
                # order; a size mismatch means the controller's robot model does not match this
                # MJCF, so apply nothing rather than drive the wrong joints.
                target_drives = controller.sim_plugin.robot_commands().target_drives
                if len(target_drives) == len(controller.joints):
                    if controller.torque_drives:
                        robot.instance.apply_torques(
                            [target_drives[i] for i in controller.torque_positions], controller.torque_drives
                        )
                    if controller.velocity_drives:
                        robot.instance.apply_velocities(
                            [target_drives[i] for i in controller.velocity_positions], controller.velocity_drives
                        )
                elif not controller.size_error_logged:
                    self._logger.error(
                        f"Robot [{controller.name}] received {len(target_drives)} joint commands, "
                        f"but it has {len(controller.joints)} joints in the MJCF "
                        f"{[j.split('/', 1)[-1] for j in controller.joints]}; check that the robot model "
                        f"in Elements Studio matches the configured MJCF. Commands are ignored."
                    )
                    controller.size_error_logged = True
            else:
                self._logger.warning(f"Missed 1 message from [{controller.name}]")

            # Gripper control based on digital output signals. Each gripper has its own pair
            # of ports, DOUT[0] / DOUT[1] for the first gripper by default: open / close.
            dout_list = list(controller.sim_plugin.robot_commands().digital_outputs)
            for i, gripper in enumerate(robot.grippers):
                if not dout_list or gripper.controller != index:
                    continue
                if dout_list[gripper.dout_open] and gripper.status != GripperStatus.OPENED:
                    self._logger.info(f"Opening gripper {i} of [{robot.name}]")
                    gripper.instance.open()
                    gripper.status = GripperStatus.OPENED
                if dout_list[gripper.dout_close] and gripper.status != GripperStatus.CLOSED:
                    self._logger.info(f"Closing gripper {i} of [{robot.name}]")
                    gripper.instance.close()
                    gripper.status = GripperStatus.CLOSED

            controller.last_connected = True

        else:
            if controller.last_connected:
                # Upon disconnection, hold the joints it drives where they are with the position
                # servos
                self._logger.error(f"Disconnected from robot [{controller.name}]")
                robot.instance.switch_control_mode(ControlMode.POSITION, controller.drives)
                for gripper in robot.grippers:
                    if gripper.controller == index:
                        gripper.status = GripperStatus.INIT
            controller.last_connected = False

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
                    for controller in robot.controllers:
                        self._update_calibration(robot, controller, viewer)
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
                for controller in robot.controllers:
                    if controller.kinematics_sync is not None:
                        controller.kinematics_sync.cancel()
                        controller.kinematics_sync = None
            if viewer is not None:
                viewer.close()

    def _update_calibration(self, robot: "BridgeRunner.SingleRobotData",
                            controller: "BridgeRunner.ControllerData", viewer=None) -> None:
        """
        Calibrate a robot once it is connected, see the BridgeRunner docstring: start the RDK
        sync, then apply its result once it arrives.

        Params:
            robot: The robot to calibrate.
            controller: Its controller, whose calibration RDK pulls.
            viewer: The viewer, whose lock guards the model, or None.
        """
        if controller.kinematics_sync is None:
            if controller.calibration_tried or not controller.last_connected:
                return
            controller.calibration_tried = True
            if len(robot.controllers) > 1:
                self._logger.warning(
                    f"Robot [{controller.name}] is not calibrated: calibrating a robot driven by "
                    f"several controllers is not supported, so it keeps the nominal kinematics"
                )
                return
            try:
                template = template_path(asset_name_for_mjcf(robot.mjcf_path), robot.mjcf_path)
            except FileNotFoundError as e:
                self._logger.warning(f"Robot [{controller.name}] is not calibrated: {e}")
                return
            self._logger.info(f"Pulling the calibration of robot [{controller.serial_number}] through RDK")
            controller.kinematics_sync = KinematicsSync(controller.serial_number, template)
            return

        try:
            kine = controller.kinematics_sync.poll()
        except Exception as e:  # noqa: BLE001 -- any failure leaves the nominal kinematics
            controller.kinematics_sync = None
            self._logger.warning(
                f"Could not pull the calibration of robot [{controller.serial_number}] through RDK, "
                f"so it keeps the nominal kinematics of its MJCF. Check that Remote Mode is on in "
                f"Elements Studio. {e}"
            )
            return
        if kine is None:
            return
        controller.kinematics_sync = None

        try:
            if viewer is None:
                n = apply_to_model(self._model, self._data, robot.prefix, kine)
            else:
                with viewer.lock():
                    n = apply_to_model(self._model, self._data, robot.prefix, kine)
        except (KeyError, ValueError) as e:
            self._logger.warning(
                f"Could not apply the calibration of robot [{controller.serial_number}], so it "
                f"keeps the nominal kinematics of its MJCF: {e}"
            )
            return
        self._logger.info(f"Calibrated robot [{controller.name}]: {n} link poses of its MJCF overridden")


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


def release_numbers(version: str) -> List[int]:
    """The numbers a version starts with, e.g. [2, 2, 1, 1] for 2.2.1.1, or [2, 3, 0] for 2.3.0rc1."""
    return [int(n) for n in re.match(r"\d+(?:\.\d+)*", version).group().split(".")]


def is_compatible_plugin(version: str) -> bool:
    """Whether a flexivsimplugin version is COMPATIBLE_SIM_PLUGIN_VER or a later release in its line.

    Params:
        version: The version, e.g. 2.2.1, or 2.2.1.1 for a candidate on the PyPI test server.
    """
    found, oldest = release_numbers(version), release_numbers(COMPATIBLE_SIM_PLUGIN_VER)
    return found[:2] == oldest[:2] and found >= oldest


def main() -> int:
    argparser = ArgumentParser(description="Simulate Flexiv robots in MuJoCo, driven by Flexiv Elements Studio.")
    argparser.add_argument("--config", required=True, help="Path to YAML config file")
    argparser.add_argument("--headless", action="store_true", help="Run without the viewer")
    argparser.add_argument("--duration", type=float, help="Stop after this many seconds")
    args = argparser.parse_args()

    # Send this app's log messages to the console
    logging.basicConfig(level=logging.INFO, format="[%(name)s] [%(levelname)s] %(message)s")

    # Check version. A plugin outside COMPATIBLE_SIM_PLUGIN_VER is warned about
    # rather than fatal so the app can run against in-development plugin builds.
    if not is_compatible_plugin(flexivsimplugin.__version__):
        line = ".".join(COMPATIBLE_SIM_PLUGIN_VER.split(".")[:2])
        print(
            f"WARNING: this app needs flexivsimplugin {COMPATIBLE_SIM_PLUGIN_VER} or a later "
            f"{line}.x release, but found {flexivsimplugin.__version__}. Continuing anyway; an "
            f"older release can leave a robot a step behind Elements Studio after this app "
            f"restarts, and another line may not match Elements Studio's messages.",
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
