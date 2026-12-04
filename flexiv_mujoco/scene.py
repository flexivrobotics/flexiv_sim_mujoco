# Copyright (c) 2026, Flexiv Ltd. All rights reserved.
#
# Builds one MuJoCo model from an environment MJCF and robot MJCFs: each robot
# is attached to the world at its pose, its names prefixed with its own name, and
# each tool (gripper) is attached to one of the robot's flanges. Uses MuJoCo's
# model editing (MjSpec), as flexiv_sim_assets' attach/attach_mjcf.py does.

import os
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence

import mujoco
import numpy as np

# The keyframe of each flexiv_sim_assets model with the pose it starts from: the
# home pose of the robot's controller, or a gripper's own
HOME_KEY = "home"

# The joint types with one position each, which a controller or a gripper drives
_MOVING_JOINT_TYPES = (int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE))


def load_mjcf(path):
    """An MjSpec of an MJCF file, with the paths of its meshes, textures and
    height fields made absolute, so it can be attached into a spec loaded from
    another folder."""
    path = os.path.abspath(path)
    spec = mujoco.MjSpec.from_file(path)
    base = os.path.dirname(path)
    for elements, directory in (
        (spec.meshes, spec.meshdir),
        (spec.textures, spec.texturedir),
        (spec.hfields, spec.meshdir),
    ):
        for element in elements:
            if element.file and not os.path.isabs(element.file):
                element.file = os.path.join(base, directory or "", element.file)
    spec.meshdir = ""
    spec.texturedir = ""
    return spec


def home_positions(spec):
    """{joint name: qpos} of a spec's home keyframe, or of its default pose
    without one. Compiles a copy, so the spec is left as it is."""
    model = spec.copy().compile()
    key = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, HOME_KEY)
    qpos = model.key_qpos[key] if key >= 0 else model.qpos0
    home = {}
    for joint in range(model.njnt):
        if int(model.jnt_type[joint]) in _MOVING_JOINT_TYPES:
            home[model.joint(joint).name] = float(qpos[model.jnt_qposadr[joint]])
    return home


def _actuated_joints(spec):
    """Names of the hinge and slide joints of a spec, in qpos order."""
    model = spec.copy().compile()
    return [
        model.joint(j).name
        for j in range(model.njnt)
        if int(model.jnt_type[j]) in _MOVING_JOINT_TYPES
    ]


@dataclass
class ToolInScene:
    """A tool attached to a robot of the scene. Names are full names in the model."""

    prefix: str
    flange: str
    joints: List[str]
    home: Dict[str, float]


@dataclass
class RobotInScene:
    """A robot of the scene. Names are full names in the model, which start with
    the robot's prefix."""

    name: str
    prefix: str
    mjcf_path: str
    # The robot's own joints, tools excluded, in the controller's order
    joint_names: List[str]
    # Each joint's position in the robot's home keyframe
    home: Dict[str, float]
    tools: List[ToolInScene] = field(default_factory=list)


def _find_flange(robot_spec, flange):
    """The name of a robot's flange body: `flange` itself, or the only body whose
    name ends with "_<flange>", e.g. "left_arm_flange" for "flange" on a robot
    with one arm per prefix. Raises if there is none, or several."""
    if robot_spec.body(flange) is not None:
        return flange
    names = [body.name for body in robot_spec.bodies if body.name.endswith("_" + flange)]
    if len(names) == 1:
        return names[0]
    if names:
        raise ValueError(f"The robot has several flanges {names}; set `flange` in the tool config to pick one")
    raise ValueError(f"The robot has no flange body [{flange}]")


class SceneBuilder:
    """Builds the scene's MjSpec: the environment, then robots and cameras, then
    compiles it.

    Params:
        env_path (Optional[str]): Environment MJCF, e.g. a floor and a table. Without
            one, an empty environment with a floor.
        timestep (float): Physics step [s].
    """

    def __init__(self, env_path: Optional[str] = None, timestep: float = 0.0005) -> None:
        self.spec = load_mjcf(env_path) if env_path else self._empty_environment()
        # The robot models carry their inertia, so a body without an <inertial>,
        # like a gripper's fingertip, has none, rather than one from its geoms
        self.spec.compiler.inertiafromgeom = mujoco.mjtInertiaFromGeom.mjINERTIAFROMGEOM_FALSE
        self.spec.compiler.autolimits = True
        self.spec.option.timestep = timestep
        # The robot models' integrator, which keeps their joint armature and the
        # servos' damping stable at this timestep
        self.spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        self.robots: List[RobotInScene] = []

    @staticmethod
    def _empty_environment():
        spec = mujoco.MjSpec()
        spec.modelname = "empty_env"
        spec.worldbody.add_light(pos=[0, 0, 3], dir=[0, 0, -1], type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL)
        spec.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05])
        return spec

    def add_robot(
        self,
        name: str,
        mjcf_path: str,
        position: Sequence[float] = (0.0, 0.0, 0.0),
        orientation: Sequence[float] = (1.0, 0.0, 0.0, 0.0),
        tools: Sequence[Dict] = (),
    ) -> RobotInScene:
        """Attach a robot MJCF to the world at a pose, with its tools on its flanges.

        Params:
            name: The robot's name, which prefixes its names in the model, "<name>/".
            mjcf_path: The robot MJCF, e.g. one of flexiv_sim_assets' mjcf/.
            position: (x, y, z) of the robot's base in the world [m].
            orientation: (w, x, y, z) of the robot's base in the world.
            tools: Each a dict with `mjcf`, the tool MJCF; `prefix`, which prefixes
                its names on the robot and must be unique per robot; and `flange`,
                the flange body to attach it to.

        Return:
            RobotInScene: The robot's names in the model.
        """
        prefix = name + "/"
        robot = load_mjcf(mjcf_path)
        joint_names = _actuated_joints(robot)
        home = home_positions(robot)
        for key in list(robot.keys):
            robot.delete(key)

        tools_in_scene = []
        for tool in tools:
            accessory = load_mjcf(tool["mjcf"])
            tool_home = home_positions(accessory)
            tool_joints = _actuated_joints(accessory)
            for key in list(accessory.keys):
                accessory.delete(key)
            flange = _find_flange(robot, tool.get("flange", "flange"))
            robot.body(flange).add_frame().attach_body(accessory.worldbody.first_body(), tool["prefix"], "")
            tool_prefix = prefix + tool["prefix"]
            tools_in_scene.append(
                ToolInScene(
                    prefix=tool_prefix,
                    flange=prefix + flange,
                    joints=[tool_prefix + j for j in tool_joints],
                    home={tool_prefix + j: q for j, q in tool_home.items()},
                )
            )

        frame = self.spec.worldbody.add_frame(pos=list(position), quat=list(orientation))
        frame.attach_body(robot.worldbody.first_body(), prefix, "")
        robot_in_scene = RobotInScene(
            name=name,
            prefix=prefix,
            mjcf_path=os.path.abspath(mjcf_path),
            joint_names=[prefix + j for j in joint_names],
            home={prefix + j: q for j, q in home.items()},
            tools=tools_in_scene,
        )
        self.robots.append(robot_in_scene)
        return robot_in_scene

    def add_camera(
        self,
        name: str,
        position: Sequence[float],
        orientation: Sequence[float],
        fovy: float = 45.0,
        resolution: Sequence[int] = (1280, 720),
    ) -> None:
        """Add a camera to the world, which looks along its -z axis with +y up.

        Params:
            name: The camera's name.
            position: (x, y, z) in the world [m].
            orientation: (w, x, y, z) in the world.
            fovy: Vertical field of view [deg].
            resolution: (width, height) [pixels].
        """
        camera = self.spec.worldbody.add_camera(name=name, pos=list(position), quat=list(orientation))
        camera.fovy = float(fovy)
        camera.resolution = [int(v) for v in resolution]

    def compile(self):
        """Compile the scene. Returns (model, data), with every robot and tool at
        its home pose."""
        model = self.spec.compile()
        data = mujoco.MjData(model)
        for robot in self.robots:
            for joint, q in robot.home.items():
                data.joint(joint).qpos = q
            for tool in robot.tools:
                for joint, q in tool.home.items():
                    data.joint(joint).qpos = q
        mujoco.mj_forward(model, data)
        return model, data


def quat_from_config(orientation):
    """A config's orientation block {w, x, y, z} as a normalized (w, x, y, z)."""
    quat = np.array([float(orientation[k]) for k in ("w", "x", "y", "z")])
    return quat / np.linalg.norm(quat)


def position_from_config(position):
    """A config's position block {x, y, z} as (x, y, z)."""
    return np.array([float(position[k]) for k in ("x", "y", "z")])
