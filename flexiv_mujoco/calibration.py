# Copyright (c) 2026, Flexiv Ltd. All rights reserved.
#
# Applies a robot's calibrated kinematics (see kinematics_sync.py) to its MJCF,
# so the simulated robot matches the real one. A calibration sets each joint's
# origin in its parent link, which in an MJCF is the pose (pos, quat) of the
# body the joint moves, relative to its parent body.
#   apply_to_model()  writes them into a compiled model, for one robot of a
#                     scene, while it runs: the joint positions stay
#   apply_to_spec()   writes them into an MjSpec, to save a calibrated copy
#
# The template's entries map to the bodies of the flexiv_sim_assets MJCFs:
#   jointN                   the body jointN moves (a single arm)
#   link7_to_flange          the body `flange`
#   ARM_1.*, ARM_2.*         the same on the arm prefixed left_arm_ / right_arm_
#   EXT_AXIS.jointN          the body body_jointN moves (a MICO's waist)
#   EXT_AXIS.<arm>_adapter   where the arm is mounted on the robot's body: the
#                            arm's base link body, or, where the MJCF has none,
#                            composed into the pose of the arm's link1
# The flange of a robot with a wrist force-torque sensor (Rizon 4s, 10s) hangs
# on link7_distal, which the sensor's fixed joint holds to link7_proximal. The
# template has the flange's pose on link7 as one offset, so the flange takes
# what is left of it beyond link7_distal, which keeps its nominal pose.

import math

import mujoco
import numpy as np

# The arm prefix of each arm section of a dual-arm template. ARM_1 is the arm on
# the left adapter, ARM_2 the one on the right adapter.
ARM_PREFIXES = {"ARM_1": "left_arm_", "ARM_2": "right_arm_"}
EXTERNAL_AXIS_SECTION = "EXT_AXIS"
# The joints of the robot's body (a MICO's waist) in the MJCF
EXTERNAL_AXIS_PREFIX = "body_"
FLANGE_ENTRY = "link7_to_flange"
ADAPTER_SUFFIX = "_adapter"


def rpy_to_quat(roll, pitch, yaw):
    """URDF fixed-axis roll, pitch, yaw (R = Rz * Ry * Rx) as a quaternion
    (w, x, y, z), the convention of MuJoCo's body quat."""
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return np.array([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ])


def entry_pose(entry):
    """(pos, quat) of a template entry, a dict of x, y, z, roll, pitch, yaw."""
    pos = np.array([float(entry["x"]), float(entry["y"]), float(entry["z"])])
    quat = rpy_to_quat(float(entry["roll"]), float(entry["pitch"]), float(entry["yaw"]))
    return pos, quat


def compose(a, b):
    """The pose b, given in the frame of pose a, in a's parent frame: a * b."""
    pos, quat = np.zeros(3), np.zeros(4)
    mujoco.mju_mulPose(pos, quat, a[0], a[1], b[0], b[1])
    return pos, quat


def inverse(a):
    """The inverse of a pose."""
    pos, quat = np.zeros(3), np.zeros(4)
    mujoco.mju_negPose(pos, quat, a[0], a[1])
    return pos, quat


class ModelFrames:
    """The bodies of one robot in a compiled model, whose names start with the
    robot's prefix."""

    def __init__(self, model, prefix=""):
        self._model = model
        self._prefix = prefix

    def has_body(self, name):
        return mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_BODY, self._prefix + name) >= 0

    def _body_id(self, name):
        body = mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_BODY, self._prefix + name)
        if body < 0:
            raise KeyError(f"The model has no body [{self._prefix + name}]")
        return body

    def body_of_joint(self, joint):
        jid = mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_JOINT, self._prefix + joint)
        if jid < 0:
            raise KeyError(f"The model has no joint [{self._prefix + joint}]")
        return self._model.body(self._model.jnt_bodyid[jid]).name[len(self._prefix):]

    def parent(self, name):
        parent = self._model.body_parentid[self._body_id(name)]
        return self._model.body(parent).name[len(self._prefix):]

    def get(self, name):
        body = self._body_id(name)
        return self._model.body_pos[body].copy(), self._model.body_quat[body].copy()

    def set(self, name, pose):
        body = self._body_id(name)
        self._model.body_pos[body] = pose[0]
        self._model.body_quat[body] = pose[1]


class SpecFrames:
    """The bodies of a robot in an MjSpec, e.g. a robot MJCF loaded on its own."""

    def __init__(self, spec, prefix=""):
        self._spec = spec
        self._prefix = prefix

    def has_body(self, name):
        return self._spec.body(self._prefix + name) is not None

    def _body(self, name):
        body = self._spec.body(self._prefix + name)
        if body is None:
            raise KeyError(f"The MJCF has no body [{self._prefix + name}]")
        return body

    def body_of_joint(self, joint):
        spec_joint = self._spec.joint(self._prefix + joint)
        if spec_joint is None:
            raise KeyError(f"The MJCF has no joint [{self._prefix + joint}]")
        return spec_joint.parent.name[len(self._prefix):]

    def parent(self, name):
        return self._body(name).parent.name[len(self._prefix):]

    def get(self, name):
        body = self._body(name)
        quat = np.array(body.quat, dtype=float)
        return np.array(body.pos, dtype=float), quat / np.linalg.norm(quat)

    def set(self, name, pose):
        body = self._body(name)
        body.pos = pose[0]
        body.quat = pose[1]


def _sections(kine):
    """[(section, {name: entry})] of a template: one section, None, for a single
    arm's flat template, else its EXT_AXIS and arm sections."""
    if any(isinstance(v, dict) and "x" not in v for v in kine.values()):
        return [(section, entries) for section, entries in kine.items() if isinstance(entries, dict)]
    return [(None, kine)]


def calibrated_poses(frames, kine):
    """{body name: (pos, quat) relative to its parent body} that the calibrated
    kinematics `kine` (the `kinematics` node of a kinematics YAML) give a robot,
    whose bodies `frames` reads. Raises KeyError for an entry with no body, and
    ValueError for an entry this mapping does not know."""
    sections = _sections(kine)
    adapters = {}
    for section, entries in sections:
        if section == EXTERNAL_AXIS_SECTION:
            for name, entry in entries.items():
                if name.endswith(ADAPTER_SUFFIX):
                    adapters[name[: -len(ADAPTER_SUFFIX)] + "_"] = entry_pose(entry)

    poses = {}
    for section, entries in sections:
        if section == EXTERNAL_AXIS_SECTION:
            for name, entry in entries.items():
                if name.endswith(ADAPTER_SUFFIX):
                    arm = name[: -len(ADAPTER_SUFFIX)] + "_"
                    # An arm base link of its own takes the adapter; else link1 does, below
                    if frames.has_body(arm + "base_link"):
                        poses[arm + "base_link"] = adapters[arm]
                elif name.startswith("joint"):
                    poses[frames.body_of_joint(EXTERNAL_AXIS_PREFIX + name)] = entry_pose(entry)
                else:
                    raise ValueError(f"Unknown kinematics entry [{section}.{name}]")
            continue

        if section is None:
            arm = ""
        elif section in ARM_PREFIXES:
            arm = ARM_PREFIXES[section]
        else:
            raise ValueError(f"Unknown kinematics section [{section}]")
        for name, entry in entries.items():
            pose = entry_pose(entry)
            if name == FLANGE_ENTRY:
                flange = arm + "flange"
                link7 = frames.body_of_joint(arm + "joint7")
                # The bodies between link7 and the flange, e.g. a wrist sensor's
                # link7_distal, keep their nominal poses; the flange takes the rest
                between = (np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0]))
                body = frames.parent(flange)
                while body != link7:
                    between = compose(frames.get(body), between)
                    body = frames.parent(body)
                poses[flange] = compose(inverse(between), pose)
            elif name.startswith("joint"):
                body = frames.body_of_joint(arm + name)
                if name == "joint1" and arm in adapters and not frames.has_body(arm + "base_link"):
                    pose = compose(adapters[arm], pose)
                poses[body] = pose
            else:
                raise ValueError(f"Unknown kinematics entry [{section}.{name}]" if section else
                                 f"Unknown kinematics entry [{name}]")
    return poses


def apply(frames, kine):
    """Write the calibrated kinematics into the bodies `frames` reads and writes.
    Returns the number of bodies written. Nothing is written if an entry fails."""
    poses = calibrated_poses(frames, kine)
    for body, pose in poses.items():
        frames.set(body, pose)
    return len(poses)


def apply_to_model(model, data, prefix, kine):
    """Calibrate one robot, whose names start with prefix, in a compiled model
    while it runs. Its joint positions stay; the model's constants are
    recomputed. Returns the number of bodies written."""
    n = apply(ModelFrames(model, prefix), kine)
    # mj_setConst uses data as scratch, so keep the state across it
    spec = mujoco.mjtState.mjSTATE_INTEGRATION
    state = np.zeros(mujoco.mj_stateSize(model, spec))
    mujoco.mj_getState(model, data, state, spec)
    mujoco.mj_setConst(model, data)
    mujoco.mj_setState(model, data, state, spec)
    mujoco.mj_forward(model, data)
    return n


def apply_to_spec(spec, kine, prefix=""):
    """Calibrate the robot, whose names start with prefix, in an MjSpec. Returns
    the number of bodies written."""
    return apply(SpecFrames(spec, prefix), kine)
