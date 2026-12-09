# Copyright (c) 2026, Flexiv Ltd. All rights reserved.
#
# Control interface for one Flexiv robot in a compiled MuJoCo model: a single
# arm, or a dual arm (e.g. MICO, AICO2) with any external robot axes (e.g. the
# waist), driven by one controller, or by one per arm. Each joint has its own
# control mode, as each controller drives its own joints.

import logging
from enum import Enum
from typing import List, Optional, Sequence, Tuple

import mujoco
import numpy as np


class ControlMode(Enum):
    """How a robot's actuators drive its joints."""

    # The model's position servos, with the real joints' gains, and gravity
    # compensation, as a robot's controller holds a pose
    POSITION = "position"
    # Joint torques, e.g. from the robot's controller in Elements Studio
    EFFORT = "effort"
    # Joint velocities, through a velocity loop, as a servo drive in cyclic
    # synchronous velocity mode, e.g. an external axis on Elements Studio v3.11.x
    VELOCITY = "velocity"


def _joint_actuator(model, joint_id):
    """The id of the actuator that drives a joint, or -1."""
    for actuator in range(model.nu):
        if (
            int(model.actuator_trntype[actuator]) == int(mujoco.mjtTrn.mjTRN_JOINT)
            and model.actuator_trnid[actuator, 0] == joint_id
        ):
            return actuator
    return -1


class Gripper:
    """A gripper of a robot, driven by one position actuator, e.g. the Grav's
    finger_width_joint, the opening between its fingers.

    Params:
        model, data: The compiled model and its data.
        actuator (str): Full name of the gripper's actuator in the model.
        opened (float): The actuator's target to open the gripper.
        closed (float): The actuator's target to close the gripper.
    """

    def __init__(self, model, data, actuator: str, opened: float, closed: float) -> None:
        self._data = data
        self._actuator = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, actuator)
        if self._actuator < 0:
            raise KeyError(f"The model has no gripper actuator [{actuator}]")
        self.name = actuator
        self._opened = opened
        self._closed = closed

    def open(self) -> None:
        self._data.ctrl[self._actuator] = self._opened

    def close(self) -> None:
        self._data.ctrl[self._actuator] = self._closed

    def hold(self, position: float) -> None:
        """Hold the gripper at a position of its joint, e.g. its home."""
        self._data.ctrl[self._actuator] = position


class FlexivRobot:
    """One Flexiv robot in a compiled model.

    Params:
        model, data: The compiled model and its data.
        name (str): The robot's name.
        joint_names (List[str]): Full names of the robot's joints, tools excluded, in the order
            of the robot's controller, which is the order of q and dq. With several controllers,
            each one's joints, each once, in the order they are listed.
        ft_sensor_prefix (Optional[str]): Prefix of the wrist force-torque sensors
            `<prefix>link7_ft_sensor_force` / `_torque`, for a model that reports them (the "s"
            variants, e.g. Rizon 4s); None for one that does not.
        grippers (Optional[List[Gripper]]): The robot's grippers.
        controller_motor_joints (Optional[Sequence[str]]): Full names of the joints whose motor and
            spring the controller simulates itself, as Elements Studio does for Flexiv joints: it
            integrates the motor, the motor's reflected inertia included, and commands the torque
            of the spring and damper between motor and link. Their armature, which the model
            carries for simulations without such a controller, drops to 0, so the motor's inertia
            is counted once. A joint with a spring joint, `<joint>_spring`, is left as it is: the
            model holds its motor and spring.
        motor_link_damping (float): In EFFORT mode, the damper of those joints' commanded torque
            [Nm*s/rad or N*s/m], applied implicitly; 0 for none. See before_step().
    """

    _FT_FORCE = "link7_ft_sensor_force"
    _FT_TORQUE = "link7_ft_sensor_torque"
    # The suffix of the spring joint of a joint whose motor and spring the model holds
    _SPRING_SUFFIX = "_spring"

    def __init__(
        self,
        model,
        data,
        name: str,
        joint_names: List[str],
        ft_sensor_prefix: Optional[str] = None,
        grippers: Optional[List[Gripper]] = None,
        controller_motor_joints: Optional[Sequence[str]] = None,
        motor_link_damping: float = 0.0,
    ) -> None:
        self._model = model
        self._data = data
        self.name = name
        self._logger = logging.getLogger("flexiv." + name)
        self._joint_names = list(joint_names)
        self.grippers = list(grippers or [])

        joint_ids = []
        for joint in self._joint_names:
            jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint)
            if jid < 0:
                raise KeyError(f"The model has no joint [{joint}]")
            joint_ids.append(jid)
        self._qpos_adr = np.array([model.jnt_qposadr[j] for j in joint_ids])
        self._dof_adr = np.array([model.jnt_dofadr[j] for j in joint_ids])
        self._actuators = np.array([_joint_actuator(model, j) for j in joint_ids])
        missing = [n for n, a in zip(self._joint_names, self._actuators) if a < 0]
        if missing:
            raise KeyError(f"Joints {missing} have no actuator")

        # The position servos as the model defines them, to switch back to
        self._servo_gain = model.actuator_gainprm[self._actuators].copy()
        self._servo_bias = model.actuator_biasprm[self._actuators].copy()
        self._servo_ctrlrange = model.actuator_ctrlrange[self._actuators].copy()
        self._servo_ctrllimited = model.actuator_ctrllimited[self._actuators].copy()
        self._force_range = model.actuator_forcerange[self._actuators].copy()
        self._modes = [ControlMode.POSITION] * len(self._joint_names)
        # The DoFs of the joints in POSITION mode, which before_step() compensates
        self._position_dofs = self._dof_adr.copy()

        # The joints whose motor the controller simulates carry no armature, and in EFFORT mode get
        # motor_link_damping (before_step())
        self._controller_motor = np.zeros(len(self._joint_names), dtype=bool)
        if controller_motor_joints:
            self._controller_motor[self._indices(controller_motor_joints)] = True
        for i, joint in enumerate(self._joint_names):
            if self._controller_motor[i] and mujoco.mj_name2id(
                    model, mujoco.mjtObj.mjOBJ_JOINT, joint + self._SPRING_SUFFIX) >= 0:
                self._controller_motor[i] = False
        model.dof_armature[self._dof_adr[self._controller_motor]] = 0.0
        self._motor_link_damping = float(motor_link_damping)
        self._model_damping = model.dof_damping[self._dof_adr].copy()
        # The DoFs that before_step() applies motor_link_damping to
        self._damped_dofs = self._dof_adr[:0]

        self._ft_sensors = None
        if ft_sensor_prefix is not None:
            ids = [
                mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, ft_sensor_prefix + s)
                for s in (self._FT_FORCE, self._FT_TORQUE)
            ]
            if min(ids) < 0:
                self._logger.error(
                    f"The model has no wrist force-torque sensors [{ft_sensor_prefix}{self._FT_FORCE}] "
                    f"and [{ft_sensor_prefix}{self._FT_TORQUE}]; the wrist wrench reports zeros"
                )
            else:
                self._ft_sensors = [model.sensor_adr[i] for i in ids]
        self._logger.info(f"Robot joints ({self.arm_dof}) in controller order: {self.short_joint_names}")

    @property
    def arm_dof(self) -> int:
        """Number of robot joints (arms and external robot axes), grippers excluded."""
        return len(self._joint_names)

    @property
    def joint_names(self) -> List[str]:
        """Full names of the robot joints in controller order."""
        return self._joint_names

    @property
    def short_joint_names(self) -> List[str]:
        """The robot joints' names without the robot's prefix."""
        return [n.split("/", 1)[-1] for n in self._joint_names]

    @property
    def control_mode(self) -> Optional[ControlMode]:
        """The control mode of every joint, or None while the joints are in different modes."""
        return self._modes[0] if len(set(self._modes)) == 1 else None

    def control_mode_of(self, joint: str) -> ControlMode:
        """The control mode of one joint, by its full name."""
        return self._modes[self._joint_names.index(joint)]

    @property
    def controller_motor_joints(self) -> List[str]:
        """Full names of the joints whose motor the controller simulates, see the class docstring."""
        return [n for n, c in zip(self._joint_names, self._controller_motor) if c]

    @property
    def q(self) -> List[float]:
        """Joint positions [rad or m]."""
        return self._data.qpos[self._qpos_adr].tolist()

    @property
    def dq(self) -> List[float]:
        """Joint velocities [rad/s or m/s]."""
        return self._data.qvel[self._dof_adr].tolist()

    @property
    def tau(self) -> List[float]:
        """Joint torques of the actuators [Nm or N]."""
        return self._data.actuator_force[self._actuators].tolist()

    @property
    def has_ft_sensor(self) -> bool:
        """Whether this robot reports a wrist force-torque sensor."""
        return self._ft_sensors is not None

    @property
    def wrist_wrench(self) -> Tuple[List[float], List[float]]:
        """The wrist force-torque sensor's reading, in the sensor frame: what everything beyond the
        sensing frame (link7_distal, the flange, any tool, and what touches them) exerts on the rest
        of the robot, as the real sensor measures it, and as the Isaac Sim bridge reports it.

        MuJoCo's force and torque sensors report the opposite: what the body before the sensing
        frame (link7_proximal) exerts on everything beyond it. So the reading is their negative.

        Return:
            ([f_x, f_y, f_z] in N, [m_x, m_y, m_z] in Nm); zeros without a sensor.
        """
        if self._ft_sensors is None:
            return [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
        force_adr, torque_adr = self._ft_sensors
        force = -self._data.sensordata[force_adr: force_adr + 3]
        torque = -self._data.sensordata[torque_adr: torque_adr + 3]
        return force.tolist(), torque.tolist()

    def _indices(self, joints: Optional[Sequence[str]]) -> np.ndarray:
        """Positions in joint_names of the joints, by their full names; every joint for None."""
        if joints is None:
            return np.arange(len(self._joint_names))
        unknown = [j for j in joints if j not in self._joint_names]
        if unknown:
            raise KeyError(f"Robot [{self.name}] has no joints {unknown}")
        return np.array([self._joint_names.index(j) for j in joints], dtype=int)

    def switch_control_mode(self, mode: ControlMode, joints: Optional[Sequence[str]] = None) -> None:
        """Drive robot joints, grippers excluded, by position or by torque.

        In EFFORT mode each joint's actuator applies its control value as the joint torque,
        within the joint's torque limit. POSITION mode restores the model's position servos, which
        hold the joints where they are, and before_step() adds gravity compensation.

        Params:
            mode: POSITION or EFFORT; drive_velocities() sets VELOCITY.
            joints: Full names of the joints to switch; every joint for None.
        """
        if mode == ControlMode.VELOCITY:
            raise ValueError("Use drive_velocities() for VELOCITY mode: it needs the loop's gain")
        index = self._indices(joints)
        actuators = self._actuators[index]
        model = self._model
        if mode == ControlMode.EFFORT:
            gain = np.zeros_like(self._servo_gain[index])
            gain[:, 0] = 1.0
            model.actuator_gainprm[actuators] = gain
            model.actuator_biasprm[actuators] = 0.0
            model.actuator_ctrlrange[actuators] = self._force_range[index]
            model.actuator_ctrllimited[actuators] = 1
            self._data.ctrl[actuators] = 0.0
        else:
            model.actuator_gainprm[actuators] = self._servo_gain[index]
            model.actuator_biasprm[actuators] = self._servo_bias[index]
            model.actuator_ctrlrange[actuators] = self._servo_ctrlrange[index]
            model.actuator_ctrllimited[actuators] = self._servo_ctrllimited[index]
            self._data.ctrl[actuators] = self._data.qpos[self._qpos_adr[index]]
        # Gravity compensation is for POSITION mode only: commanded torques or velocities
        # compensate gravity themselves
        self._data.qfrc_applied[self._dof_adr[index]] = 0.0
        self._set_modes(index, mode)

    def drive_velocities(self, joints: Sequence[str], damping: float) -> None:
        """Drive joints by velocity: each joint's actuator applies damping * (commanded velocity -
        velocity), within the joint's torque limit, like a servo drive's velocity loop.

        Params:
            joints: Full names of the joints.
            damping: The velocity loop's gain [Nm*s/rad or N*s/m].
        """
        index = self._indices(joints)
        actuators = self._actuators[index]
        model = self._model
        gain = np.zeros_like(self._servo_gain[index])
        gain[:, 0] = damping
        bias = np.zeros_like(self._servo_bias[index])
        bias[:, 2] = -damping
        model.actuator_gainprm[actuators] = gain
        model.actuator_biasprm[actuators] = bias
        model.actuator_ctrllimited[actuators] = 0
        self._data.ctrl[actuators] = 0.0
        self._data.qfrc_applied[self._dof_adr[index]] = 0.0
        self._set_modes(index, ControlMode.VELOCITY)

    def _set_modes(self, index: np.ndarray, mode: ControlMode) -> None:
        for i in index:
            self._modes[i] = mode
        self._position_dofs = self._dof_adr[[m == ControlMode.POSITION for m in self._modes]]
        # The damper of the controller's torque, on its motor joints in EFFORT mode (before_step())
        damped = np.array([m == ControlMode.EFFORT for m in self._modes]) & self._controller_motor
        if self._motor_link_damping <= 0.0:
            damped[:] = False
        self._model.dof_damping[self._dof_adr] = self._model_damping + self._motor_link_damping * damped
        self._damped_dofs = self._dof_adr[damped]
        self._logger.info(
            f"Control mode of joints {[self.short_joint_names[i] for i in index]} switched to [{mode.value}]"
        )

    def apply_torques(self, tau_d: Sequence[float], joints: Optional[Sequence[str]] = None) -> None:
        """Command joint torques, of joints in EFFORT mode; every joint for None."""
        self._data.ctrl[self._actuators[self._indices(joints)]] = tau_d

    def apply_velocities(self, dq_d: Sequence[float], joints: Sequence[str]) -> None:
        """Command joint velocities, of joints in VELOCITY mode."""
        self._data.ctrl[self._actuators[self._indices(joints)]] = dq_d

    def hold_position(self, q_d: Optional[Sequence[float]] = None, joints: Optional[Sequence[str]] = None) -> None:
        """Hold joints at q_d, or where they are, in POSITION mode; every joint for None."""
        index = self._indices(joints)
        self._data.ctrl[self._actuators[index]] = self._data.qpos[self._qpos_adr[index]] if q_d is None else q_d

    def teleport_to(self, q_d: Sequence[float], joints: Optional[Sequence[str]] = None) -> None:
        """Put joints at q_d at rest, with no control involved, e.g. to start the robot at its
        initial pose. The servos of those in POSITION mode then hold them there."""
        index = self._indices(joints)
        self._data.qpos[self._qpos_adr[index]] = q_d
        self._data.qvel[self._dof_adr[index]] = 0.0
        for i, q in zip(index, np.atleast_1d(q_d)):
            if self._modes[i] == ControlMode.POSITION:
                self._data.ctrl[self._actuators[i]] = q
        mujoco.mj_forward(self._model, self._data)

    def before_step(self) -> None:
        """Call before each physics step, after the commands. Compensate the gravity and other bias
        forces of the joints in POSITION mode, so the servos hold the pose without sagging, as a
        robot's controller does. Commanded torques and velocities already compensate them.

        On the controller's motor joints in EFFORT mode, apply the damper of the commanded torque
        implicitly: the joint's damping is motor_link_damping, and this adds motor_link_damping
        times the velocity the step starts from. The joint then gets the commanded torque at the
        start of the step, and the damper on the velocity's change over the step, which the
        integrator takes at the step's end. Elements Studio computes each joint's torque from the
        state at the start of the step, its damper included; on a light link, like the flange
        behind joint 7, applying that damper explicitly would make the link ring, and this
        ensures stability.
        """
        self._data.qfrc_applied[self._position_dofs] = self._data.qfrc_bias[self._position_dofs]
        self._data.qfrc_applied[self._damped_dofs] = self._motor_link_damping * self._data.qvel[self._damped_dofs]
