# Copyright (c) 2026, Flexiv Ltd. All rights reserved.
#
# Control interface for one Flexiv robot in a compiled MuJoCo model: a single
# arm, or a dual arm (e.g. MICO) with any external robot axes (e.g. the waist),
# all driven by one controller.

import logging
from enum import Enum
from typing import List, Optional, Tuple

import mujoco
import numpy as np


class ControlMode(Enum):
    """How a robot's actuators drive its joints."""

    # The model's position servos, with the real joints' gains, and gravity
    # compensation, as a robot's controller holds a pose
    POSITION = "position"
    # Joint torques, e.g. from the robot's controller in Elements Studio
    EFFORT = "effort"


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
            of the robot's controller, which is the order of q, dq and the commanded torques.
        ft_sensor_prefix (Optional[str]): Prefix of the wrist force-torque sensors
            `<prefix>link7_ft_sensor_force` / `_torque`, for a model that reports them (the "s"
            variants, e.g. Rizon 4s); None for one that does not.
        grippers (Optional[List[Gripper]]): The robot's grippers.
    """

    _FT_FORCE = "link7_ft_sensor_force"
    _FT_TORQUE = "link7_ft_sensor_torque"

    def __init__(
        self,
        model,
        data,
        name: str,
        joint_names: List[str],
        ft_sensor_prefix: Optional[str] = None,
        grippers: Optional[List[Gripper]] = None,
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
        self._mode = ControlMode.POSITION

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
    def control_mode(self) -> ControlMode:
        return self._mode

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

    def switch_control_mode(self, mode: ControlMode) -> None:
        """Drive every robot joint, grippers excluded, by position or by torque.

        In EFFORT mode each joint's actuator applies its control value as the joint torque,
        within the joint's torque limit. POSITION mode restores the model's position servos, and
        before_step() adds gravity compensation.
        """
        model = self._model
        if mode == ControlMode.EFFORT:
            gain = np.zeros_like(self._servo_gain)
            gain[:, 0] = 1.0
            model.actuator_gainprm[self._actuators] = gain
            model.actuator_biasprm[self._actuators] = 0.0
            model.actuator_ctrlrange[self._actuators] = self._force_range
            model.actuator_ctrllimited[self._actuators] = 1
            self._data.ctrl[self._actuators] = 0.0
            # The commanded torques compensate gravity themselves
            self._data.qfrc_applied[self._dof_adr] = 0.0
        else:
            model.actuator_gainprm[self._actuators] = self._servo_gain
            model.actuator_biasprm[self._actuators] = self._servo_bias
            model.actuator_ctrlrange[self._actuators] = self._servo_ctrlrange
            model.actuator_ctrllimited[self._actuators] = self._servo_ctrllimited
            self._data.ctrl[self._actuators] = self._data.qpos[self._qpos_adr]
        self._mode = mode
        self._logger.info(f"Control mode switched to [{mode.value}]")

    def apply_torques(self, tau_d: List[float]) -> None:
        """Command joint torques, in EFFORT mode."""
        self._data.ctrl[self._actuators] = tau_d

    def hold_position(self, q_d: Optional[List[float]] = None) -> None:
        """Hold the joints at q_d, or where they are, in POSITION mode."""
        self._data.ctrl[self._actuators] = self._data.qpos[self._qpos_adr] if q_d is None else q_d

    def teleport_to(self, q_d: List[float]) -> None:
        """Put the joints at q_d at rest, with no control involved, e.g. to start the robot at its
        initial pose. In POSITION mode, the servos then hold it there."""
        self._data.qpos[self._qpos_adr] = q_d
        self._data.qvel[self._dof_adr] = 0.0
        if self._mode == ControlMode.POSITION:
            self.hold_position(q_d)
        mujoco.mj_forward(self._model, self._data)

    def before_step(self) -> None:
        """Call before each physics step. In POSITION mode, compensate the joints' gravity and
        other bias forces, so the servos hold the pose without sagging, as a robot's controller
        does. Commanded torques, in EFFORT mode, already compensate them."""
        if self._mode == ControlMode.POSITION:
            self._data.qfrc_applied[self._dof_adr] = self._data.qfrc_bias[self._dof_adr]
