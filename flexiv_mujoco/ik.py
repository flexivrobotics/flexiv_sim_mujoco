# Copyright (c) 2026, Flexiv Ltd. All rights reserved.
#
# Inverse kinematics on MuJoCo's Jacobians: the joint positions that put a body
# of a robot, e.g. its flange, at a target pose. Damped least-squares steps,
# each limited in size and kept within the joint limits, so a target out of reach
# is approached as near as the joints allow instead of overshooting.

from typing import List, Sequence

import mujoco
import numpy as np


class DifferentialIK:
    """
    Moves a body of a robot to a target pose by damped least squares.

    Params:
        model: The compiled model.
        body (str): Full name of the body to move, e.g. the robot's flange.
        joint_names (List[str]): Full names of the joints to move it with.
        damping (float): Damping of the least-squares step [m], which keeps steps near
            singularities small.
        max_step (float): Largest change of any joint in one step [rad].
        iterations (int): Most steps per solve().
        tolerance (float): Pose error [m and rad] at which solve() stops early.
    """

    def __init__(
        self,
        model,
        body: str,
        joint_names: Sequence[str],
        damping: float = 0.05,
        max_step: float = 0.05,
        iterations: int = 50,
        tolerance: float = 1e-4,
    ) -> None:
        self._model = model
        self._body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body)
        if self._body < 0:
            raise KeyError(f"The model has no body [{body}]")
        joints = [model.joint(name) for name in joint_names]
        self._dofs = np.array([j.dofadr[0] for j in joints])
        self._qpos = np.array([j.qposadr[0] for j in joints])
        self._lower = np.array([j.range[0] if model.jnt_limited[j.id] else -np.inf for j in joints])
        self._upper = np.array([j.range[1] if model.jnt_limited[j.id] else np.inf for j in joints])
        self._damping = damping
        self._max_step = max_step
        self._iterations = iterations
        self._tolerance = tolerance
        # The steps run on a copy of the state, so the simulation is left as it is
        self._scratch = mujoco.MjData(model)

    def error(self, data, position: np.ndarray, quat: np.ndarray) -> np.ndarray:
        """The body's pose error to the target: [position error in m, rotation error in rad],
        each in the world frame."""
        err = np.zeros(6)
        err[:3] = position - data.xpos[self._body]
        current_inv = np.zeros(4)
        mujoco.mju_negQuat(current_inv, data.xquat[self._body])
        delta = np.zeros(4)
        mujoco.mju_mulQuat(delta, quat, current_inv)
        mujoco.mju_quat2Vel(err[3:], delta, 1.0)
        return err

    def solve(self, data, position: Sequence[float], quat: Sequence[float]) -> List[float]:
        """
        Joint positions that put the body at the target, starting from those in data.

        Params:
            data: The model's data, whose joint positions to start from. It is not changed.
            position: Target position [m] of the body in the world.
            quat: Target orientation (w, x, y, z) of the body in the world.

        Return:
            List[float]: The joints' positions, within their limits.
        """
        position = np.asarray(position, dtype=float)
        quat = np.asarray(quat, dtype=float)
        scratch = self._scratch
        scratch.qpos[:] = data.qpos
        scratch.mocap_pos[:] = data.mocap_pos
        scratch.mocap_quat[:] = data.mocap_quat
        jacp = np.zeros((3, self._model.nv))
        jacr = np.zeros((3, self._model.nv))
        for _ in range(self._iterations):
            mujoco.mj_kinematics(self._model, scratch)
            mujoco.mj_comPos(self._model, scratch)
            err = self.error(scratch, position, quat)
            if np.linalg.norm(err) < self._tolerance:
                break
            mujoco.mj_jacBody(self._model, scratch, jacp, jacr, self._body)
            jac = np.vstack([jacp, jacr])[:, self._dofs]
            dq = jac.T @ np.linalg.solve(jac @ jac.T + self._damping**2 * np.eye(6), err)
            largest = np.abs(dq).max()
            if largest > self._max_step:
                dq *= self._max_step / largest
            scratch.qpos[self._qpos] = np.clip(scratch.qpos[self._qpos] + dq, self._lower, self._upper)
        return scratch.qpos[self._qpos].tolist()
