# Copyright (c) 2026, Flexiv Ltd. All rights reserved.
"""Tests of the scene, the robot's control modes, its wrist sensor and its gripper."""

import glob
import os
import sys
import unittest

import mujoco
import numpy as np

REPO_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, REPO_DIR)

from flexiv_mujoco.robot import ControlMode, FlexivRobot, Gripper, _joint_actuator
from flexiv_mujoco.scene import SceneBuilder

ASSETS = os.path.join(REPO_DIR, "assets", "mjcf")
GRAV = os.path.join(ASSETS, "grippers", "flexiv_grav", "flexiv_grav.xml")


def mjcf_of(asset):
    return os.path.join(ASSETS, f"flexiv_{asset}", f"flexiv_{asset}.xml")


def build(asset, tools=(), position=(0.0, 0.0, 0.0)):
    """A scene with one robot, at its home pose, and its FlexivRobot."""
    builder = SceneBuilder()
    in_scene = builder.add_robot("robot", mjcf_of(asset), position, tools=tools)
    model, data = builder.compile()
    return model, data, in_scene


def run(model, data, robots, seconds, torques=None):
    for _ in range(int(seconds / model.opt.timestep)):
        for robot in robots:
            if torques is not None:
                robot.apply_torques(torques(robot))
            robot.before_step()
        mujoco.mj_step(model, data)


class SceneTest(unittest.TestCase):
    def test_every_robot_loads(self):
        """Every robot MJCF attaches to a scene, with its actuated joints and a home pose."""
        tested = 0
        for path in sorted(glob.glob(os.path.join(ASSETS, "flexiv_*", "flexiv_*.xml"))):
            with self.subTest(robot=os.path.basename(path)):
                builder = SceneBuilder()
                in_scene = builder.add_robot("robot", path)
                model, data = builder.compile()
                self.assertGreaterEqual(len(in_scene.joint_names), 7)
                robot = FlexivRobot(model, data, "robot", in_scene.joint_names)
                np.testing.assert_allclose(robot.q, [in_scene.home[n] for n in in_scene.joint_names])
                tested += 1
        self.assertGreaterEqual(tested, 19)

    def test_two_robots(self):
        builder = SceneBuilder()
        a = builder.add_robot("a", mjcf_of("rizon_4"), (0.0, -0.5, 0.0))
        b = builder.add_robot("b", mjcf_of("rizon_4"), (0.0, 0.5, 0.0), (0.0, 0.0, 0.0, 1.0))
        model, data = builder.compile()
        self.assertTrue(all(n.startswith("a/") for n in a.joint_names))
        self.assertTrue(all(n.startswith("b/") for n in b.joint_names))
        self.assertAlmostEqual(data.body("b/base_link").xpos[1], 0.5)

    def test_gripper_on_each_flange(self):
        """A dual-arm robot takes a gripper on each flange, each its own prefix."""
        tools = [
            {"mjcf": GRAV, "prefix": "left_", "flange": "left_arm_flange"},
            {"mjcf": GRAV, "prefix": "right_", "flange": "right_arm_flange"},
        ]
        model, data, in_scene = build("enlight_ll", tools)
        self.assertEqual([t.flange for t in in_scene.tools], ["robot/left_arm_flange", "robot/right_arm_flange"])
        for tool in in_scene.tools:
            # The gripper's joint hangs below its flange
            body = model.joint(tool.joints[0]).bodyid[0]
            while body not in (0, model.body(tool.flange).id):
                body = model.body_parentid[body]
            self.assertEqual(body, model.body(tool.flange).id)


class ControlModeTest(unittest.TestCase):
    def test_position_mode_holds_home(self):
        """The servos, with gravity compensation, hold the home pose."""
        for asset in ["rizon_4", "enlight_ll", "mico_plus"]:
            with self.subTest(robot=asset):
                model, data, in_scene = build(asset)
                robot = FlexivRobot(model, data, "robot", in_scene.joint_names)
                home = np.array(robot.q)
                robot.hold_position()
                run(model, data, [robot], 1.0)
                self.assertLess(np.abs(np.array(robot.q) - home).max(), 1e-3)

    def test_effort_mode_with_gravity_torques_holds(self):
        """Commanding the gravity torques, as a robot's controller does, holds the pose."""
        model, data, in_scene = build("rizon_4")
        robot = FlexivRobot(model, data, "robot", in_scene.joint_names)
        dofs = [model.joint(n).dofadr[0] for n in in_scene.joint_names]
        robot.switch_control_mode(ControlMode.EFFORT)
        self.assertEqual(robot.control_mode, ControlMode.EFFORT)
        home = np.array(robot.q)
        run(model, data, [robot], 1.0, torques=lambda r: data.qfrc_bias[dofs])
        self.assertLess(np.abs(np.array(robot.q) - home).max(), 1e-3)

    def test_effort_mode_without_torques_falls(self):
        model, data, in_scene = build("rizon_4")
        robot = FlexivRobot(model, data, "robot", in_scene.joint_names)
        robot.teleport_to([0.0, -0.5, 0.0, 1.0, 0.0, 0.5, 0.0])
        robot.switch_control_mode(ControlMode.EFFORT)
        q = np.array(robot.q)
        run(model, data, [robot], 0.3, torques=lambda r: [0.0] * r.arm_dof)
        self.assertGreater(np.abs(np.array(robot.q) - q).max(), 0.01)

    def test_back_to_position_mode_holds_where_it_is(self):
        model, data, in_scene = build("rizon_4")
        robot = FlexivRobot(model, data, "robot", in_scene.joint_names)
        robot.switch_control_mode(ControlMode.EFFORT)
        run(model, data, [robot], 0.1, torques=lambda r: [0.0] * r.arm_dof)
        robot.switch_control_mode(ControlMode.POSITION)
        q = np.array(robot.q)
        run(model, data, [robot], 1.0)
        self.assertLess(np.abs(np.array(robot.q) - q).max(), 0.02)

    def test_torques_are_limited(self):
        model, data, in_scene = build("rizon_4")
        robot = FlexivRobot(model, data, "robot", in_scene.joint_names)
        robot.switch_control_mode(ControlMode.EFFORT)
        robot.apply_torques([1e6] * robot.arm_dof)
        mujoco.mj_forward(model, data)
        for joint, tau in zip(in_scene.joint_names, robot.tau):
            limit = model.actuator_forcerange[_joint_actuator(model, model.joint(joint).id)][1]
            self.assertAlmostEqual(tau, limit)


# A light link on a hinge, like the flange behind a wrist joint, driven by torque
LIGHT_LINK = """
<mujoco>
  <option timestep="0.0005" integrator="implicitfast" gravity="0 0 0"/>
  <worldbody>
    <body name="link">
      <joint name="joint" type="hinge" axis="0 0 1"/>
      <geom type="cylinder" size="0.03 0.01"/>
      <inertial pos="0 0 0" mass="0.5" diaginertia="0.0003 0.0003 0.0003"/>
    </body>
  </worldbody>
  <actuator>
    <position name="joint" joint="joint" kp="100" kv="1" forcerange="-100 100"/>
  </actuator>
</mujoco>
"""


class ControllerMotorTest(unittest.TestCase):
    """The joints whose motor the controller simulates, as Elements Studio does."""

    def test_armature_drops_to_zero(self):
        model, data, in_scene = build("rizon_4")
        published = [model.dof_armature[model.joint(n).dofadr[0]] for n in in_scene.joint_names]
        robot = FlexivRobot(model, data, "robot", in_scene.joint_names,
                            controller_motor_joints=in_scene.joint_names[:-1])
        self.assertEqual(robot.controller_motor_joints, in_scene.joint_names[:-1])
        armature = [model.dof_armature[model.joint(n).dofadr[0]] for n in in_scene.joint_names]
        self.assertEqual(armature[:-1], [0.0] * 6)
        self.assertEqual(armature[-1], published[-1])
        self.assertGreater(published[-1], 0.0)

    def test_joint_with_a_spring_joint_keeps_it(self):
        """A joint that models its motor and spring in the engine keeps the motor's inertia."""
        model = mujoco.MjModel.from_xml_string("""
            <mujoco>
              <worldbody>
                <body name="link1">
                  <joint name="joint1" axis="0 0 1" armature="0.5"/>
                  <joint name="joint1_spring" axis="0 0 1" stiffness="1000"/>
                  <geom type="box" size="0.1 0.1 0.1" mass="1"/>
                  <body name="link2" pos="0.3 0 0">
                    <joint name="joint2" axis="0 0 1" armature="0.2"/>
                    <geom type="box" size="0.1 0.1 0.1" mass="1"/>
                  </body>
                </body>
              </worldbody>
              <actuator>
                <position joint="joint1" kp="100"/>
                <position joint="joint2" kp="100"/>
              </actuator>
            </mujoco>""")
        data = mujoco.MjData(model)
        robot = FlexivRobot(model, data, "robot", ["joint1", "joint2"],
                            controller_motor_joints=["joint1", "joint2"], motor_link_damping=2.0)
        self.assertEqual(robot.controller_motor_joints, ["joint2"])
        dofs = [model.joint(n).dofadr[0] for n in ("joint1", "joint2")]
        np.testing.assert_allclose(model.dof_armature[dofs], [0.5, 0.0])
        robot.switch_control_mode(ControlMode.EFFORT)
        np.testing.assert_allclose(model.dof_damping[dofs], [0.0, 2.0])

    def test_damper_in_effort_mode_only(self):
        """In EFFORT mode the damping is motor_link_damping and the step starts with the commanded
        torque; back in POSITION mode the model's damping and gravity compensation return."""
        model, data, in_scene = build("rizon_4")
        dofs = [model.joint(n).dofadr[0] for n in in_scene.joint_names]
        robot = FlexivRobot(model, data, "robot", in_scene.joint_names,
                            controller_motor_joints=in_scene.joint_names, motor_link_damping=2.0)
        np.testing.assert_array_equal(model.dof_damping[dofs], 0.0)
        robot.switch_control_mode(ControlMode.EFFORT)
        np.testing.assert_array_equal(model.dof_damping[dofs], 2.0)
        data.qvel[dofs] = np.linspace(-1.0, 1.0, len(dofs))
        robot.before_step()
        np.testing.assert_allclose(data.qfrc_applied[dofs], 2.0 * data.qvel[dofs])
        robot.switch_control_mode(ControlMode.POSITION)
        np.testing.assert_array_equal(model.dof_damping[dofs], 0.0)
        robot.before_step()
        np.testing.assert_allclose(data.qfrc_applied[dofs], data.qfrc_bias[dofs])

    def _two_step(self, motor_link_damping):
        """A light link driven, as Elements Studio drives it, by the torque of a spring and damper
        to a still motor, from the state at the start of each step. Returns the largest distance
        from the motor over the last 0.1 s [rad]."""
        stiffness, damping, motor = 5000.0, 2.0, 0.01
        model = mujoco.MjModel.from_xml_string(LIGHT_LINK)
        data = mujoco.MjData(model)
        robot = FlexivRobot(model, data, "robot", ["joint"], controller_motor_joints=["joint"],
                            motor_link_damping=motor_link_damping)
        robot.switch_control_mode(ControlMode.EFFORT)
        worst = 0.0
        for i in range(1000):
            q, dq = robot.q[0], robot.dq[0]
            robot.apply_torques([stiffness * (motor - q) - damping * dq])
            robot.before_step()
            mujoco.mj_step(model, data)
            if i >= 800:
                worst = max(worst, abs(robot.q[0] - motor))
        return worst

    def test_damper_keeps_a_light_link_stable(self):
        self.assertLess(self._two_step(2.0), 1e-4)

    def test_light_link_rings_without_it(self):
        self.assertGreater(self._two_step(0.0), 1e-3)


class PerJointModeTest(unittest.TestCase):
    """An AICO2 on Elements Studio v3.11.x: two controllers, each driving its own joints, the
    torso by velocity."""

    TORSO = ["robot/body_joint1", "robot/body_joint2"]

    def setUp(self):
        self.model, self.data, in_scene = build("aico2_4")
        self.robot = FlexivRobot(self.model, self.data, "robot", in_scene.joint_names)
        self.robot.hold_position()
        self.left = [n for n in in_scene.joint_names if n.startswith("robot/left_arm_")]
        self.right = [n for n in in_scene.joint_names if n.startswith("robot/right_arm_")]

    def q_of(self, joints):
        return np.array([self.data.joint(j).qpos[0] for j in joints])

    def test_velocity_drive_follows_command(self):
        self.robot.drive_velocities(self.TORSO, 1.0e4)
        self.assertEqual(self.robot.control_mode_of(self.TORSO[0]), ControlMode.VELOCITY)
        self.assertIsNone(self.robot.control_mode)
        start = self.q_of(self.TORSO)
        # body_joint2 starts at its lower limit, 0
        self.robot.apply_velocities([0.1, 0.05], self.TORSO)
        run(self.model, self.data, [self.robot], 1.0)
        np.testing.assert_allclose(self.q_of(self.TORSO) - start, [0.1, 0.05], atol=0.01)

    def test_velocity_drive_holds_at_zero(self):
        """A stiff velocity loop barely creeps under the arms' weight."""
        self.robot.drive_velocities(self.TORSO, 1.0e4)
        start = self.q_of(self.TORSO)
        self.robot.apply_velocities([0.0, 0.0], self.TORSO)
        run(self.model, self.data, [self.robot], 1.0)
        self.assertLess(np.abs(self.q_of(self.TORSO) - start).max(), np.radians(1.0))

    def test_one_arm_by_torque_leaves_the_other_held(self):
        self.robot.switch_control_mode(ControlMode.EFFORT, self.left)
        right = self.q_of(self.right)
        dofs = [self.model.joint(n).dofadr[0] for n in self.left]
        for _ in range(int(1.0 / self.model.opt.timestep)):
            self.robot.apply_torques(self.data.qfrc_bias[dofs], self.left)
            self.robot.before_step()
            mujoco.mj_step(self.model, self.data)
        self.assertEqual(self.robot.control_mode_of(self.right[0]), ControlMode.POSITION)
        self.assertLess(np.abs(self.q_of(self.right) - right).max(), 1e-3)

    def test_unknown_joint_raises(self):
        with self.assertRaises(KeyError):
            self.robot.switch_control_mode(ControlMode.EFFORT, ["robot/no_joint"])


class WristSensorTest(unittest.TestCase):
    def test_sign(self):
        """The reading is what the side beyond the sensor exerts on the rest of the robot, as the
        Isaac Sim bridge reports it: a push on the flange adds to it as it is."""
        model, data, in_scene = build("rizon_4s")
        robot = FlexivRobot(model, data, "robot", in_scene.joint_names, ft_sensor_prefix="robot/")
        self.assertTrue(robot.has_ft_sensor)
        robot.hold_position()
        flange = model.body("robot/flange").id
        site = model.site("robot/link7_ft_sensor").id

        def force_in_world(push):
            """The sensor's force, in the world, once the arm is at rest under the push."""
            data.xfrc_applied[flange, :3] = push
            run(model, data, [robot], 2.0)
            self.assertLess(np.abs(robot.dq).max(), 1e-5)
            return data.site_xmat[site].reshape(3, 3) @ np.array(robot.wrist_wrench[0])

        free = force_in_world([0.0, 0.0, 0.0])
        push = np.array([0.0, 0.0, 10.0])
        np.testing.assert_allclose(force_in_world(push) - free, push, atol=1e-3)

    def test_no_sensor_reads_zero(self):
        model, data, in_scene = build("rizon_4")
        robot = FlexivRobot(model, data, "robot", in_scene.joint_names)
        self.assertFalse(robot.has_ft_sensor)
        self.assertEqual(robot.wrist_wrench, ([0.0] * 3, [0.0] * 3))


class GripperTest(unittest.TestCase):
    def test_open_and_close(self):
        # Raised, so the gripper clears the floor at the home pose
        model, data, in_scene = build("enlight_l", [{"mjcf": GRAV, "prefix": "grav_", "flange": "flange"}],
                                      position=(0.0, 0.0, 0.5))
        tool = in_scene.tools[0]
        gripper = Gripper(model, data, tool.prefix + "finger_width_joint", 0.1, 0.0)
        robot = FlexivRobot(model, data, "robot", in_scene.joint_names, grippers=[gripper])
        joint = data.joint(tool.prefix + "finger_width_joint")
        gripper.open()
        run(model, data, [robot], 1.0)
        self.assertGreater(joint.qpos[0], 0.09)
        gripper.close()
        run(model, data, [robot], 1.0)
        self.assertLess(joint.qpos[0], 0.01)


if __name__ == "__main__":
    unittest.main()
