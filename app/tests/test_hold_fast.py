"""Numerical parity and release guards for the physics-step grip wrench."""
import unittest
from unittest.mock import Mock

import numpy as np
from gz.math7 import Pose3d, Vector3d

from codex_g1.arm_kinematics import PALM
from codex_g1.extraction import load_profile
from course_arm_system import CourseArmSystem, frame, vector


class GripWrench(unittest.TestCase):
    def setUp(self):
        arm = self.arm = CourseArmSystem.__new__(CourseArmSystem)
        arm.item = Mock()
        arm.item.valid.return_value = True
        arm.item.world_pose.return_value = Pose3d()
        arm.item.world_linear_velocity.return_value = Vector3d.ZERO
        arm.item.world_angular_velocity.return_value = Vector3d.ZERO
        arm.wrists = (Mock(), Mock())
        for wrist in arm.wrists:
            wrist.world_pose.return_value = Pose3d(-PALM[0], 0., -PALM[2], 0., 0., 0.)
            wrist.world_linear_velocity.return_value = Vector3d.ZERO
        arm.wrist_positions = np.array([[.02, .09, 0.], [-.01, -.07, .02]])
        arm.center = np.zeros(3)
        arm.balance_gait = arm.held = True
        arm.phase = 'carry'
        arm.action = 'pick'
        arm.stock = {'mass': .39}
        arm.palm_offset = Vector3d(*PALM)
        arm.grip_start = 0.
        arm.grip_offset = np.array([.045, -.018, .024])

    def test_native_wrench_matches_array_model_and_equal_wrist_reactions(self):
        arm = self.arm
        rng = np.random.default_rng(3858)
        for walking in (True, False):
            arm.balance_gait = walking
            for age in (0., .15, .24, 1.5, 2.4):
                for scale in (.1, 1.):
                    with self.subTest(walking=walking, age=age, scale=scale):
                        arm.item.world_pose.return_value = Pose3d(
                            *rng.uniform(-.09, .09, 3), *rng.uniform(-2., 2., 3))
                        arm.item.world_linear_velocity.return_value = Vector3d(
                            *(scale*rng.uniform(-2., 2., 3)))
                        arm.item.world_angular_velocity.return_value = Vector3d(
                            *(scale*rng.uniform(-10., 10., 3)))
                        for wrist in arm.wrists:
                            wrist.world_pose.return_value = Pose3d(
                                -PALM[0], 0., -PALM[2], *rng.uniform(-.3, .3, 3))
                            wrist.world_linear_velocity.return_value = Vector3d(*rng.uniform(-1., 1., 3))
                        mid = arm.wrist_positions.mean(axis=0)
                        speed = np.zeros(3)
                        if walking:
                            wrists = [frame(w.world_pose.return_value) for w in arm.wrists]
                            mid = np.mean([p + r @ PALM for p, r in wrists], axis=0)
                            speed = np.mean([vector(w.world_linear_velocity.return_value)
                                             for w in arm.wrists], axis=0)
                        p, rotation = frame(arm.item.world_pose.return_value)
                        velocity = vector(arm.item.world_linear_velocity.return_value)
                        angular = vector(arm.item.world_angular_velocity.return_value)
                        load, bias = load_profile(age)
                        force = np.clip(load*(180.*(mid + bias*arm.grip_offset - p) +
                                              12.*(speed - velocity) + [0., 0., .39*9.81]), -22., 22.)
                        torque = np.clip(.6*np.cross(rotation[:, 2], [0., 0., 1.]) -
                                         .05*angular, -.4, .4)
                        arm.item.reset_mock()
                        for wrist in arm.wrists:
                            wrist.reset_mock()
                        arm.apply_hold(None, age)
                        self.assertTrue(arm.held)
                        arm.item.add_world_wrench.assert_called_once()
                        _, actual, twist = arm.item.add_world_wrench.call_args.args
                        np.testing.assert_allclose(vector(actual), force, rtol=0., atol=1e-12)
                        np.testing.assert_allclose(vector(twist), torque, rtol=0., atol=1e-12)
                        for wrist in arm.wrists:
                            if walking:
                                wrist.world_linear_velocity.assert_called_once_with(None, arm.palm_offset)
                            else:
                                wrist.world_linear_velocity.assert_not_called()
                            wrist.add_world_force.assert_called_once()
                            reaction = wrist.add_world_force.call_args.args[1]
                            np.testing.assert_allclose(vector(reaction), -.5*force, rtol=0., atol=1e-12)

    def test_bad_palm_feedback_releases_without_forces(self):
        for bad in (None, Vector3d(0., np.nan, 0.), Vector3d(np.inf, 0., 0.), Vector3d(2., 2., 2.)):
            with self.subTest(bad=bad):
                self.arm.held = True
                self.arm.posture_fault = None
                self.arm.wrists[1].world_linear_velocity.return_value = bad
                self.arm.apply_hold(None, 1.)
                self.assertFalse(self.arm.held)
                self.assertIn('手掌速度', self.arm.posture_fault)
                self.arm.item.add_world_wrench.assert_not_called()
                for wrist in self.arm.wrists:
                    wrist.add_world_force.assert_not_called()

    def test_slip_retains_distinct_lift_and_carry_responses(self):
        self.arm.item.world_pose.return_value = Pose3d(.231, 0., 0., 0., 0., 0.)
        self.arm.apply_hold(None, 1.)
        self.assertFalse(self.arm.held)
        self.assertIn('滑落', self.arm.reason)
        self.arm.held = True
        self.arm.phase = 'lift'
        self.arm.next = 1.035
        self.arm.failed_pick = Mock()
        self.arm.apply_hold(None, 1.)
        self.assertFalse(self.arm.held)
        self.assertEqual(self.arm.failed_pick.call_args.args[1], 'slip')
        self.arm.item.add_world_wrench.assert_not_called()
