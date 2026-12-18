"""A stationary double-support window must precede the first reach command."""
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock

import numpy as np
from gz.math7 import Vector3d
from course_arm_system import CourseArmSystem


class PickupStance(unittest.TestCase):
    def setUp(self):
        self.arm=CourseArmSystem.__new__(CourseArmSystem)
        self.arm.phase='prepare_pick'
        self.arm.action='pick'
        self.arm.status='running'
        self.arm.held=False
        self.arm.balance_gait=True
        self.arm.center=np.array([.49,0.,.81])
        self.arm.phase_time=self.arm.started=0.
        self.arm.qref=self.arm.settled_since=None
        self.arm.evidence={}
        self.q=np.linspace(0,.2,14)
        self.feet=np.array([[0.,.12,.035],[0.,-.12,.035]])

    def sample(self,t,lead=.031,contacts=8,stopped=True,velocity=0.):
        self.arm.prepare_pick(t,self.q,np.array([lead,0.,.79]),np.eye(3),self.feet,
                              np.array([velocity,0.,0.]),contacts,stopped)

    def test_reanchor_dwell_holds_gait_ownership_until_center_of_support_recovers(self):
        self.sample(.1,lead=.049)
        self.assertIsNone(self.arm.qref)
        self.sample(.6)
        self.sample(1.6)
        self.assertEqual(self.arm.phase,'prepare_pick')
        self.sample(2.52)
        self.assertEqual(self.arm.phase,'pregrasp')
        np.testing.assert_array_equal(self.arm.qref,self.q)
        self.assertGreater(self.arm.evidence['pickup_stance']['steady_sim_s'],.85)
        self.assertEqual(self.arm.phase_time,self.arm.started)
        self.arm.presets={}
        self.arm.wrist_positions=np.array([[.25,.16,1.], [.25,-.16,1.]])
        self.arm.progress(4.1,self.q,np.zeros(3),np.eye(3))
        self.assertEqual(self.arm.phase,'pregrasp')
        reached=self.arm.qref.copy()
        self.arm.progress(4.2,reached,np.zeros(3),np.eye(3))
        self.assertEqual(self.arm.phase,'open')
        np.testing.assert_array_equal(self.arm.open_origins,self.arm.wrist_positions)

    def test_braking_foot_lift_stop_request_and_missing_support_reset_window(self):
        for fault in ('speed','moving','contacts','foot'):
            with self.subTest(fault=fault):
                self.setUp()
                self.sample(.5)
                if fault=='foot':self.feet[0,2]=.065
                self.sample(2.45,contacts=0 if fault=='contacts' else 8,
                            stopped=fault!='moving',velocity=.2 if fault=='speed' else 0.)
                self.feet[0,2]=.035
                self.sample(2.65)
                self.assertEqual(self.arm.phase,'prepare_pick')
                self.assertIsNone(self.arm.qref)

    def test_shelf_beyond_supported_reach_is_rejected_before_arm_ownership(self):
        self.arm.center[0] = .577
        self.sample(1.)
        self.sample(2.6)
        self.assertFalse(self.arm.held)
        self.assertIsNone(self.arm.qref)
        self.assertEqual(self.arm.status,'failed')
        self.assertIn('超出双足支撑',self.arm.reason)
        self.assertAlmostEqual(self.arm.evidence['pickup_stance']['support_to_carton_m'],.577)

    def test_reach_reserves_support_when_leading_at_a_distant_shelf(self):
        # Measured stance with the feet staggered 72 mm: both the old
        # individual depth and lead thresholds passed before the forward tip.
        self.feet[:,0] = [-.036,.036]
        self.arm.center[0] = .537417
        self.sample(1.,lead=.034585)
        self.sample(2.6,lead=.034585)
        info=self.arm.evidence['pickup_stance']
        self.assertAlmostEqual(info['reach_reserve_m'],.009585)
        self.assertLess(info['pelvis_to_carton_m'],.522)
        self.assertLess(info['support_to_carton_m'],.543)
        self.assertEqual((self.arm.status,self.arm.phase,self.arm.held),('failed','idle',False))
        self.assertIsNone(self.arm.qref)
        self.assertEqual(self.arm.reason,'取货前实测商品超出双足支撑下的抓取范围，已停止开臂')

    def test_reach_preserves_neutral_and_close_stances(self):
        for lead,depth in ((.024,.539),(.034,.515),(.025,.543),(.006,.52)):
            with self.subTest(lead=lead,depth=depth):
                self.setUp()
                self.arm.center[0] = depth
                self.sample(1.,lead=lead)
                self.sample(2.6,lead=lead)
                self.assertEqual(self.arm.phase,'pregrasp')
                self.assertAlmostEqual(self.arm.evidence['pickup_stance']['reach_reserve_m'],
                                       max(0.,lead-.025))

    def test_reach_stops_before_next_arm_command_on_forward_escape_lean_or_lift(self):
        for phase, lead, vx, pitch, foot_z, unsafe in [
            ('close', .064, .07, 0., .035, True),
            ('open', .025, .01, .30, .035, True),
            ('pregrasp', .025, .01, 0., .064, True),
            ('close', .064, -.07, 0., .035, False),
        ]:
            with self.subTest(phase=phase, lead=lead, vx=vx, pitch=pitch, foot_z=foot_z):
                self.setUp()
                arm = self.arm
                arm.phase, arm.next, arm.next_write = phase, 0., float('inf')
                arm.qref = self.q.copy()
                arm.refresh_frames, arm.measure_item, arm.receive, arm.progress = (Mock() for _ in range(4))
                feet = [Mock(), Mock()]
                feet[0].world_pose.return_value.pos.return_value = Vector3d(0., .12, foot_z)
                feet[1].world_pose.return_value.pos.return_value = Vector3d(0., -.12, .035)
                c, s = np.cos(pitch), np.sin(pitch)
                rot = np.array([[c, 0., s], [0., 1., 0.], [-s, 0., c]])
                arm.tick(1., object(), self.q, np.array([lead, 0., .79]), rot, None, feet,
                         np.array([vx, 0., 0.]), 8, True)
                if unsafe:
                    self.assertEqual((arm.status, arm.phase, arm.held), ('failed', 'idle', False))
                    self.assertIsNone(arm.qref)
                    self.assertIn('reach_balance_stop', arm.evidence)
                    arm.progress.assert_not_called()
                else:
                    self.assertEqual((arm.status, arm.phase), ('running', phase))
                    arm.progress.assert_called_once()

    def test_timeout_or_cancel_keeps_the_hand_empty_and_releases_joint_ownership(self):
        self.sample(8.04,lead=.049)
        self.assertEqual((self.arm.status,self.arm.phase,self.arm.held),('failed','idle',False))
        self.assertIsNone(self.arm.qref)
        self.setUp()
        with tempfile.TemporaryDirectory() as folder:
            self.arm.command_path=Path(folder)/'command.json'
            self.arm.token='active'
            self.arm.last_command=None
            self.arm.command_path.write_text(json.dumps(dict(action='cancel',token='active')))
            self.arm.receive(.6,self.q,[0.,0.,.79])
        self.assertEqual((self.arm.status,self.arm.phase,self.arm.held),('failed','idle',False))
        self.assertIsNone(self.arm.qref)

    def test_one_hand_miss_retracts_and_corrects_only_from_measured_error(self):
        arm=self.arm
        arm.phase='close'
        arm.presets={}
        arm.center=np.array([.50,0.,.81])
        arm.visual_center=arm.center.copy()
        arm.stock=dict(size=(.09,.08,.20),grip_extra=0.,pick_center=arm.center.tolist())
        arm.attempt=1
        arm.retry_bias=np.zeros((2,3))
        arm.cartesian_bias=np.zeros((2,3))
        arm.wrist_positions=arm.center+np.array([[-.025,.11,0.],[-.025,-.072,0.]])
        arm.wrist_normals=np.array([[0.,-1.,0.],[0.,1.,0.]])
        arm.arm_geometry=dict(hand_mesh_gap_m=.05,palm_forward=[1.,1.],elbow_outward_m=[.18,.18])
        arm.velocity=np.zeros(3)
        arm.closed_since=None
        arm.evidence=dict(failures=[])
        arm.track=Mock()
        arm.progress(5.6,self.q,np.zeros(3),np.eye(3))
        self.assertEqual(arm.phase,'withdraw_pick')
        self.assertFalse(arm.held)
        self.assertEqual(arm.evidence['failures'][0]['code'],'single_palm')
        self.assertEqual(arm.evidence['palm_check']['ready'],[False,True])
        self.assertAlmostEqual(arm.retry_bias[0,1],-.018)
        self.assertAlmostEqual(arm.retry_bias[1,1],0.)
        arm.pick_camera=Mock()
        arm.phase='reacquire'
        arm.reacquire(object(),9.)
        self.assertEqual((arm.attempt,arm.phase),(2,'locate_product'))
        self.assertIsNone(arm.visual_center)
        arm.reacquire(object(),16.)
        self.assertEqual((arm.status,arm.phase,arm.held),('failed','idle',False))
        self.assertIn('左掌',arm.reason)

    def test_lift_without_shelf_clearance_never_reports_success(self):
        arm=self.arm
        arm.phase='lift'
        arm.held=True
        arm.presets={}
        arm.stock=dict(size=(.09,.08,.20),grip_extra=0.,pick_center=arm.center.tolist())
        arm.lift_origin=arm.center.copy()
        arm.wrist_positions=np.array([arm.center+[0,.07,0],arm.center-[0,.07,0]])
        arm.velocity=np.zeros(3)
        arm.track=Mock()
        arm.valid_branch=Mock(return_value=True)
        arm.evidence=dict(failures=[],source_position=arm.center.tolist())
        arm.attempt=1
        arm.arm_geometry={}
        arm.cartesian_bias=np.zeros((2,3))
        for t in (4.4,5.,7.1):
            arm.progress(t,self.q,np.zeros(3),np.eye(3))
        self.assertEqual(arm.evidence['lift_check']['stable_sim_s'],0)
        self.assertEqual(arm.evidence['failures'][0]['code'],'lift_blocked')
        self.assertEqual((arm.held,arm.phase),(False,'withdraw_pick'))
