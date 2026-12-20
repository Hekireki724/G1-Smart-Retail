"""Physical policy and free-base regressions. No live commands."""
import sys,unittest
from pathlib import Path
import xml.etree.ElementTree as E
import numpy as np
import yaml
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from codex_g1.locomotion_policy import LocomotionPolicy,VelocityTracker
class PolicyTests(unittest.TestCase):
    def setUp(self):self.p=LocomotionPolicy()
    def test_one_bin_brake_hold_releases_for_clear_path_turn_docking_or_payload(self):
        import time
        from types import SimpleNamespace
        from codex_g1.adaptive_speed import CommandSlew,load_config
        from drivers.locomotion_system import LocomotionSystem
        cfg=load_config()
        now=time.monotonic()
        for command,turn,held,next_range,expect_stop in [
            (.42,0.,False,.405,True),(.42,0.,False,.61,False),
            (.16,0.,False,.405,False),(.42,.03,False,.405,False),(.42,0.,True,.405,False)
        ]:
            rig=SimpleNamespace(speed_config=cfg,slew=CommandSlew(cfg),obstacle_contacts=[],emergency=False,
                                test=False,command_at=now,policy=SimpleNamespace(dt=.02),speed_status={},
                                arms=SimpleNamespace(held=False))
            def apply(distance,v,w):
                rig.scan_info=(np.array([[distance,0.]]),1.,now)
                return LocomotionSystem.guarded_command(rig,[v,0.,w],1.,np.zeros(3))
            self.assertEqual(apply(.355,.42,0.)[0],0.)
            self.assertTrue(rig.speed_status["empty_forward_brake"])
            rig.arms.held=held
            value=apply(next_range,command,turn)[0]
            self.assertEqual(value==0.,expect_stop)
    def test_unloaded_shelf_approach_limits_each_integral_in_its_own_body_axis(self):
        # Face the shelves (+world Y). A planted foot can saturate the lateral
        # correction while the next short forward step still needs to build.
        heading = [2**-.5, 0., 0., 2**-.5]
        for side in (-1., 1.):
            with self.subTest(side=side):
                tracker = VelocityTracker()
                outputs = [tracker.command(
                    [.095, 0., 0.], [side*.14, 0., .79], heading,
                    [side*.10, 0., 0.], [0., 0., 0.], .02,
                    pickup_error=side*.14) for _ in range(240)]
                self.assertTrue(all(np.isclose(step[1], side*.21) for step in outputs))
                self.assertGreater(outputs[100][0], outputs[0][0]+.13)
                self.assertTrue(all(0. < step[0] <= .40 for step in outputs))
                self.assertAlmostEqual(outputs[-1][0], .40)
                self.assertLess(abs(tracker.linear_integral[0]), .01)
                self.assertGreater(tracker.linear_integral[1], .22)

    def test_loaded_approach_limits_footfall_feedback_and_clears_state_on_exit(self):
        tracker=VelocityTracker()
        def step(yaw,measured,scope=True):
            return tracker.command([.12,0.,yaw],[0.,0.,.79],[1.,0.,0.,0.],
                                   [-.18,-.20,0.],[0.,0.,measured],.02,loaded_approach=scope)
        for yaw,measured in ((.17,-.45),(-.17,.45)):
            for _ in range(90):
                output=step(yaw,measured)
                self.assertLessEqual(abs(output[2]),.38)
                self.assertLessEqual(abs(output[1]),.105)
                self.assertLessEqual(output[0],.29)
                self.assertLessEqual(abs(tracker.approach_yaw_integral),.09)
        step(0.,.32,False)
        self.assertEqual(tracker.approach_yaw_integral,0.)
        self.assertEqual(tracker.filtered_yaw_rate,.32)

    def test_scoped_pivot_bounds_position_integral_and_policy_speed(self):
        tracker=VelocityTracker()
        tracker.anchor=np.array([.48,0.])
        tracker.linear_integral=np.array([.3,-.25])
        support=np.array([.02,0.])
        output=tracker.command([0.,0.,0.],[0.,0.,.79],[np.cos(.15),0.,np.sin(.15),0.],
                               [-.5,0.,0.],[0.,0.,0.],.02,turn_center=support)
        self.assertLessEqual(np.linalg.norm(tracker.anchor-support),.075+1.e-12)
        self.assertLessEqual(np.linalg.norm(output[:2]),.23+1.e-12)
        self.assertLessEqual(np.max(abs(tracker.linear_integral)),.21)

    def test_grasp_targets_cannot_enter_mirrored_action_history(self):
        reference=LocomotionPolicy()
        for mirror in (False,True,True,False):
            values=(reference.default,np.zeros(29),[1,0,0,0],[0,0,0],[0,0,-.27])
            expected=reference.step(*values,mirror=mirror)
            actual=self.p.step(*values,mirror=mirror)
            np.testing.assert_allclose(actual,expected,atol=1e-6)
            self.p.target[15:]=np.linspace(-1.1,1.1,14)
    def test_reflection_is_involution_and_preserves_nominal_pose(self):
        p=self.p
        a=np.arange(29,dtype=float)
        mirror=lambda x:x[p.mirror_order]*p.mirror_sign
        np.testing.assert_allclose(mirror(mirror(a)),a)
        np.testing.assert_allclose(mirror(p.default),p.default,atol=1e-6)
        out=p.step(p.default,np.zeros(29),[1,0,0,0],[0,0,0],[0,0,-.3],mirror=True)
        self.assertTrue(np.isfinite(out).all())
    def test_transfer_stop_requires_fresh_scope_and_forward_escape(self):
        import time
        from types import SimpleNamespace
        from unittest.mock import Mock
        from drivers.locomotion_system import LocomotionSystem
        foot=Mock()
        foot.world_pose.return_value.pos.return_value.x.return_value=0.
        foot.world_pose.return_value.pos.return_value.y.return_value=0.
        s=SimpleNamespace(transfer_scope_at=time.monotonic(),speed_config={'command_max_wall_age':1.},
              course_floor='store_f1',loaded_delivery_brake=False,emergency=False,obstacle_contacts=[],
              arms=SimpleNamespace(held=True,phase='carry'),policy_command=[-.12,0.,0.],
              transfer_braking=False,feet=[foot,foot])
        rot=np.diag([1.,1.,.98])
        def update(requested=(0,0,0),slew=(0,0,0),lead=.05,forward=.1):
            return LocomotionSystem.update_transfer_braking(s,None,requested,slew,
                np.array([lead,0,.8]),rot,np.array([forward,0.,0.]))
        self.assertFalse(update(lead=.02))
        self.assertFalse(update(forward=0.))
        self.assertTrue(update())
        self.assertTrue(update(lead=0.,forward=0.))
        self.assertFalse(update(requested=(0,0,.05)))
        self.assertFalse(update(slew=(-.03,0,0)))
        for attr,value in [('emergency',True),('loaded_delivery_brake',True),
                           ('obstacle_contacts',['chest']),('course_floor','store_f2'),
                           ('transfer_scope_at',None),('transfer_scope_at',time.monotonic()-3.)]:
            old=getattr(s,attr)
            setattr(s,attr,value)
            self.assertFalse(update(),attr)
            setattr(s,attr,old)
        s.arms.held=False
        self.assertFalse(update())
        s.arms.held=True;s.arms.phase='place'
        self.assertFalse(update())
    def test_street_brake_is_limited_to_loaded_stationary_forward_escape(self):
        from types import SimpleNamespace
        from unittest.mock import Mock
        from drivers.locomotion_system import LocomotionSystem
        foot=Mock()
        foot.world_pose.return_value.pos.return_value.x.return_value=0.
        foot.world_pose.return_value.pos.return_value.y.return_value=0.
        s=SimpleNamespace(transfer_scope_at=None,course_floor='outdoor',loaded_delivery_brake=False,
                emergency=False,obstacle_contacts=[],arms=SimpleNamespace(held=True,phase='carry'),
                policy_command=[-.149,0.,0.],transfer_braking=False,feet=[foot,foot])
        # The loaded robot points towards negative Y at a crossing. Test
        # measured lead and speed in the heading frame, not a world-axis sign.
        def update(request=(0,0,0),command=(0,0,0),up=.9916,lead=.0545,v=.164):
            rot=np.array([[0.,1.,0.],[-1.,0.,0.],[0.,0.,up]])
            return LocomotionSystem.update_transfer_braking(s,None,request,command,
                  np.array([0.,-lead,.79]),rot,np.array([0.,-v,0.]))
        self.assertFalse(update(up=.998))
        self.assertFalse(update(v=-.08))
        self.assertFalse(update(lead=.025))
        self.assertTrue(update())
        self.assertTrue(update(lead=.01,v=0.))
        self.assertFalse(update(request=(.12,0.,0.)))
        self.assertTrue(update(request=(0.,0.,-.27),command=(0.,0.,-.27)))
        self.assertFalse(update(command=(.05,0.,-.27)))
        self.assertFalse(update(command=(0.,-.04,.05)))
        s.arms.held=False
        self.assertFalse(update())
        s.arms.held=True
        s.arms.phase='release'
        self.assertFalse(update())
        s.arms.phase='carry'
        for key,active in [('emergency',True),('obstacle_contacts',['torso']),('loaded_delivery_brake',True)]:
            original=getattr(s,key)
            setattr(s,key,active)
            self.assertFalse(update(),key)
            setattr(s,key,original)
    def test_outdoor_pivot_has_no_dock_scope_and_needs_fresh_scans(self):
        import time
        from types import SimpleNamespace
        from drivers.locomotion_system import LocomotionSystem
        from codex_g1.adaptive_speed import load_config
        now=time.monotonic()
        scan=(np.zeros((0,2)),20.,now)
        rig=SimpleNamespace(speed_config=load_config(),course_floor='outdoor',next_policy=20.,
               emergency=False,obstacle_contacts=[],loaded_delivery_brake=False,reverse_active=False,
               arms=SimpleNamespace(held=True,phase='carry',posture_fault=None,center=[18.,5.,1.],product_id='course_juice'),
               locked_base=False,scan_info=scan,rear_scan_info=scan)
        test=LocomotionSystem.loaded_control_scope
        self.assertTrue(test(rig,now,turning=True))
        self.assertFalse(test(rig,now))
        for stamp in (None,now-10.):
            self.assertFalse(test(rig,stamp,turning=True))
        for k,v in [('locked_base',True),('emergency',True),('obstacle_contacts',['wall']),
                    ('rear_scan_info',None),('scan_info',(scan[0],10.,now)),('reverse_active',True)]:
            saved=getattr(rig,k)
            setattr(rig,k,v)
            self.assertFalse(test(rig,now,turning=True),k)
            setattr(rig,k,saved)
        rig.arms.held=False
        self.assertFalse(test(rig,now,turning=True))

    def test_outdoor_loaded_yield_does_not_ask_for_a_sustained_reverse_step(self):
        def command(tilt, yaw=0., street=True, speed=0.):
            tracker = VelocityTracker()
            tracker.anchor = np.array([-.08,0.])
            tracker.linear_integral[:] = [-.18,0.]
            q = [np.cos(tilt/2),0.,np.sin(tilt/2),0.]
            return tracker.command([speed,0.,yaw],[0.,0.,.79],q,[.074,0.,0.],[0.,0.,0.],
                                   .02,transfer_stop=True,street_stop=street)
        for yaw in (0.,.27,-.27):
            cmd=command(.13,yaw)
            self.assertGreaterEqual(cmd[0],-.025)
            self.assertLessEqual(cmd[0],0.)
            self.assertLessEqual(abs(cmd[2]),.38)
            self.assertEqual(np.sign(cmd[2]),np.sign(yaw))
        self.assertLess(command(.13,street=False)[0],-.025)
        self.assertLess(command(.01)[0],-.025)
        self.assertLess(command(.13,speed=-.04)[0],-.025)

    def test_transfer_feedback_bounds_anchor_and_keeps_blue_brake_separate(self):
        def stop(**kw):
            tracker=VelocityTracker()
            tracker.anchor=np.array([-.4,0.])
            tracker.linear_integral[:]=[-.32,0.]
            cmd=tracker.command([0,0,0],[0,0,.8],[1,0,0,0],[.25,0,0],[0,0,0],.02,**kw)
            return tracker,cmd
        limited,cmd=stop(transfer_stop=True)
        self.assertLessEqual(np.linalg.norm(limited.anchor),.025001)
        self.assertAlmostEqual(np.linalg.norm(cmd[:2]),.13)
        blue,bcmd=stop(loaded_stop=True)
        self.assertAlmostEqual(np.linalg.norm(bcmd[:2]),.24)
        self.assertAlmostEqual(np.linalg.norm(blue.anchor),.4)
        _,normal=stop()
        self.assertAlmostEqual(normal[0],-.5)
    def test_loaded_shelf_stop_rebases_only_in_quiet_two_foot_support(self):
        from types import SimpleNamespace
        from unittest.mock import Mock
        from drivers.locomotion_system import LocomotionSystem
        def fixture():
            return SimpleNamespace(shelf_stop_until=9.,shelf_stance_rebased=False,course_floor='store_f1',
                transfer_scope_at=4.,support_contacts=2,loaded_control_scope=lambda t:True,
                tracker=SimpleNamespace(anchor=np.array([0.,2.10]),linear_integral=np.array([0.,.17]),line_anchor=3.))
        def sample(body,lead=.03,high=False,vel=.08,request=0.,time=5.):
            feet=[]
            for x in (-.09,.09):
                foot=Mock();foot.pos.return_value.x.return_value=x
                foot.pos.return_value.y.return_value=2.-lead
                foot.pos.return_value.z.return_value=.07 if high else .035
                feet.append(foot)
            # Heading is world +Y. The zero-command anchor may only rebase
            # on real planted soles which still support the measured pelvis.
            rot=np.array([[0.,-1.,0.],[1.,0.,0.],[0.,0.,1.]])
            LocomotionSystem.settle_shelf_departure(body,time,np.array([request,0.,0.]),np.zeros(3),
                np.array([0.,2.,.79]),rot,np.array([0.,vel,0.]),.03,feet)
        body=fixture();sample(body)
        self.assertTrue(body.shelf_stance_rebased)
        np.testing.assert_allclose(body.tracker.anchor,[0.,2.])
        np.testing.assert_allclose(body.tracker.linear_integral,0.)
        for invalid in ({'high':True},{'vel':.25},{'lead':.10},{'request':.09},{'time':11.}):
            body=fixture();sample(body,**invalid)
            self.assertFalse(body.shelf_stance_rebased)
            np.testing.assert_allclose(body.tracker.anchor,[0.,2.10])
        body=fixture();body.course_floor='outdoor';sample(body);self.assertFalse(body.shelf_stance_rebased)

    def test_both_lidar_soft_limit_bounds_checkout_forward_and_lateral_steps(self):
        import time
        from types import SimpleNamespace
        from codex_g1.adaptive_speed import CommandSlew,corridor_limit,load_config
        from drivers.locomotion_system import LocomotionSystem
        cfg=load_config()
        cfg['max_linear']=.8
        obstacle=np.array([[.40,.34]])
        clear=np.empty((0,2))
        t=12.
        speed=np.array([0.,.08,0.])
        def shot(points):
            return (points,t,time.monotonic())
        def observe(front,rear):
            body=SimpleNamespace(speed_config=cfg,scan_info=front,rear_scan_info=rear,
                speed_status=corridor_limit(obstacle,.12,0.,cfg,.08),slew=CommandSlew(cfg),
                policy=SimpleNamespace(dt=.02))
            body.slew.value[:]=(.12,0.,0.)
            cmd,guard=LocomotionSystem.guard_center_step(body,np.array([.12,0.,0.]),t,speed,0.,False)
            return body,cmd,guard
        q=np.array([2**-.5,0.,0.,2**-.5])
        for front,rear in ((shot(obstacle),shot(clear)),(shot(clear),shot(-obstacle))):
            body,cmd,guard=observe(front,rear)
            self.assertFalse(guard['hard_stop'])
            self.assertAlmostEqual(guard['limit'],.08916,places=4)
            self.assertAlmostEqual(body.speed_status['limit'],guard['limit'])
            self.assertAlmostEqual(body.slew.value[0],guard['limit'])
            self.assertAlmostEqual(cmd[0],guard['limit'])
            tracker=VelocityTracker()
            for _ in range(45):
                step=tracker.command(cmd,[.09,0.,.8],q,speed,[0,0,0],.02,
                    loaded_approach=True,checkout_error=.09,checkout_speed_limit=guard['limit'])
                self.assertLessEqual(np.linalg.norm(step[:2]),guard['limit']+1.e-10)
            self.assertGreater(min(step[:2]),.015)
        for front,rear in ((None,shot(clear)),(shot(clear),None)):
            _,cmd,guard=observe(front,rear)
            self.assertTrue(guard['hard_stop'])
            self.assertFalse(np.any(cmd))
        # Above 0.17m/s the measured braking term exceeds the constant guard;
        # the whole telemetry message must still be plain JSON primitives.
        import json
        speed[1]=.23
        _,_,near=observe(shot(obstacle),shot(clear))
        json.dumps(near)
        speed[1]=.08
        _,cmd,guard=observe(shot(clear),shot(clear))
        self.assertAlmostEqual(cmd[0],.12)
        old,new=VelocityTracker(),VelocityTracker()
        for _ in range(45):
            params=(cmd,[.09,0.,.8],q,speed,[0,0,0],.02)
            previous=old.command(*params,loaded_approach=True,checkout_error=.09)
            current=new.command(*params,loaded_approach=True,checkout_error=.09,checkout_speed_limit=guard['limit'])
            np.testing.assert_array_equal(current,previous)

    def test_loaded_checkout_lateral_tracking_respects_payload_step_limits(self):
        q=np.array([2**-.5,0.,0.,2**-.5])
        for offset in (-.09,.09):
            with self.subTest(offset=offset):
                tracker=VelocityTracker()
                observed=[]
                for _ in range(45):
                    observed.append(tracker.command([.12,0.,0.],[offset,0.,.8],q,[0,0,0],[0,0,0],.02,
                        loaded_approach=True,checkout_error=offset))
                samples=np.asarray(observed)
                self.assertGreater(samples[-1,1]*np.sign(offset),.07)
                self.assertLessEqual(np.max(np.abs(samples[:,1])),.105001)
                self.assertGreater(samples[-1,0],samples[0,0])
                self.assertLessEqual(np.max(samples[:,0]),.292001)
                legacy=VelocityTracker().command([.12,0,0],[offset,0.,.8],q,[0,0,0],[0,0,0],.02,
                                                 loaded_approach=True)
                self.assertAlmostEqual(legacy[1],0.)

    def test_clamped_carton_wrist_housings_and_external_contacts(self):
        from types import SimpleNamespace
        from drivers.locomotion_system import clamped_between_palms, is_held_palm_contact
        from gz.msgs10.contact_pb2 import Contact
        palms=np.array([[0.,.06,1.],[0.,-.06,1.]])
        arms=SimpleNamespace(held=True,center=np.array([.025,0.,1.]),wrist_positions=palms)
        self.assertTrue(clamped_between_palms(arms))
        contact=Contact()
        contact.collision1.name='course_milk::body::graspable_body_collision'
        for joint in ('left_wrist_pitch_link','right_wrist_yaw_link','left_wrist_roll_link','torso_link'):
            contact.collision2.name='g1::'+joint+'::'+joint+'_collision_1'
            self.assertEqual(is_held_palm_contact(joint,contact,True),joint in ('left_wrist_pitch_link','right_wrist_yaw_link'))
            self.assertFalse(is_held_palm_contact(joint,contact,False))
        contact.collision2.name='g1::left_wrist_pitch_link::left_wrist_pitch_link_collision_1'
        contact.collision1.name='scene_environment::fixtures::course_pick_top_collision'
        self.assertFalse(is_held_palm_contact('left_wrist_pitch_link',contact,True))
        for center in ([0.,.063,1.],[.07,0.,1.],[1.,0.,1.]):
            arms.center=np.array(center)
            self.assertFalse(clamped_between_palms(arms))
        arms.held=False
        arms.center=np.array([0.,0.,1.])
        self.assertFalse(clamped_between_palms(arms))

    def test_contact_cache_keeps_classification_across_release_and_regrasp(self):
        from types import SimpleNamespace
        from unittest.mock import patch
        from drivers.locomotion_system import LocomotionSystem
        from gz.msgs10.contacts_pb2 import Contacts

        system=LocomotionSystem()
        system.link_contacts={}
        system.arms=SimpleNamespace(held=True,product_id='course_milk',center=np.zeros(3),
                                    wrist_positions=np.array([[0.,.06,0.],[0.,-.06,0.]]))
        link='left_wrist_pitch_link'
        wrist='g1::'+link+'::'+link+'_collision_1'
        carton='course_milk::body::graspable_body_collision'
        table='scene_environment::fixtures::course_drop_top_collision'
        sample=Contacts()
        for name in (carton,table):
            c=sample.contact.add()
            c.collision1.name=wrist
            c.collision2.name=name
        with patch('drivers.locomotion_system.time.monotonic',return_value=10.) as clock:
            system.on_contacts(link,sample)
            system.arms.held=False
            system.recent_contacts()
            self.assertEqual(system.grasp_pairs,[(wrist,carton)])
            self.assertEqual(system.obstacle_contacts,[(wrist,table)])
            clock.return_value=10.2
            system.on_contacts(link,sample)
            system.arms.held=True
            system.recent_contacts()
            self.assertEqual(system.grasp_contacts,0)
            self.assertEqual(system.obstacle_contacts,[(wrist,carton),(wrist,table)])
            system.arms.center=np.array([.3,0.,0.])
            system.on_contacts(link,sample)
            system.arms.center=np.zeros(3)
            system.recent_contacts()
            self.assertEqual(system.grasp_contacts,0)
            clock.return_value=11.21
            system.recent_contacts()
            self.assertEqual(system.obstacle_contacts,[])

    def test_only_sole_ground_contacts_are_filtered(self):
        from drivers.locomotion_system import is_sole_ground_contact
        from gz.msgs10.contact_pb2 import Contact
        c=Contact()
        c.collision1.name='g1::left_ankle_roll_link::sole'
        c.collision2.name='floor::body::floor_collision'
        self.assertTrue(is_sole_ground_contact('left_ankle_roll_link',c))
        self.assertFalse(is_sole_ground_contact('pelvis',c))
        c.collision2.name='rack_A::body::collision'
        self.assertFalse(is_sole_ground_contact('left_ankle_roll_link',c))
    def test_export_contract_and_sdk_mapping(self):
        p=self.p
        self.assertEqual(len(set(p.names)),29)
        self.assertEqual(sorted(p.order.tolist()),list(range(29)))
        np.testing.assert_allclose(p.default[p.order],p.default_policy)
        result=p.step(p.default,np.zeros(29),[1,0,0,0],[0,0,0],[0,0,0])
        self.assertEqual(p.last_observation.shape,(1,480))
        self.assertTrue(np.isfinite(result).all())
    def test_per_term_history_oldest_first(self):
        p=self.p
        p.step(p.default,np.zeros(29),[1,0,0,0],[1,2,3],[0,0,0])
        p.step(p.default,np.zeros(29),[1,0,0,0],[4,5,6],[.1,0,0])
        scale=np.asarray(p.cfg['observations']['base_ang_vel']['scale'])
        np.testing.assert_allclose(p.last_observation[0,:12],np.tile(np.array([1,2,3])*scale,4))
        np.testing.assert_allclose(p.last_observation[0,12:15],np.array([4,5,6])*scale)
    def test_torque_saturates_at_motor_limits(self):
        p=self.p
        for sign in (-1,1):
            p.target=np.ones(29)*100*sign
            np.testing.assert_allclose(p.torque(np.zeros(29),np.zeros(29)),sign*p.limits)
    def test_empty_pivot_keeps_normal_anchoring_before_saturation(self):
        for sign in (-1.,1.):
            base,guard=VelocityTracker(),VelocityTracker()
            def turn(tracker,x,guarded):
                return tracker.command([0.,0.,sign*.3],[x,0.,.79],[1.,0.,0.,0.],
                                       np.zeros(3),np.zeros(3),.02,empty_pivot=guarded)
            for x in (0.,-.05,-.08,-.10):
                np.testing.assert_allclose(turn(guard,x,True),turn(base,x,False))
            integral=guard.linear_integral.copy()
            for _ in range(50):
                current=turn(guard,-.30,True)
                self.assertAlmostEqual(np.linalg.norm(current[:2]),.205,places=6)
                self.assertGreater(current[2]*sign,.70)
            np.testing.assert_allclose(guard.linear_integral,integral)

    def test_empty_pivot_keeps_lateral_balance_authority(self):
        for sign in (-1.,1.):
            base,guard=VelocityTracker(),VelocityTracker()
            def turn(tracker,x,guarded):
                return tracker.command([0.,0.,sign*.3],[0.,x,.79],[1.,0.,0.,0.],
                                       np.zeros(3),np.zeros(3),.02,empty_pivot=guarded)
            for x in (0.,-.05,-.10,-.15):
                np.testing.assert_allclose(turn(guard,x,True),turn(base,x,False))
            integral=guard.linear_integral.copy()
            for _ in range(50):
                current=turn(guard,-.30,True)
                self.assertAlmostEqual(np.linalg.norm(current[:2]),.30,places=6)
                self.assertGreater(current[2]*sign,.70)
            self.assertAlmostEqual(guard.linear_integral[0],integral[0])

    def test_empty_pivot_limited_along_rotating_body_axis(self):
        for yaw in (-1.,0.,1.57):
            q=[np.cos(yaw/2),0.,0.,np.sin(yaw/2)]
            axis=np.array([np.cos(yaw),np.sin(yaw)])
            for sign in (-1.,1.):
                tracker=VelocityTracker()
                tracker.command([0.,0.,.3],[0.,0.,.79],q,np.zeros(3),np.zeros(3),.02,empty_pivot=True)
                for _ in range(50):
                    out=tracker.command([0.,0.,.3],[*(-.20*sign*axis),.79],q,
                                        np.zeros(3),np.zeros(3),.02,empty_pivot=True)
                    self.assertAlmostEqual(out[0],sign*.205)
                    self.assertAlmostEqual(axis@tracker.linear_integral,0.)
                    self.assertGreater(out[2],0.)

    def test_empty_shelf_pivot_uses_live_in_place_turn_only(self):
        from types import SimpleNamespace
        import time
        from drivers.locomotion_system import LocomotionSystem,FLOOR
        from codex_g1.adaptive_speed import load_config
        now=time.monotonic()
        scan=(np.empty((0,2)),53.6,now)
        rig=SimpleNamespace(course_floor=FLOOR,command_at=now,scan_info=scan,rear_scan_info=scan,
            speed_config=load_config(),test=False,reverse_active=False,emergency=False,obstacle_contacts=[],
            arms=SimpleNamespace(phase='idle',held=False,posture_fault=False,stock={'pick_dock':(5.23,2.47,np.pi/2)}))
        def enabled(x=5.17,y=1.71,raw=(0,0,.3),slew=(0,0,.3)):
            return LocomotionSystem.empty_pickup_pivot(rig,[x,y],raw,slew,53.62)
        self.assertTrue(enabled())
        self.assertTrue(enabled(raw=(0,0,-.3),slew=(0,0,-.2)))
        for args in [dict(raw=(0,0,0)),dict(slew=(0,0,0)),dict(raw=(.12,0,.3)),dict(slew=(.12,0,.3)),
                     dict(x=5.7),dict(y=2.48)]:
            self.assertFalse(enabled(**args))
        for obj,attr,value in [(rig,'course_floor','outdoor'),(rig,'emergency',True),(rig,'scan_info',None),
                               (rig,'rear_scan_info',(scan[0],51.,now)),(rig,'command_at',now-4.),
                               (rig,'reverse_active',True),(rig,'obstacle_contacts',['leg']),
                               (rig.arms,'held',True),(rig.arms,'phase','pregrasp'),(rig.arms,'posture_fault',True)]:
            old=getattr(obj,attr)
            setattr(obj,attr,value)
            self.assertFalse(enabled(),attr)
            setattr(obj,attr,old)

    def test_checkout_staging_feedback_requires_a_scoped_cross_aisle_step(self):
        from types import SimpleNamespace
        from drivers.locomotion_system import LocomotionSystem,FLOOR
        rig=SimpleNamespace(course_floor=FLOOR,transfer_scope_at=2.,loaded_control_scope=lambda t:t==2.,
                            arms=SimpleNamespace(stock={'drop_dock':(4.73,-6.27,np.pi/2)}))
        def active(x=4.45,y=-7.23,heading_x=.99,v=.105):
            return LocomotionSystem.checkout_staging_step(rig,(x,y),heading_x,v)
        self.assertTrue(active())
        self.assertTrue(active(x=5.21,heading_x=-.97))
        for change in [dict(v=0.),dict(v=.28),dict(heading_x=.11),dict(x=3.8),dict(y=-6.69),dict(y=-7.8)]:
            self.assertFalse(active(**change))
        rig.course_floor='outdoor'
        self.assertFalse(active())
        rig.course_floor=FLOOR
        rig.transfer_scope_at=None
        self.assertFalse(active())

    def test_checkout_steering_integral_never_reaches_pivot_input(self):
        for sign in (-1.,1.):
            a,b=VelocityTracker(),VelocityTracker()
            def step(obj, v, w, scoped):
                return obj.command([v,0.,sign*w],[4.45,-7.23,.79],[1.,0.,0.,0.],
                                   [v,0.,0.],np.zeros(3),.02,staging_step=scoped)
            for _ in range(130):
                bounded=step(a,.105,.13,True)
                normal=step(b,.105,.13,False)
                np.testing.assert_allclose(bounded[:2],normal[:2])
                self.assertLessEqual(abs(a.yaw_integral),.10001)
                self.assertLessEqual(abs(bounded[2]),.48001)
                self.assertGreater(sign*bounded[2],.38)
            self.assertGreater(abs(normal[2]),.70)
            self.assertEqual(step(a,0.,0.,True)[2],0.)
            self.assertEqual(a.yaw_integral,0.)
            self.assertGreater(abs(step(a,0.,.27,True)[2]),.70)

    def test_loaded_pivot_caps_stance_correction_in_both_directions(self):
        for sign in (-1.,1.):
            with self.subTest(sign=sign):
                tracker=VelocityTracker()
                def yaw_step(x,turn_center):
                    return tracker.command([0.,0.,sign*.27],[x,0.,.79],
                                           [1.,0.,0.,0.],np.zeros(3),np.zeros(3),
                                           .02,turn_center=turn_center)
                center=np.zeros(2)
                yaw_step(0.,center)
                for _ in range(100):
                    command=yaw_step(-.16,center)
                    self.assertLessEqual(np.linalg.norm(command[:2]),.205001)
                    self.assertGreater(sign*command[2],.5)
                # An unloaded turn uses the general velocity tracker.
                self.assertGreater(yaw_step(-.16,None)[0],.205)

    def test_stop_and_turn_hold_position(self):
        t=VelocityTracker()
        np.testing.assert_allclose(t.command([0,0,0],[0,0,.8],[1,0,0,0],[0,0,0],[0,0,0],.02),[0,0,0])
        cmd=t.command([0,0,.2],[.1,0,.8],[1,0,0,0],[0,0,0],[0,0,0],.02)
        self.assertAlmostEqual(cmd[0],0);self.assertGreater(cmd[2],0)
        correction=t.command([0,0,.2],[.2,0,.8],[1,0,0,0],[0,0,0],[0,0,0],.02)
        self.assertLess(correction[0],0)
    def test_free_base_with_joint_force_actuation(self):
        m=E.parse(ROOT/'runtime/locomotion/models/g1_walking.sdf').find('model')
        self.assertNotEqual(m.findtext('static'),'true')
        self.assertEqual(len(m.findall('joint')),30)
        for j in m.findall('joint'):self.assertNotEqual(j.findtext('parent'),'world')
        source=(ROOT/'drivers/locomotion_system.py').read_text()
        self.assertIn('joint.set_force(ecm',source)
        for forbidden in ('set_linear_velocity','add_world_force','set_world_pose','/set_pose'):
            self.assertNotIn(forbidden,source)
        for side in ('left','right'):
            foot=m.find("link[@name='"+side+"_ankle_roll_link']")
            self.assertGreater(len(foot.findall('collision')),0)
            self.assertEqual(foot.findtext('sensor/contact/topic'),'/g1/walking/contacts/'+side+'_ankle_roll_link')
    def test_locked_variant_fixes_legs_and_preserves_arm_actuation(self):
        from codex_g1.motion_model import LEG_JOINTS, select_model
        source = ROOT/'runtime/locomotion/models/g1_walking.sdf'
        self.assertEqual(select_model(source,'articulated'),source)
        with self.assertRaises(ValueError):
            select_model(source,'invalid')
        model = E.parse(select_model(source,'locked')).find('model')
        joints = {j.get('name'): j for j in model.findall('joint')}
        self.assertEqual({name for name,j in joints.items() if j.get('type')=='fixed'},
                         set(LEG_JOINTS))
        self.assertTrue(all(joints[n].get('type')=='revolute' for n in self.p.names[12:]))
        self.assertEqual([joints[n].get('type') for n in ('world_to_x','x_to_y','y_to_pelvis')],
                         ['prismatic','prismatic','revolute'])
        self.assertEqual(joints['world_to_x'].findtext('parent'),'world')
        self.assertEqual(joints['planar_support'].findtext('axis/xyz'),'0 0 1')
        self.assertEqual(model.findtext('plugin[module_name]/motion_mode'),'locked')
        self.assertEqual(len(model.findall('plugin[module_name]')),1)
        self.assertFalse(hasattr(LocomotionPolicy(inference=False),'session'))

    def test_lidar_excludes_self_but_rgb_and_external_geometry_remain_visible(self):
        m=E.parse(ROOT/'runtime/locomotion/models/g1_walking.sdf').find('model')
        lidar=m.find(".//sensor[@type='gpu_lidar']/lidar")
        mask=int(lidar.findtext('visibility_mask'))
        visuals=m.findall('.//visual');self.assertGreater(len(visuals),20)
        self.assertTrue(all(mask&int(v.findtext('visibility_flags'))==0 for v in visuals))
        self.assertNotEqual(mask&0xFFFFFFFF,0)  # Default scene/NPC rendering layer.
        for camera in m.findall('.//camera'):
            rgb_mask=int(camera.findtext('visibility_mask') or str(0xFFFFFFFF))
            self.assertTrue(all(rgb_mask&int(v.findtext('visibility_flags')) for v in visuals))
class RearLidarTests(unittest.TestCase):
    def test_pelvis_scanners_in_generated_and_shipped_models(self):
        from scripts.build_walking_model import build
        installed = E.parse(ROOT/'runtime/locomotion/models/g1_walking.sdf').getroot()
        for label, tree in [('installed', installed), ('generated', build(implicit=True))]:
            with self.subTest(model=label):
                pelvis = tree.find("model/link[@name='pelvis']")
                self.assertEqual(len(pelvis.findall("sensor[@type='gpu_lidar']")), 2)
                for name, topic, x, yaw in [
                    ('navigation_lidar', '/model/g1/nav_scan', 0.30, 0),
                    ('rear_navigation_lidar', '/model/g1/rear_scan', -0.24, np.pi)
                ]:
                    sensor = pelvis.find(f"sensor[@name='{name}']")
                    self.assertEqual(sensor.findtext('topic'), topic)
                    self.assertEqual(sensor.findtext('always_on'), 'true')
                    self.assertEqual(int(sensor.findtext('update_rate')), 25)
                    np.testing.assert_allclose(
                        [float(v) for v in sensor.findtext('pose').split()], [x, 0, -0.40, 0, 0, yaw])
                    sweep = sensor.find('lidar/scan/horizontal')
                    self.assertEqual(int(sweep.findtext('samples')), 181)
                    self.assertAlmostEqual(float(sweep.findtext('min_angle')), -np.pi/2)
                    self.assertAlmostEqual(float(sweep.findtext('max_angle')), np.pi/2)
                    if label == 'installed':
                        self.assertEqual(sensor.findtext('lidar/visibility_mask'), '1')
                plugins = [p for p in tree.findall('model/plugin')
                           if p.findtext('module_name') == 'locomotion_system']
                self.assertEqual([p.findtext('course_floor') for p in plugins], ['store_f1'])

    def test_bridge_keeps_scan_and_command_topics_independent(self):
        entries = yaml.safe_load((ROOT/'config/walking_bridge.yaml').read_text())
        for ros, gz, ros_type, gz_type, direction in [
            ('/nav/scan', '/model/g1/nav_scan', 'sensor_msgs/msg/LaserScan', 'gz.msgs.LaserScan', 'GZ_TO_ROS'),
            ('/nav/rear_scan', '/model/g1/rear_scan', 'sensor_msgs/msg/LaserScan', 'gz.msgs.LaserScan', 'GZ_TO_ROS'),
            ('/nav/cmd_vel_sim', '/g1/walking/cmd_vel', 'geometry_msgs/msg/Twist', 'gz.msgs.Twist', 'ROS_TO_GZ'),
            ('/nav/station_reverse', '/g1/walking/station_reverse', 'geometry_msgs/msg/Twist', 'gz.msgs.Twist', 'ROS_TO_GZ')
        ]:
            with self.subTest(topic=ros):
                matches = [r for r in entries if r['ros_topic_name'] == ros or r['gz_topic_name'] == gz]
                self.assertEqual([(r['ros_topic_name'], r['gz_topic_name'], r['ros_type_name'],
                                   r['gz_type_name'], r['direction']) for r in matches],
                                 [(ros, gz, ros_type, gz_type, direction)])

if __name__=='__main__':unittest.main()
