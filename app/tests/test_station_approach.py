"""Measured-pose regressions for the course tables' final approach. No live commands."""
import json
import math
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
from codex_g1.adaptive_speed import load_config
from codex_g1.controller import G1Controller
from codex_g1.course_arms import PICK_DOCK, DROP_DOCK
from codex_g1.map_oracle import SupermarketMapOracle

ROOT=Path(__file__).resolve().parents[1]


class StationApproach(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.oracle=SupermarketMapOracle(ROOT,ROOT/'runtime/district/scenes/store_f1')

    def rig(self, dock, offset=.10, yaw_error_deg=0):
        self.x,self.y=dock[0]+offset,dock[1]-1.0
        self.yaw=dock[2]+math.radians(yaw_error_deg)
        self.t=1.
        self.v=self.w=0.
        self.observed_velocity=None
        self.commands=[]
        ctrl=SimpleNamespace(oracle=self.oracle,speed_config=load_config(),_progress=Mock(),
                             navigation_cancel=threading.Event(),locomotion_fault=False,
                             contact_active=False,collision_events=2,pedestrians=lambda:[])
        def pose():
            ctrl.odom_time=self.t
            return dict(position=[self.x,self.y,.79], yaw=self.yaw,
                        sim_stamp=dict(sec=int(self.t),nanosec=round((self.t%1)*1e9)),
                        linear_velocity=[self.v if self.observed_velocity is None else self.observed_velocity,0.,0.],
                        angular_velocity=[0.,0.,self.w])
        ctrl.control_pose=pose
        ctrl._station_scan_pair=lambda:((np.empty((0,2)),self.t,self.t),)*2
        ctrl.motion_arc_is_free=lambda *args:G1Controller.motion_arc_is_free(ctrl,*args)
        def publish(v,w):
            self.commands.append([dock[1]-self.y,v,w,self.yaw])
            self.v,self.w=v,w
        ctrl.publish_velocity=publish
        ctrl.stop=Mock(side_effect=lambda:publish(0.,0.))
        return ctrl

    def advance(self,dt):
        self.t+=dt
        self.yaw+=self.w*dt
        self.x+=self.v*dt*math.cos(self.yaw)
        self.y+=self.v*dt*math.sin(self.yaw)

    def drive(self,ctrl,dock,advance=None):
        with patch('codex_g1.controller.time.monotonic',side_effect=lambda:self.t), \
             patch('codex_g1.controller.time.sleep',side_effect=advance or self.advance):
            return G1Controller.approach_station(ctrl,dock)

    def test_sideways_arrival_near_shelf_hands_off_to_final_turn_only_in_pick_lane(self):
        for dock, offset, depth, handoff in [
                (PICK_DOCK, .065, .78, True),
                (PICK_DOCK, .085, .78, False),
                (PICK_DOCK, .020, .75, False),
                (DROP_DOCK, .065, .78, False)]:
            with self.subTest(dock=dock, offset=offset, depth=depth), \
                    patch.dict('os.environ', G1_EXECUTION_BACKEND='joint_policy'):
                c = self.rig(dock, offset, -127.)
                self.y = dock[1] - depth
                c.pose, c.lock = c.control_pose, threading.Lock()
                c.arrival_radius_m, c.max_linear, c.max_angular, c.lookahead_m = .06, .70, .30, .45
                c.velocity_messages = c.stop_command_events = 0
                c.max_observed_linear = c.max_observed_angular = 0.
                c._lookahead_point = Mock(side_effect=RuntimeError("continue tracking"))
                route = [[self.x, self.y], [dock[0], dock[1]-.85]]
                if handoff:
                    result = G1Controller._follow_path(c, route, approach_dock=dock)
                    self.assertGreater(result["final_goal_distance_m"], c.arrival_radius_m)
                    c._lookahead_point.assert_not_called()
                    c.stop.assert_called_once()
                else:
                    with self.assertRaisesRegex(RuntimeError, "continue tracking"):
                        G1Controller._follow_path(c, route, approach_dock=dock)

    def test_both_docks_brake_on_centerline_without_turning_to_the_endpoint(self):
        for dock,offset,yaw in [(PICK_DOCK,-.10,6.),(DROP_DOCK,.10,-6.)]:
            with self.subTest(dock=dock):
                ctrl=self.rig(dock,offset,yaw)
                result=self.drive(ctrl,dock)
                self.assertEqual(result['collision_events'],0)
                self.assertGreaterEqual(result['settled_sim_seconds'],.75)
                self.assertLess(abs(result['lateral_error_m']),.052)
                self.assertLess(result['distance_to_goal_m'],.09)
                self.assertAlmostEqual(result['max_forward_command'],.16)
                self.assertGreater(result['path_length_m'],.90)
                self.assertGreater(len(result['actual_path']),10)
                for remain,v,w,h in self.commands:
                    self.assertTrue(0<=v<=.16)
                    self.assertLessEqual(abs(w),.17)
                    if remain<.15:
                        self.assertLessEqual(w*(h-dock[2]),1.e-9)

    def test_locked_base_stops_inside_tested_arm_reach_on_both_tables(self):
        for dock in (PICK_DOCK,DROP_DOCK):
            with self.subTest(dock=dock):
                ctrl=self.rig(dock,offset=0.)
                pose=ctrl.control_pose
                ctrl.control_pose=lambda: dict(pose(),execution_backend='locked_planar')
                ctrl.delivery_brake_pub=Mock()
                with patch('codex_g1.controller.time.monotonic',side_effect=lambda:self.t), \
                     patch('codex_g1.controller.time.sleep',side_effect=self.advance):
                    result=G1Controller.approach_station(ctrl,dock,carrying=dock==DROP_DOCK)
                self.assertLess(result['distance_to_goal_m'],.012)
                self.assertGreater(result['settled_sim_seconds'],.74)

    def test_empty_pickup_turns_back_toward_center_before_the_final_straight(self):
        # The failed 05ed approach was already 5 cm left at 30.4 cm remaining.
        # Check both sides and retain the original final straight approach.
        for offset in (-.0502,.0502):
            c=self.rig(PICK_DOCK)
            self.yaw=math.pi/2
            poses=iter((-.304,-.14))
            def advance(dt):
                self.t+=dt
                try:
                    self.y=PICK_DOCK[1]+next(poses)
                    self.x=PICK_DOCK[0]+offset
                except StopIteration:
                    c.navigation_cancel.set()
            with self.assertRaisesRegex(RuntimeError,'取消'):
                self.drive(c,PICK_DOCK,advance)
            middle=next(row for row in self.commands if abs(row[0]-.304)<1.e-6)
            self.assertAlmostEqual(middle[1],.095)
            self.assertAlmostEqual(middle[2],math.copysign(.17,offset))
            final=next(row for row in self.commands if abs(row[0]-.14)<1.e-6)
            self.assertAlmostEqual(final[2],0.)

    def test_scan_arriving_during_snapshot_is_fresh_but_stale_data_stops(self):
        ctrl = self.rig(PICK_DOCK, offset=0.)
        def incoming():
            stamp = self.t
            self.t += .0005
            return ((np.empty((0,2)), stamp, self.t),)*2
        ctrl._station_scan_pair = incoming
        result = self.drive(ctrl, PICK_DOCK)
        self.assertLess(result['distance_to_goal_m'], .10)
        for sim_age, wall_age in ((.36, .001), (.01, 1.51), (.01, -.02)):
            with self.subTest(sim_age=sim_age, wall_age=wall_age):
                ctrl = self.rig(PICK_DOCK, offset=0.)
                ctrl._station_scan_pair = lambda: ((np.empty((0,2)),self.t,self.t),
                    (np.empty((0,2)),self.t-sim_age,self.t-wall_age))
                with self.assertRaisesRegex(RuntimeError, "雷达或里程计"):
                    self.drive(ctrl, PICK_DOCK)
                self.assertFalse(any(v or w for _,v,w,_ in self.commands))
                self.assertTrue(any(ev.args[0]=='station_telemetry_stop' for ev in ctrl._progress.call_args_list))

    def test_missing_scan_obstacle_person_cancel_and_map_stop(self):
        for failure in ['stale','laser','npc','cancel','contact','map']:
            with self.subTest(failure=failure):
                ctrl=self.rig(PICK_DOCK)
                if failure=='stale':
                    ctrl._station_scan_pair=lambda:((np.empty((0,2)),self.t,self.t),None)
                elif failure=='laser':
                    ctrl._station_scan_pair=lambda:((np.asarray([[.32,0.]]),self.t,self.t),
                                                     (np.empty((0,2)),self.t,self.t))
                elif failure=='npc':
                    ctrl.pedestrians=lambda:[dict(id='walker',position=[self.x,self.y+.2],velocity=[0.,0.])]
                elif failure=='cancel':
                    ctrl.navigation_cancel.set()
                elif failure=='contact':
                    ctrl.contact_active=True
                else:
                    ctrl.motion_arc_is_free=lambda *args:False
                with self.assertRaises(RuntimeError):self.drive(ctrl,PICK_DOCK)
                self.assertFalse(any(v>0 for _,v,_,_ in self.commands))
                ctrl.stop.assert_called()

    def test_single_zero_speed_does_not_release_the_arms(self):
        ctrl=self.rig(PICK_DOCK,offset=0.)
        def noisy(dt):
            self.advance(dt)
            if self.y>PICK_DOCK[1]-.055:
                self.observed_velocity=.16 if round(self.t*25)%4 else 0.
        with self.assertRaisesRegex(RuntimeError,'持续稳定'):
            self.drive(ctrl,PICK_DOCK,noisy)

    def test_quiet_empty_pickup_outside_grasp_window_requests_observed_redock(self):
        from codex_g1.course_arms import PickupAlignmentRetry
        ctrl=self.rig(PICK_DOCK,offset=-.069)
        def measured(dt):
            self.advance(dt)
            if self.y > PICK_DOCK[1]-.09:
                self.x=PICK_DOCK[0]-.069
        with self.assertRaises(PickupAlignmentRetry):
            self.drive(ctrl,PICK_DOCK,measured)

    def test_delivery_accepts_measured_offset_only_in_its_validated_range(self):
        for dock, offset, accepted in [(DROP_DOCK,-.055,True), (DROP_DOCK,-.063,False), (PICK_DOCK,-.055,False)]:
            with self.subTest(dock=dock,offset=offset):
                ctrl = self.rig(dock, offset=offset)
                def measured_stance(dt):
                    self.advance(dt)
                    if self.y >= dock[1]-.09:
                        self.x = dock[0]+offset
                if accepted:
                    result = self.drive(ctrl,dock,measured_stance)
                    self.assertAlmostEqual(result['lateral_error_m'],offset)
                    self.assertGreaterEqual(result['settled_sim_seconds'],.75)
                else:
                    with self.assertRaisesRegex(RuntimeError,'持续稳定'):
                        self.drive(ctrl,dock,measured_stance)

    def test_loaded_checkout_stands_before_an_unavailable_next_step(self):
        from codex_g1.course_arms import DeliveryAlignmentRetry
        for depth,conflict,expected in ((.535,None,'placed_stance'),(.565,None,'retry'),
                                         (.535,'stationary','reject'),(.535,'laser','reject')):
            with self.subTest(depth=depth,conflict=conflict):
                ctrl=self.rig(DROP_DOCK,.032)
                initial=ctrl.control_pose
                samples=iter((DROP_DOCK[1]-.85,DROP_DOCK[1]-.037))
                def observed():
                    self.y=next(samples,DROP_DOCK[1]-.037)
                    return {**initial(),'execution_backend':'joint_policy'}
                ctrl.control_pose=observed
                self.observed_velocity=.003
                ctrl.delivery_brake_pub=Mock()
                ctrl.approach_scope_pub=Mock()
                # The current body fits here; the next 0.8 seconds of the
                # proposed forward step would enter the inflated counter.
                ctrl.motion_arc_is_free=lambda x,y,h,v,w:conflict!='stationary' and v==0. and w==0.
                if conflict=='laser':
                    ctrl._station_scan_pair=lambda:((np.asarray([[.10,0.]]),self.t,self.t),
                                                     (np.empty((0,2)),self.t,self.t))
                support=lambda pose:dict(depth=depth,lead=.022,both_down=True)
                with patch('codex_g1.controller.time.monotonic',side_effect=lambda:self.t), \
                     patch('codex_g1.controller.time.sleep',side_effect=lambda dt:setattr(self,'t',self.t+dt)):
                    call=lambda:G1Controller.approach_station(ctrl,DROP_DOCK,carrying=True,support_feedback=support)
                    if expected=='placed_stance':
                        result=call()
                        self.assertGreaterEqual(result['settled_sim_seconds'],.75)
                    elif expected=='retry':
                        with self.assertRaises(DeliveryAlignmentRetry):
                            call()
                    else:
                        with self.assertRaisesRegex(RuntimeError,'净空'):
                            call()
                self.assertFalse(any(v>0 for _,v,_,_ in self.commands))
                event=any(row.args==('checkout_stopped_before_step',) for row in ctrl._progress.call_args_list)
                self.assertEqual(event,expected!='reject')

    def test_checkout_publishes_only_a_smaller_map_clear_step(self):
        ctrl=self.rig(DROP_DOCK,.014)
        measured=ctrl.control_pose
        samples=iter((DROP_DOCK[1]-.85,DROP_DOCK[1]-.08))
        def pose():
            self.y=next(samples,DROP_DOCK[1]-.08)
            return {**measured(),'execution_backend':'joint_policy'}
        ctrl.control_pose=pose
        self.observed_velocity=.005
        ctrl.delivery_brake_pub=Mock()
        ctrl.approach_scope_pub=Mock()
        ctrl.motion_arc_is_free=lambda x,y,h,v,w: v<=.080
        def advance(dt):
            self.t+=dt
            if self.v>.07 or self.t>4.:
                ctrl.navigation_cancel.set()
        with patch('codex_g1.controller.time.monotonic',side_effect=lambda:self.t), \
             patch('codex_g1.controller.time.sleep',side_effect=advance), self.assertRaisesRegex(RuntimeError,'取消'):
            G1Controller.approach_station(ctrl,DROP_DOCK,carrying=True,
                support_feedback=lambda p:dict(depth=.563,lead=.042,both_down=True))
        self.assertAlmostEqual(max(v for _,v,_,_ in self.commands),.080)

    def test_loaded_delivery_recenters_from_both_sides_of_its_far_approach(self):
        for offset in (-.22, .22):
            with self.subTest(offset=offset):
                ctrl=self.rig(DROP_DOCK,offset)
                self.y=DROP_DOCK[1]-.85
                result=self.drive(ctrl,DROP_DOCK)
                self.assertLess(abs(result['lateral_error_m']),.052)
                self.assertLess(abs(result['yaw_error_deg']),8.)
                self.assertGreaterEqual(result['settled_sim_seconds'],.75)
                self.assertLessEqual(self.commands[0][1],.105)

    def test_checkout_braking_uses_actual_support_even_at_identical_pelvis_position(self):
        # At the same 4.5 cm pelvis gap one stance can release the item, while
        # the other still needs an additional supported step before braking.
        for depth,speed,lead,planted,expected_move in (
                (.49,0.,.045,True,False), (.56,0.,.045,True,True),
                (.56,.15,.045,True,False), (.56,-.10,.045,True,True),
                # A final step with 9 cm lead must brake before the pelvis
                # can coast beyond the last clear checkout cell.
                (.58,.055,.091,True,False), (.58,.055,.055,True,True),
                (.58,.055,.091,False,True), (.58,.0,.091,True,True),
                (.58,-.06,.091,True,True)):
            with self.subTest(depth=depth,speed=speed,lead=lead,planted=planted):
                ctrl=self.rig(DROP_DOCK,offset=0.)
                self.observed_velocity=speed
                measured=ctrl.control_pose
                measurements=iter((DROP_DOCK[1]-1.,DROP_DOCK[1]-.045))
                def pose():
                    self.y=next(measurements,DROP_DOCK[1]-.045)
                    return {**measured(),'execution_backend':'joint_policy'}
                ctrl.control_pose=pose
                ctrl.delivery_brake_pub=Mock()
                ctrl.approach_scope_pub=Mock()
                def stop_after_sample(dt):
                    self.t+=dt
                    ctrl.navigation_cancel.set()
                with patch('codex_g1.controller.time.monotonic',side_effect=lambda:self.t), \
                     patch('codex_g1.controller.time.sleep',side_effect=stop_after_sample), \
                     self.assertRaisesRegex(RuntimeError,'取消'):
                    G1Controller.approach_station(ctrl,DROP_DOCK,carrying=True,
                        support_feedback=lambda pose:dict(depth=depth,lead=lead,both_down=planted))
                self.assertEqual(any(v>0. for _,v,_,_ in self.commands),expected_move)

    def test_far_checkout_pauses_once_on_planted_stall_without_extending_timeout(self):
        for supported, speed, pauses in ((True, .0, 1), (False, .0, 0), (True, .04, 0)):
            with self.subTest(supported=supported, speed=speed):
                ctrl = self.rig(DROP_DOCK, offset=-.05392, yaw_error_deg=3.15)
                self.y = DROP_DOCK[1]-1.07856
                original = ctrl.control_pose
                ctrl.control_pose = lambda: dict(original(), execution_backend="joint_policy",
                                                angular_velocity=[0.,0.,0.])
                self.observed_velocity = speed
                ctrl.approach_scope_pub = Mock()
                ctrl.delivery_brake_pub = Mock()
                def stand(dt):
                    self.t += .14
                with patch('codex_g1.controller.time.monotonic', side_effect=lambda: self.t), \
                     patch('codex_g1.controller.time.sleep', side_effect=stand), \
                     self.assertRaisesRegex(RuntimeError, "没有实测推进"):
                    G1Controller.approach_station(ctrl, DROP_DOCK, carrying=True,
                        support_feedback=lambda pose: dict(depth=1.59,lead=.069,both_down=supported))
                events = [q for q in ctrl._progress.call_args_list if q.args[0]=='checkout_stance_pause']
                self.assertEqual(len(events), pauses)
                self.assertLessEqual(self.t, 29.3)
                self.assertTrue(all(v<=.12 for _,v,_,_ in self.commands))
                if pauses:
                    self.assertGreaterEqual(events[0].kwargs['sim_time'], 2.25)
                    v = [a[1] for a in self.commands]
                    self.assertGreater(v[0],0.)
                    first = v.index(0.)
                    self.assertTrue(all(x==0. for x in v[first:first+3]))
                    self.assertTrue(any(x>0. for x in v[first+3:]))

    def test_stalled_articulated_checkout_step_uses_measured_motion_and_both_scans(self):
        for blocked in (False, True):
            with self.subTest(blocked=blocked):
                ctrl=self.rig(DROP_DOCK, offset=.025)
                snapshot=ctrl.control_pose
                ctrl.control_pose=lambda:{**snapshot(), 'execution_backend':'joint_policy'}
                ctrl.approach_scope_pub=Mock()
                ctrl.delivery_brake_pub=Mock()
                checks=[]
                self.observed_velocity=0.
                def advance(dt):
                    self.t+=dt
                    self.y=DROP_DOCK[1]-.096
                    if self.t>1.04:
                        checks.append((self.t,self.v))
                    if self.v>.10 and self.t>1.2:
                        self.observed_velocity=.16
                    if self.t>2.4:
                        ctrl.navigation_cancel.set()
                if blocked:
                    scans=ctrl._station_scan_pair
                    ctrl._station_scan_pair=lambda:((np.asarray([[.31,0.]]),self.t,self.t),scans()[1])
                with patch('codex_g1.controller.time.monotonic',side_effect=lambda:self.t), \
                     patch('codex_g1.controller.time.sleep',side_effect=advance):
                    with self.assertRaisesRegex(RuntimeError,'激光' if blocked else '取消'):
                        G1Controller.approach_station(ctrl,DROP_DOCK,carrying=True)
                if blocked:
                    self.assertFalse(any(v for _,v,_,_ in self.commands))
                else:
                    steps=[(t,v) for t,v in checks if v>.10]
                    self.assertTrue(steps)
                    self.assertGreaterEqual(steps[0][0],1.90)
                    self.assertLessEqual(max(v for t,v in steps),.12)
                    self.assertLessEqual(checks[-1][1],.055)

    def test_delivery_funnel_refuses_close_bias_and_obstruction_on_far_edge(self):
        ctrl=self.rig(DROP_DOCK,.25)
        self.y=DROP_DOCK[1]-.46
        with self.assertRaisesRegex(RuntimeError,'通道'):
            self.drive(ctrl,DROP_DOCK)
        ctrl=self.rig(DROP_DOCK,.25)
        ctrl._station_scan_pair=lambda:((np.asarray([[.32,0.]]),self.t,self.t),
                                        (np.empty((0,2)),self.t,self.t))
        with self.assertRaisesRegex(RuntimeError,'激光'):
            self.drive(ctrl,DROP_DOCK)
        self.assertFalse(any(v for _,v,_,_ in self.commands))

    def test_different_floor_and_nearby_side_are_refused(self):
        ctrl=self.rig(PICK_DOCK,.24)
        with self.assertRaisesRegex(RuntimeError,'通道'):self.drive(ctrl,PICK_DOCK)
        ctrl.oracle=SimpleNamespace(manifest={'scene_id':'store_f2'})
        with self.assertRaises(ValueError):self.drive(ctrl,PICK_DOCK)
        self.assertEqual(self.commands,[])

    def test_measured_failed_trajectory_still_hits_the_blocked_cell(self):
        path = ROOT/'tests/samples/delivery-braking.json'
        rows = json.loads(path.read_text())
        braking_speeds = []
        for longitudinal_offset in (-.04, 0., .04):
            # Repeat the same recorded stride across the allowed docking tolerance.
            c = self.rig(DROP_DOCK)
            c.delivery_brake_pub = Mock()
            def measured_pose():
                i = min(len(rows)-1,max(0,int((self.t-1.+1.e-6)/.1)))
                row = rows[i]
                c.odom_time = self.t
                # Replay the recorded offsets relative to the current checkout face.
                self.x = DROP_DOCK[0] + row['p'][0]-2.
                self.y = DROP_DOCK[1] + row['p'][1]+6.7 + longitudinal_offset
                return dict(position=[self.x,self.y,row['p'][2]], yaw=row['yaw'], sim_stamp=dict(sec=int(self.t),nanosec=round(self.t%1*1e9)),
                            linear_velocity=row['velocity_world'], angular_velocity=row['angular_velocity_body'])
            c.control_pose = measured_pose
            def advance(dt):
                self.t += dt
            with patch('codex_g1.controller.time.monotonic',side_effect=lambda:self.t), \
                 patch('codex_g1.controller.time.sleep',side_effect=advance):
                with self.assertRaisesRegex(RuntimeError,'扫掠路径的地图净空不足'):
                    G1Controller.approach_station(c,DROP_DOCK,carrying=True)
            stop = next(call.kwargs for call in c._progress.call_args_list
                        if call.args == ('station_approach_map_stop',))
            self.assertFalse(stop['line_clear'])
            self.assertFalse(stop['arc_clear'])
            self.assertEqual(stop['extra_clearance_m'],0.)
            self.assertEqual(stop['phase'],'braking')
            braking_speeds.append(stop['speed_mps'])
            self.assertGreater(stop['speed_mps'], .07)
            c.delivery_brake_pub.publish.assert_called()
            self.assertLessEqual(max(x[1] for x in self.commands),.12)
            first_zero = next(x for x in self.commands if x[1] == 0.)
            self.assertGreater(first_zero[0], .055)
        self.assertGreater(max(braking_speeds), .1)

    def test_loaded_hold_limits_feedback_on_the_recorded_runaway(self):
        from codex_g1.locomotion_policy import VelocityTracker
        path = ROOT/'tests/samples/delivery-braking.json'
        rows = [r for r in json.loads(path.read_text()) if 160.4 <= r['t'] <= 165.5]
        tracker=VelocityTracker()
        limited=[]
        for r in rows:
            yaw=r['yaw']; q=[math.cos(yaw/2),0.,0.,math.sin(yaw/2)]
            out=tracker.command([0.,0.,0.],r['p'],q,r['velocity_world'],r['angular_velocity_body'],.10,loaded_stop=True)
            limited.append(np.linalg.norm(out[:2]))
        self.assertGreater(max(np.linalg.norm(r['policy_cmd'][:2]) for r in rows),1.)
        self.assertLessEqual(max(limited),.240001)
