"""Offline carry-controller tests with measured-pose samples on the course map."""
import json
import math
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
from codex_g1.adaptive_speed import load_config
from codex_g1.controller import G1Controller
from codex_g1.course_arms import PICK_DOCK, DROP_DOCK
from codex_g1.geometry import normalize_angle
from codex_g1.map_oracle import SupermarketMapOracle
from codex_g1.station_transfer import aisle_heading_cap, facing_checkout, staging_heading, measured_foot_support, observe, plan, transfer, transit_seconds, visible_straight_target


class StationTransfer(unittest.TestCase):
    def test_loaded_rest_facing_checkout_does_not_request_another_sideways_turn(self):
        x, y, yaw = DROP_DOCK
        for sign in (-1., 1.):
            self.assertTrue(facing_checkout(DROP_DOCK, (x + sign*.192, y-1.06), yaw-.105))
            for offset, depth, angle in ((.23,1.,0.),(.192,.78,0.),(.192,1.35,0.),(.192,1.06,.14)):
                self.assertFalse(facing_checkout(DROP_DOCK, (x+sign*offset,y-depth), yaw+angle))

    def test_loaded_turns_and_brakes_count_even_on_equal_length_routes(self):
        straight = [(0,0), (10,0), (20,0)]
        bends = [(0,0), (5,0), (5,5), (10,5), (10,0)]
        self.assertEqual(transit_seconds(straight, 0., 0., True), 205.)
        self.assertEqual(transit_seconds(bends, 0., 0., False), 205.)
        self.assertGreater(transit_seconds(bends, 0., 0., True), 250.)
        self.assertAlmostEqual(transit_seconds(straight, 0., 0., True),
                               transit_seconds(straight, 2*math.pi, -2*math.pi, True))
        self.assertGreater(transit_seconds(straight, 0., math.pi/2, True), 205.)

    def test_loaded_checkout_steers_on_lane_without_chasing_the_stop_point(self):
        target = (5.73, -7.295)
        for dx in (.357, .19, .10, -.19):
            p = (target[0]+dx, -7.362)
            requested = staging_heading(p, target)
            axis = math.pi if dx>0 else 0.
            self.assertLess(abs(normalize_angle(requested-axis)), .09)
            self.assertGreater(math.sin(requested), 0.)
        # Measured yaw as the loaded right-to-left approach started to lunge.
        actual = math.radians(175.1)
        self.assertLess(abs(staging_heading((6.087, -7.362),target)-actual), .03)
        for dx,dy in ((.92,.04),(.36,-.26),(.0,.12),(-1.,.04)):
            self.assertAlmostEqual(staging_heading((target[0]-dx, target[1]-dy),target),math.atan2(dy,dx))

    def test_loaded_corner_does_not_accelerate_with_steering_saturated(self):
        for sign in (-1, 1):
            caps = [aisle_heading_cap(sign*i/1000.) for i in range(321)]
            self.assertAlmostEqual(caps[0], .70)
            self.assertTrue(all(a >= b for a,b in zip(caps, caps[1:])))
            self.assertTrue(all(abs(a-b) < .01 for a,b in zip(caps, caps[1:])))
            self.assertEqual(min(caps), .16)
            self.assertEqual(caps[125], caps[160])
            self.assertEqual(caps[125], .16)

    @classmethod
    def setUpClass(cls):
        root = Path(__file__).resolve().parents[1]
        cls.oracle = SupermarketMapOracle(root, root/'runtime/district/scenes/store_f1')
        cls.staging = [DROP_DOCK[0], DROP_DOCK[1]-.85]

    def setUp(self):
        self.x, self.y, self.yaw = PICK_DOCK
        self.clock = 1.
        self.v = self.w = self.roll = 0.
        self.held = True
        self.commands = []
        self.ctrl = SimpleNamespace(oracle=self.oracle, speed_config=load_config(), _progress=Mock(),
            navigation_cancel=threading.Event(), locomotion_fault=False, contact_active=False,
            collision_events=0, pedestrians=lambda:[], max_linear=1., max_angular=.3,
            transfer_scope_pub=Mock())
        self.ctrl._local_extra_blocked = lambda state:set()
        self.ctrl.control_pose = self.pose
        self.ctrl._station_scan_pair = self.scans
        self.ctrl.motion_arc_is_free = lambda *a:G1Controller.motion_arc_is_free(self.ctrl,*a)
        self.ctrl.leave_station = Mock(side_effect=self.depart)
        self.ctrl.stop = Mock(side_effect=lambda:self.command(0.,0.,'stop'))
        self.ctrl.publish_velocity = self.command
        self.arms = SimpleNamespace(logs=Path('/unused-fixture'),state=lambda:dict(available=True, held=self.held,
            sim_time=self.clock, product_position=[self.x,self.y,1.05]))

        self.enterContext(patch('codex_g1.station_transfer.measured_foot_support',
            side_effect=lambda logs,stamp: ([self.x-.02*math.cos(self.yaw),self.y-.02*math.sin(self.yaw)],True)))

    def pose(self):
        self.ctrl.odom_time = self.clock
        cr, sr = math.cos(self.roll/2), math.sin(self.roll/2)
        cy, sy = math.cos(self.yaw/2), math.sin(self.yaw/2)
        return dict(position=[self.x,self.y,.79],yaw=self.yaw,orientation_xyzw=[sr*cy,sr*sy,cr*sy,cr*cy],
            sim_stamp={'sec':int(self.clock),'nanosec':round((self.clock%1)*1e9)},
            linear_velocity=[self.v,0.,0.],angular_velocity=[0.,0.,self.w])

    def scans(self):
        return ((np.empty((0,2)),self.clock,self.clock),)*2

    def depart(self, station, side_exit,monitor=None):
        if monitor:monitor(self.pose())
        self.assertEqual(tuple(station), PICK_DOCK[:2])
        self.assertEqual(list(side_exit),[PICK_DOCK[0]+.85,PICK_DOCK[1]-.43])
        start = [self.x,self.y]
        self.y -= .55
        return dict(mode='station_reverse',start=start,actual_exit=[self.x,self.y],travel_m=.55)

    def command(self, v, w, kind='publish'):
        self.commands.append((self.clock,self.x,self.y,self.yaw,v,w,kind))
        self.v, self.w = v, w

    def advance(self, dt):
        self.clock += dt
        self.yaw += self.w*dt
        self.x += self.v*dt*math.cos(self.yaw)
        self.y += self.v*dt*math.sin(self.yaw)

    def drive(self, advance=None):
        with patch('codex_g1.station_transfer.time.monotonic',side_effect=lambda:self.clock), \
             patch('codex_g1.station_transfer.time.sleep',side_effect=advance or self.advance):
            return transfer(self.ctrl,PICK_DOCK,DROP_DOCK,self.arms)

    def test_transfer_limits_speed_and_brakes_before_aligning_to_table(self):
        result = self.drive()
        self.ctrl.leave_station.assert_called_once()
        scope = self.ctrl.transfer_scope_pub.publish.call_args_list
        self.assertTrue(all(entry.args[0].data for entry in scope[:-1]))
        self.assertFalse(scope[-1].args[0].data)
        self.assertGreater(len(result['actual_path']),8)
        self.assertLess(math.dist(result['actual_path'][-1],[self.x,self.y]),.1)
        self.assertLess(math.dist([self.x,self.y],self.staging),.23)
        self.assertLess(abs(normalize_angle(self.yaw-DROP_DOCK[2])),.27)
        self.assertLessEqual(max(v for _,_,_,_,v,_,_ in self.commands),.25)
        self.assertGreater(max(v for _,_,_,_,v,_,_ in self.commands),.15)
        observed_large_turn = False
        route = next(call.kwargs['route'] for call in self.ctrl._progress.call_args_list
                     if call.args == ('carry_transfer_start',))
        waypoint = 1
        for _,x,y,yaw,v,w,_ in self.commands:
            self.assertLessEqual(abs(w),.19 if v else .27)
            dx, dy = route[waypoint][0]-x, route[waypoint][1]-y
            if math.hypot(dx,dy) > .45 and abs(normalize_angle(math.atan2(dy,dx)-yaw)) > .32:
                self.assertEqual(v,0.)
                observed_large_turn |= abs(w) > .01
            if waypoint < len(route)-1 and math.hypot(dx,dy) < .11:
                waypoint += 1
        self.assertTrue(observed_large_turn)
        near = [r for r in self.commands if math.dist(r[1:3],self.staging)<.26]
        brakes = [i for i,r in enumerate(near) if abs(r[4])+abs(r[5])<1e-6
                  and abs(normalize_angle(r[3]-DROP_DOCK[2]))>.35]
        self.assertTrue(brakes, 'the robot must brake in the lane while still facing along the transit leg')
        align = next(r for r in near[brakes[0]+1:] if r[4]==0. and abs(r[5])>.01)
        self.assertGreaterEqual(align[0]-near[brakes[0]][0],.85)
        self.assertTrue(all(v == 0 for _,_,_,_,v,_,_ in near[brakes[0]+1:]))

    def test_lookahead_keeps_bends_and_checks_measured_front_rear_clearance(self):
        grid=Mock()
        grid.line_is_free.return_value=True
        c=SimpleNamespace(oracle=SimpleNamespace(grid=grid), speed_config=load_config())
        route=[[0.,0.],[.7,0.],[1.6,.05]]
        clear=np.empty((0,2))
        look=lambda yaw,pts:visible_straight_target(c,route[0],yaw,pts,route,1)
        self.assertEqual(look(0.,clear),2)
        self.assertEqual(look(0.,np.asarray([[.85,0.]])),1)
        # The actual rear scanner measures the same barrier after turning around.
        self.assertEqual(look(math.pi,np.asarray([[-.85,0.]])),1)
        grid.line_is_free.return_value=False
        self.assertEqual(look(0.,clear),1)
        grid.line_is_free.return_value=True
        route[1]=[.7,.32]
        self.assertEqual(look(0.,clear),1)

    def test_real_mode_selects_cruise_only_on_the_clear_straight(self):
        for backend,ceiling in [('joint_policy',.70),('locked_planar',.80)]:
            for blocked in (False,True):
                with self.subTest(mode=backend,blocked=blocked):
                    self.x,self.y,self.yaw=PICK_DOCK
                    self.clock=1.
                    self.v=self.w=self.roll=0.
                    self.ctrl._station_scan_pair=self.scans
                    start=[9.1,-1.1]
                    route=[start,[9.1,-2.1],[9.1,-3.1],[8.7,-5.5],self.staging]
                    self.ctrl.control_pose=lambda:{**self.pose(),'execution_backend':backend}
                    def depart(*_,**__):
                        self.x,self.y=start
                        self.yaw=-math.pi/2
                        return {'mode':'station_reverse'}
                    self.ctrl.leave_station.side_effect=depart
                    if blocked:
                        self.ctrl._station_scan_pair=lambda:((np.asarray([[.5,0.]]),self.clock,self.clock),
                                                             (np.empty((0,2)),self.clock,self.clock))
                    samples=[]
                    self.commands.clear()
                    def record(event,**data):
                        if event=='carry_transfer_progress' and data['phase']=='track' and (blocked or data['linear']>0):
                            samples.append(data)
                            raise RuntimeError('captured measured aisle command')
                    self.ctrl._progress.side_effect=record
                    with patch('codex_g1.station_transfer.plan',return_value=('astar',route)), \
                         self.assertRaisesRegex(RuntimeError,'captured measured aisle command'):
                        self.drive()
                    if blocked:
                        self.assertLess(samples[0]['linear'],ceiling/2)
                    else:
                        peak = max(row[4] for row in self.commands)
                        self.assertGreater(peak,ceiling*.95)
                        self.assertLessEqual(peak,ceiling)

    def test_pinned_articulated_first_pivot_retries_once_and_never_steps_forward(self):
        self.ctrl.control_pose=lambda:{**self.pose(),'execution_backend':'joint_policy'}
        def planted(dt):
            self.clock+=dt
            self.v=self.w=0.
        with self.assertRaisesRegex(RuntimeError,'角度进展'):
            self.drive(planted)
        rests=[call for call in self.ctrl._progress.call_args_list if call.args==('carry_pivot_rest',)]
        self.assertEqual(len(rests),1)
        self.assertFalse(any(row[4] for row in self.commands))

    def test_loaded_straight_aisle_previews_corner_sample_before_commanding_a_pivot(self):
        start = [8.89,-5.28]
        vertex = [8.8,-5.4]
        ahead = [8.6,-6.3]
        controls = []
        self.ctrl.control_pose = lambda:{**self.pose(), "execution_backend":"joint_policy"}
        def depart(*args,**kwargs):
            self.x, self.y = start
            self.yaw = math.atan2(vertex[1]-self.y,vertex[0]-self.x)
            return {"mode":"station_reverse"}
        def trace(event,**fields):
            if event == "carry_rest_confirmed" and fields["next_phase"] == "track":
                self.yaw = -1.89  # Recorded heading before the old controller reversed yaw.
            if event == "carry_transfer_progress" and fields["phase"] == "track":
                controls.append(fields)
                raise RuntimeError("observed first loaded command")
        self.ctrl.leave_station.side_effect = depart
        self.ctrl._progress.side_effect = trace
        with patch("codex_g1.station_transfer.plan",return_value=("astar",[start,vertex,ahead,self.staging])):
            with self.assertRaisesRegex(RuntimeError,"observed first loaded command"):
                self.drive()
        self.assertEqual(controls[0]["target"], ahead)
        self.assertGreater(controls[0]["linear"], .1)
        self.assertLess(abs(controls[0]["angular"]), .19)

    def test_loaded_base_that_coasts_past_center_turns_before_forward_correction(self):
        turn_start=None
        def settling(event, **fields):
            nonlocal turn_start
            if event=='carry_lane_braking':
                self.x=DROP_DOCK[0]+.197
            if event=='carry_rest_confirmed' and fields['next_phase']=='aim_center' and turn_start is None:
                turn_start=self.clock
        def sway(dt):
            self.advance(dt)
            if turn_start is not None and self.clock-turn_start<.9:
                self.x=DROP_DOCK[0]+(.085 if self.clock-turn_start<.45 else .197)
        self.ctrl._progress.side_effect=settling
        pose=self.ctrl.control_pose
        self.ctrl.control_pose=lambda:dict(pose(),execution_backend='joint_policy')
        result=self.drive(sway)
        self.assertEqual(result['staging_centering_passes'],1)
        self.assertLess(abs(self.x-DROP_DOCK[0]),.06)
        self.assertTrue(any(v>0 and x>DROP_DOCK[0]+.10 and math.cos(yaw)<-.85
                            for _,x,_,yaw,v,_,_ in self.commands))
        self.assertTrue(all(v>=0 for _,_,_,_,v,_,_ in self.commands))

    def test_staging_starts_slowing_early_and_finishes_a_supported_step(self):
        start = [self.staging[0]+1.1,self.staging[1]-.58]
        approach_yaw = math.atan2(.58,-1.1)
        samples = []
        def leave(*args,**kwargs):
            self.x, self.y = start
            self.yaw = approach_yaw
            return {"mode":"station_reverse"}
        def support(logs,stamp):
            # Mirror the real failed stance: pelvis 8.6 cm ahead of its feet.
            lead = .086 if self.staging[0]+.042 < self.x < start[0] else .018
            return [self.x-lead*math.cos(self.yaw),self.y-lead*math.sin(self.yaw)],True
        def trace(event, **data):
            if event == 'carry_lane_braking':
                samples.append(data)
                raise RuntimeError('observed supported brake')
        self.ctrl.control_pose = lambda:{**self.pose(),'execution_backend':'joint_policy'}
        self.ctrl.leave_station.side_effect = leave
        self.ctrl._progress.side_effect = trace
        with patch('codex_g1.station_transfer.plan',return_value=('direct',[start,self.staging])), \
             patch('codex_g1.station_transfer.measured_foot_support',side_effect=support), \
             self.assertRaisesRegex(RuntimeError,'observed supported brake'):
            self.drive()
        self.assertLessEqual(samples[0]['position'][0]-self.staging[0], .043)
        commands = [row for row in self.commands if row[4]>0.]
        self.assertLessEqual(max(row[4] for row in commands), .18)
        near = [row[4] for row in commands if .042 < row[1]-self.staging[0] < .09]
        self.assertTrue(near)
        self.assertTrue(all(abs(v-.10)<1.e-6 for v in near))

    def test_stale_nan_or_faulted_feet_cannot_authorize_loaded_placement(self):
        with tempfile.TemporaryDirectory() as directory:
            logs = Path(directory)
            body = dict(t=1.,fault=None,obstacle_contacts=[],feet_position=[[2.,-6.4,.035],[2.1,-6.2,.035]])
            def sample(change):
                (logs/'state.json').write_text(json.dumps({**body,**change}))
                return measured_foot_support(logs,1.)
            center, planted = sample({})
            self.assertTrue(planted)
            np.testing.assert_allclose(center,[2.05,-6.3])
            for change in ({'t':.3},{'feet_position':[[1.,float('nan'),.035],[2.,2.,.035]]},
                           {'fault':'fallen'},{'obstacle_contacts':['table']}):
                with self.subTest(change=change), self.assertRaises(RuntimeError):
                    sample(change)

    def test_aisle_obstacle_from_either_rotated_scanner_uses_astar_and_requires_reachable_map(self):
        self.y -= .55
        start = np.array([self.x,self.y])
        goal = np.asarray(self.staging)
        direction = (goal-start)/np.linalg.norm(goal-start)
        obstacle = start + .85*direction
        cell_x, cell_y = self.oracle.grid.grid_index(*obstacle)
        extra = {(ix,iy) for ix in range(cell_x-3,cell_x+4)
                 for iy in range(cell_y-3,cell_y+4)}
        for yaw_offset in (.87,2.63):
            with self.subTest(yaw_offset=yaw_offset):
                self.yaw = math.atan2(direction[1],direction[0])+yaw_offset
                cs,sn = math.cos(self.yaw),math.sin(self.yaw)
                body = (obstacle-start) @ np.array([[cs,-sn],[sn,cs]])
                front = np.array([body]) if body[0]>0. else np.empty((0,2))
                rear = np.array([-body]) if body[0]<0. else np.empty((0,2))
                self.ctrl._station_scan_pair = lambda:((front,self.clock,self.clock),(rear,self.clock,self.clock))
                self.ctrl._local_extra_blocked = Mock(return_value=extra)
                with patch('codex_g1.station_transfer.time.monotonic',return_value=self.clock):
                    state,_,points,_ = observe(self.ctrl,self.arms,0)
                mode,waypoints = plan(self.ctrl,state,points,self.staging)
                self.assertEqual(mode,'astar')
                self.assertGreaterEqual(len(waypoints),3)
                self.assertTrue(all(self.oracle.grid.line_is_free(a,b,extra_blocked=extra)
                                    for a,b in zip(waypoints,waypoints[1:])))
                self.ctrl._local_extra_blocked.return_value = {self.oracle.grid.grid_index(*goal)}
                with self.assertRaises(RuntimeError):
                    plan(self.ctrl,state,points,self.staging)

    def test_payload_is_checked_during_departure(self):
        def dropping_during_exit(station, side_exit, monitor):
            self.held=False
            monitor(self.pose())
        self.ctrl.leave_station=Mock(side_effect=dropping_during_exit)
        with self.assertRaisesRegex(RuntimeError, "持货或商品"):
            self.drive()
        self.assertTrue(self.ctrl.stop.called)
        self.assertFalse(any(v or w for _,_,_,_,v,w,_ in self.commands))

    def test_stalled_turn_is_reported_from_measured_heading(self):
        def holding_yaw(dt):
            self.clock+=dt
        with self.assertRaisesRegex(RuntimeError, "角度进展"):
            self.drive(holding_yaw)
        self.assertLess(self.clock,10.)
        self.assertFalse(any(v for _,_,_,_,v,_,_ in self.commands))

    def test_partially_stalled_loaded_aisle_turn_gets_one_measured_rest(self):
        initial = self.yaw
        rest_times = []
        stuck = False
        restarted = False
        def gait(dt):
            nonlocal stuck, restarted
            if not restarted and abs(self.yaw-initial) > .20:
                stuck = True
            if stuck:
                self.clock += dt
                if self.w == 0:
                    rest_times.append(self.clock)
                elif rest_times and rest_times[-1]-rest_times[0] >= 1.35:
                    stuck = False
                    restarted = True
            else:
                self.advance(dt)
        result = self.drive(gait)
        self.assertTrue(restarted)
        self.assertTrue(result['aisle_pivot_retried'])
        self.assertGreaterEqual(rest_times[-1]-rest_times[0],1.35)
        self.assertEqual(sum(c.args==('carry_pivot_rest',) for c in self.ctrl._progress.call_args_list),1)
        self.assertEqual(result['collision_events'],0)

    def test_slow_renderer_keeps_physical_budget_and_freshness_checks_independent(self):
        def wall():
            return 1.+(self.clock-1.)/.15
        def measured_pose():
            state = self.pose()
            self.ctrl.odom_time = wall()
            return state
        def loaded_step(dt):
            self.clock += .15*dt
            self.yaw += .15*dt*self.w*.65
            self.x += .15*dt*self.v*.65*math.cos(self.yaw)
            self.y += .15*dt*self.v*.65*math.sin(self.yaw)
        self.ctrl.control_pose = measured_pose
        self.ctrl._station_scan_pair = lambda:((np.empty((0,2)), self.clock, wall()),)*2
        with patch('codex_g1.station_transfer.time.monotonic',side_effect=wall), \
             patch('codex_g1.station_transfer.time.sleep',side_effect=loaded_step):
            result = transfer(self.ctrl,PICK_DOCK,DROP_DOCK,self.arms)
        self.assertGreater(wall(), 210.)
        self.assertEqual(result['collision_events'], 0)

    def test_stalled_final_loaded_pivot_restarts_once_after_standing_still(self):
        stuck = False
        restarted = False
        quiet_since = None
        def measured_pose():
            state = self.pose()
            state['execution_backend'] = 'joint_policy'
            if stuck:
                state['angular_velocity'] = [0.,0.,0.]
            return state
        def step(dt):
            nonlocal stuck, restarted, quiet_since
            if not restarted and math.dist([self.x,self.y],self.staging)<.28 and self.v==0. and abs(self.w)>.24:
                stuck = True
            if stuck:
                self.clock += dt
                if self.w==0. and quiet_since is None:
                    quiet_since = self.clock
                if abs(self.w)>.01 and quiet_since is not None and self.clock-quiet_since>=1.35:
                    stuck, restarted = False, True
            else:
                self.advance(dt)
        self.ctrl.control_pose = measured_pose
        result = self.drive(step)
        self.assertTrue(restarted)
        self.assertTrue(result['alignment_pivot_retried'])
        self.assertEqual(result['collision_events'],0)
        self.setUp()
        def exceed_budget(dt):
            self.advance(dt)
            self.clock += 500
        with self.assertRaisesRegex(RuntimeError, "仿真时间上限"):
            self.drive(exceed_budget)
        self.assertEqual(self.commands[-1][4:6], (0.,0.))

    def test_table_turn_allows_measured_sway_and_refuses_departure_from_funnel(self):
        for x_swing, permitted in [(DROP_DOCK[0]-.193, True), (DROP_DOCK[0]-.32, False)]:
            with self.subTest(x_swing=x_swing):
                self.setUp()
                swing_start = None
                def sway(dt):
                    nonlocal swing_start
                    self.advance(dt)
                    if swing_start is None and math.dist([self.x,self.y],self.staging)<.2 and abs(self.w) > .15 and not self.v:
                        swing_start = self.clock
                    if swing_start is not None:
                        self.x = x_swing if self.clock-swing_start < .7 else DROP_DOCK[0]-.061
                if permitted:
                    result = self.drive(sway)
                    self.assertAlmostEqual(result['staging_position'][0], DROP_DOCK[0]-.061)
                else:
                    with self.assertRaisesRegex(RuntimeError, "进站通道"):
                        self.drive(sway)
                    self.assertEqual(self.commands[-1][4:6], (0.,0.))
                self.assertIsNotNone(swing_start)

    def test_loaded_transit_waits_for_crossing_and_resumes_with_grip(self):
        held_commands = []
        entered = None
        def pedestrian():
            nonlocal entered
            if entered is None and self.v>.10:
                entered = self.clock
            if entered is not None and self.clock-entered < 1.6:
                return [dict(id='walker',position=[self.x+.62,self.y],velocity=[0.,.2],radius=.30)]
            return []
        self.ctrl.pedestrians = pedestrian
        def advance(dt):
            if entered is not None and .05 < self.clock-entered < 1.6:
                held_commands.append((self.v,self.w))
            self.advance(dt)
        result = self.drive(advance)
        self.assertGreater(len(held_commands),10)
        self.assertTrue(all(cmd==(0.,0.) for cmd in held_commands))
        self.assertTrue(self.held)
        self.assertLess(math.dist(result['staging_position'],self.staging),.23)

    def test_recoil_after_first_aisle_stop_requires_safe_forward_centering(self):
        for fault in (None,'outside','heading','scan','person','blocked'):
            with self.subTest(fault=fault):
                self.setUp()
                braking = False
                recenters = []
                def record(event, **fields):
                    nonlocal braking
                    if event == 'carry_lane_braking':
                        braking = True
                    if event == 'carry_staging_recenter':
                        recenters.append(fields)
                        if fault == 'scan':
                            self.ctrl._station_scan_pair = lambda:((np.empty((0,2)),0.,0.),)*2
                        if fault == 'person':
                            self.ctrl.pedestrians = lambda:[dict(position=[self.x+.3,self.y], velocity=[0.,0.], id='ped')]
                        if fault == 'blocked':
                            self.ctrl.motion_arc_is_free = lambda *args: not args[-2]
                self.ctrl._progress.side_effect = record
                def measured_recoil(dt):
                    nonlocal braking
                    self.advance(dt)
                    if braking:
                        # Actual settled pelvis from order acb4 at 64.004 s.
                        self.x = DROP_DOCK[0]-(.30 if fault=='outside' else .2162929)
                        self.y = self.staging[1]-.0454941
                        self.yaw = 1.1 if fault=='heading' else .050452
                        braking = False
                if fault:
                    with self.assertRaises(RuntimeError):
                        self.drive(measured_recoil)
                    self.assertEqual(self.commands[-1][4:6],(0.,0.))
                else:
                    result = self.drive(measured_recoil)
                    self.assertEqual(result['staging_centering_passes'],1)
                    self.assertLess(abs(result['staging_position'][0]-DROP_DOCK[0]), .04)
                    self.assertLessEqual(abs(result['staging_yaw_error_deg']),9.17)
                    corrections = [r for r in self.commands if r[0] > recenters[0]['sim_time'] and r[4]>0.]
                    self.assertTrue(corrections)
                    self.assertLessEqual(max(r[4] for r in corrections),.105)

    def test_payload_tilt_contact_and_expired_scan_each_stop_travel(self):
        for fault in ('lost','tilt','contact','scan'):
            with self.subTest(fault=fault):
                self.setUp()
                injected = []
                def inject(dt):
                    self.advance(dt)
                    if not injected and math.dist([self.x,self.y], [PICK_DOCK[0],PICK_DOCK[1]-.55])>.23:
                        injected.append(len(self.commands))
                        if fault == 'lost':
                            self.held = False
                        elif fault == 'tilt':
                            self.roll = math.radians(39.)
                        elif fault == 'contact':
                            self.ctrl.contact_active = True
                            self.ctrl.collision_events += 1
                        else:
                            self.ctrl._station_scan_pair = lambda:((np.empty((0,2)),0.,0.),)*2
                with self.assertRaises(RuntimeError):
                    self.drive(inject)
                self.assertTrue(injected, 'the fault must be injected during normal motion')
                self.assertEqual(self.commands[-1][4:6],(0.,0.))
                self.assertLess(math.dist([self.x,self.y], [PICK_DOCK[0],PICK_DOCK[1]-.55]),.41)
                self.ctrl.stop.assert_called()


if __name__ == '__main__':
    unittest.main()
