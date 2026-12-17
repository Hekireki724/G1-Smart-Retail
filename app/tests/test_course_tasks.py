"""Command arbitration and evidence gates added by course manipulation."""
import os
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from codex_g1.course_tasks import CourseMissions
from codex_g1.course_arms import PICK_CENTER, DROP_CENTER, PICK_DOCK, DROP_DOCK, PickupAlignmentRetry


def at(dock, dx=0., dy=0.):
    return [dock[0]+dx, dock[1]+dy]


class CourseTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from codex_g1.map_oracle import SupermarketMapOracle
        root = Path(__file__).resolve().parents[1]
        cls.store = SupermarketMapOracle(root, root / 'runtime/district/scenes/store_f1')

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        ctrl = SimpleNamespace(collision_events=0, navigation_cancel=threading.Event(),
                               command_lock=threading.Lock(), stop=Mock())
        self.env = SimpleNamespace(root=Path(self.tmp.name), ui_motion_lock=threading.Lock(),
                                   controller=ctrl, oracle=self.store, district=SimpleNamespace(active="store_f1"))
        self.enterContext(patch.dict(os.environ, {"G1_RUNTIME_DIR": str(self.env.root / "isolated-arms")}))
        self.m = CourseMissions(self.env)

    def test_checkout_message_identifies_the_occupant(self):
        from codex_g1.course_arms import STOCK
        milk = STOCK["course_milk"]
        arm = {"inventory": {"course_mineral_water": {"position": milk["drop_center"]}}}
        with self.assertRaisesRegex(RuntimeError, "矿泉水.*手动双臂.*商品归位"):
            self.m.require_free_checkout(arm, milk)
        self.m.require_free_checkout(arm, STOCK["course_milk_2"])
        self.m.require_free_checkout(arm, STOCK["course_mineral_water"])

    def test_new_destination_after_failed_start_execution_and_same_goal(self):
        self.env.district.resolve = lambda dest: {
            "local_id":dest.split(":")[1],"name":dest,"position":[0,0],"scene_id":"store_f1"}
        first = {"mode":"navigate","destination":"store_f1:start"}
        second = {"mode":"navigate","destination":"store_f1:checkout_front"}
        with patch("codex_g1.course_tasks.threading.Thread.start",side_effect=RuntimeError("worker unavailable")):
            with self.assertRaisesRegex(RuntimeError,"worker unavailable"):
                self.m.start(first)
        self.assertEqual(self.m.task["status"],"failed")
        self.m.sample = Mock()
        self.env.district.walk_to = Mock(side_effect=[RuntimeError("route blocked"),None,None])
        with patch.object(threading.Thread,"start",threading.Thread.run):
            failed = self.m.start(first)
            self.assertEqual(self.m.task["status"],"failed")
            successful = self.m.start(second)
            self.assertEqual(self.m.task["status"],"success")
            repeated = self.m.start(second)
        self.assertEqual(self.m.task["status"],"success")
        self.assertEqual(repeated["navigation_target"]["local_id"],"checkout_front")
        self.assertEqual(len({r["id"] for r in (failed,successful,repeated)}),3)
        self.assertFalse(self.env.ui_motion_lock.locked())

    def test_legacy_controller_excludes_course_arm_and_fetch(self):
        self.env.ui_motion_lock.acquire()
        with self.assertRaisesRegex(RuntimeError, "已有"):
            self.m.start({"action": "reach"}, manual=True)
        with self.assertRaisesRegex(RuntimeError, "已有"):
            self.m.start({"product": "course_milk"})
        self.assertFalse(self.env.controller.navigation_cancel.is_set())

    def test_replayed_submit_creates_one_task_and_scoped_cancel_checks_id(self):
        with patch("codex_g1.course_tasks.threading.Thread.start") as launch:
            first = self.m.start({"product":"course_milk","request_id":"a"})
            replay = self.m.start({"product":"course_milk","request_id":"a"})
            self.assertEqual(first["id"],replay["id"])
            launch.assert_called_once()
            with self.assertRaisesRegex(RuntimeError, "其他指令"):
                self.m.start({"action":"reach", "request_id":"a"}, manual=True)
        with self.assertRaises(RuntimeError):
            self.m.cancel("wrong-task")
        self.assertFalse(self.env.controller.navigation_cancel.is_set())
        self.m.cancel(first["id"])
        self.assertTrue(self.env.controller.navigation_cancel.is_set())
        restored = CourseMissions(self.env)
        result = restored.start({"product":"course_milk","request_id":"a"})
        self.assertEqual(result["status"],"interrupted")

    def test_manual_pick_checks_selected_entity_before_closing_palms(self):
        ctrl = Mock()
        self.m.arm_client = ctrl
        self.m.task = {"mode":"arm", "product":"course_juice"}
        ctrl.perform.return_value = {"ok":True,"product_id":"course_milk"}
        with self.assertRaisesRegex(RuntimeError,"实体"):
            self.m.arm_action("pick")
        self.assertEqual([call.args[0] for call in ctrl.perform.call_args_list], ["select_product"])
        ctrl.reset_mock()
        ctrl.perform.return_value = {"ok":True,"product_id":"course_juice"}
        self.m.arm_action("pick")
        self.assertEqual([call.args[0] for call in ctrl.perform.call_args_list], ["select_product","pick"])
        self.assertEqual(ctrl.perform.call_args_list[0].kwargs["product_id"], "course_juice")
        ctrl.reset_mock()
        self.m.task["product"] = None
        self.m.arm_action("pick")
        self.assertEqual([call.args[0] for call in ctrl.perform.call_args_list], ["pick"])
        with self.assertRaisesRegex(ValueError,"商品"):
            self.m.start({"action":"pick","product":"unknown"}, manual=True)

    def test_pick_requires_two_seconds_of_continuous_double_support(self):
        import json
        import math
        log = self.env.root / "runtime/locomotion/logs/state.json"
        log.parent.mkdir(parents=True)
        first_leg_up = {1: [.035, .09]}
        steps = iter(range(5))
        def pose():
            t = next(steps)
            row = dict(t=t, p=[*PICK_DOCK[:2], .78], yaw=math.pi/2, feet_z=first_leg_up.get(t, [.035,.035]),
                       up=1., velocity_world=[0.,0.,0.], angular_velocity_body=[0.,0.,0.],
                       fault=None, obstacle_contacts=[], support_contacts=6)
            log.write_text(json.dumps(row))
            return {"sim_stamp":{"sec":t,"nanosec":0}}
        self.env.controller.control_pose = pose
        self.m.record = Mock()
        with patch("codex_g1.course_tasks.time.sleep"):
            measured = self.m.wait_for_arm_stance(PICK_DOCK)
        self.assertEqual(measured["sim_seconds"],2)
        self.assertEqual(json.loads(log.read_text())["t"],4)

    def test_product_motion_and_release_require_measured_settling(self):
        before = {"available":True, "held":False, "product_position":list(PICK_CENTER)}
        held = {**before, "held":True}
        carried = {**held,"product_position":list(DROP_CENTER)}
        end = {**carried,"held":False}
        self.m.dock = Mock()
        self.m.wait_for_arm_stance = Mock()
        self.m.wait_for_carry_stance = Mock()
        self.m.record = Mock()
        self.m.arm_action = Mock(return_value={"ok":True, "evidence":{}})
        def samples(*states):
            self.m.sample = Mock(side_effect=[{"arm":s} for s in states])
        samples(before,before,held,held)
        with self.assertRaisesRegex(RuntimeError, "随机器人"):
            self.m.fetch()
        samples(before,before,held,carried,end)
        with self.assertRaisesRegex(RuntimeError,"放置后"):
            self.m.fetch()
        self.m.arm_action.return_value = {"ok":True,"evidence":{"settled_seconds":.5,"speed_mps":.01}}
        samples(before,before,held,carried,end)
        self.m.fetch()

    def test_only_one_empty_redock_after_an_eligible_rejection(self):
        before = dict(available=True,held=False,product_position=list(PICK_CENTER))
        self.m.sample = Mock(return_value={'arm':before})
        self.m.dock = Mock(side_effect=PickupAlignmentRetry('测得停车横偏'))
        self.m.pick_at_dock = Mock(side_effect=PickupAlignmentRetry('开臂前拒绝'))
        self.m.redock_empty_pickup = Mock()
        with self.assertRaisesRegex(PickupAlignmentRetry,'开臂前拒绝'):
            self.m.fetch()
        self.m.redock_empty_pickup.assert_called_once()
        self.m.dock.side_effect = None
        self.m.redock_empty_pickup.reset_mock()
        self.m.pick_at_dock.side_effect = RuntimeError('夹持中断')
        with self.assertRaisesRegex(RuntimeError,'夹持中断'):
            self.m.fetch()
        self.m.redock_empty_pickup.assert_not_called()

    def test_empty_recovery_is_checked_before_and_during_reverse(self):
        import math
        c = self.env.controller
        s = dict(sim_stamp={'sec':24,'nanosec':304000000},position=[*at(PICK_DOCK,-.05717,-.051),.79],yaw=math.pi/2)
        arm = dict(sim_time=24.304,available=True,held=False,status='idle',phase='idle',product_position=list(PICK_CENTER))
        self.m.task['collision_start'] = 0
        c.control_pose = Mock(return_value=s)
        c.contact_active = c.locomotion_fault = False
        self.m.arm_state = Mock(return_value=arm)
        self.m.wait_for_arm_stance = Mock()
        self.m.record = self.m.dock = Mock()
        def reverse(station,initial,monitor):
            self.assertEqual(station,PICK_DOCK[:2])
            monitor(initial)
            return dict(mode='station_reverse',travel_m=.55)
        c._reverse_from_station = Mock(side_effect=reverse)
        self.m.redock_empty_pickup('横偏')
        self.m.dock.assert_called_with(PICK_DOCK,'walking_to_pickup',recovery_exit={'mode':'station_reverse','travel_m':.55})
        for key,value in [('held',True),('phase','open'),('available',False),('sim_time',20.),('product_position',[0.,0.,0.])]:
            with self.subTest(key=key):
                self.m.arm_state.return_value = {**arm,key:value}
                c._reverse_from_station.reset_mock()
                with self.assertRaisesRegex(RuntimeError,'空手'):
                    self.m.redock_empty_pickup('横偏')
                c._reverse_from_station.assert_not_called()
        self.m.arm_state.return_value = arm
        c.collision_events = 1
        with self.assertRaisesRegex(RuntimeError,'空手'):
            self.m.redock_empty_pickup('碰撞')
        c.collision_events = 0
        c.navigation_cancel.set()
        with self.assertRaisesRegex(RuntimeError,'停止'):
            self.m.redock_empty_pickup('取消')

    def test_loaded_approach_refuses_fault_even_if_last_frame_reports_hold(self):
        self.m.arm_state = Mock(return_value=dict(available=True, held=True, sim_time=7.,
                                                 posture_fault="右肘进入躯干范围"))
        with self.assertRaisesRegex(RuntimeError, "右肘"):
            self.m.check_carry_feedback(dict(sim_stamp=dict(sec=7,nanosec=0)))

    def test_loaded_approach_requires_a_finite_recent_arm_timestamp(self):
        for stale in (None, float("nan"), 2.):
            with self.subTest(timestamp=stale):
                self.m.arm_state = Mock(return_value=dict(available=True, held=True, sim_time=stale))
                with self.assertRaisesRegex(RuntimeError, "反馈过期"):
                    self.m.check_carry_feedback(dict(sim_stamp=dict(sec=7,nanosec=0)))

    def test_delivery_waits_until_feet_support_the_reach(self):
        import json
        log = self.env.root / "runtime/locomotion/logs/state.json"
        log.parent.mkdir(parents=True)
        samples = iter(range(5))
        self.m.record = Mock()
        self.m.arm_state = Mock(return_value={"available":True,"held":True})
        def pose():
            t = next(samples)
            self.m.arm_state.return_value["sim_time"] = t
            ankle_y = DROP_DOCK[1] + (-.17 if t < 2 else .015)
            row = dict(t=t, p=[*at(DROP_DOCK,dy=.01),.79], yaw=DROP_DOCK[2], up=.99,
                       feet_z=[.035,.036], feet_position=[[DROP_DOCK[0]-.10,ankle_y,.035],[DROP_DOCK[0]+.10,ankle_y,.036]],
                       support_contacts=6, fault=None, obstacle_contacts=[],
                       velocity_world=[0.,0.,0.],angular_velocity_body=[0.,0.,0.])
            log.write_text(json.dumps(row))
            return {"sim_stamp":{"sec":t,"nanosec":0}}
        self.env.controller.control_pose = pose
        with patch("codex_g1.course_tasks.time.sleep"):
            stance = self.m.wait_for_arm_stance(DROP_DOCK)
        self.assertEqual(stance["support_y"], DROP_DOCK[1]+.015)
        self.assertEqual(json.loads(log.read_text())["t"], 4)

    def test_shelf_and_checkout_have_mapped_side_departures(self):
        from codex_g1.map_oracle import SupermarketMapOracle
        root = Path(__file__).resolve().parents[1]
        self.env.oracle = SupermarketMapOracle(root, root/"runtime/district/scenes/store_f1")
        for start,goal,yaw,expected_side in [
            (at(PICK_DOCK,dy=-.07),at(DROP_DOCK),1.57,-1),
            (at(DROP_DOCK,dy=-.07),[-1.35,-1.55],1.57,-1),
            (at(DROP_DOCK,.033,-.07),[-1.35,-1.55],-.429,1),
        ]:
            with self.subTest(start=start, yaw=yaw):
                self.env.controller.pose = lambda:{"yaw":yaw}
                docking = goal == at(DROP_DOCK)
                route = self.m.station_route(start, goal, docking=docking)
                points = route["waypoints"]
                self.assertAlmostEqual(points[-1][0], goal[0])
                self.assertAlmostEqual(points[-1][1], goal[1]-.85 if docking else goal[1])
                self.assertGreater(expected_side*(points[1][0]-start[0]), .7)
                self.assertTrue(all(self.env.oracle.grid.line_is_free(a,b)
                                    for a,b in zip(points,points[1:])))
        # This former departure pose now overlaps the receiving shelf's clearance.
        unsafe = self.m.station_route(at(DROP_DOCK,.033,.059),[-1.35,-1.55])
        self.assertFalse(unsafe["reachable"])
        self.assertFalse(unsafe["waypoints"])

    def test_transit_ends_at_prepoint_and_never_tracks_the_table(self):
        from codex_g1.map_oracle import SupermarketMapOracle
        root = Path(__file__).resolve().parents[1]
        self.env.oracle = SupermarketMapOracle(root, root/"runtime/district/scenes/store_f1")
        start, goal = [.002, -8.002], at(PICK_DOCK)
        self.env.district.active = 'store_f1'
        route = self.m.station_route(start,goal,True)
        self.assertEqual(route["waypoints"], self.env.oracle.route(start,at(PICK_DOCK,dy=-.85))["waypoints"])
        self.assertNotIn(goal, route["waypoints"])
        self.env.district.active = 'store_f2'
        with self.assertRaisesRegex(ValueError,'一楼'):
            self.m.station_route(start,goal,True)

    def test_dock_selects_approach_from_measured_geometry(self):
        import math
        from codex_g1.course_arms import PICK_DOCK, DROP_DOCK
        for dock in (PICK_DOCK, DROP_DOCK):
            for ahead, side, yaw_deg, use_transit in [
                (1.1,.09,12.,False), (.85,0.,60.,False), (1.32,0.,0.,False),
                (1.34,.12,15.,False), (1.35,0.,0.,True), (1.1,.14,0.,True), (1.1,0.,16.,True),
                (.48,.24,0.,True)
            ]:
                with self.subTest(dock=dock,ahead=ahead,side=side,yaw=yaw_deg):
                    c = self.env.controller
                    xy = list(dock[:2])
                    prepoint = [xy[0],xy[1]-.85]
                    start = [xy[0]+side,xy[1]-ahead]
                    initial = dict(position=[*start,.78],yaw=dock[2]+math.radians(yaw_deg))
                    entry = {**initial,'position':[*prepoint,.78]} if use_transit else initial
                    stopped = dict(position=[*xy,.78],yaw=dock[2],linear_velocity=[.01,0.,0.])
                    c.arrival_radius_m = .06
                    c.wait_ready, c.control_pose = Mock(), Mock(side_effect=[initial,entry])
                    c.follow_route = Mock(return_value={"physical_distance_m":1.82})
                    c.approach_station = Mock(return_value={"path_length_m":.81,"final":stopped,
                                                           "settled_sim_seconds":.79})
                    self.m.record, self.m.task = Mock(), {"legs":[]}
                    self.m.station_route = Mock(return_value={
                        "reachable":True,"waypoints":[start,prepoint],"station_exit":at(PICK_DOCK)})
                    leg = self.m.dock(dock,"walking_to_pickup")
                    if use_transit:
                        c.follow_route.assert_called_once_with([start,prepoint],goal_yaw=dock[2],
                                                               station_exit=at(PICK_DOCK), approach_dock=dock)
                        self.assertEqual(leg['execution'], c.follow_route.return_value)
                    else:
                        c.follow_route.assert_not_called()
                    c.approach_station.assert_called_once_with(dock)
                    self.assertEqual(leg['approach'], c.approach_station.return_value)
                    self.assertEqual(leg['approach_start'], entry)
                    self.assertEqual(leg['transit_route'], [start,prepoint] if use_transit else [start])
                    self.assertEqual(leg['route'][-1], xy)
                    self.assertEqual(leg['status'], 'success')
                    self.assertEqual(leg['distance_to_goal_m'], 0.)

    def test_dock_records_failed_observations_and_stops(self):
        from codex_g1.course_arms import PICK_DOCK
        c = self.env.controller
        aligned = dict(position=[*at(PICK_DOCK,dy=-1.),.78],yaw=PICK_DOCK[2],linear_velocity=[0.,0.,0.])
        c.wait_ready = Mock()
        c.control_pose = Mock(return_value=aligned)
        c.approach_station = Mock(side_effect=RuntimeError('rear scan expired'))
        c.follow_route = Mock()
        self.m.record, self.m.task = Mock(), {"legs":[]}
        with self.assertRaisesRegex(RuntimeError,'scan expired'):
            self.m.dock(PICK_DOCK, 'walking_to_pickup')
        failed = self.m.record.call_args.kwargs['legs'][-1]
        self.assertEqual(failed['failed_phase'],'approach')
        self.assertEqual(failed['status'],'failed')
        c.follow_route.assert_not_called()
        c.stop.assert_called()
        c.approach_station.side_effect = None
        c.approach_station.return_value = {'final':aligned,'settled_sim_seconds':.8}
        with self.assertRaisesRegex(RuntimeError, '操作位偏差'):
            self.m.dock(PICK_DOCK, 'walking_to_pickup')
        self.assertEqual(self.m.record.call_args.kwargs['legs'][-1]['failed_phase'],'settling')
        c.approach_station.return_value = {'final':aligned,'settled_sim_seconds':.049}
        with self.assertRaisesRegex(RuntimeError, '持续稳定'):
            self.m.dock(PICK_DOCK, 'walking_to_pickup')

    def test_carry_transit_is_limited_to_pick_to_drop_during_fetch(self):
        from codex_g1.course_arms import PICK_DOCK, DROP_DOCK
        for mode,stage,start,dock,dedicated in [
            ('fetch','carrying',at(PICK_DOCK,.03,-.07),DROP_DOCK,True),
            ('navigate','carrying',at(PICK_DOCK,.03,-.07),DROP_DOCK,False),
            ('fetch','walking_to_pickup',at(PICK_DOCK,.03,-.07),DROP_DOCK,False),
            ('fetch','carrying',at(DROP_DOCK,.01,-.07),PICK_DOCK,False),
            ('fetch','carrying',at(PICK_DOCK,.49,-.07),DROP_DOCK,False)
        ]:
            with self.subTest(mode=mode,stage=stage,start=start,dock=dock):
                c = self.env.controller
                xy = list(dock[:2])
                prepoint = [xy[0],xy[1]-.85]
                waypoints = [start,at(PICK_DOCK,.85,-.43),prepoint]
                measured = [start,at(PICK_DOCK,.07,-.61),at(DROP_DOCK,-.09,-.82)]
                c.wait_ready, c.arrival_radius_m = Mock(), .06
                c.control_pose = Mock(side_effect=[
                    dict(position=[*start,.78],yaw=dock[2]),dict(position=[*prepoint,.78],yaw=dock[2])])
                c.follow_route = Mock(return_value={'actual_path':[start,prepoint]})
                c.carry_to_staging = Mock(return_value={'actual_path':measured})
                c.approach_station = Mock(return_value={'settled_sim_seconds':.8,
                    'final':dict(position=[*xy,.78],yaw=dock[2])})
                self.m.record, self.m.task = Mock(), {'mode':mode,'legs':[]}
                self.m.arm_state = Mock(return_value={'available':True,'held':True})
                self.m.station_route = Mock(return_value={
                    'reachable':True,'waypoints':waypoints,'station_exit':list(PICK_DOCK[:2])})
                leg = self.m.dock(dock,stage)
                if dedicated:
                    c.carry_to_staging.assert_called_once_with(PICK_DOCK,DROP_DOCK)
                    c.follow_route.assert_not_called()
                    self.assertEqual(leg['execution']['actual_path'],measured)
                else:
                    c.carry_to_staging.assert_not_called()
                    c.follow_route.assert_called_once_with(waypoints,goal_yaw=dock[2],
                        station_exit=list(PICK_DOCK[:2]),approach_dock=dock)
                if mode == 'fetch' and stage == 'carrying' and dock == DROP_DOCK:
                    c.approach_station.assert_called_once_with(dock, carrying=True, monitor=self.m.check_carry_feedback,
                        support_feedback=self.m.check_checkout_support)
                else:
                    c.approach_station.assert_called_once_with(dock)
                self.assertEqual(leg['transit_route'],waypoints)

    def test_carry_transit_guard_failure_prevents_docking_and_route_fallback(self):
        from codex_g1.course_arms import PICK_DOCK, DROP_DOCK
        c = self.env.controller
        c.control_pose = Mock(return_value=dict(position=[*at(PICK_DOCK,dy=-.01),.78],yaw=PICK_DOCK[2]))
        c.wait_ready, c.arrival_radius_m = Mock(), .06
        c.carry_to_staging = Mock(side_effect=RuntimeError('rear clearance'))
        c.follow_route, c.approach_station = Mock(), Mock()
        self.m.record, self.m.task = Mock(), {'mode':'fetch','legs':[]}
        self.m.station_route = Mock(return_value={'reachable':True,'waypoints':[at(PICK_DOCK,dy=-.01),at(DROP_DOCK,dy=-.85)]})
        with self.assertRaisesRegex(RuntimeError,'rear clearance'):
            self.m.dock(DROP_DOCK,'carrying')
        c.follow_route.assert_not_called()
        c.approach_station.assert_not_called()
        result = self.m.record.call_args.kwargs['legs'][-1]
        self.assertEqual((result['status'],result['failed_phase']),('failed','transit'))
        c.stop.assert_called()

    def test_quiet_offset_delivery_reverses_once_without_releasing_the_carton(self):
        from codex_g1.course_arms import DROP_DOCK, DeliveryAlignmentRetry
        c=self.m.env.controller
        staging=dict(position=[*at(DROP_DOCK,dy=-.85),.79],yaw=DROP_DOCK[2])
        miss=dict(position=[*at(DROP_DOCK,-.073,-.063),.79],yaw=1.55,sim_stamp=dict(sec=15,nanosec=0))
        done=dict(final=dict(position=[*at(DROP_DOCK,dy=-.01),.79],yaw=DROP_DOCK[2]),settled_sim_seconds=.82)
        c.control_pose=Mock(side_effect=[staging,staging,miss])
        c.wait_ready=Mock()
        c.arrival_radius_m=.06
        self.m.task={'mode':'fetch','legs':[]}
        self.m.record=Mock()
        self.m.wait_for_arm_stance=Mock()
        self.m.arm_state=Mock(return_value=dict(available=True,held=True,sim_time=15.))
        c._reverse_from_station=Mock(return_value=dict(mode='station_reverse',travel_m=.55))
        c.approach_station=Mock(side_effect=[DeliveryAlignmentRetry('横向偏位'),done])
        leg=self.m.dock(DROP_DOCK,'carrying')
        self.assertEqual(leg['status'],'success')
        self.m.wait_for_arm_stance.assert_called_once_with(DROP_DOCK,for_departure=True)
        c._reverse_from_station.assert_called_once_with(DROP_DOCK[:2],miss,monitor=self.m.check_carry_feedback)
        self.assertEqual(c.approach_station.call_count,2)

    def test_station_exit_aligns_before_walking_out_of_either_dock(self):
        import math
        from codex_g1.adaptive_speed import load_config
        from codex_g1.controller import G1Controller
        from codex_g1.geometry import normalize_angle
        from codex_g1.map_oracle import SupermarketMapOracle
        root = Path(__file__).resolve().parents[1]
        oracle = SupermarketMapOracle(root,root/"runtime/district/scenes/store_f1")
        for station, side in [(PICK_DOCK[:2],1),(DROP_DOCK[:2],-1)]:
            with self.subTest(station=station):
                xy = at(station,dy=-.08)
                # Already turned away from the table; use and align to the side aisle.
                yaw = math.radians(40 if side > 0 else 140)
                target = [station[0]+side*.85, station[1]-.43]
                control = SimpleNamespace(collision_events=0,contact_active=False,
                    speed_config=load_config(),speed_status={},oracle=oracle,stop=Mock(),
                    pedestrians=lambda:[],_progress=Mock())
                control.control_pose=lambda:{'position':[*xy,.78],'yaw':yaw,'linear_velocity':[0,0,0]}
                control.motion_arc_is_free=lambda *args:G1Controller.motion_arc_is_free(control,*args)
                commands=[]
                def move(v,w):
                    nonlocal yaw
                    error=normalize_angle(math.atan2(target[1]-xy[1],target[0]-xy[0])-yaw)
                    if v>0:self.assertLessEqual(abs(error),math.radians(8))
                    self.assertTrue(0<=v<=.16)
                    commands.append(v)
                    yaw += .05*w
                    xy[0] += v*.05*math.cos(yaw)
                    xy[1] += v*.05*math.sin(yaw)
                control.publish_velocity=move
                with patch("codex_g1.controller.time.sleep"):
                    result=G1Controller.leave_station(control,station,target)
                self.assertEqual(commands[0],0)
                self.assertAlmostEqual(result['max_forward_command'],.16)
                self.assertLess(math.dist(result['actual_exit'],target),.09)
                self.assertLess(result['actual_exit'][1],station[1]-.25)
                control.stop.assert_called()

    def test_exit_refuses_unrecognized_station_contact_and_cancel(self):
        from codex_g1.controller import G1Controller
        station=at(PICK_DOCK);target=at(PICK_DOCK,.85,-.43)
        c=SimpleNamespace(control_pose=Mock(return_value={'position':[*at(PICK_DOCK,dy=-.08),.78],'yaw':0.}),
            oracle=SimpleNamespace(manifest={'scene_id':'store_f1'},grid=SimpleNamespace(line_is_free=Mock(return_value=True))),
            _progress=Mock(),collision_events=0,contact_active=True,stop=Mock(),publish_velocity=Mock())
        with self.assertRaises(ValueError):G1Controller.leave_station(c,[7,0],target)
        with self.assertRaisesRegex(RuntimeError,"碰撞"):G1Controller.leave_station(c,station,target)
        c.contact_active=False
        c.control_pose.side_effect=[c.control_pose.return_value,RuntimeError("navigation cancelled")]
        with self.assertRaisesRegex(RuntimeError,"cancelled"):G1Controller.leave_station(c,station,target)
        c.publish_velocity.assert_not_called();c.stop.assert_called()

    def test_station_exit_waits_for_pedestrian_and_refuses_blocked_arc(self):
        import math
        from codex_g1.adaptive_speed import load_config
        from codex_g1.controller import G1Controller
        station, target = at(PICK_DOCK), at(PICK_DOCK,.85,-.43)
        xy=at(PICK_DOCK,dy=-.08)
        pose={'position':[*xy,.78], 'yaw':math.atan2(target[1]-xy[1],target[0]-xy[0]),
              'linear_velocity':[0,0,0]}
        c=SimpleNamespace(control_pose=Mock(side_effect=[pose,pose,RuntimeError('cancelled')]),
            oracle=SimpleNamespace(manifest={'scene_id':'store_f1'},grid=SimpleNamespace(line_is_free=Mock(return_value=True))),
            pedestrians=lambda:[dict(position=at(PICK_DOCK,.6,-.08),velocity=[0.,0.],id='pedestrian')],
            speed_config=load_config(),speed_status={},_progress=Mock(),publish_velocity=Mock(),
            stop=Mock(),collision_events=0,contact_active=False,motion_arc_is_free=Mock(return_value=True))
        with patch('codex_g1.controller.time.sleep'), self.assertRaisesRegex(RuntimeError,'cancelled'):
            G1Controller.leave_station(c,station,target)
        c.publish_velocity.assert_called_once_with(0.,0.)
        c.control_pose.side_effect=[pose,pose]
        c.motion_arc_is_free.return_value=False
        c.publish_velocity.reset_mock()
        with self.assertRaisesRegex(RuntimeError,'扫掠区'):
            G1Controller.leave_station(c,station,target)
        c.publish_velocity.assert_not_called()

    def test_facing_table_uses_only_reverse_channel_until_measured_retreat(self):
        import math
        import time
        import numpy as np
        from codex_g1.adaptive_speed import load_config
        from codex_g1.controller import G1Controller
        from codex_g1.map_oracle import SupermarketMapOracle
        root = Path(__file__).resolve().parents[1]
        oracle = SupermarketMapOracle(root, root/'runtime/district/scenes/store_f1')
        for x,y,_ in (PICK_DOCK, DROP_DOCK):
            with self.subTest(dock=(x,y)):
                c = SimpleNamespace(oracle=oracle, control_pose=Mock(), collision_events=0,
                    contact_active=False, locomotion_fault=False, velocity_messages=0,
                    navigation_cancel=threading.Event(), command_lock=threading.RLock(),
                    station_reverse_pub=Mock(), velocity_pub=Mock(), pedestrians=lambda:[],
                    speed_config=load_config(), _progress=Mock(), stop=Mock())
                distances = iter([0., .01, .24, .51, .55, .55])
                tick = 0
                def pose():
                    nonlocal tick
                    tick += 1
                    c.odom_time = time.monotonic()
                    return {'position':[x,y-.08-next(distances),.78], 'yaw':math.pi/2,
                            'linear_velocity':[0.,0.,0.], 'sim_stamp':{'sec':tick,'nanosec':0}}
                def scans():
                    scan = (np.empty((0, 2)), tick, time.monotonic())
                    return scan, scan
                c.control_pose = pose
                c._station_scan_pair = scans
                c._reverse_from_station = lambda s,p:G1Controller._reverse_from_station(c,s,p)
                with patch('codex_g1.controller.time.sleep'):
                    result = G1Controller.leave_station(c, [x,y], [x+.85,y-.43])
                self.assertEqual(result['mode'], 'station_reverse')
                self.assertAlmostEqual(result['travel_m'], .55)
                self.assertEqual(c.station_reverse_pub.publish.call_count, 3)
                for (msg,), _ in c.station_reverse_pub.publish.call_args_list:
                    self.assertTrue(-.16 <= msg.linear.x < 0.)
                    self.assertEqual(msg.angular.z, 0.)
                c.velocity_pub.publish.assert_not_called()
                c.stop.assert_called()

    def test_station_reverse_cannot_use_missing_rear_scan_or_false_completion(self):
        import math
        import time
        import numpy as np
        from codex_g1.adaptive_speed import load_config
        from codex_g1.controller import G1Controller
        initial = dict(position=[*at(PICK_DOCK,dy=-.08),.78], yaw=math.pi/2, linear_velocity=[0.,0.,0.],
                       sim_stamp=dict(sec=1,nanosec=0))
        c = SimpleNamespace(control_pose=Mock(return_value=initial),collision_events=0,
            contact_active=False,locomotion_fault=False,velocity_messages=0,stop=Mock(),_progress=Mock(),
            command_lock=threading.RLock(),navigation_cancel=threading.Event(), station_reverse_pub=Mock(),
            oracle=SimpleNamespace(manifest={'scene_id':'store_f1'},grid=SimpleNamespace(line_is_free=lambda *a:True)),
            odom_time=time.monotonic(),pedestrians=lambda:[],speed_config=load_config())
        front = (np.empty((0,2)),1.,c.odom_time)
        c._station_scan_pair = lambda:(front,None)
        with self.assertRaisesRegex(RuntimeError,'station_rear_scan_invalid'):
            G1Controller._reverse_from_station(c,at(PICK_DOCK),initial)
        c.station_reverse_pub.publish.assert_not_called()
        c._station_scan_pair = lambda:(front,front)
        c.control_pose.side_effect = [dict(initial, position=[*at(PICK_DOCK,dy=-.59),.78]), RuntimeError('cancelled')]
        with patch('codex_g1.controller.time.sleep'), self.assertRaisesRegex(RuntimeError,'cancelled'):
            G1Controller._reverse_from_station(c,at(PICK_DOCK),initial)
        self.assertFalse(any(call.args[0]=='station_exit_done' for call in c._progress.call_args_list))
        c.stop.assert_called()

    def test_reverse_rejoins_only_clear_measured_path_and_preserves_final_approach(self):
        from codex_g1.controller import G1Controller
        path = [at(PICK_DOCK),at(PICK_DOCK,.85,-.43),at(DROP_DOCK,dy=-.85),at(DROP_DOCK)]
        actual_exit = at(PICK_DOCK,-.04,-.59)
        result = dict(mode='station_reverse',actual_exit=actual_exit)
        for fast in (True, False):
            for direct, side, expected in [
                (True, False, [actual_exit,*path[2:]]),
                (False, True, [actual_exit,*path[1:]]),
                (False, False, None)
            ]:
                with self.subTest(fast=fast,direct=direct,side=side):
                    check = Mock(side_effect=[direct,side])
                    c = SimpleNamespace(fast_tracking=fast, wait_ready=Mock(), leave_station=Mock(return_value=result),
                        oracle=SimpleNamespace(grid=SimpleNamespace(line_is_free=check)), replans=0,
                        _follow_path=Mock(return_value={}), _follow_route_legacy=Mock(return_value={}))
                    if expected is None:
                        with self.assertRaisesRegex(RuntimeError,'无法连接'):
                            G1Controller.follow_route(c,path,station_exit=path[0])
                        c._follow_path.assert_not_called()
                        c._follow_route_legacy.assert_not_called()
                    else:
                        done = G1Controller.follow_route(c,path,station_exit=path[0])
                        self.assertEqual(done['station_departure'], result)
                        if fast:
                            c._follow_path.assert_called_once_with(expected)
                        else:
                            c._follow_route_legacy.assert_called_once_with(expected,None,2)

    def test_unknown_sku_and_destination_never_start(self):
        for body in [{"product":"货架上的静态装饰"}, {"product":"course_milk", "destination":"store_f2:cafe"}]:
            with self.assertRaises(ValueError):
                self.m.start(body)
        self.assertFalse(self.env.ui_motion_lock.locked())


if __name__ == "__main__":
    unittest.main()
