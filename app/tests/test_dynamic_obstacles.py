import math
import unittest
from types import SimpleNamespace

import numpy as np

from codex_g1.adaptive_speed import load_config
from codex_g1.district import pedestrian_limit
from codex_g1.dynamic_obstacles import (LaserTracks, ObstacleWait, OdomHistory, checked_path, clusters, detour,
                                       dynamic_cells, fuse_tracks)
from codex_g1.geometry import GridMap


class DynamicObstacles(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config()
        self.grid = GridMap.create(-4,4,-2.,2.,.10,.30,[])
        self.ped = dict(id='crossing',position=[1.3,-.8],velocity=[0.,.62],radius=.3)

    def test_scan_stamp_aligns_to_odom_across_pi(self):
        h = OdomHistory()
        h.add(1.,0.,0.,math.radians(177))
        h.add(1.1,.10,0.,math.radians(-177))
        pose = h.at(1.05)
        self.assertAlmostEqual(pose[0],.05)
        self.assertAlmostEqual(abs(pose[2]),math.pi)
        self.assertIsNone(h.at(1.31))
        h.add(.1,-2,4,0)
        self.assertIsNone(h.at(1.05))

    def test_ego_motion_does_not_create_moving_pedestrian(self):
        tracker = LaserTracks('front')
        for i in range(6):
            x = i*.08
            points = np.array([[1.2-x,-.16],[1.16-x,-.02],[1.17-x,.12]])
            tracker.update(i*.1,clusters(points,(x,0.,0.),self.grid))
        self.assertEqual(len(tracker.active(.5)),1)
        self.assertLess(math.hypot(*tracker.active(.5)[0]['velocity']),.02)
        self.assertEqual(tracker.active(1.2),[])

    def test_unmapped_crossing_is_associated_and_fused_with_report(self):
        tracker=LaserTracks('rear')
        for i in range(6):
            points=np.array([[-1.2,y+i*.06] for y in (-.1,0.,.1)])
            tracker.update(.1*i,clusters(points,(0.,0.,0.),self.grid))
        laser=tracker.active(.5)
        self.assertGreater(laser[0]['velocity'][1],.5)
        report={**self.ped,'sim_time':.4,'position':laser[0]['position']}
        fused=fuse_tracks(laser,[report],.5)
        self.assertEqual([r['id'] for r in fused],['crossing'])
        self.assertEqual(fused[0]['source'],'npc_feedback')
        self.assertEqual(fuse_tracks(laser,[{**report,'sim_time':-1}],.5),laser)

    def test_turn_checks_fresh_rear_lidar_at_the_physics_step(self):
        import time
        from codex_g1.adaptive_speed import CommandSlew
        from drivers.locomotion_system import LocomotionSystem
        now = time.monotonic()
        s = LocomotionSystem()
        s.test, s.emergency, s.obstacle_contacts = False, False, []
        s.policy = SimpleNamespace(dt=.02)
        s.speed_config = self.cfg
        s.slew = CommandSlew(self.cfg)
        s.command_at = now
        s.speed_status = {}
        s.arms = SimpleNamespace(held=False)
        clear = (np.empty((0,2)),1.,now)
        s.scan_info = clear
        turn = lambda: s.guarded_command([0.,0.,.25],1.,np.zeros(3))
        s.rear_scan_info = None
        self.assertEqual(turn()[2],0.)
        self.assertEqual(s.speed_status['reason'],'turn_rear_scan_expired')
        s.rear_scan_info = (np.array([[.26,.20]]),1.,now)
        self.assertEqual(turn()[2],0.)
        self.assertTrue(s.speed_status['hard_stop'])
        s.rear_scan_info = clear
        self.assertGreater(turn()[2],0.)

    def test_known_wall_and_isolated_return_are_not_tracked(self):
        self.grid.free[:,self.grid.grid_index(1,0)[0]] = False
        hits=np.array([[1.,-.1],[1.,0.],[1.,.1],[2.,1.35]])
        self.assertEqual(clusters(hits,(0.,0.,0.),self.grid),[])

    def test_unmapped_cart_does_not_disappear_when_its_side_is_wider_than_a_person(self):
        points=np.column_stack((np.ones(31),np.linspace(-1.,1.,31)))
        seen=clusters(points,(0.,0.,0.),self.grid)
        self.assertGreater(len(seen),1)
        for x,y in points:
            self.assertTrue(any(math.dist([x,y],center)<radius+.12 for center,radius in seen))

    def test_detour_uses_dynamic_inflation_and_exact_original_goal(self):
        obstacle={**self.ped,'position':[.7,0.],'velocity':[0.,0.]}
        start=(-1.7,0)
        goal=[2.973,.026]
        route=detour(self.grid,start,[goal],[obstacle],self.cfg)
        self.assertIsNotNone(route)
        np.testing.assert_allclose(route[-1],goal)
        margin=math.hypot(.30,.26)+.04
        occupied=dynamic_cells(self.grid,[obstacle],margin)
        self.assertTrue(all(self.grid.line_is_free(a,b,extra_blocked=occupied) for a,b in zip(route,route[1:])))
        self.assertGreater(max(abs(y) for _,y in route),.72)
        self.assertTrue(self.grid.line_is_free(start,goal))

    def test_fallback_never_returns_a_snapped_or_single_point_destination(self):
        start=[.019,.011]
        goal=[.034,-.006]
        self.assertEqual(checked_path(self.grid,start,goal,set()),[start,goal])
        self.assertIsNone(checked_path(self.grid,start,[2.,0.],{self.grid.grid_index(2.,0.)}))

    def test_loaded_pivot_does_not_use_last_sidewalk_cells(self):
        self.grid.free[np.abs(self.grid.ys)>.91,:] = False
        start, goal = (-1.6,0), [2.,0.]
        person = {**self.ped, 'position':[.4,0.], 'velocity':[0.,0.]}
        original = self.grid.free.copy()
        fragile = detour(self.grid,start,[goal],[person],self.cfg)
        self.assertIsNotNone(fragile)
        self.assertLess(min(map(self.grid.clearance_at,fragile)),.20)
        self.assertIsNone(detour(self.grid,start,[goal],[person],self.cfg,edge_reserve=.20))
        np.testing.assert_array_equal(self.grid.free,original)
        self.assertTrue(self.grid.line_is_free(start,goal))

    def test_loaded_detour_still_works_with_turning_space(self):
        target = [2.97,.03]
        person = {**self.ped, 'position':[.4,0.], 'velocity':[0.,0.]}
        route = detour(self.grid,(-1.6,0),[target],[person],self.cfg,edge_reserve=.20)
        self.assertIsNotNone(route)
        self.assertEqual(route[-1],target)
        self.assertGreaterEqual(min(map(self.grid.clearance_at,route)),.20)
        blocked = dynamic_cells(self.grid,[person],math.hypot(.30,.26)+.04)
        self.assertTrue(all(self.grid.line_is_free(a,b,extra_blocked=blocked) for a,b in zip(route,route[1:])))

    def test_narrow_aisle_waits_until_obstacle_clears(self):
        self.grid.free[np.abs(self.grid.ys)>.4,:]=False
        stationary={**self.ped,'position':[.9,0.],'velocity':[0.,0.]}
        self.assertIsNone(detour(self.grid,(-1.6,0),[[2.,0.]],[stationary],self.cfg))
        wait=ObstacleWait()
        self.assertEqual([wait.should_replan(t,True) for t in [0.,.5,1.1,1.2,3.2]],
                         [False,False,True,False,True])
        self.assertFalse(wait.should_replan(4.,False))
        self.assertIsNone(wait.blocked_since)
        pose=dict(position=[0.,0.,.8],yaw=0.,linear_velocity=[.7,0,0])
        self.assertLess(pedestrian_limit(pose,.7,0.,[self.ped],self.cfg)['limit'],.7)
        self.assertEqual(pedestrian_limit(pose,.7,0.,[],self.cfg)['action'],'clear')


if __name__=='__main__':
    unittest.main()
