"""Course table departures use fresh real sensors on an explicitly scoped gait channel."""
import math
from pathlib import Path
from types import SimpleNamespace
import time
import unittest
from unittest.mock import Mock

import numpy as np
from gz.msgs10.twist_pb2 import Twist
from codex_g1.adaptive_speed import CommandSlew, load_config
from codex_g1.map_oracle import SupermarketMapOracle
from codex_g1.course_arms import PICK_DOCK, DROP_DOCK
from codex_g1.station_reverse import FLOOR, MAX_SPEED, reverse_guard, station_at
from drivers.locomotion_system import LocomotionSystem

ROOT = Path(__file__).resolve().parents[1]
YAW = math.pi/2
PX, PY = PICK_DOCK[:2]


class RearDepartureTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid = SupermarketMapOracle(ROOT, ROOT/'runtime/district/scenes'/FLOOR).grid

    def setUp(self):
        self.cfg = load_config()
        self.now = time.monotonic()
        self.clear = (np.empty((0, 2)), 5., self.now)
        self.args = dict(scene=FLOOR, station=(PX,PY), start=(PX,PY-0.08), start_yaw=YAW,
                         xy=(PX,PY-0.08), yaw=YAW, speed=MAX_SPEED, measured_speed=-.16,
                         front=self.clear, rear=self.clear, sim_now=5.01, wall_now=self.now+.01,
                         cfg=self.cfg, grid=self.grid, pedestrians=[])

    def guard(self, **changes):
        return reverse_guard(**{**self.args, **changes})

    def test_only_two_floor_one_docks_facing_the_table(self):
        for x,y,_ in (PICK_DOCK,DROP_DOCK):
            self.assertEqual(station_at(FLOOR, [x,y-.06],YAW), (x,y))
            self.assertFalse(self.guard(station=(x,y),start=(x,y-.07),xy=(x,y-.60))['hard_stop'])
        for scene,xy,yaw in [('store_f2',[PX,PY],YAW),(FLOOR,[PX,PY],.5),
                             (FLOOR,[PX+1.0,PY],YAW),(FLOOR,[PX,PY-0.46],YAW)]:
            self.assertIsNone(station_at(scene,xy,yaw))
        for fields in [dict(scene='store_f2'), dict(start=(PX+1.0,PY)),dict(speed=.21),
                       dict(yaw=YAW+.4),dict(xy=(PX+0.2,PY-0.1)),dict(xy=(PX,PY-0.79))]:
            self.assertTrue(self.guard(**fields)['hard_stop'])

    def test_checks_both_scan_directions_and_sim_and_wall_ages(self):
        for name in ['front','rear']:
            for scan in [None,(None,5.,self.now),(self.clear[0],4.,self.now),
                         (self.clear[0],5.,self.now-1.6),(self.clear[0],5.2,self.now)]:
                self.assertTrue(self.guard(**{name:scan})['hard_stop'])
        for key,point in [('rear',[.29,0]),('front',[.32,0])]:
            self.assertTrue(self.guard(**{key:(np.array([point]),5.,self.now)})['hard_stop'])
        self.assertAlmostEqual(self.guard()['limit'], MAX_SPEED)
        self.assertAlmostEqual(self.guard(xy=(PX,PY-0.6))['travel_m'], .52)

    def test_each_step_checks_static_and_predicted_dynamic_clearance(self):
        grid=Mock()
        grid.line_is_free.return_value=False
        self.assertEqual(self.guard(grid=grid)['reason'],'station_reverse_map')
        grid.line_is_free.assert_called_once()
        npc=dict(position=[PX+1.25,PY-0.48],velocity=[-.8,0.])
        self.assertEqual(self.guard(pedestrians=[npc])['reason'],'station_reverse_pedestrian')
        self.assertFalse(self.guard(pedestrians=[dict(position=[PX+2.0,PY-1.3],velocity=[0.,0.])])['hard_stop'])

    def test_executor_enforces_separate_channel_scope_lease_and_contacts(self):
        system=LocomotionSystem()
        system.portal=SimpleNamespace(locked=False)
        system.speed_config=self.cfg
        system.slew=CommandSlew(self.cfg)
        system.policy=SimpleNamespace(dt=.02)
        system.test=False
        system.emergency=False
        system.obstacle_contacts=[]
        system.speed_status={}
        system.reverse_npcs={}
        system.reverse_origin=None
        system.reverse_active=False
        system.reverse_grid=self.grid
        system.course_floor=FLOOR
        system.scan_info=system.rear_scan_info=self.clear
        system.command_at=self.now
        velocity=np.zeros(3)
        msg=Twist()
        msg.linear.x=-MAX_SPEED
        def command(xy=(PX,PY-0.08),reverse=None):
            return system.guarded_command([-MAX_SPEED,0.,0.],5.01,velocity,0.,reverse,xy,YAW)
        system.on_command(msg)
        np.testing.assert_array_equal(command(),0.)
        self.assertEqual(system.speed_status['reason'],'direction_unobserved')
        system.on_reverse_request(msg)
        self.assertLess(command(reverse=system.reverse_request)[0],0.)
        system.obstacle_contacts=['table']
        np.testing.assert_array_equal(command(reverse=system.reverse_request),0.)
        system.obstacle_contacts=[]
        system.on_reverse_request(msg)
        np.testing.assert_array_equal(command((PX+0.8,PY-0.08),system.reverse_request),0.)
        np.testing.assert_array_equal(command(reverse=(MAX_SPEED,self.now-2.)),0.)
        system.on_reverse_request(msg)
        self.assertLess(command(reverse=system.reverse_request)[0],0.)
        system.on_command(Twist())
        self.assertIsNone(system.reverse_request)
        np.testing.assert_array_equal(command(),0.)
        msg.angular.z=.1
        system.on_reverse_request(msg)
        self.assertIsNone(system.reverse_request)
        msg.angular.z=0.
        msg.linear.x=-.23
        system.on_reverse_request(msg)
        self.assertIsNone(system.reverse_request)
