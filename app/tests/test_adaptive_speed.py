import unittest,sys,math
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from codex_g1.adaptive_speed import *
class SpeedTests(unittest.TestCase):
 def setUp(self):self.c=load_config();self.c['max_linear']=.6
 def test_clear_straight(self):
  self.assertAlmostEqual(corridor_limit([], .6,0,self.c)['limit'],.6)
 def test_parallel_shelf_not_frontal_stop(self):
  pts=[[x,.50] for x in np.arange(.1,2,.05)]
  r=corridor_limit(pts,.6,0,self.c)
  self.assertFalse(r['hard_stop']);self.assertGreater(r['limit'],.35)
 def test_braking_distance_body_boundary(self):
  obstacle=1.
  r=corridor_limit([[obstacle,0]],.6,0,self.c)
  self.assertLessEqual(r['free_path'],obstacle-self.c['front_extent']-self.c['margin'])
  self.assertLessEqual(stopping_distance(r['limit'],self.c),r['free_path']+1e-8)
 def test_sudden_obstacle_inside_braking_distance_stops(self):
  r=corridor_limit([[.55,0]],.6,0,self.c,measured_speed=.6)
  self.assertTrue(r['hard_stop']);self.assertEqual(r['limit'],0)
 def test_body_contact_stops_rotation(self):
  r=corridor_limit([[.31,0]],0,.3,self.c)
  self.assertTrue(r['hard_stop']);self.assertEqual(r['limit'],0)
 def test_corner_path_brakes_before_turn(self):
  straight=path_limit([[0,0],[3,0]],[0,0],0,lambda p:1.,self.c)
  corner=path_limit([[0,0],[.35,0],[.35,2]],[0,0],0,lambda p:1.,self.c)
  self.assertLess(corner,straight)
 def test_upcoming_narrow_section(self):
  cap=path_limit([[0,0],[2,0]],[0,0],0,lambda p:0. if p[0]>.3 else 1.,self.c)
  self.assertLess(cap,.6);self.assertGreater(cap,.25)
 def test_invalid_scan_and_infinity(self):
  self.assertIsNone(scan_points([float('nan')]*181,-1.57,.017,.05,10.,.3))
  self.assertEqual(scan_points([float('inf')]*181,-1.57,.017,.05,10.,.3).shape,(0,2))
  self.assertTrue(corridor_limit(None,.6,0,self.c)['hard_stop'])
 def test_slew_both_directions_and_emergency(self):
  slew=CommandSlew(self.c);prev=np.zeros(3)
  for _ in range(200):
   cur=slew.update([.6,0,.3],.02)
   self.assertLessEqual(cur[0]-prev[0],self.c['acceleration']*.02+1e-9);prev=cur
  self.assertAlmostEqual(cur[0],.6)
  cur=slew.update([0,0,0],.02)
  self.assertAlmostEqual(prev[0]-cur[0],self.c['deceleration']*.02)
  np.testing.assert_array_equal(slew.update([.6,0,.3],.02,emergency=True),[0,0,0])
 def test_reverse_and_nonfinite(self):
  self.assertTrue(corridor_limit([[1,1]],-.2,0,self.c)['hard_stop'])
  np.testing.assert_array_equal(CommandSlew(self.c).update([float('nan'),0,0],.02),[0,0,0])
 def test_stale_execution_guard(self):
  from drivers.locomotion_system import LocomotionSystem
  from types import SimpleNamespace
  import time
  s=LocomotionSystem();s.test=False;s.emergency=False;s.obstacle_contacts=[];s.speed_config=self.c
  s.policy=SimpleNamespace(dt=.02);s.slew=CommandSlew(self.c);s.speed_status={};s.command_at=time.monotonic()
  s.scan_info=(np.empty((0,2)),0.,time.monotonic())
  np.testing.assert_array_equal(s.guarded_command([.6,0,0],2.,np.zeros(3)),[0,0,0])
  self.assertEqual(s.speed_status['reason'],'scan_expired')
 def test_execution_rejects_unobserved_motion(self):
  from drivers.locomotion_system import LocomotionSystem
  from types import SimpleNamespace
  import time
  s=LocomotionSystem();s.test=False;s.emergency=False;s.obstacle_contacts=[];s.speed_config=self.c
  s.policy=SimpleNamespace(dt=.02);s.slew=CommandSlew(self.c);s.speed_status={};s.command_at=time.monotonic()
  s.scan_info=(np.empty((0,2)),2.,time.monotonic())
  for command in [[-.2,0,0],[0,.2,0]]:
   np.testing.assert_array_equal(s.guarded_command(command,2.,np.zeros(3)),[0,0,0])
   self.assertEqual(s.speed_status['reason'],'direction_unobserved')
 def test_rotation_sector_not_full_disc(self):
  self.assertFalse(corridor_limit([[0,.41]],0,.3,self.c)['hard_stop'])
  self.assertTrue(corridor_limit([[-.10,.31]],0,-.3,self.c)['hard_stop'])
 def test_map_sweep_near_shelf_and_contact(self):
  from codex_g1.geometry import Footprint
  shelf=Footprint('box',0,1.,0,3.,.58,3.1,.1,1.5,'shelf','box','static_obstacle')
  # Rear corner passes a shelf 42 cm north while turning from west toward south.
  self.assertTrue(rotation_map_is_free([shelf],[0,0],-2.74,.3,self.c))
  overlapping=Footprint('box',0,.3,0,3.,.1,3.1,.1,1.5,'shelf','box','static_obstacle')
  self.assertFalse(rotation_map_is_free([overlapping],[0,0],0,.3,self.c))
 def test_straight_heading_hold(self):
  from codex_g1.locomotion_policy import VelocityTracker
  t=VelocityTracker(max_linear=.6)
  t.command([.35,0,0],[0,0,.8],[1,0,0,0],[.35,0,0],[0,0,0],.02)
  q=[math.cos(.05),0,0,math.sin(.05)]
  command=t.command([.35,0,0],[1,0,.8],q,[.35,0,0],[0,0,.05],.02)
  self.assertLess(command[2],0)
  t.command([.35,0,.2],[1,0,.8],q,[.35,0,0],[0,0,.05],.02)
  self.assertIsNone(t.heading_anchor)
if __name__=='__main__':unittest.main()
