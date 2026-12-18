import unittest

from codex_g1.residential import doorstep_reach, loaded_street_speed, loaded_bend_speed, doorstep_step


class DoorstepReachTests(unittest.TestCase):
    def test_last_sidewalk_turn_does_not_backtrack(self):
        from codex_g1.residential import sidewalk_corner
        from unittest.mock import Mock
        grid = Mock()
        grid.clearance_at.return_value=.4
        grid.line_is_free.return_value=True
        for sign in (1,-1):
            goal, forward = [19.42,sign*6.22], [0.,sign]
            path = [[18.1,sign*5.1],[19.1,sign*5.1],[19.42,sign*4.77]]
            corner = [19.42,sign*5.1]
            out = sidewalk_corner(path,goal,forward,grid)
            self.assertEqual(out,[*path[:-1],corner])
            self.assertEqual(path[-1][1],sign*4.77)
            self.assertEqual(sidewalk_corner([*out,path[-1]],goal,forward,grid),out)
            self.assertEqual(sidewalk_corner(path[::-1],goal,forward,grid),path[::-1])

    def test_last_turn_preserves_safe_grid_path_if_shortcut_invalid(self):
        from codex_g1.residential import sidewalk_corner
        from unittest.mock import Mock
        grid=Mock()
        goal=[19.42,-6.22]
        path=[[18.1,-5.1],[19.1,-5.1],[19.42,-4.77]]
        for room,ok in [(.19,[]),(.3,[False]),(.3,[True,False])]:
            grid.clearance_at.return_value=room
            grid.line_is_free.side_effect=ok
            self.assertIs(sidewalk_corner(path,goal,[0.,-1.],grid),path)
        for unusual in (path[1:], [[18.1,-4.8],*path[1:]], [[19.9,-5.1],*path[1:]]):
            self.assertIs(sidewalk_corner(unusual,goal,[0.,-1.],grid),unusual)

    def test_loaded_crosswalk_reduces_speed_before_both_entrances(self):
        dock = (19.42,-7.1,-1.57)
        for y in (5.4,0.,-5.4):
            for side in (-1.,1.):
                def cap(x,cruise=.60):
                    return loaded_street_speed([side*x,y,.79],dock,cruise)
                self.assertEqual(cap(5.),.60)
                self.assertLess(cap(2.),cap(3.))
                self.assertLess(cap(1.15),cap(2.))
                self.assertEqual(cap(1.15),cap(0.))
                self.assertLessEqual(cap(.2),.22)
                self.assertEqual(cap(0.,.1),.1)
        self.assertEqual(loaded_street_speed([19.42,-5.4],dock,.6),.23)

    def test_turn_first_on_both_sidewalk_headings_then_release_once(self):
        from codex_g1.residential import SidewalkDeparture
        import math
        for sign in (-1,1):
            launch=SidewalkDeparture()
            for degrees in (83,39,31,41,27,12,8):
                self.assertTrue(launch.turning([18.,5.3],math.radians(sign*degrees)))
                self.assertEqual(launch.forward_limit([17.8,5.3],.6),0.)
            self.assertFalse(launch.turning([17.7,5.3],math.radians(sign*6)))
            self.assertEqual(launch.forward_limit([17.7,5.3],.6),.18)
            self.assertFalse(launch.turning([17.65,5.3],math.radians(sign*19)))
            self.assertAlmostEqual(launch.forward_limit([17.45,5.3],.6),.285)
            for speed in (0.,.05,.12,.16):
                self.assertEqual(launch.forward_limit([17.65,5.3],speed),speed)
            self.assertEqual(launch.forward_limit([15.,5.3],.6),.6)

    def test_loaded_sidewalk_turns_never_raise_a_lower_limit(self):
        import math
        for sign in (-1,1):
            caps=[loaded_bend_speed(.6, math.radians(sign*a)) for a in range(41)]
            self.assertEqual(caps[0],.6)
            self.assertTrue(all(x>=y for x,y in zip(caps,caps[1:])))
            self.assertEqual(caps[36],.15)
            for limit in (.0,.08,.14):
                self.assertEqual(loaded_bend_speed(limit, sign*.7),limit)

    def test_planted_doorstep_step_needs_sustained_aligned_standstill(self):
        # Recorded failure at y=-7.05, dock y=-7.10. A tiny command
        # repeatedly reached the brake window without moving the feet.
        pose = [.050, .030, .005, .008, True]
        self.assertEqual(doorstep_step(*pose, 10., None), (False, 10.))
        self.assertFalse(doorstep_step(*pose, 10.8, 10.)[0])
        self.assertTrue(doorstep_step(*pose, 11., 10.)[0])
        for k, val in ((0,.036), (0,.125), (1,-.06), (2,.13), (3,.07), (4,False)):
            p = pose.copy()
            p[k] = val
            with self.subTest(value=val):
                self.assertEqual(doorstep_step(*p, 11., 10.), (False,None))

    def test_final_step_matches_normal_dock_lateral_window(self):
        # Both soles stationary, 77.7 mm left to advance, 56.7 mm sideways.
        # The acceptance envelope must not leave a dead band before the dock.
        for sign in (-1., 1.):
            args = (.0777, sign*.0567, .01295, .004, True)
            self.assertEqual(doorstep_step(*args, 539., None), (False, 539.))
            self.assertTrue(doorstep_step(*args, 540., 539.)[0])
            for cross in (.06, .061, .098):
                self.assertEqual(doorstep_step(.0777, sign*cross, .01295, .004, True, 540., 539.), (False, None))

    def setUp(self):
        self.pose = {"yaw": 0.}
        self.arm = {"held": True, "palms": [[.32,.075,1.02], [.32,-.075,1.02]]}
        self.target = [.45,0.,.96]
        self.feet = [-.03,0.]

    def test_short_reach_between_palms_with_two_feet_supported(self):
        self.assertTrue(doorstep_reach(self.arm,self.pose,self.target,self.feet,True))

    def test_rejects_lateral_overreach_and_forward_overreach(self):
        for target in ([.45,.07,.96], [.50,0.,.96], [.26,0.,.96]):
            with self.subTest(target=target):
                self.assertFalse(doorstep_reach(self.arm,self.pose,target,self.feet,True))

    def test_requires_supported_reach_and_real_palm_feedback(self):
        self.assertFalse(doorstep_reach(self.arm,self.pose,self.target,self.feet,False))
        self.assertFalse(doorstep_reach(self.arm,self.pose,self.target,[-.15,0.],True))
        for arm in ({**self.arm,"held":False}, {"held":True}, {**self.arm,"palms":[[.32,0.,1.]]}):
            with self.subTest(arm=arm):
                self.assertFalse(doorstep_reach(arm,self.pose,self.target,self.feet,True))


if __name__ == "__main__":
    unittest.main()
