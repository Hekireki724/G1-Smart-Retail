import unittest

from codex_g1.residential import doorstep_reach, loaded_street_speed, loaded_bend_speed, doorstep_step


class DoorstepReachTests(unittest.TestCase):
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
