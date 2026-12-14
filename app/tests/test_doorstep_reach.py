import unittest

from codex_g1.residential import doorstep_reach


class DoorstepReachTests(unittest.TestCase):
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
