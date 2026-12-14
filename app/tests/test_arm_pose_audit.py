import math
import unittest

from scripts.audit_arm_pose import ArmPoseAudit


class ArmGeometry(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.audit=ArmPoseAudit()

    def test_previously_accepted_joint_limits_can_allow_torso_intersection(self):
        # First observed carry in Gazebo order 6dee9cf1. FK should also
        # reproduce the TCP spacing measured independently on its wrist links.
        joints=[-.169295,-.247287,-.177818,-.113681,.442552,-.674200,.172176,
                .114016,.686165,.269740,-.491524,-.771415,-.270944,.011802]
        palms=([-.0183219,-6.4437642,1.0225965],[.0900233,-6.4587909,1.0417802])
        sample=self.audit.frame(joints)
        self.assertAlmostEqual(sample['palm_distance_m'],math.dist(*palms),places=5)
        self.assertEqual(sample['limit_overshoot_rad'],0.)
        self.assertIn('right_elbow_link/torso_link',sample['mesh_intersections'])

    def test_neutral_retracted_posture_has_no_nonadjacent_intersections(self):
        sample=self.audit.frame([.3,.25,0,.97,.15,0,0,.3,-.25,0,.97,-.15,0,0])
        self.assertFalse(sample['mesh_intersections'])
        self.assertGreater(min(sample[s]['elbow_side_m'] for s in ('left','right')),.15)
