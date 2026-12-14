import unittest

import numpy as np
from codex_g1.geometry import Footprint, GridMap
from robot_recovery import nearest_escape


class EscapeLanding(unittest.TestCase):
    def test_lidar_enclosure_refuses_empty_map_cell_beyond_barrier(self):
        grid = GridMap.create(-3,3,-3,3,.1,.30,[])
        angles = np.linspace(0., 2*np.pi, 72, endpoint=False)
        hits = .65*np.column_stack((np.cos(angles), np.sin(angles)))
        self.assertIsNone(nearest_escape(grid, np.zeros(2), hits, [], True))
        # A single nearby contact can still be escaped in the other direction.
        contact = np.array([[.2, 0.]])
        p = nearest_escape(grid, np.zeros(2), contact, [], True)
        self.assertIsNotNone(p)
        self.assertLessEqual(p[0], 0.)

    def test_all_nearby_cells_occupied(self):
        grid = GridMap.create(-3,3,-3,3,.1,.30,[])
        # A single exclusion covering the entire reachable neighbourhood.
        self.assertIsNone(nearest_escape(grid,np.array([0.,0.]),[],[(np.zeros(2),2.1)],True))

    def test_contact_against_continuous_wall_stays_on_original_side(self):
        wall=Footprint('box',0,0,0,.12,3.,3.1,0.,1.,'rack','rack_geometry','fixture')
        grid=GridMap.create(-3,3,-3,3,.1,.30,[wall])
        xy=np.array([-.24,0.])
        p=nearest_escape(grid,xy,[],[],True)
        self.assertIsNotNone(p)
        self.assertLess(p[0],-.42)
        self.assertGreaterEqual(grid.clearance_at(p),.32)
        self.assertGreaterEqual(np.linalg.norm(p-xy),.85)


class RecoveryLock(unittest.TestCase):
    def test_partial_move_faults_stops_and_allows_retry_without_unlocking_other_owner(self):
        import json
        from pathlib import Path
        import tempfile
        import time
        from types import SimpleNamespace
        from unittest.mock import Mock

        from portal_relocation import PortalRelocation
        from robot_recovery import RobotRecovery

        with tempfile.TemporaryDirectory() as root:
            runtime=Path(root)
            logs=runtime/'locomotion/logs'
            logs.mkdir(parents=True)
            project=Path(__file__).resolve().parents[1]
            gate=PortalRelocation(runtime,project)
            recovery=RobotRecovery(runtime,project)
            arms=SimpleNamespace(held=True,finish=Mock(),portal_locked=False)
            host=SimpleNamespace(course_floor='store_f1',portal=gate,arms=arms,
                                 obstacle_contacts=[],fault=None,command=np.ones(3),
                                 slew=SimpleNamespace(value=np.ones(3)))
            gate.move=Mock(side_effect=RuntimeError('joint reset failed'))
            def submit(token):
                tmp=logs/'request.tmp'
                tmp.write_text(json.dumps(dict(action='posture',token=token,scene='store_f1',expires=time.time()+10)))
                tmp.replace(recovery.file)
                return recovery.tick(host,float(token),None,np.array([0.,-8.,.786]),np.eye(3),np.zeros(3),np.zeros(3))

            self.assertFalse(submit('1'))
            ack=json.loads((logs/'recovery_ack.json').read_text())
            self.assertFalse(ack['ok'])
            self.assertIn('joint reset failed',ack['reason'])
            self.assertEqual(host.fault,ack['reason'])
            arms.finish.assert_called_once_with(host.fault)
            self.assertFalse(arms.held or gate.locked or arms.portal_locked)
            np.testing.assert_equal(host.command,np.zeros(3))
            np.testing.assert_equal(host.slew.value,np.zeros(3))
            gate.locked=arms.portal_locked=True
            self.assertFalse(submit('2'))
            self.assertTrue(gate.locked and arms.portal_locked)
            self.assertEqual(gate.move.call_count,1)
            gate.locked=arms.portal_locked=False
            gate.move.side_effect=None
            self.assertTrue(submit('3'))
            self.assertIsNone(host.fault)
            self.assertEqual(gate.move.call_count,2)
