"""The physical executor accepts only stopped, empty transfers from a catalog portal."""
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
from portal_relocation import PortalRelocation


class PortalScopes(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        runtime=Path(self.tmp.name)
        (runtime/'locomotion/logs').mkdir(parents=True)
        self.gate=PortalRelocation(runtime,Path(__file__).resolve().parents[1])
        self.host=SimpleNamespace(course_floor='store_f1',arms=SimpleNamespace(held=False,status='idle'),
                fault=None,command=np.ones(3),slew=SimpleNamespace(value=np.ones(3)))
        self.stamp=0.

    def request(self,phase,scene,arrival,xy):
        self.stamp+=1.
        request=dict(token=str(self.stamp),phase=phase,scene=scene,arrival=arrival)
        tmp=self.gate.file.with_suffix('.tmp')
        tmp.write_text(json.dumps(request))
        tmp.replace(self.gate.file)
        self.gate.poll(self.host,self.stamp,xy,0.)

    def test_remote_held_and_unregistered_destination_never_move(self):
        self.request('hold','store_f1',[2.,2.,0.],np.array([2.,2.,.79]))
        self.assertFalse(self.gate.locked)
        self.host.arms.held=True
        self.request('hold','store_f1',[9.,-7.3,0.],np.array([9.,-7.3,.79]))
        self.assertFalse(self.gate.locked)
        self.host.arms.held=False
        self.request('hold','store_f1',[9.,-7.3,0.],np.array([9.,-7.3,.79]))
        self.assertTrue(self.gate.locked)
        self.assertTrue(self.host.arms.portal_locked)
        np.testing.assert_equal(self.host.command,np.zeros(3))
        self.assertFalse(self.host.reverse_active)
        self.request('move','outdoor',[18.,5.4,-1.57],np.array([9.,-7.3,.79]))
        self.assertIsNone(self.gate.pending)
        self.assertTrue(self.gate.locked)
        self.assertFalse(json.loads((self.gate.folder/'portal_ack.json').read_text())['ok'])

    def test_release_requires_two_new_scans_and_continuous_support(self):
        host=self.host;host.model=Mock();host.model.entity.return_value=17
        host.feet=[Mock(),Mock()]
        for foot in host.feet:foot.world_pose.return_value.pos.return_value.z.return_value=.035
        host.obstacle_contacts=[];host.support_contacts=6
        host.speed_config={'scan_max_sim_age':.35,'scan_max_wall_age':1.5,'max_linear':.8}
        host.scan_info=host.rear_scan_info=None
        self.gate.locked=True;self.gate.destination=('store_f2',[8.7,-7.3,0.]);host.course_floor='store_f2'
        self.request('release','store_f2',[8.7,-7.3,0.],np.array([8.7,-7.3,.79]))
        import time
        for t in [2.,2.4,2.8,3.2]:
            host.scan_info=(np.empty((0,2)),t,time.monotonic())
            if t>=2.8:host.rear_scan_info=host.scan_info
            self.gate.tick(host,t,None,np.array([8.7,-7.3,.79]),np.eye(3),np.zeros(3),np.zeros(3))
            self.assertEqual(self.gate.locked,t<3.2)
        response=json.loads((self.gate.folder/'portal_ack.json').read_text())
        self.assertTrue(response['ok'])
        self.assertEqual(response['robot_entity'],17)
