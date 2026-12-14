import unittest,sys,math,json
from pathlib import Path
from types import SimpleNamespace
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'drivers'))
from media_agent import valid_pose,CameraMailbox
from media_relay import Relay
from aiohttp import web
class MediaTests(unittest.TestCase):
 def setUp(self):self.view=dict(az=0.,el=1.,radius=14.,target=[0,0,0])
 def test_pose_rejects_nonfinite_and_wrong_target(self):
  for key,value in [('az',float('nan')),('radius',float('inf')),('target',[0,0]),('target',[0,0,101])]:
   with self.assertRaises((ValueError,TypeError)):valid_pose(dict(self.view,**{key:value}))
 def test_pose_bounds(self):
  p=valid_pose(dict(self.view,el=9,radius=-1));self.assertEqual(p['el'],1.56);self.assertEqual(p['radius'],2.)
 def test_camera_updates_drop_old_and_intermediate_packets(self):
  c=SimpleNamespace(readyState='open',send=lambda msg:None);box=CameraMailbox()
  box.accept(c,3,self.view);box.accept(c,4,dict(self.view,radius=8))
  self.assertFalse(box.accept(c,2,dict(self.view,radius=20)))
  _,seq,view=box.take();self.assertEqual(seq,4);self.assertEqual(view['radius'],8);self.assertIsNone(box.take())
 def test_duplicate_ack_after_loss(self):
  sent=[];c=SimpleNamespace(readyState='open',send=sent.append);box=CameraMailbox()
  box.accept(c,7,self.view);box.take();c.g1_pose_applied=7
  self.assertFalse(box.accept(c,7,self.view));self.assertEqual(json.loads(sent[-1])['seq'],7)
 def test_invalid_pose_does_not_replace_pending(self):
  c=SimpleNamespace(readyState='open',send=lambda msg:None);box=CameraMailbox();box.accept(c,1,self.view)
  with self.assertRaises(ValueError):box.accept(c,2,dict(self.view,az=float('nan')))
  self.assertEqual(box.take()[1],1)
 def test_signaling_requires_role_token(self):
  relay=Relay({'client_token':'demo','agent_token':'local'})
  relay.auth(SimpleNamespace(headers={'Authorization':'Bearer demo'}),'client')
  with self.assertRaises(web.HTTPUnauthorized):relay.auth(SimpleNamespace(headers={}), 'client')
  with self.assertRaises(web.HTTPUnauthorized):relay.auth(SimpleNamespace(headers={'Authorization':'Bearer demo'}),'agent')
 def test_local_endpoint_allowlist(self):
  sys.path.insert(0,str(ROOT/'web'))
  from media_client import signaling
  with self.assertRaises(ValueError):signaling('../call/move')
if __name__=='__main__':unittest.main()
