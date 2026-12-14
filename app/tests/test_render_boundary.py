"""An ECS removal and a rendered frame are different scene-switch boundaries."""
import os
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

from codex_g1 import district


class RenderBoundaryTests(unittest.TestCase):
    def test_waits_for_two_source_frames_and_restarts_on_counter_reset(self):
        with patch.object(district,'observer_frame_sequence',side_effect=[40,40,41,1,2,3]) as count:
            with patch.object(district.time,'sleep'):
                district.wait_for_render_frames('test')
        self.assertEqual(count.call_count,6)

    def test_missing_service_skips_stalled_service_rejects(self):
        with patch.object(district,'observer_frame_sequence',return_value=None) as count:
            district.wait_for_render_frames('test')
        self.assertEqual(count.call_count,1)
        with patch.object(district,'observer_frame_sequence',return_value=7):
            with self.assertRaisesRegex(RuntimeError,'未推进两帧'):
                district.wait_for_render_frames('test',timeout=.025)
        with patch.dict(os.environ,{'GZ_PARTITION':'unrelated_scene'}):
            with patch.object(district,'HTTPConnection') as http:
                self.assertIsNone(district.observer_frame_sequence(.1))
                http.assert_not_called()

    def test_scene_order(self):
        manager=district.District.__new__(district.District)
        manager.env=SimpleNamespace(controller=MagicMock())
        manager.base=Path('/scene-fixture')
        manager.epoch=0
        manager.lock=MagicMock()
        manager.npc_rows={}
        manager.active_file=MagicMock()
        existing={'npc_walker','g1','scene_environment'}
        events=[]
        manager.entities=lambda:existing.copy()
        def remove(name):
            events.append('remove '+name)
            existing.remove(name)
        def create(sdf):
            import xml.etree.ElementTree as ET
            name=ET.fromstring(sdf).find('model').get('name')
            events.append('add '+name)
            existing.add(name)
        def remove_models(names):
            for name in sorted(names):
                remove(name)
        manager.remove_models=remove_models
        manager.remove=remove
        manager.create=create
        manager.attach=lambda _:events.append('attach')
        manager.spawn_npcs=lambda:events.append('npcs')
        manager.portal_request=lambda phase,scene,arrival:events.append(phase)
        environment=MagicMock()
        environment.read_text.return_value='<sdf><model name="scene_environment"/></sdf>'
        with patch.object(district,'render_scene',return_value=environment):
            with patch.object(district,'wait_for_render_frames',side_effect=lambda s:events.append(s)):
                manager.load_scene('store_f1',[8.7,-7.3,3.14],[9,-7.3,1.57])
        self.assertEqual(events,['add portal_support','remove npc_walker','remove scene_environment',
            'environment_removed','move','add scene_environment','environment_created','attach',
            'remove portal_support','npcs','release'])
        self.assertIn('g1',existing)
        self.assertNotIn('portal_support',existing)

    def test_support_pads_cover_both_outdoor_gate_positions_without_visuals(self):
        import xml.etree.ElementTree as ET
        root=ET.fromstring(district.portal_support_sdf((0.,-8.,0.),(18.,5.4,0.)))
        self.assertFalse(root.findall('.//visual'))
        collisions=root.findall('.//link[@name="floor"]/collision')
        self.assertEqual(len(collisions),2)
        for pad in collisions:
            z=float(pad.findtext('pose').split()[2])
            height=float(pad.findtext('geometry/box/size').split()[2])
            self.assertAlmostEqual(z+height/2,-.003)



if __name__=='__main__':
    unittest.main()
