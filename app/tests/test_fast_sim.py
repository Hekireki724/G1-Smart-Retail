"""Regressions for the optional Gazebo fast profile and its normal fallback."""
import json
from pathlib import Path
import sys
import subprocess
import os
from unittest.mock import patch
import unittest
import xml.etree.ElementTree as ET

APP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(APP))
from codex_g1.camera_profiles import media_profile, world_with_head_display
from codex_g1.pedestrians import add_walking_skins, routes
from scripts.prepare_fast_renderer import install


class FastSimulation(unittest.TestCase):
    def test_feedback_polling_follows_instance_mode(self):
        script = ('from codex_g1.adaptive_speed import ROUTE_POLL_SECONDS, STATION_POLL_SECONDS; '
                  'print(ROUTE_POLL_SECONDS, STATION_POLL_SECONDS)')
        for fast, intervals in [('0', '0.02 0.04'), ('1', '0.007 0.012')]:
            out = subprocess.check_output([sys.executable, '-B', '-c', script], cwd=APP,
                                          env=dict(os.environ, G1_FAST_SIM=fast), text=True)
            self.assertEqual(out.strip(), intervals)

    def test_fast_view_retains_head_geometry(self):
        with patch.dict(os.environ, G1_MEDIA_PROFILE='local_fast'):
            name, profile = media_profile()
        with patch.dict(os.environ, G1_MEDIA_PROFILE='local_smooth'):
            _, normal = media_profile()
        self.assertEqual(name, 'local_fast')
        self.assertEqual(profile['head_topic'], normal['head_topic'])
        for dim in ('width', 'height'):
            self.assertEqual(profile['head'][dim], normal['head'][dim])
        self.assertLess(profile['observer']['hz'], normal['observer']['hz'])

    def test_fast_world_preserves_physics_and_sensor_calibration(self):
        source = APP / 'runtime/district/scenes/district.sdf'
        robot = APP / 'runtime/locomotion/models/g1_walking.sdf'
        trees = []
        for profile in ('local_smooth', 'local_fast'):
            with patch.dict(os.environ, G1_MEDIA_PROFILE=profile):
                trees.append(ET.parse(world_with_head_display(source, robot, crowd=routes())))
        for key in ('physics', 'gravity', 'model/link/sensor/camera/horizontal_fov',
                    'model/link/sensor/camera/clip', 'model/link/sensor/camera/image'):
            a, b = [tree.find('world/' + key) for tree in trees]
            self.assertIsNotNone(a)
            self.assertEqual(ET.tostring(a), ET.tostring(b))
        self.assertEqual(len(trees[0].findall('.//actor/plugin')), 6)
        self.assertEqual(trees[1].findall('.//actor/plugin'), [])
        self.assertIsNotNone(trees[1].find('world/plugin/slots_json'))

    def test_skin_batch_preserves_per_actor_bindings(self):
        original, batch = ET.Element('world'), ET.Element('world')
        add_walking_skins(original, routes())
        add_walking_skins(batch, routes(), batch=True)
        self.assertEqual(len(batch.findall('plugin')), 1)
        self.assertEqual(batch.findall('actor/plugin'), [])
        slots = json.loads(batch.findtext('plugin/slots_json'))
        self.assertEqual(len(slots), len(original.findall('actor')))
        for spec, actor in zip(slots, original.findall('actor')):
            self.assertEqual(spec['actor'], actor.get('name'))
            self.assertEqual(spec['models'], actor.findtext('plugin/models').split())
            street = actor.findtext('plugin/street_models').split()
            self.assertEqual(spec['street'], [] if street == ['none'] else street)
            actor.remove(actor.find('plugin'))
        batch.remove(batch.find('plugin'))
        self.assertEqual(ET.tostring(batch), ET.tostring(original))

    def test_unverified_renderer_is_rejected_before_extraction(self):
        with self.assertRaisesRegex(ValueError, 'checksum'):
            install(b'invalid archive', APP / 'runtime/cache/not-installed')
