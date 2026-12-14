"""No live nodes, processes, or shared scene cache writes."""
from io import BytesIO
import math
import os
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

import cv2
from PIL import Image, JpegImagePlugin
from codex_g1 import camera_profiles, market_scene as market, render_batches

sys.path.insert(0, str(market.APP/'drivers'))
from camera_frames import GazeboFrames
from observer_pose_worker import camera_pose


class MarketSceneTests(unittest.TestCase):
    def setUp(self):
        self.folder = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.enterContext(patch.object(market, 'CACHE', self.folder/'overlay'))
        self.enterContext(patch.object(render_batches, 'CACHE_ROOT', self.folder/'batches'))
        self.enterContext(patch.dict(os.environ, G1_SCENE_STYLE='market',
                                     G1_MEDIA_PROFILE='local', G1_RENDER_BATCHES='1'))

    def test_startup_and_portals_keep_contacts_and_market_meshes(self):
        for file in [market.SCENES/'district.sdf', *(market.SCENES/s/'environment.sdf' for s in market.FLOORS)]:
            with self.subTest(file=file):
                source = ET.parse(file)
                result = render_batches.render_scene(file)
                self.assertTrue(result.is_relative_to(self.folder))
                installed = ET.parse(result)
                meshes = [v for v in installed.iter('visual') if v.get('name').startswith('market_')]
                self.assertGreaterEqual(len(meshes), 6)
                for mesh in meshes:
                    self.assertIn(mesh.findtext('visibility_flags'), ('4','8'))
                    self.assertTrue(Path(mesh.findtext('geometry/mesh/uri')).is_file())
                for tag in ('collision','sensor','plugin','joint'):
                    self.assertEqual([ET.tostring(c).strip() for c in source.iter(tag)],
                                     [ET.tostring(c).strip() for c in installed.iter(tag)])
                self.assertEqual(result, render_batches.render_scene(file))

    def test_original_mode_and_unrelated_scenes(self):
        with patch.dict(os.environ, G1_SCENE_STYLE='original'):
            src = market.SCENES/'district.sdf'
            self.assertEqual(market.select(src), src)
        other = self.folder/'store_f1/environment.sdf'
        self.assertEqual(market.select(other), other)
        self.assertFalse(market.CACHE.exists())

    def test_mismatch_or_damaged_install_is_rejected(self):
        scene = ET.parse(market.SCENES/'outdoor/environment.sdf')
        folder = market.ASSETS/'outdoor'
        scene.find('.//collision').set('name', 'changed')
        with self.assertRaisesRegex(ValueError, 'differ'):
            market.compose(scene.getroot(), ET.parse(folder/'finish.xml').getroot(), folder)
        incomplete = self.folder/'assets/market_v2/store_f1'
        incomplete.mkdir(parents=True)
        (incomplete/'finish.xml').write_bytes((market.ASSETS/'store_f1/finish.xml').read_bytes())
        with self.assertRaisesRegex(ValueError, 'Incomplete'):
            market.verify_install(self.folder)

    def test_head_calibration_and_ceiling_layer(self):
        path = market.APP/'runtime/locomotion/models/g1_walking.sdf'
        sensor = ET.parse(path).find(".//link[@name='d435_link']/sensor[@type='rgbd_camera']")
        profile = camera_profiles.media_profile()[1]
        self.assertEqual(profile['head'], dict(width=1280, height=960, hz=15))
        for style, mask, far in [('market',14,80), ('original',6,35)]:
            with patch.dict(os.environ, G1_SCENE_STYLE=style):
                display = camera_profiles.head_display_model(path, profile).find('.//sensor')
                for field in ('pose','camera/horizontal_fov','camera/clip/near'):
                    self.assertEqual(display.findtext(field), sensor.findtext(field))
                self.assertEqual(float(display.findtext('camera/clip/far')), far)
                self.assertEqual(int(display.findtext('camera/visibility_mask')), mask)

    def test_initial_orbit_matches_native_pose_worker(self):
        sdf, orbit = camera_profiles.observer_start(True)
        x,y,z,roll,pitch,yaw = map(float, sdf.split())
        pose = camera_pose(orbit)
        for actual, expected in zip((pose.position.x,pose.position.y,pose.position.z),(x,y,z)):
            self.assertAlmostEqual(actual, expected)
        self.assertEqual(roll, 0)
        self.assertAlmostEqual(pitch, orbit['el'])
        self.assertAlmostEqual(yaw, orbit['az'] + math.pi)

    def test_native_frame_survives_remote_tier_and_preserves_chroma(self):
        profile = camera_profiles.media_profile()[1]
        cache = GazeboFrames(profile['jpeg_quality'], economy_width=16,
                             native_only=profile['native_only'], jpeg_444=profile['jpeg_444'])
        frame = SimpleNamespace(width=64,height=48,step=192,data=bytes(192*48),
                                header=SimpleNamespace(stamp=SimpleNamespace(sec=1,nsec=2)))
        cache.on_image(frame)
        raw, headers = cache.jpeg(tier='economy')
        self.assertEqual(headers['X-Frame-Tier'], 'native')
        self.assertIs(cache.jpeg()[0], raw)
        with Image.open(BytesIO(raw)) as image:
            self.assertEqual(image.size, (64,48))
            if hasattr(cv2, 'IMWRITE_JPEG_SAMPLING_FACTOR_444'):
                self.assertEqual(JpegImagePlugin.get_sampling(image), 0)
