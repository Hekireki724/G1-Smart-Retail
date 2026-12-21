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

    def test_articulated_step_and_motor_gains_are_paired(self):
        from codex_g1.motion_model import select_model
        from codex_g1.locomotion_policy import LocomotionPolicy
        source = APP / 'runtime/district/scenes/district.sdf'
        robot = APP / 'runtime/locomotion/models/g1_walking.sdf'
        policy = LocomotionPolicy(inference=False)
        fast = select_model(robot, 'articulated', fast=True)
        original, generated = [ET.parse(path).find('model') for path in (robot, fast)]
        plugin = generated.find("plugin/physics_step/..")
        self.assertIsNotNone(plugin)
        friction = list(map(float, plugin.findtext('joint_friction').split()))
        self.assertEqual(len(friction), len(policy.names))
        share = float(plugin.findtext('implicit_fraction'))
        for i, name in enumerate(policy.names):
            a, b = [model.find(f"joint[@name='{name}']/axis") for model in (original, generated)]
            self.assertEqual(ET.tostring(a.find('limit')), ET.tostring(b.find('limit')))
            self.assertAlmostEqual(friction[i] + float(b.findtext('dynamics/friction')),
                                   float(a.findtext('dynamics/friction')))
            explicit = 0. if i in (5,11) or i >= 15 else (1. - share) * policy.kd[i]
            self.assertAlmostEqual(explicit + float(b.findtext('dynamics/damping')), .05 + policy.kd[i])
        self.assertEqual(select_model(robot, 'locked', fast=True), select_model(robot, 'locked'))
        self.assertEqual(select_model(robot, 'articulated'), robot)
        with patch.dict(os.environ, G1_MEDIA_PROFILE='local_fast'):
            standard, quick = [ET.parse(world_with_head_display(source, path)) for path in (robot,fast)]
        self.assertAlmostEqual(float(standard.findtext('world/physics/max_step_size')), .002)
        self.assertAlmostEqual(float(quick.findtext('world/physics/max_step_size')), policy.dt / 2)
        for path in ('world/gravity', 'world/physics/real_time_factor'):
            self.assertEqual(standard.findtext(path), quick.findtext(path))
        for path in ('.//collision', './/model/static'):
            self.assertEqual([ET.tostring(el) for el in standard.findall(path)],
                             [ET.tostring(el) for el in quick.findall(path)])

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
