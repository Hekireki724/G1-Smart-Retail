"""Exercise the shipped COLLADA tracks and their timing without Gazebo or a display."""
import gzip
import math
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image

from codex_g1.crowd_appearance import (
    BLEND, CHARACTERS, GaitClock, IDLE, PHASES, PIVOT, STREET_FACTOR, STRIDES,
)


ASSETS = Path(__file__).resolve().parents[1] / 'assets/crowd'


def numbers(source):
    return np.fromstring(source.findtext('{*}float_array'), sep=' ')


class BakedRig:
    """Follow the DAE sampler and skin references, independent of the baking code."""

    def __init__(self, name):
        self.root = ET.fromstring(gzip.decompress((ASSETS / (name + '.dae.gz')).read_bytes()))
        self.ids = {node.get('id'): node for node in self.root.iter() if node.get('id')}
        self.local = {}
        self.world = {}
        self.times = None
        for channel in self.root.findall('.//{*}channel'):
            sampler = self.ids[channel.get('source')[1:]]
            joint, transform = channel.get('target').split('/')
            if joint in self.local or self.ids[joint].find(f"{{*}}matrix[@sid='{transform}']") is None:
                raise ValueError(f'Invalid or duplicate animation target {joint}/{transform}')
            times = numbers(self.source(sampler, 'INPUT'))
            if self.times is None:
                self.times = times
            np.testing.assert_array_equal(times, self.times)
            self.local[joint] = numbers(self.source(sampler, 'OUTPUT')).reshape(len(times), 4, 4)
        self.visit(self.root.find(".//{*}visual_scene//{*}node[@name='Hips']"), np.eye(4))

    def source(self, element, semantic):
        ref = element.find(f"{{*}}input[@semantic='{semantic}']").get('source')
        return self.ids[ref[1:]]

    def visit(self, joint, parent):
        poses = parent @ self.local[joint.get('id')]
        self.world[joint.get('sid')] = poses
        for child in joint.findall("{*}node[@type='JOINT']"):
            self.visit(child, poses)

    def index(self, time):
        return np.flatnonzero(np.isclose(self.times, time, atol=1e-6, rtol=0)).item()

    def soles(self):
        """Compute both soles from weighted shoe vertices, not just ankle heights."""
        shoe = next(g for g in self.root.findall('.//{*}geometry') if 'shoes' in g.get('name'))
        skin = next(s for s in self.root.findall('.//{*}controller/{*}skin')
                    if s.get('source') == '#' + shoe.get('id'))
        xyz = numbers(self.source(shoe.find('{*}mesh/{*}vertices'), 'POSITION')).reshape(-1, 3)
        bind = np.fromstring(skin.findtext('{*}bind_shape_matrix'), sep=' ').reshape(4, 4)
        vertices = np.column_stack((xyz, np.ones(len(xyz)))) @ bind.T
        inverse = numbers(self.source(skin.find('{*}joints'), 'INV_BIND_MATRIX')).reshape(-1, 4, 4)
        vw = skin.find('{*}vertex_weights')
        names = self.source(vw, 'JOINT').findtext('{*}Name_array').split()
        counts = np.fromstring(vw.findtext('{*}vcount'), sep=' ', dtype=int)
        vertex_ids = np.repeat(np.arange(len(xyz)), counts)
        indices = np.fromstring(vw.findtext('{*}v'), sep=' ', dtype=int).reshape(-1, 2)
        offsets = {e.get('semantic'): int(e.get('offset')) for e in vw.findall('{*}input')}
        joint_ids = indices[:, offsets['JOINT']]
        weights = numbers(self.source(vw, 'WEIGHT'))[indices[:, offsets['WEIGHT']]]
        # The actor origin is one metre above the ground, plus the pelvis track.
        z = np.ones((len(self.times), len(xyz)))
        for j in np.unique(joint_ids):
            active = joint_ids == j
            ids = vertex_ids[active]
            transform = self.world[names[j]][:, 2, :] @ inverse[j]
            z[:, ids] += (transform @ vertices[ids].T) * weights[active]
        return [z[:, sign * xyz[:, 1] > 0].min(axis=1) for sign in (1, -1)]


class CrowdAnimation(unittest.TestCase):
    def test_complete_skins_and_planting(self):
        self.assertEqual(len(set(CHARACTERS)), 6)
        outfits = set()
        for slot, name in enumerate(CHARACTERS):
            with self.subTest(character=name):
                rig = BakedRig(name)
                textures = [ref.text for ref in rig.root.findall('.//{*}image/{*}init_from')]
                self.assertTrue(textures)
                outfits.add(tuple(sorted(textures)))
                for ref in textures:
                    self.assertEqual(ref, '@TEXTURES@/' + Path(ref).name)
                    with Image.open(ASSETS / Path(ref).name) as image:
                        image.load()
                joints = rig.root.findall(".//{*}visual_scene//{*}node[@type='JOINT']")
                self.assertEqual({j.get('id') for j in joints}, set(rig.local))
                self.assertEqual(len(rig.world), 31)
                self.assertTrue(np.all(np.diff(rig.times) > 0))
                transforms = np.stack(list(rig.local.values()))
                self.assertTrue(np.isfinite(transforms).all())
                rotation = transforms[:, :, :3, :3]
                np.testing.assert_allclose(np.linalg.det(rotation), 1., atol=2e-5)
                for start in (0., 2., IDLE, PIVOT):
                    np.testing.assert_allclose(transforms[:, rig.index(start)],
                                               transforms[:, rig.index(start + 1)], atol=1e-5)
                for i in range(2 * PHASES):
                    start = BLEND + 2 * i
                    np.testing.assert_allclose(transforms[:, rig.index(start)],
                                               transforms[:, rig.index(IDLE)], atol=1e-5)
                    phase = 2 * (i // PHASES) + (i % PHASES) / PHASES
                    np.testing.assert_allclose(transforms[:, rig.index(start + 1)],
                                               transforms[:, rig.index(phase)], atol=1e-5)
                self.check_feet(rig, slot)
                # Gazebo replaces root translation. Its compensation must match
                # the authored gait even between consecutive sampled keyframes.
                clock = GaitClock(slot, False)
                keys = rig.times
                hips = rig.world['Hips'][:, :3, 3]
                np.testing.assert_allclose([clock.offset(t) for t in keys], hips, atol=1e-6)
                root = rig.root.find(".//{*}visual_scene//{*}node[@name='Hips']")
                bind = np.fromstring(root.findtext('{*}matrix'), sep=' ').reshape(4, 4)
                rendered = np.array([clock.displacement(t) for t in keys]) + bind[:3, 3]
                np.testing.assert_allclose(rendered, hips, atol=1e-6)
                midpoints = (keys[:-1] + keys[1:]) / 2
                np.testing.assert_allclose([clock.offset(t) for t in midpoints],
                                           (hips[:-1] + hips[1:]) / 2, atol=1e-6)
        self.assertEqual(len(outfits), 6)

    def check_feet(self, rig, slot):
        left, right = rig.soles()
        self.assertGreaterEqual(np.minimum(left, right).min(), -.005, 'Shoe below floor')
        self.assertLess(np.minimum(left, right).max(), .015, 'Both feet airborne')
        distance = rig.world['LeftFoot'][:, 1, 3] - rig.world['RightFoot'][:, 1, 3]
        self.assertGreater(distance.min(), .07, 'Ankles crossed or collapsed')
        for side, sole, shift in [('Left', left, 0.), ('Right', right, .5)]:
            self.assertLess(sole[(rig.times >= IDLE) & (rig.times <= IDLE + 1)].max(), .015)
            for start, factor in [(0., 1.), (2., STREET_FACTOR)]:
                cycle = (rig.times >= start) & (rig.times < start + 1)
                phase = rig.times[cycle] - start
                foot = rig.world[side + 'Foot'][cycle, 0, 3]
                hand = rig.world[side + 'Hand'][cycle, 0, 3]
                self.assertLess(np.corrcoef(foot, hand)[0, 1], -.55, 'Same-side arm and leg swing together')
                self.assertGreater(sole[cycle].max(), .04, 'No swing-foot clearance')
                # During the middle of stance the moving body's translation
                # should cancel local ankle travel, leaving the shoe in place.
                stance = (phase > shift + .12) & (phase < shift + .43)
                planted = foot + phase * STRIDES[slot] * factor
                self.assertLess(np.ptp(planted[stance]), .012, 'Sliding during stance')
                self.assertLess(sole[cycle][stance].max(), .015, 'Unplanted stance foot')

    def test_clock_follows_distance_and_handles_stops_turns_and_resets(self):
        for slot in range(len(CHARACTERS)):
            for street in (False, True):
                with self.subTest(slot=slot, street=street):
                    clock = GaitClock(slot, street)
                    stride = STRIDES[slot] * (STREET_FACTOR if street else 1.)
                    samples = [clock.sample(i * .04, (i * stride / 32, 0.), 0.) for i in range(45)]
                    self.assertTrue(any(t >= BLEND for t in samples[:5]))
                    self.assertTrue(all(2 * street <= t < 2 * street + 1 for t in samples[8:]))
                    self.assertAlmostEqual(samples[8], samples[40])
                    self.assertAlmostEqual((samples[24] - samples[8]) % 1, .5)
                    end = (44 * stride / 32, 0.)
                    stopped = [clock.sample(i * .04, end, 0.) for i in range(45, 64)]
                    self.assertTrue(any(t >= BLEND for t in stopped))
                    self.assertTrue(IDLE <= stopped[-1] < IDLE + 1)
                    self.assertGreater(stopped[-1], stopped[-2])
                    self.assertTrue(PIVOT <= clock.sample(2.56, end, .08) < PIVOT + 1)
                    # Warping between floors or rewinding must not trigger a long stride.
                    self.assertTrue(IDLE <= clock.sample(2.60, (8., 1.), .08) < IDLE + 1)
                    self.assertTrue(IDLE <= clock.sample(.01, (8.02, 1.), .08) < IDLE + 1)
                    clock.reset()
                    clock.sample(0., end, math.pi - .0001)
                    self.assertTrue(IDLE <= clock.sample(.04, end, -math.pi + .0001) < IDLE + 1)
