import itertools
import json
import math
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from codex_g1.pedestrians import RADIUS, WalkingRoute, add_walking_skins, npc_sdf, routes

ROOT = Path(__file__).resolve().parents[1]
SCENES = ROOT/'runtime/district/scenes'


class Pedestrians(unittest.TestCase):
    def test_every_swept_route_is_clear_even_with_unrelated_timing(self):
        catalog = json.loads((SCENES/'catalog.json').read_text())
        for scene in catalog['scenes']:
            key = scene['scene_id']
            specs = routes()[key]
            self.assertEqual(scene['npcs'], specs)
            self.assertEqual(json.loads((SCENES/key/'manifest.json').read_text())['npcs'], specs)
            self.assertGreaterEqual(len(specs), 5)
            with np.load(SCENES/key/'occupancy.npz') as grid:
                paths = []
                for spec in specs:
                    route = WalkingRoute(spec)
                    pts = np.array([route.point(d)[0] for d in np.linspace(0,route.total,math.ceil(route.total/.05)+1)])
                    ix = np.abs(pts[:,0,None]-grid['xs']).argmin(axis=1)
                    iy = np.abs(pts[:,1,None]-grid['ys']).argmin(axis=1)
                    self.assertTrue(grid['reachable'][iy,ix].all(), spec['id'])
                    paths.append(pts)
                for a,b in itertools.combinations(paths, 2):
                    gap = np.linalg.norm(a[:,None,:]-b,axis=2).min()
                    self.assertGreater(gap, 2*RADIUS+.10)

    def test_circuits_turn_smoothly_and_follow_the_configured_pace(self):
        for specs in routes().values():
            for spec in specs:
                route=WalkingRoute(spec)
                self.assertTrue(spec['loop'])
                self.assertGreaterEqual(len(spec['route']),6)
                self.assertGreater(route.total,8.)
                points=[route.point(d) for d in np.arange(0,route.total,.025)]
                headings=np.unwrap([h for _,h in points])
                self.assertLess(max(abs(np.diff(headings))),.55,spec['id'])
                measured=[]
                for _ in range(200):
                    _, _, vel, state=route.step(.05,(-100.,-100.))
                    if state=='walking':
                        measured.append(math.hypot(*vel))
                self.assertAlmostEqual(float(np.median(measured)),spec['speed'],places=3)

    def test_physical_and_lidar_envelopes_match_and_skins_reuse_slots(self):
        data = routes()
        world = ET.Element('world')
        add_walking_skins(world, data)
        actors = world.findall('actor')
        self.assertEqual(len(actors), max(map(len,data.values())))
        driven = set()
        for actor in actors:
            self.assertTrue(Path(actor.findtext('skin/filename')).is_file())
            self.assertTrue(Path(actor.findtext('animation/filename')).is_file())
            driven.update(actor.findtext('plugin/models').split())
        for spec in itertools.chain.from_iterable(data.values()):
            model = ET.fromstring(npc_sdf(spec)).find('model')
            self.assertIn(model.get('name'), driven)
            self.assertEqual(model.findtext('link/visual/visibility_flags'), '1')
            for tag in ('collision','visual'):
                self.assertEqual(float(model.findtext(f'link/{tag}/geometry/cylinder/radius')), RADIUS)

    def test_wait_depart_and_pause_at_shelf(self):
        route = WalkingRoute(dict(route=[[0,0],[1,0]],speed=.5,phase=.5,dwell=.4))
        pos,_,vel,state=route.step(.1,robot=(.9,0))
        self.assertEqual((pos,vel,state),((.5,0.),(0.,0.),'yielding'))
        self.assertEqual(route.step(.1,robot=None)[-1], 'awaiting_odometry')
        for _ in range(11):
            route.step(.1,robot=(-3,0))
        self.assertEqual(route.point(route.distance)[0], (1.,0.))
        self.assertEqual(route.step(.1,(-3,0))[-1], 'browsing')
        for _ in range(6):
            pos,_,vel,state=route.step(.1,(-3,0))
        self.assertLess(vel[0],0.)
        self.assertEqual(route.step(.1,(-3,0),enabled=False)[-1],'disabled')
