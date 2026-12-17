"""Jointly step the actual NPC controllers on their packaged occupancy maps."""
import itertools
import json
import math
import unittest
import xml.etree.ElementTree as ET

import numpy as np

from codex_g1.pedestrians import (
    ROOT, RADIUS, WalkingRoute, neighbor_specs, npc_sdf, route_for, routes, vehicle_routes,
)


def spawn(scene, spec, seed):
    # Exercise the same SDF serialization boundary as Gazebo's Python system.
    model = ET.fromstring(npc_sdf(dict(spec, scene_id=scene, seed=seed))).find('model')
    route = route_for(json.loads(model.findtext('plugin/route_json')))
    pose = tuple(map(float, model.findtext('pose').split()))
    if math.dist(pose[:2], route.pose[0]) > 1e-6:
        raise AssertionError('The skin and physics body would jump on the first update')
    return route


class CrowdRoutes(unittest.TestCase):
    def test_scene_navigation_and_traffic(self):
        dt = .05
        for scene, specs in routes().items():
            street = scene == 'outdoor'
            robot = (18., 5.4) if street else (0., -8.)
            if street:
                specs += vehicle_routes()
            agents = {s['id']: spawn(scene, s, 31415) for s in specs}
            peers = {s['id']: neighbor_specs(dict(s, scene_id=scene)) for s in specs}
            people = [name for name in agents if not name.startswith('car_')]
            visited = {name: set() for name in people}
            stopped = {name: 0 for name in people}
            car_wait = crossed = False
            with np.load(ROOT/'runtime/district/scenes'/scene/'occupancy.npz') as grid:
                free, xs, ys = grid['reachable'], grid['xs'], grid['ys']
            for _ in range(2400):
                poses = {name: r.pose for name, r in agents.items()}
                for name, r in agents.items():
                    neighbors = [(n, *poses[n], car) for n,car in peers[name]]
                    pos, yaw, vel, state = r.step(dt, robot, True, neighbors)
                    if name not in visited:
                        car_wait |= state == 'yielding' and abs(pos[0]) < 5.1
                        continue
                    before, heading = poses[name]
                    self.assertLessEqual(abs(math.remainder(yaw-heading,math.tau)), 2.2*dt+1e-8)
                    self.assertLessEqual(math.dist(before, pos), dt*(1.25 if street else .95)+1e-8)
                    self.assertGreaterEqual(math.dist(robot, pos), 1.1)
                    self.assertTrue(free[np.abs(ys-pos[1]).argmin(), np.abs(xs-pos[0]).argmin()], name)
                    if state == 'browsing':
                        self.assertEqual(before, pos)
                        self.assertLess(math.dist(r.goals[r.goal],pos), 1.3)
                        visited[name].add(r.goal)
                    if street and abs(pos[1]) < 3.5:
                        self.assertLessEqual(abs(pos[0])+RADIUS, 1.15+1e-6)
                        self.assertNotEqual(state, 'browsing')
                        crossed |= before[1]*pos[1] <= 0
                    stopped[name] = stopped[name]+dt if state!='browsing' and math.hypot(*vel)<.03 else 0.
                    self.assertLess(stopped[name], 8., name)
                for a,b in itertools.combinations(people,2):
                    self.assertGreater(math.dist(agents[a].position, agents[b].position), 2*RADIUS+.1)
                if street:
                    for car in ('car_0', 'car_1'):
                        (x,y), yaw = agents[car].pose
                        c, s = math.cos(yaw), math.sin(yaw)
                        for name in people:
                            px, py = agents[name].position
                            # Circle vs the moving 4.01 x 2.15 m collision box.
                            dx = max(0., abs((px-x)*c+(py-y)*s)-2.005)
                            dy = max(0., abs((py-y)*c-(px-x)*s)-1.075)
                            self.assertGreater(math.hypot(dx,dy), RADIUS)
            self.assertTrue(all(len(goals)>=2 for goals in visited.values()), visited)
            if street:
                self.assertTrue(car_wait and crossed)

    def test_reproducible_visits_and_pause(self):
        def trace(seed):
            r = spawn('store_f1', routes()['store_f1'][0], seed)
            history = []
            for _ in range(1200):
                p, yaw, vel, state = r.step(.05, (0., -8.))
                if state=='browsing' and (not history or history[-1][0]!=r.goal):
                    history.append((r.goal,p))
            for g in (False,True):
                frozen = r.pose
                self.assertEqual(r.step(.05, None, g)[3], 'awaiting_odometry' if g else 'disabled')
                self.assertEqual(r.pose, frozen)
            return history
        a, b = trace(0), trace(12345)
        self.assertEqual(trace(0), a)
        self.assertGreaterEqual(len(a), 3)
        self.assertEqual(len(set(k for k, _ in a[:3])), 3)
        self.assertNotEqual(a, b)

    def test_parked_robot_or_vehicle_blocks_crossing(self):
        walker = spawn('outdoor', routes()['outdoor'][1], 42)
        car = ('car_0', (0.,-1.65), 0., True)
        for _ in range(80):
            pos, _, _, _ = walker.step(.05, (18.,5.4), True, [car])
            self.assertLessEqual(pos[1], -3.85)
        for _ in range(300):
            pos, _, _, _ = walker.step(.05, (0.,0.))
            self.assertGreaterEqual(math.hypot(*pos), 1.1)
        scripted = route_for(dict(id='fixture', scene_id='store_f1', speed=.3, route=[[0,0],[1,0]]))
        self.assertIsInstance(scripted, WalkingRoute)
