"""Scene-local collidable pedestrians and persistent Gazebo walking skins."""
import itertools
import json
import math
import os
import random
from bisect import bisect_right
from functools import lru_cache
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from .geometry import GridMap, normalize_angle

ROOT = Path(__file__).resolve().parents[1]
RADIUS = .30
HEIGHT = 1.72


def routes():
    return json.loads((ROOT / 'config/pedestrians.json').read_text(encoding='utf-8'))


class WalkingRoute:
    """Move at constant arc speed along a filleted circuit or a legacy out-and-back."""
    def __init__(self, spec):
        points = spec['route']
        self.vehicle = spec.get('kind') == 'vehicle'
        loop = spec.get('loop', False)
        if loop:
            self.points = []
            for i, corner in enumerate(points):
                before, after = points[i-1], points[(i+1)%len(points)]
                radius = min(.55, .35*math.dist(before,corner), .35*math.dist(after,corner))
                def inset(neighbor):
                    f = radius/math.dist(neighbor,corner)
                    return [a+(b-a)*f for a,b in zip(corner,neighbor)]
                a,b = inset(before),inset(after)
                for k in range(9):
                    f=k/8
                    self.points.append([(1-f)**2*x+2*f*(1-f)*v+f*f*y for x,v,y in zip(a,corner,b)])
            self.points.append(self.points[0])
        else:
            self.points = points + points[-2::-1]
        self.lengths = [math.dist(a,b) for a,b in zip(self.points,self.points[1:])]
        self.ends = list(itertools.accumulate(self.lengths))
        self.total = self.ends[-1]
        self.half = self.total/2
        self.stops = ([self.ends[9*(len(points)//2)-1], self.total]
                      if loop else [self.half,self.total])
        self.distance = spec.get('phase', 0.) % self.total
        self.speed = spec['speed']
        self.dwell = spec.get('dwell', 1.5)
        self.remaining = 0.

    def point(self, distance):
        distance %= self.total
        i = bisect_right(self.ends,distance)
        a,b = self.points[i:i+2]
        f=(distance-(self.ends[i-1] if i else 0.))/self.lengths[i]
        dx,dy = b[0]-a[0],b[1]-a[1]
        return (a[0]+dx*f,a[1]+dy*f),math.atan2(dy,dx)

    @property
    def pose(self):
        return self.point(self.distance)

    def step(self, dt, robot=None, enabled=True, neighbors=()):
        pos, heading = self.point(self.distance)
        speed = 0.
        state = 'walking'
        if not enabled:
            state = 'disabled'
        elif robot is None:
            state = 'awaiting_odometry'
        elif self.remaining > 0:
            self.remaining = max(0., self.remaining-dt)
            state = 'browsing'
        elif self.vehicle and vehicle_yields(pos, heading, robot, neighbors):
            state = 'yielding'
        elif dt > 0:
            boundary = next(stop for stop in self.stops if stop > self.distance)
            length = min(dt*self.speed, boundary-self.distance)
            dest, yaw = self.point(self.distance+length)
            if pedestrian_yields(pos, dest, robot):
                state = 'yielding'
            else:
                if length >= boundary-self.distance-1e-10:
                    self.remaining = self.dwell
                    self.distance = boundary % self.total
                else:
                    self.distance += length
                speed = math.dist(pos, dest)/dt
                heading = math.atan2(dest[1]-pos[1], dest[0]-pos[0]) if speed else yaw
                pos = dest
        velocity = (speed*math.cos(heading), speed*math.sin(heading))
        return pos, heading, velocity, state


def pedestrian_yields(position, next_position, robot_position):
    old = math.dist(position, robot_position)
    new = math.dist(next_position, robot_position)
    return new < 1.1 and new < old-1e-6


def vehicle_yields(center, heading, robot, neighbors):
    """Preserve the G1 stop zone and give way before entering an occupied crossing."""
    c, s = math.cos(heading), math.sin(heading)
    approaching = abs(center[0]) < 5. and -center[0]*c > 3.3
    dx, dy = robot[0]-center[0], robot[1]-center[1]
    if (0 < dx*c+dy*s < 4.7 and abs(dy*c-dx*s) < 1.65
            or approaching and abs(robot[0]) < 1.1 and abs(robot[1]) < 3.85):
        return True
    for _, xy, _, car in neighbors:
        dx, dy = xy[0]-center[0], xy[1]-center[1]
        ahead, lateral = dx*c+dy*s, abs(dy*c-dx*s)
        if car and 0 < ahead < 5.3 and lateral < 1.4:
            return True
        if not car and approaching and abs(xy[0]) < 1.1 and abs(xy[1]) < 3.85:
            return True
    return False


def _bearing(a, b):
    return math.atan2(b[1]-a[1], b[0]-a[0])


def _shrink(mask):
    """Reserve one extra cell around the already radius-inflated shelves."""
    return np.logical_and.reduce([np.roll(mask, (i, j), axis=(0, 1))
                                  for i in (-1, 0, 1) for j in (-1, 0, 1)])


@lru_cache(maxsize=3)
def _walking_map(scene):
    """Shared scene inputs. Load each map only once per interpreter."""
    folder = ROOT/'runtime/district/scenes'/scene
    with np.load(folder/'occupancy.npz') as file:
        xs, ys, mask = file['xs'], file['ys'], file['reachable']
    mask = _shrink(mask)
    mask[[0, -1], :] = mask[:, [0, -1]] = False
    if scene == 'outdoor':
        # Keep the whole collision cylinder inside a sidewalk or the zebra crossing.
        x, y = abs(xs[None, :]), abs(ys[:, None])
        mask &= ((y >= 3.8) & (y <= 6.2) & (x <= 24.8)) | ((x <= .81) & (y <= 4.2))
    locations = json.loads((folder/'locations.json').read_bytes())['locations']
    goals = {place['location_id']: tuple(place['position']) for place in locations
             if place['kind']=='zone' and place['location_id'] not in ('crosswalk', 'street_start', 'upper_lobby')}
    if scene == 'outdoor':
        goals['market_entrance'] = (18., 5.75)
    # Plan infrequently on a coarser lattice. The fine mask still checks line
    # of sight and every individual footpath step. GridMap's navigation code
    # handles diagonal corner cutting, without calling a robot controller.
    def grid(free, stride):
        return GridMap(float(xs[0]), float(xs[-1]), float(ys[0]), float(ys[-1]),
                       round(float(xs[1]-xs[0])*stride, 5), RADIUS, ~free, free, free,
                       xs[::stride], ys[::stride])
    fine = grid(mask, 1)
    coarse = grid(_shrink(mask)[::4, ::4], 4)
    coarse.traversal_cost = np.where(_shrink(coarse.free), 1., 1.45)
    return fine, coarse, goals


def _local_cell(grid, xy, blocked):
    ix, iy = grid.grid_index(*xy)
    cells = [(i, j) for i in range(ix-2, ix+3) for j in range(iy-2, iy+3)
             if grid.inside(i, j) and grid.free[j, i] and (i, j) not in blocked]
    return min(cells, key=lambda p: math.dist(grid.world(*p), xy), default=None)


def _blocks(grid, obstacles):
    cells = set()
    for center, radius in obstacles:
        ix, iy = grid.grid_index(*center)
        n = math.ceil(radius/grid.resolution)
        cells.update((i, j) for i in range(ix-n, ix+n+1) for j in range(iy-n, iy+n+1)
                     if math.dist(center, grid.world(i, j)) < radius)
    return cells


class Shopper:
    """Pick destinations, browse, steer around others and yield to the G1."""
    def __init__(self, spec):
        self.id = spec['id']
        self.scene = spec['scene_id']
        self.street = self.scene == 'outdoor'
        self.first_crossing = self.id == 'crossing_pedestrian'
        self.grid, self.coarse, self.goals = _walking_map(self.scene)
        self.rng = random.Random(f"{spec.get('seed', 0)}/{self.scene}/{self.id}")
        self.position, self.heading = WalkingRoute(spec).pose
        # Former loops spawned two people in active traffic, one in the western U-turn.
        if self.id == 'west_resident':
            self.position, self.heading = (-22.4, -5.5), 0.
        elif self.id == 'crossing_pedestrian':
            self.position, self.heading = (.4, -5.1), math.pi/2
        self.base = spec['speed']*(1.50 if self.street else 1.85)
        self.dwell = spec.get('dwell', 2.)
        self.pace = self.base
        self.speed = self.wait = self.stuck = self.retry = 0.
        self.anchor = self.position
        self.linger = 0.
        self.history = []
        self.goal = None
        self.path = []
        self.gaze = self.heading

    @property
    def pose(self):
        return self.position, self.heading

    def _plan(self, goal, obstacles):
        # In opposing traffic, merge onto the right half of the zebra before
        # leaving the pavement. This avoids a head-on negotiation over the road.
        if self.street and self.position[1]*goal[1] < 0 and abs(self.position[1]) > 3.85:
            side = math.copysign(1., goal[1])
            x = side*self.rng.uniform(.52, .68)
            entry, exit_ = (x, -4.35*side), (x, 4.35*side)
            if all(math.dist(entry,p) > r and math.dist(exit_,p) > r for p,r in obstacles):
                approach = self._segment(self.position, entry, obstacles)
                departure = self._segment(exit_, goal, obstacles)
                if (approach and departure and self.grid.line_is_free(entry, exit_)
                        and all(abs(p[0]-x) >= r or abs(p[1]) > 4.35 for p,r in obstacles)):
                    return approach + [exit_] + departure
        return self._segment(self.position, goal, obstacles)

    def _segment(self, start, goal, obstacles):
        """String-pull a collision-free A* path, maintaining room for a passing person."""
        origin = start
        cells = _blocks(self.grid, [(p, min(radius, math.dist(p,start)-.12))
                                    for p,radius in obstacles])
        if self.grid.line_is_free(start, goal, extra_blocked=cells):
            return [goal]
        blocked = _blocks(self.coarse, obstacles)
        a, b = (_local_cell(self.coarse, p, blocked) for p in (start, goal))
        if not a or not b:
            return []
        route = self.coarse.astar(self.coarse.world(*a), self.coarse.world(*b), blocked)
        if not route:
            return []
        if not self.grid.line_is_free(route[-1], goal):
            return []
        route.append(goal)
        path = []
        while route:
            # A blocked start is allowed to leave a neighbour's avoidance bubble.
            i, end = 0, len(route)
            while end-i > 1:
                j = (i+end)//2
                if self.grid.line_is_free(start, route[j], extra_blocked=cells):
                    i = j
                else:
                    end = j
            if not self.grid.line_is_free(start, route[i]):
                return []
            start = route[i]
            if math.dist(path[-1] if path else origin, start) > .05:
                path.append(start)
            route = route[i+1:]
        return path

    def _choose(self, obstacles):
        opts = [key for key, xy in self.goals.items() if key not in self.history[-2:]
                and math.dist(xy, self.position) > 2.]
        if self.first_crossing:
            opts = [k for k in opts if self.goals[k][1] > 0]
            self.first_crossing = False
        self.rng.shuffle(opts)
        # Each visit chooses a different point on the frontage. Prefer closer
        # destinations, with occasional trips across the store or across the street.
        if self.rng.random() < .65:
            opts.sort(key=lambda k: math.dist(self.position, self.goals[k])*self.rng.uniform(.6, 1.4))
        for key in opts[:4]:
            x, y = self.goals[key]
            goal = (x+self.rng.uniform(-1.1, 1.1), y+self.rng.uniform(-.16, .16))
            if not self.grid.line_is_free(goal, goal):
                continue
            if any(math.dist(goal,p) < radius for p,radius in obstacles):
                continue
            path = self._plan(goal, obstacles)
            if not path:
                continue
            self.path = path
            self.goal = key
            self.anchor, self.linger = self.position, 0.
            self.history = self.history[-1:]+[key]
            low, high = (1., 1.25) if self.street else (.7, .95)
            self.pace = max(low, min(high, self.base*self.rng.uniform(.92, 1.10)))
            face = (y < 0 if self.street else key == 'convenience_staples')
            self.gaze = (-1 if face else 1)*math.pi/2 + self.rng.uniform(-.39, .39)
            break

    def _turn(self, target, dt):
        delta = normalize_angle(target-self.heading)
        limit = dt*(2.2 if self.speed < .2 else 1.75)
        self.heading = normalize_angle(self.heading + max(-limit, min(limit, delta)))
        return abs(delta)

    def _steer(self, target, obstacles):
        aim = _bearing(self.position, target)
        reach = min(math.dist(self.position, target), 1.35)
        nearby = [(p, min(radius, math.dist(p,self.position)))
                  for p,radius in obstacles if math.dist(p, self.position) < 2.7]
        # People pass on their own right. Project the candidate bearing rather
        # than repelling bodies sideways (which would slide planted feet).
        for offset in (0., -.32, .32, -.62, .62, -.96, .96, -1.3, 1.3, -1.65, 1.65, -2., 2.):
            yaw = aim+offset
            ux, uy = math.cos(yaw), math.sin(yaw)
            x, y = self.position
            for (px,py), radius in nearby:
                ahead = min(reach, max(0., (px-x)*ux+(py-y)*uy))
                if math.hypot(x+ahead*ux-px,y+ahead*uy-py) < radius-1e-9:
                    break
            else:
                check = min(.36,reach) if not nearby else reach
                # The edge of a rounded grid cell can be millimetres away.
                # Test the first centimetre too, before a longer ray can skip it.
                if (self.grid.line_is_free(self.position, (x+.01*ux,y+.01*uy))
                        and self.grid.line_is_free(self.position, (x+check*ux,y+check*uy))):
                    return yaw
        return aim

    def step(self, dt, robot=None, enabled=True, neighbors=()):
        pos = self.position
        def stationary(state):
            self.speed = 0.
            return pos, self.heading, (0., 0.), state
        if not enabled:
            return stationary('disabled')
        if robot is None:
            return stationary('awaiting_odometry')
        if dt <= 0:
            return stationary('walking')
        if self.retry > 0:
            self.retry = max(0., self.retry-dt)
            return stationary('yielding')
        if self.wait > 0 and math.dist(pos,robot) > 1.55:
            self.wait = max(0., self.wait-dt)
            self._turn(self.gaze, dt)
            return stationary('browsing')
        self.wait = 0.
        # An occupied shelf can stay blocked even after repeated local replans.
        # Pick a different department instead of circling or waiting indefinitely.
        if math.dist(pos,self.anchor) > .55:
            self.anchor, self.linger = pos, 0.
        self.linger += dt
        if self.linger > 4.5 and (not self.street or abs(pos[1]) > 3.85):
            self.path.clear()
            self.goal = None
        people = [(xy, .93) for _, xy, _, vehicle in neighbors
                  if not vehicle and math.dist(pos, xy) < 3.5]
        obstacles = [(robot, 1.25), *people]
        if not self.path:
            self._choose(obstacles)
            if not self.path:
                self.retry = .6
                return stationary('yielding')
        # Switch to the next segment only when a short, smooth shortcut is clear.
        while len(self.path)>1 and math.dist(pos,self.path[0]) < .65:
            if not self.grid.line_is_free(pos,self.path[1]):
                break
            self.path.pop(0)
        target = self.path[0]
        gap = math.dist(pos,target)
        if gap < .08:
            self.path.pop(0)
            if not self.path:
                self.wait = self.rng.uniform(.75, 1.8)*self.dwell
                return stationary('browsing')
            return stationary('walking')
        angle = self._turn(self._steer(target, obstacles), dt)
        limit = self.pace*max(0., math.cos(angle))**2
        if len(self.path)==1:
            limit = min(limit, math.sqrt(2.*gap))
        elif gap < 1.:
            turn = abs(normalize_angle(_bearing(target,self.path[1])-_bearing(pos,target)))
            limit *= 1.-min(.8, turn/2)*(1.-gap)
        ux, uy = math.cos(self.heading), math.sin(self.heading)
        # Brake early. Keep the existing 1.1 m G1 yield radius, and enough
        # separation for two independent actors advancing on the same tick.
        for xy, radius in obstacles:
            radius = min(radius, math.dist(pos,xy)-.025)
            ahead = (xy[0]-pos[0])*ux + (xy[1]-pos[1])*uy
            lateral = abs((xy[0]-pos[0])*uy - (xy[1]-pos[1])*ux)
            if ahead > 0 and lateral < radius:
                limit = min(limit, math.sqrt(2.4*max(0., ahead-math.sqrt(radius**2-lateral**2))))
        self.speed = min(self.speed+1.1*dt,max(self.speed-1.7*dt,limit),gap/dt)
        dest = (pos[0]+self.speed*dt*ux, pos[1]+self.speed*dt*uy)
        blocked = not self.grid.line_is_free(pos,dest) or pedestrian_yields(pos,dest,robot)
        entering = self.street and abs(pos[1]) >= 3.85 > abs(dest[1])
        for name, xy, _, car in neighbors:
            if not car:
                blocked |= math.dist(dest,xy) < .84 and math.dist(dest,xy) < math.dist(pos,xy)
                if entering and abs(xy[0]) < 1.1 and abs(xy[1]-pos[1]) < 1.9:
                    # Queue behind the person already crossing or waiting closer
                    # to the curb. Leave room for people walking the other way.
                    if (abs(xy[1]),name) < (abs(pos[1]),self.id):
                        return stationary('yielding')
            elif entering and abs(xy[0]) < 4.4:
                # Let the car clear the crossing without changing destinations.
                return stationary('yielding')
        if blocked or (self.speed < .005 and angle < .45):
            self.stuck += dt
            if self.stuck > .8:
                self.path = self._plan(self.path[-1], obstacles)
                self.stuck = 0.
            return stationary('yielding')
        self.stuck = 0.
        self.position = dest
        return dest, self.heading, (self.speed*ux, self.speed*uy), 'walking'


@lru_cache(maxsize=1)
def _names():
    return {scene:tuple(s['id'] for s in specs) for scene, specs in routes().items()}


def route_for(spec):
    # Custom scripted walks and regression fixtures must still follow the
    # explicitly requested trajectory, including their original speed.
    if spec.get('loop') and spec.get('id') in _names().get(spec.get('scene_id'), ()):
        return Shopper(spec)
    return WalkingRoute(spec)


def neighbor_specs(spec):
    scene = spec.get('scene_id')
    peers = [(name, False) for name in _names().get(scene, ())]
    if scene == 'outdoor':
        peers.extend((car['id'], True) for car in vehicle_routes())
    if spec['id'] not in {name for name, _ in peers}:
        return []
    return [(name, car) for name, car in peers if name != spec['id']]


def vehicle_routes():
    points = []
    for x, start in ((23., -math.pi/2), (-23., math.pi/2)):
        for i in range(13):
            angle = start + i*math.pi/12
            points.append([x+1.65*math.cos(angle), 1.65*math.sin(angle)])
    return [dict(id=f'car_{i}', kind='vehicle', route=points, loop=True,
                 phase=phase, speed=1.8, dwell=0.) for i,phase in enumerate((12.,64.))]


def npc_sdf(spec):
    sdf = ET.Element('sdf', version='1.9')
    model = ET.SubElement(sdf, 'model', name='npc_'+spec['id'])
    ET.SubElement(model, 'static').text = 'true'
    if spec.get('id') in _names().get(spec.get('scene_id'), ()):
        if 'seed' not in spec:
            spec = dict(spec, seed=os.environ.get('G1_CROWD_SEED') or random.getrandbits(64))
    route = route_for(spec)
    (x, y), yaw = route.pose
    if not spec.get('enabled', True):
        x += 500
    ET.SubElement(model, 'pose').text = f'{x} {y} 0 0 0 {yaw}'
    link = ET.SubElement(model, 'link', name='pedestrian')
    vehicle = spec.get('kind') == 'vehicle'
    if vehicle:
        collision = ET.SubElement(link, 'collision', name='car_body')
        ET.SubElement(collision, 'pose').text = '0 0 .77 0 0 0'
        box = ET.SubElement(ET.SubElement(collision, 'geometry'), 'box')
        ET.SubElement(box, 'size').text = '4.01 2.15 1.56'
        visual = ET.SubElement(link, 'visual', name='hatchback')
        ET.SubElement(visual, 'pose').text = '-.34 0 .015 0 0 1.5707963'
        mesh = ET.SubElement(ET.SubElement(visual,'geometry'),'mesh')
        ET.SubElement(mesh,'uri').text = str(ROOT/'assets/traffic/hatchback/meshes/hatchback.obj')
        ET.SubElement(mesh,'scale').text = '.0254 .0254 .0254'
    for tag in (() if vehicle else ('collision', 'visual')):
        shape = ET.SubElement(link, tag, name='pedestrian_body_'+tag)
        ET.SubElement(shape, 'pose').text = f'0 0 {HEIGHT/2} 0 0 0'
        cylinder = ET.SubElement(ET.SubElement(shape, 'geometry'), 'cylinder')
        ET.SubElement(cylinder, 'radius').text = str(RADIUS)
        ET.SubElement(cylinder, 'length').text = str(HEIGHT)
        if tag == 'visual':
            ET.SubElement(shape, 'visibility_flags').text = '1'  # GPU lidar only
            ET.SubElement(shape, 'cast_shadows').text = 'false'
    plugin = ET.SubElement(model, 'plugin', filename='gz-sim-python-system-loader-system',
                           name='gz::sim::systems::PythonSystemLoader')
    ET.SubElement(plugin, 'module_name').text = 'npc_system'
    ET.SubElement(plugin, 'route_json').text = json.dumps(spec)
    return ET.tostring(sdf, encoding='unicode')


def add_walking_skins(world, scenes, *, batch=False):
    """Reuse skeletons across floor changes. Missing physical bodies hide their skins."""
    from .crowd_appearance import attach_character

    slots = []
    for i, group in enumerate(itertools.zip_longest(*scenes.values())):
        names = ['npc_'+spec['id'] for spec in group if spec]
        actor = ET.SubElement(world, 'actor', name=f'crowd_skin_{i}')
        attach_character(actor, i)
        # A parked first trajectory keeps actors hidden until their model is spawned.
        script = ET.SubElement(actor, 'script')
        traj = ET.SubElement(script, 'trajectory', id='0', type='shop')
        for t in ('0', '1'):
            wp = ET.SubElement(traj, 'waypoint')
            ET.SubElement(wp, 'time').text = t
            ET.SubElement(wp, 'pose').text = '0 0 -90 0 0 0'
        street = ['npc_'+spec['id'] for spec in group if spec and spec['speed'] >= .60]
        if batch:
            slots.append(dict(actor=actor.get('name'), models=names, street=street))
            continue
        plugin = ET.SubElement(actor, 'plugin', filename='gz-sim-python-system-loader-system',
                               name='gz::sim::systems::PythonSystemLoader')
        ET.SubElement(plugin, 'module_name').text = 'pedestrian_skin'
        ET.SubElement(plugin, 'slot').text = str(i)
        ET.SubElement(plugin, 'models').text = ' '.join(names)
        ET.SubElement(plugin, 'street_models').text = ' '.join(street) or 'none'
    if slots:
        # One Python callback for the whole set of persistent actors.
        plugin = ET.SubElement(world, 'plugin', filename='gz-sim-python-system-loader-system',
                               name='gz::sim::systems::PythonSystemLoader')
        ET.SubElement(plugin, 'module_name').text = 'pedestrian_skin'
        ET.SubElement(plugin, 'slots_json').text = json.dumps(slots)
