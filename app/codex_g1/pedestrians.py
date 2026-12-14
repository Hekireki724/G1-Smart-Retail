"""Scene-local collidable pedestrians and persistent Gazebo walking skins."""
import itertools
import json
import math
from bisect import bisect_right
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
RADIUS = .30
HEIGHT = 1.72


def routes():
    return json.loads((ROOT / 'config/pedestrians.json').read_text())


class WalkingRoute:
    """Move at constant arc speed along a filleted circuit or a legacy out-and-back."""
    def __init__(self, spec):
        points = spec['route']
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

    def step(self, dt, robot=None, enabled=True):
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
    route = WalkingRoute(spec)
    (x, y), yaw = route.point(route.distance)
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


def add_walking_skins(world, scenes):
    """Reuse skeletons across floor changes. Missing physical bodies hide their skins."""
    base = ROOT / 'assets/pedestrians'
    for i, group in enumerate(itertools.zip_longest(*scenes.values())):
        names = ['npc_'+spec['id'] for spec in group if spec]
        actor = ET.SubElement(world, 'actor', name=f'crowd_skin_{i}')
        skin = ET.SubElement(actor, 'skin')
        ET.SubElement(skin, 'filename').text = str(ROOT/'assets/traffic/casual_man.dae')
        clip = ET.SubElement(actor, 'animation', name='shop')
        ET.SubElement(clip, 'filename').text = str(ROOT/'assets/traffic/shop.dae')
        # A parked first trajectory keeps actors hidden until their model is spawned.
        script = ET.SubElement(actor, 'script')
        traj = ET.SubElement(script, 'trajectory', id='0', type='shop')
        for t in ('0', '1'):
            wp = ET.SubElement(traj, 'waypoint')
            ET.SubElement(wp, 'time').text = t
            ET.SubElement(wp, 'pose').text = '0 0 -90 0 0 0'
        plugin = ET.SubElement(actor, 'plugin', filename='gz-sim-python-system-loader-system',
                               name='gz::sim::systems::PythonSystemLoader')
        ET.SubElement(plugin, 'module_name').text = 'pedestrian_skin'
        ET.SubElement(plugin, 'models').text = ' '.join(names)
        ET.SubElement(plugin, 'street_models').text = ' '.join(
            'npc_'+spec['id'] for spec in group if spec and spec['speed'] >= .60) or 'none'
