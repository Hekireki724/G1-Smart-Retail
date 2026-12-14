"""Read-only clearance audit of the generated second-floor SDF and installed meshes."""
from collections import Counter
from pathlib import Path


EPS = 1e-5  # metres, inclusive tolerance for the decimal OBJ coordinates


def _boxes(link):
    for collision in link.findall('collision'):
        name = collision.get('name').split('__')[0]
        x, y, _, roll, pitch, yaw = map(float, collision.findtext('pose').split())
        width, depth, _ = map(float, collision.findtext('geometry/box/size').split())
        if any((roll, pitch, yaw)) or not (width > 0 and depth > 0):
            raise ValueError(f'Unexpected second-floor collision geometry {name}')
        yield (name, x-width/2-EPS, x+width/2+EPS, y-depth/2-EPS, y+depth/2+EPS)


def _check_obj(path, boxes):
    """A triangle is contained iff its three vertices share a convex box footprint."""
    members = [None]  # Wavefront indices start at 1
    counts = Counter()
    with path.open(encoding='ascii') as stream:
        for line_number, line in enumerate(stream, 1):
            if line.startswith('v '):
                x, y, z = map(float, line.split()[1:])
                match = {name for name, left, right, back, front, low, high in boxes
                         if left <= x <= right and back <= y <= front and low <= z <= high}
                if not match:
                    raise ValueError(f'{path.name}:{line_number} outside footprint at {(x, y, z)}')
                members.append(match)
            elif line.startswith('f '):
                indices = [int(field.split('/')[0]) for field in line.split()[1:]]
                if len(indices) != 3 or min(indices) < 1 or max(indices) >= len(members):
                    raise ValueError(f'{path.name}:{line_number} invalid triangle')
                shared = set.intersection(*(members[i] for i in indices))
                if not shared:
                    raise ValueError(f'{path.name}:{line_number} triangle crosses the aisle')
                counts[min(shared)] += 1
    if not counts:
        raise ValueError(f'No triangles in {path.name}')
    return len(members)-1, counts


def check(root, folder):
    """Validate the composed ET.Element without changing it or writing any files."""
    folder = Path(folder).resolve()
    model = root if root.tag == 'model' else root.find(".//model[@name='scene_environment']")
    fixtures, base = [model.find(f"link[@name='{name}']") for name in ('fixtures', 'floor')]
    if any(link.find('pose') is not None for link in (fixtures, base)):
        raise ValueError('Review non-identity second-floor fixture transforms')
    footprint = list(_boxes(fixtures))
    floor, = _boxes(base)
    if len(footprint) != 14:
        raise ValueError('Expected six islands, five walls, two lift walls and the café table')
    fixed = [(*box, -EPS, 3.48+EPS) for box in footprint]
    fixed.append(('subfloor', *floor[1:], -.2-EPS, -EPS))
    top = ('head_canopy', *floor[1:], 3.48-EPS, 3.57+EPS)
    panel = ('floor_inlay', *floor[1:], 0, .005+EPS)
    groups = {'market_living_'+part: fixed for part in ('fittings', 'lights', 'signage', 'joinery')}
    groups.update(market_living_floor=[panel], market_living_canopy=[top])
    counts = Counter()
    vertices = scan_visuals = 0
    for link in (fixtures, base):
        for v in link.findall('visual'):
            name = v.get('name')
            mask = v.findtext('visibility_flags')
            if not name.startswith('market_'):
                if mask != '1':
                    raise ValueError(f'Unexpected sensor proxy mask {name}')
                scan_visuals += 1
                continue
            if mask != ('8' if name == 'market_living_canopy' else '4'):
                raise ValueError(f'Unexpected second-floor camera mask {name}')
            mesh = v.find('geometry/mesh')
            if (v.find('pose') is not None or mesh.find('scale') is not None or
                    mesh.find('submesh') is not None):
                raise ValueError(f'Expected identity mesh transform {name}')
            path = (folder/mesh.findtext('uri')).resolve()
            if path != folder/(name+'.obj'):
                raise ValueError(f'Unexpected mesh reference {name}')
            n, per_area = _check_obj(path, groups.pop(name))
            vertices += n
            counts.update(per_area)
    absent = {item[0] for item in footprint}-set(counts)
    if groups or absent or scan_visuals != 112:
        raise ValueError(f'Incomplete 2F meshes or scan proxies: {groups.keys()}, {absent}, {scan_visuals}')
    return dict(scan_visuals=scan_visuals, collisions=len(footprint)+1, vertices=vertices,
                triangles=counts.total(), triangles_by_footprint=dict(sorted(counts.items())),
                tolerance_m=EPS, outside_footprint=0, crossing_aisles=0)
