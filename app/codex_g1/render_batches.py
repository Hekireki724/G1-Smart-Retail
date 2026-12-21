"""Batch static shop fixtures using gz-common 5.7.1's native primitive meshes.

render_primitives.json contains vertices, normals, texture coordinates and winding
from MeshManager::MeshByName("unit_box"/"unit_cylinder"). Positions are baked
into the containing SDF link frame. RGB-visible batches keep the original
materials. Range-only batches share materials within each sensor-sized tile.
"""
import collections
import copy
import fcntl
import hashlib
import json
import math
import os
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

from . import market_scene

CACHE_ROOT = Path(__file__).resolve().parents[1] / 'runtime' / 'render_batches'
TEMPLATE = Path(__file__).with_name('render_primitives.json')
VERSION = b'fixture-batches-3'
MIN_LINK_VISUALS = 512
LIDAR_TILE_M = 5.0
VISUAL_SETTINGS = {'material', 'cast_shadows', 'visibility_flags', 'transparency'}
COLOR_FIELDS = {'ambient', 'diffuse', 'specular', 'emissive'}


def numbers(text, length):
    values = tuple(map(float, (text or '').split()))
    if len(values) != length or not all(map(math.isfinite, values)):
        raise ValueError('unsupported numeric field')
    return values


def primitive(visual, *, lidar_only=False):
    if set(visual.attrib) != {'name'}:
        return None
    tags = [child.tag for child in visual]
    if len(tags) != len(set(tags)) or set(tags) - VISUAL_SETTINGS - {'pose', 'geometry'}:
        return None
    material = visual.find('material')
    geometry = visual.find('geometry')
    if material is None or material.attrib or geometry is None or geometry.attrib or len(geometry) != 1:
        return None
    settings = []
    try:
        if float(visual.findtext('transparency', '0')) != 0:
            return None
        if material.find('diffuse') is None or material.find('ambient') is None:
            return None
        for field in material:
            if lidar_only and field.tag == 'pbr':
                # Shop labels use albedo textures. Do not discard maps that
                # affect geometry, or generalise this to arbitrary shaders.
                metal = field.find('metal')
                if (metal is None or len(field) != 1 or field.attrib or metal.attrib
                        or any(x.tag not in ('albedo_map', 'roughness', 'metalness')
                               or x.attrib or len(x) for x in metal)):
                    return None
                continue
            if field.tag not in COLOR_FIELDS | {'shininess', 'lighting'} or field.attrib or len(field):
                return None
            if field.tag in COLOR_FIELDS:
                alpha = numbers(field.text, 4)[3]
                if alpha != 1 and not (lidar_only and 0 < alpha < 1):
                    return None
        for field in visual:
            if field.tag in VISUAL_SETTINGS:
                if field.tag != 'material' and (field.attrib or len(field)):
                    return None
                if field.tag == 'material' and lidar_only:
                    # Only the two range scanners see mask 1. They need the
                    # surfaces, not the distinct RGB colours or label maps.
                    value = tuple(numbers(field.findtext(tag, '0 0 0 1'), 4)[3]
                                  for tag in sorted(COLOR_FIELDS))
                else:
                    value = tuple((child.tag, (child.text or '').strip()) for child in field) if field.tag == 'material' else (field.text or '').strip()
                settings.append((field.tag, value))
        shape = geometry[0]
        if shape.attrib or any(child.attrib or len(child) for child in shape):
            return None
        if shape.tag == 'box' and [x.tag for x in shape] == ['size']:
            scale = numbers(shape.findtext('size'), 3)
        elif shape.tag == 'cylinder' and sorted(x.tag for x in shape) == ['length', 'radius']:
            radius, = numbers(shape.findtext('radius'), 1)
            height, = numbers(shape.findtext('length'), 1)
            scale = (2 * radius, 2 * radius, height)
        else:
            return None
        if min(scale) <= 0:
            return None
        pose = visual.find('pose')
        if pose is None:
            xyzrpy = (0.,) * 6
        else:
            if len(pose) or set(pose.attrib) - {'degrees', 'rotation_format'} or pose.get('rotation_format', 'euler_rpy') != 'euler_rpy':
                return None
            xyzrpy = numbers(pose.text, 6)
            degrees = pose.get('degrees', 'false').lower()
            if degrees in ('true', '1'):
                xyzrpy = xyzrpy[:3] + tuple(map(math.radians, xyzrpy[3:]))
            elif degrees not in ('false','0'):
                return None
    except (ValueError, OverflowError):
        return None
    if lidar_only:
        # Limit mesh extent for frustum culling and avoid one huge mesh.
        settings.append(('lidar_tile', tuple(math.floor(x/LIDAR_TILE_M) for x in xyzrpy[:2])))
    return tuple(sorted(settings)), (shape.tag, scale, xyzrpy)


def rotation(roll, pitch, yaw):
    cr, cp, cy = map(math.cos, (roll, pitch, yaw))
    sr, sp, sy = map(math.sin, (roll, pitch, yaw))
    return ((cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr),
            (sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr),
            (-sp, cp*sr, cp*cr))


def transform(matrix, x, y, z):
    return tuple(row[0]*x + row[1]*y + row[2]*z for row in matrix)


def write_mesh(stream, items, templates):
    offset = 1
    for shape, (sx, sy, sz), (x, y, z, roll, pitch, yaw) in items:
        mesh = templates[shape]
        matrix = rotation(roll, pitch, yaw)
        for a, b, c in mesh['vertices']:
            vx, vy, vz = transform(matrix, a*sx, b*sy, c*sz)
            stream.write('v %.12g %.12g %.12g\n' % (vx+x, vy+y, vz+z))
        for a, b, c in mesh['normals']:
            # Normals transform with the inverse transpose of non-uniform scale.
            nx, ny, nz = transform(matrix, a/sx, b/sy, c/sz)
            magnitude = math.hypot(nx, ny, nz)
            stream.write('vn %.12g %.12g %.12g\n' % (nx/magnitude, ny/magnitude, nz/magnitude))
        for u, v in mesh['uv']:
            stream.write('vt %.12g %.12g\n' % (u, v))
        for triangle in mesh['triangles']:
            stream.write('f ' + ' '.join(f'{n}/{n}/{n}' for n in (i+offset for i in triangle)) + '\n')
        offset += len(mesh['vertices'])


def obj_material(folder, element):
    # An explicit Wavefront material also lets standalone OBJ and Gazebo loaders
    # resolve each shape's material. SDF retains its authoritative RGBA settings.
    fields = [('Ka','ambient','0 0 0 1'),('Kd','diffuse','1 1 1 1'),
              ('Ks','specular','0 0 0 1'),('Ke','emissive','0 0 0 1')]
    lines = ['newmtl course_surface']
    for key, tag, default in fields:
        rgba = numbers(element.findtext(tag, default), 4)
        lines.append(key + ' ' + ' '.join(format(v, '.12g') for v in rgba[:3]))
    opacity = numbers(element.findtext('diffuse', '1 1 1 1'), 4)[3]
    lines.extend(['Ns ' + element.findtext('shininess','0'), f'd {opacity:.12g}', 'illum 2'])
    raw = ('\n'.join(lines) + '\n').encode()
    path = folder / (hashlib.sha256(raw).hexdigest() + '.mtl')
    if not path.is_file():
        with tempfile.NamedTemporaryFile(dir=folder, prefix='.material-', delete=False) as output:
            try:
                output.write(raw)
                output.close()
                os.replace(output.name, path)
            finally:
                Path(output.name).unlink(missing_ok=True)
    return path


def mesh_file(folder, items, templates, material):
    # Worlds and respawn SDFs refer to the same content-addressed mesh files.
    mtl = obj_material(folder, material)
    digest = hashlib.sha256(json.dumps(items, separators=(',', ':')).encode() + mtl.name.encode()).hexdigest()
    path = folder / (digest + '.obj')
    if not path.is_file():
        with tempfile.NamedTemporaryFile(mode='w', dir=folder, prefix='.mesh-', delete=False) as output:
            try:
                output.write(f'mtllib {mtl.name}\no course_fixture\nusemtl course_surface\n')
                write_mesh(output, items, templates)
                output.close()
                os.replace(output.name, path)
            finally:
                Path(output.name).unlink(missing_ok=True)
    return path


def render_scene(path: Path) -> Path:
    # Both initial district.sdf and later environment.sdf loads resolve here.
    source = market_scene.select(Path(path).resolve())
    if os.environ.get('G1_RENDER_BATCHES') == '0':
        return source
    data = source.read_bytes()
    template_data = TEMPLATE.read_bytes()
    lidar_batches = os.environ.get('G1_LIDAR_BATCHES', os.environ.get('G1_FAST_SIM')) == '1'
    generator = hashlib.sha256(VERSION + bytes([lidar_batches]) + template_data).hexdigest()[:16]
    cache = CACHE_ROOT.resolve() / generator
    key = hashlib.sha256(data + str(source).encode() + str(cache).encode()).hexdigest()
    output = cache / (key + '.sdf')
    cache.mkdir(parents=True, exist_ok=True)
    with (cache / '.build.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if output.is_file():
            return output
        root = ET.fromstring(data)
        # Relocating a relative URI would change how Gazebo resolves that resource.
        for elem in root.iter():
            if elem.tag == 'uri' or str(elem.tag).endswith('_map'):
                value = (elem.text or '').strip()
                if value and '://' not in value and not Path(value).is_absolute():
                    return source
        templates = json.loads(template_data)
        all_visuals = len(root.findall('.//visual'))
        fixture_shapes = collections.Counter()
        mesh_paths = []
        for model in root.iter('model'):
            if model.get('name') != 'scene_environment' or model.findtext('static','').strip().lower() not in ('true','1'):
                continue
            for link in model.findall('link'):
                visuals = link.findall('visual')
                if len(visuals) < MIN_LINK_VISUALS:
                    continue
                groups = collections.defaultdict(list)
                for visual in visuals:
                    lidar_only = lidar_batches and visual.findtext('visibility_flags') == '1'
                    candidate = primitive(visual, lidar_only=lidar_only)
                    if candidate is not None:
                        settings, instance = candidate
                        groups[settings].append((visual, instance))
                reserved = {v.get('name') for v in visuals}
                for index, group in enumerate(groups.values()):
                    if len(group) < 2:
                        continue
                    name = f'course_render_batch_{index}'
                    while name in reserved:
                        name += '_'
                    reserved.add(name)
                    items = [item for _, item in group]
                    obj = mesh_file(cache, items, templates, group[0][0].find('material'))
                    mesh_paths.append(obj.name)
                    fixture_shapes.update(item[0] for item in items)
                    visual = ET.Element('visual', name=name)
                    for field in group[0][0]:
                        if field.tag in VISUAL_SETTINGS:
                            visual.append(copy.deepcopy(field))
                    if lidar_batches and visual.findtext('visibility_flags') == '1':
                        material = visual.find('material')
                        for texture in material.findall('pbr'):
                            material.remove(texture)
                    geometry = ET.SubElement(visual, 'geometry')
                    ET.SubElement(ET.SubElement(geometry, 'mesh'), 'uri').text = str(obj)
                    for original, _ in group:
                        link.remove(original)
                    link.append(visual)
        if not mesh_paths:
            return source
        manifest = {'source':str(source), 'input_sha256':hashlib.sha256(data).hexdigest(),
                    'visuals_before':all_visuals,'visuals_after':len(root.findall('.//visual')),
                    'batched_primitives':dict(fixture_shapes),'mesh_visuals':len(mesh_paths),
                    'mesh_files':mesh_paths}
        output.with_suffix('.json').write_text(json.dumps(manifest,indent=2)+'\n')
        with tempfile.NamedTemporaryFile(dir=cache, prefix='.sdf-',delete=False) as file:
            try:
                ET.ElementTree(root).write(file,encoding='utf-8',xml_declaration=True)
                file.close()
                os.replace(file.name,output)
            finally:
                Path(file.name).unlink(missing_ok=True)
    return output
