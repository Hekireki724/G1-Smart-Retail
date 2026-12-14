"""Dress the existing market fixtures with local, attributed Gazebo mesh assets."""
from pathlib import Path
import math
import re
import shutil
import xml.etree.ElementTree as ET

from PIL import Image

ASSETS = Path(__file__).with_name('gazebo')
TREES = ((-24, 7, 'oak_tree', 4.1, 0.4), (-12, -7, 'pine_tree', 4.5, 1.1),
         (12, -7, 'oak_tree', 3.9, 2.1), (24, 7, 'pine_tree', 4.6, 0.7),
         (-12, 7, 'oak_tree', 4.2, 2.7), (12, 7, 'oak_tree', 4.0, 1.7))
# Restrict matching to the original house components. Delivery furniture uses its own visuals.
HOUSE = re.compile(r'house_(-?1)_([0-3])(?:_(?:roof-?1|garage(?:_line[0-5])?|(?:window|trim)(?:-?2\.5|0)|door))?')


def street_proxy(name):
    key = name.split('__')[0]
    match = HOUSE.fullmatch(key)
    return ((match is not None and match.groups() != ('1', '3')) or
            re.fullmatch(r'tree_(trunk|crown)-?\d+_-?\d+', key) is not None or
            re.fullmatch(r'bench(?:_back)?-?22', key) is not None)


def crockery_proxy(name):
    key = name.split('__')[0]
    return key == 'cafe_table' or re.fullmatch(r'(?:cafe|homeware)_goods[0-6]', key) is not None


def proxy_layers(link, matches, enable):
    # Bit 1 retains the exact original obstacle returns for the two GPU scanners.
    for visual in link.findall('visual'):
        if not matches(visual.get('name')):
            continue
        flags = visual.find('visibility_flags')
        if enable and flags is None:
            ET.SubElement(visual, 'visibility_flags').text = '1'
        elif not enable and flags is not None and flags.text == '1':
            visual.remove(flags)


def install(textures, *files):
    for name in files:
        shutil.copyfile(ASSETS / name, textures / name)


def item(link, key, paths, mesh, texture, location, scale, add_visual, *, leaves=False, roughness='.89'):
    visual = add_visual(link, 'course_finish_' + key, ' '.join(map(str, location)),
                        paths, mesh, texture)
    ET.SubElement(visual.find('geometry/mesh'), 'scale').text = ' '.join(map(str, scale))
    material = visual.find('material')
    material.find('pbr/metal/roughness').text = roughness
    if leaves:
        ET.SubElement(material, 'double_sided').text = 'true'
        # Trigger Ogre 2's alpha pass so the original leaf cutouts remain visible.
        ET.SubElement(visual, 'transparency').text = '0.001'


def surface(textures, name, strips, height, repeats):
    lines = ['vn 0 0 1']
    for i, (left, bottom, right, top) in enumerate(strips):
        corners = [(left,bottom), (right,bottom), (right,top), (left,top)]
        uv = [(0,0), (repeats[0],0), repeats, (0,repeats[1])]
        for (x,y), (u,v) in zip(corners, uv):
            lines.extend([f'v {x} {y} {height}', f'vt {u} {v}'])
        a,b,c,d = (f'{index}/{index}/1' for index in range(4*i + 1, 4*i + 5))
        lines.extend([f'f {a} {b} {c}', f'f {a} {c} {d}'])
    (textures / (name + '.obj')).write_text('\n'.join(lines) + '\n')


def street(link, textures, paths, add_visual):
    from .park_bench import make_bench
    proxy_layers(link, street_proxy, True)
    install(textures, 'asphalt.jpg', 'lawn.jpg', 'bark.jpg', 'house_1.jpg', 'house_2.jpg', 'house_1.obj', 'house_2.obj')
    for species in ('oak_tree', 'pine_tree'):
        install(textures, species + '.png', species + '_wood.obj', species + '_leaves.obj')
    make_bench(textures)
    for x in (-22,22):
        for part, texture in (('frame','bench_frame.png'),('maple','bench_maple.jpg')):
            item(link, f'bench_{x}_{part}', paths, 'bench_'+part+'.obj', texture,
                 (x,-7,0,0,0,0), (1,)*3, add_visual, roughness='.82' if part=='maple' else '.58')
    for ix, (x, y, species, height, yaw) in enumerate(TREES):
        for part in ('wood', 'leaves'):
            foliage = part == 'leaves'
            width = height * (.60 if species == 'oak_tree' else .90)
            item(link, f'tree_{ix}_{part}', paths, f'{species}_{part}.obj',
                 species + '.png' if foliage else 'bark.jpg', (x, y, .015, 0, 0, yaw),
                 (width, width, height), add_visual, leaves=foliage)
    for row in (-1, 1):
        for i, x in enumerate((-18, -6, 6, 18)):
            if (row, i) == (1, 3):  # The independent market entrance remains visible.
                continue
            house = 'house_1' if (i + (row == 1)) % 2 == 0 else 'house_2'
            yaw = 0 if row == 1 else math.pi
            item(link, f'residence_{row}_{i}', paths, house + '.obj', house + '.jpg',
                 (x, 11*row, .015, 0, 0, yaw), (8, 6, 5.8 if house == 'house_1' else 5.4), add_visual)
    # The original crosswalk and road dashes sit above the road surface at z=.0185 and .03.
    surface(textures, 'asphalt', [(-27,-3.48,27,3.48)], .0155, (15,2))
    item(link, 'road', paths, 'asphalt.obj', 'asphalt.jpg', (0,)*6, (1,)*3, add_visual)
    surface(textures, 'sidewalk', [(-27,-6.49,27,-3.61),(-27,3.61,27,6.49)], .024, (12,2))
    with Image.open(textures / 'market_atlas.png') as atlas:
        atlas.crop((0, 798, 1024, 998)).save(textures / 'sidewalk.png')
    item(link, 'sidewalk', paths, 'sidewalk.obj', 'sidewalk.png', (0,)*6, (1,)*3, add_visual)
    surface(textures, 'lawn', [(-28.99,-20.99,28.99,-6.49),(-28.99,6.49,28.99,20.99)], .008, (18,4.5))
    item(link, 'lawn', paths, 'lawn.obj', 'lawn.jpg', (0,)*6, (1,)*3, add_visual)


def wares(link, floor, textures, paths, add_visual):
    # Use the visible countertop itself to set height. Props stay inside the existing cabinet tops.
    departments = ('seafood', 'deli') if floor == 'store_f1' else ('cafe', 'homeware')
    for name in ('bowl', 'plastic_cup'):
        install(textures, name + '.obj')
    if floor == 'store_f2':
        proxy_layers(link, crockery_proxy, True)
        install(textures, 'cafe_table_top.obj', 'cafe_table_base.obj', 'cafe_maple.jpg')
        Image.new('RGB', (4,4), '#494640').save(textures / 'pedestal.png')
        table = next(v for v in link.findall('visual') if v.get('name').split('__')[0] == 'cafe_table')
        x,y,z,*_ = map(float, table.findtext('pose').split())
        dx,dy,dz = map(float, table.findtext('geometry/box/size').split())
        scale = (dx/.9144, dy/.9144, (z+dz/2)/.7747)
        for part, tex in (('top','cafe_maple.jpg'),('base','pedestal.png')):
            item(link, 'cafe_table_'+part, paths, 'cafe_table_'+part+'.obj', tex,
                 (x,y,0,0,0,0), scale, add_visual, roughness='.55')
    for dept in departments:
        top = next(v for v in link.findall('visual') if v.get('name').split('__')[0] == dept + '_top')
        x, y, z, *_ = map(float, top.findtext('pose').split())
        dx, dy, dz = map(float, top.findtext('geometry/box/size').split())
        for i in range(5):
            bowl = i % 2 == 0
            mesh = 'bowl' if bowl else 'plastic_cup'
            glazes = ('#e9dbbc', '#6b8e86', '#c89979')
            tile = f'glaze_{i%3}.png'
            if not (textures / tile).exists():
                Image.new('RGB', (4, 4), glazes[i%3]).save(textures / tile)
            size = 1.27 if bowl else 1.48
            item(link, f'{dept}_{i}', paths, mesh + '.obj', tile,
                 (x + (i-2)*dx*.171, y - dy*.345, z+dz/2+.001, 0, 0, .2*i),
                 (size,)*3, add_visual, roughness='.36')
            if floor == 'store_f2':
                # A second row replaces uniform retail cubes with full tableware silhouettes.
                mesh = 'plastic_cup' if bowl else 'bowl'
                item(link, f'{dept}_stock_{i}', paths, mesh+'.obj', tile,
                     (x+(i-2)*dx*.17, y, z+dz/2+.001, 0, 0, .42*i), (1.65,)*3, add_visual, roughness='.36')
