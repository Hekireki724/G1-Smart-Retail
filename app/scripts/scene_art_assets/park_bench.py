"""Assemble two shared street-bench meshes from the licensed café plinth and maple boards."""
from pathlib import Path
import numpy as np
from PIL import Image, ImageEnhance


def fixture_part(path):
    fields = {'v': [], 'vt': [], 'vn': [], 'f': []}
    for line in path.read_text().splitlines():
        words = line.split()
        if words and words[0] in fields:
            if words[0] == 'f':
                # These prepared furniture OBJs have one (position, UV, normal) per index.
                fields['f'].append([int(word.split('/')[0]) for word in words[1:]])
            else:
                fields[words[0]].append(list(map(float, words[1:])))
    vertices = np.asarray(fields['v'])
    lower, upper = vertices.min(axis=0), vertices.max(axis=0)
    extent = upper-lower
    return ((vertices-(lower+upper)/2)/extent, np.asarray(fields['vt']),
            np.asarray(fields['vn'])*extent, np.asarray(fields['f']))


class Assembly:
    def __init__(self):
        self.lines = ['# From osrf/gazebo_models cafe_table, CC BY 3.0. See THIRD_PARTY.md.']
        self.count = 0

    def add(self, source, center, size, tilt=0.):
        coords, uv, normals, faces = source
        c,s = np.cos(tilt), np.sin(tilt)
        rotate = np.array(((1,0,0),(0,c,-s),(0,s,c)))
        for row in (coords*size) @ rotate.T + center:
            self.lines.append('v %.6f %.6f %.6f' % tuple(row))
        for row in uv:
            self.lines.append('vt %.6f %.6f' % tuple(row))
        ns = (normals/size) @ rotate.T
        ns /= np.maximum(np.linalg.norm(ns,axis=1,keepdims=True), 1e-12)
        for row in ns:
            self.lines.append('vn %.6f %.6f %.6f' % tuple(row))
        for face in faces+self.count:
            self.lines.append('f '+' '.join(f'{i}/{i}/{i}' for i in face))
        self.count += len(coords)

    def save(self, file):
        file.write_text('\n'.join(self.lines)+'\n')


def make_bench(textures):
    assets = Path(__file__).with_name('gazebo')
    board = fixture_part(assets/'cafe_table_top.obj')
    pedestal = fixture_part(assets/'cafe_table_base.obj')
    wood, steel = Assembly(), Assembly()
    for y in (-.2115,-.0705,.0705,.2115):
        wood.add(board, (0,y,.513), (1.98,.127,.054))
    for z in (.64,.866,1.092):
        y = -.208 - .123*(z-.54)
        wood.add(board, (0,y,z), (1.98,.190,.043), tilt=-1.449)
    for x in (-.7,.7):
        # Measured from the pavement up, the two bases support both seat rails.
        steel.add(pedestal, (x,0,.233), (.31,.462,.466))
        steel.add(board, (x,0,.473), (.085,.523,.040))
        steel.add(board, (x,-.263,.810), (.060,.038,.687), tilt=.121)
    steel.add(board, (0,0,.450), (1.48,.067,.045))
    wood.save(textures/'bench_maple.obj')
    steel.save(textures/'bench_frame.obj')
    maple = Image.open(assets/'cafe_maple.jpg').convert('RGB')
    weathered = ImageEnhance.Color(maple).enhance(.75)
    Image.blend(weathered, Image.new('RGB',maple.size,'#8b6349'),.26).save(textures/'bench_maple.jpg',quality=90)
    Image.new('RGB',(4,4),'#3e4545').save(textures/'bench_frame.png')
