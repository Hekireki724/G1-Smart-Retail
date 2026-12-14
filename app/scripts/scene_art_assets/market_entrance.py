"""Generate lightweight, static street-market finishes for the outdoor scene."""
import math
import random

import numpy as np
from PIL import Image, ImageDraw, ImageFont


def storefront(font_file):
    """Paint the shopfront, including the window display behind its glazing."""
    im = Image.new('RGB', (768, 512), '#b97557')
    d = ImageDraw.Draw(im)
    for x in range(3, 767, 11):
        d.line((x, 0, x, 115), fill='#a9684e', width=2)
    d.rectangle((0, 9, 767, 22), fill='#d69470')
    d.rectangle((9, 44, 759, 169), fill='#724b39')
    d.rectangle((16, 41, 752, 159), fill='#f0dcb2')
    d.rectangle((25, 51, 743, 149), outline='#b99266', width=2)
    # Leaf mark and lettered fascia face the street above the projecting canopy.
    d.ellipse((79, 60, 158, 139), fill='#27584a')
    d.polygon([(92, 86), (109, 87), (123, 107), (109, 106)], fill='#f3d899')
    d.polygon([(119, 106), (124, 81), (145, 72), (140, 94)], fill='#b9cb90')
    d.line((115, 123, 129, 87), fill='#f5dfb4', width=3)
    def label(xy, text, size, fill, weight=0):
        font = ImageFont.truetype(str(font_file), size)
        d.text(xy, text, font=font, fill=fill, anchor='mm', stroke_width=weight, stroke_fill=fill)
    label((385, 90), '邻 里 超 市', 58, '#173a30', 2)
    label((385, 131), 'F E N G L I N   M A R K E T', 15, '#495139', 1)
    d.line((560, 69, 560, 132), fill='#b99266', width=2)
    label((641, 89), '枫林街', 23, '#784933', 1)
    label((641, 119), '生 鲜 · 日 用', 15, '#576147')
    d.rectangle((0, 166, 767, 511), fill='#64756a')
    d.rectangle((0, 181, 767, 494), fill='#263f3c')
    rng = random.Random(29)
    for left, right in ((25, 236), (275, 379), (389, 493), (533, 742)):
        d.rectangle((left - 5, 204, right + 5, 481), fill='#c7ad83')
        d.rectangle((left, 211, right, 474), fill='#638483')
        for y in range(212, 472):
            t = (y - 212) / 260
            d.line((left, y, right, y), fill=(int(111-64*t), int(150-73*t), int(145-77*t)))
        if left in (25, 533):
            for shelf in (312, 395):
                for x in range(left+7, right-16, 22):
                    height = rng.randrange(11, 23)
                    color = rng.choice(['#bb966c','#ad826a','#8c9c82','#ccab7e'])
                    d.rounded_rectangle((x, shelf-height, x+16, shelf), radius=2, fill=color)
                d.rectangle((left+4, shelf+1, right-4, shelf+6), fill='#52645a')
        d.polygon([(left+4, 226), (left+45, 212), (left+17, 293), (left+4, 306)], fill='#92afa6')
        d.line((left, 254, right, 254), fill='#344c43', width=5)
        d.rectangle((left, 438, right, 474), fill='#2a5246')
    for x in (367, 398):
        d.rounded_rectangle((x, 336, x+4, 377), radius=2, fill='#f6deac')
    d.rectangle((0, 487, 767, 511), fill='#a66a4b')
    for x in range(0, 768, 32):
        d.line((x, 491, x, 511), fill='#815c49', width=2)
    return im


def make_atlas(folder, font_file):
    atlas = Image.new('RGB', (1024, 1024), '#47705b')
    atlas.paste(storefront(font_file), (0, 0))
    d = ImageDraw.Draw(atlas)
    for x in range(768, 1024, 16):
        color = '#ece2bd' if x % 32 == 0 else '#507964'
        d.rectangle((x, 0, x+15, 175), fill=color)
        d.line((x+15, 12, x+15, 172), fill='#71816c')
    d.rectangle((768, 165, 1023, 173), fill='#264a3e')
    # A simple boarded gable closes the space below the roof ridge.
    d.rectangle((769,243,1023,504), fill='#bb7c5c')
    for x in range(770,1023,16):
        d.line((x,245,x,504),fill='#ae7156',width=2)
    d.ellipse((874,357,919,402), fill='#815c49', outline='#d39b75', width=3)
    for y in range(366,397,7):
        d.line((881,y,912,y),fill='#b28566',width=2)
    palette = ['#68824e', '#708955', '#7c9259', '#8b9e63',
               '#82975c', '#94a669', '#869b61', '#90a167', '#927b4c']
    for i, color in enumerate(palette):
        d.rectangle((775+25*i, 200, 798+25*i, 228), fill=color)
    # Modest low-frequency variation and sparse aggregate stay readable in motion.
    rng = np.random.default_rng(34)
    coarse = Image.fromarray(rng.integers(0, 255, (6, 18), dtype=np.uint8)).resize((1024, 256), Image.Resampling.BICUBIC)
    variation = (np.asarray(coarse, dtype=float)-127)*0.032
    # Fade at each end so the entrance resurfacing meets the rest of the street.
    fade = np.minimum(1, np.minimum(np.arange(1024), np.arange(1023,-1,-1))/85)
    base = np.array([112., 116., 115.])
    road = np.clip(base + (variation * fade)[..., None], 0, 255).astype(np.uint8)
    atlas.paste(Image.fromarray(road), (0, 512))
    for y in (525, 749):
        d.line((0, y, 1023, y), fill='#97998c', width=2)
    for x in (143, 802):
        for j in range(9):
            d.line((x+j*3, 530, x+j*3, 534), fill='#515653', width=2)
    bricks = ['#c1a789','#c5ab8e','#c4aa8c','#bea587']
    rand = random.Random(84)
    d.rectangle((0, 772, 1023, 1019), fill='#ac957d')
    for row, y in enumerate(range(773, 1018, 25)):
        for x in range(-32 if row%2 else 0, 1024, 64):
            d.rectangle((max(0,x), y, min(1023,x+61), y+22), fill=rand.choice(bricks))
    # A poured-stone border and narrow green-grey bands frame the forecourt.
    for y in (778, 1009):
        d.rectangle((0, y, 1023, y+4), fill='#d5c5aa')
    path = folder / 'market_atlas.png'
    atlas.save(path, optimize=True)
    return path


class Mesh:
    """Small triangle mesh with an explicit normal and texture UV at each corner."""
    def __init__(self):
        self.lines = []
        self.count = 0

    def face(self, vertices, pixels, normals=None):
        normal = np.cross(np.subtract(vertices[1],vertices[0]), np.subtract(vertices[2],vertices[0]))
        normal = normal / np.linalg.norm(normal)
        indices = []
        for i, (v, (u, y)) in enumerate(zip(vertices, pixels)):
            n = normals[i] if normals is not None else normal
            self.lines.extend(['v %.5f %.5f %.5f' % tuple(v),
                               'vt %.6f %.6f' % (u/1024, 1-y/1024),
                               'vn %.5f %.5f %.5f' % tuple(n)])
            self.count += 1
            indices.append(f'{self.count}/{self.count}/{self.count}')
        self.lines.append('f '+' '.join(indices[:3]))
        if len(indices)==4:
            self.lines.append('f '+' '.join([indices[0], *indices[2:]]))

    def panel(self, vertices, bounds):
        x1,y1,x2,y2 = bounds
        self.face(vertices, [(x1,y2),(x2,y2),(x2,y1),(x1,y1)])

    def write(self, path):
        path.write_text('\n'.join(self.lines)+'\n')
        return path


def make_entrance_mesh(folder):
    mesh = Mesh()
    # Width runs west-to-east; face winding points south toward the approach.
    mesh.panel([(14,7.76,.025),(22,7.76,.025),(22,7.76,5.40),(14,7.76,5.40)], (2,2,765,510))
    mesh.face([(14.55,7.77,5.38),(21.45,7.77,5.38),(18,7.77,6.55)],
              [(771,501),(1020,501),(896,245)])
    # Pitched striped canopy, with both faces so walkers underneath see the fabric.
    canopy = [(14.06,6.54,3.06),(21.94,6.54,3.06),(21.94,7.78,3.38),(14.06,7.78,3.38)]
    mesh.panel(canopy, (769,2,1022,120))
    mesh.panel(canopy[::-1], (769,2,1022,120))
    mesh.panel([(14.06,6.54,2.83),(21.94,6.54,2.83),*canopy[1::-1]], (769,139,1022,173))
    # Surface patches sit below the original lane markings and above the old slabs.
    mesh.panel([(10,-3.48,.013),(26,-3.48,.013),(26,3.48,.013),(10,3.48,.013)], (1,513,1022,766))
    mesh.panel([(12,3.66,.030),(24,3.66,.030),(24,6.50,.030),(12,6.50,.030)], (2,774,1021,1018))
    mesh.panel([(14,6.50,.030),(22,6.50,.030),(22,7.78,.030),(14,7.78,.030)], (155,852,863,960))
    return mesh.write(folder / 'market_front.obj')


def make_canopy_mesh(folder):
    """Several faceted leaf clusters in a single draw, shared by the entrance trees."""
    mesh = Mesh()
    rng = random.Random(61)
    for cx,cy,cz,rx,ry,rz in [(0,0,3.28,1.03,.93,1.36),(-.68,.15,2.91,.72,.70,.78),
                                (.61,.11,3.03,.79,.72,.91),(.11,-.58,2.91,.70,.72,.84),
                                (-.03,.61,3.09,.69,.69,.86),(-.20,-.03,4.03,.69,.64,.74)]:
        rings = []
        for row in range(1,5):
            lat = -math.pi/2+math.pi*row/5
            ring = []
            for i in range(8):
                a = (i+(row%2)*.43+rng.uniform(-.09,.09))*math.pi/4
                r = math.cos(lat)*rng.uniform(.88,1.08)
                ring.append((cx+rx*r*math.cos(a),cy+ry*r*math.sin(a),cz+rz*math.sin(lat)+rng.uniform(-.06,.06)))
            rings.append(ring)
        def leaf(points, row):
            shade = min(7, max(0, int(rng.normalvariate(row+.6,1.3))))
            uv = (785+25*shade, 214)
            normals = np.asarray(points) - [cx,cy,cz]
            normals /= np.array([rx*rx,ry*ry,rz*rz])
            normals /= np.linalg.norm(normals,axis=1)[:,None]
            mesh.face(points, [uv]*3, normals)
        for i in range(8):
            j = (i+1)%8
            leaf([(cx,cy,cz-rz),rings[0][j],rings[0][i]], 0)
            for row in range(3):
                low,high = rings[row:row+2]
                leaf([low[i],low[j],high[j]],row+1)
                leaf([low[i],high[j],high[i]],row+1)
            leaf([rings[-1][i],rings[-1][j],(cx,cy,cz+rz)],5)
    return mesh.write(folder/'market_maple.obj')


