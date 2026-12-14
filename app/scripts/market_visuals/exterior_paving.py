"""Paint a continuous Fenglin Street surface from metric layout coordinates.

All wear, material patterns and static contact shading are generated from a
fixed seed. Markings belong to the same texture as the paving. Decals never
create extra depth layers, curbs, ray returns or physical steps.
"""
from math import cos, pi, sin

import numpy as np
from PIL import Image, ImageDraw, ImageFilter


TREES = ((-24, 7), (-12, -7), (12, -7), (24, 7), (-12, 7), (12, 7))
LOTS = (-18, -6, 6, 18)
ROAD_HALF = 3.5


def _noise(rng, size, width, height):
    low = rng.normal(size=(height, width)).astype(np.float32)
    return np.asarray(Image.fromarray(low).resize(size, Image.Resampling.BICUBIC))


class Pavement:
    """Local +v points away from the street on both sidewalks."""

    def __init__(self, bottom, top, color, seed, width=4096, height=512):
        self.bottom, self.top = bottom, top
        self.image = Image.new('RGB', (width, height), color)
        self.draw = ImageDraw.Draw(self.image)
        self.np = np.random.default_rng(seed)
        self.u = width / 54
        self.v = height / (top - bottom)

    def point(self, x, y):
        return round((x + 27) * self.u), round((self.top - y) * self.v)

    def rect(self, a, b, c, d, color):
        self.draw.rectangle((self.point(a, d), self.point(c, b)), fill=color)

    def line(self, points, color, width):
        self.draw.line([self.point(*p) for p in points], fill=color, width=max(1, round(width * self.u)))

    def stones(self, a, b, c, d, color, cols, rows, *, stagger=False, noise=6):
        dx, dy = (c-a) / cols, (d-b) / rows
        rng = self.np
        for j in range(rows):
            y = b + j * dy
            offset = .5 if stagger and j % 2 else 0.
            for i in range(cols + int(offset > 0)):
                x = a + (i-offset) * dx
                x0, x1 = max(a, x), min(c, x+dx)
                shade = round(rng.normal()*noise)
                base = tuple(v+shade for v in color)
                self.rect(x0, y, x1, y+dy, base)
                self.line([(x0, y), (x0, y+dy), (x1, y+dy)], tuple(v+20 for v in base), .011)
                self.line([(x0, y), (x1, y), (x1, y+dy)], tuple(v-41 for v in base), .012)

    def save(self, output, level, shade=None):
        # Frequency bands for aggregate grain, porosity and long-term stains.
        w, h = self.image.size
        grain = _noise(self.np, (w, h), w, h)*level
        grain += _noise(self.np, (w, h), w//3, h//3)*(level*.47)
        grain += _noise(self.np, (w, h), w//24, h//14)*(level*.24)
        grain += _noise(self.np, (w, h), w//125, h//96)*3
        painted = np.array(self.image, np.float32)
        painted += grain[:, :, None]
        if shade is not None:
            painted *= np.asarray(shade.filter(ImageFilter.GaussianBlur(4)), np.float32)[:, :, None] / 255
        Image.fromarray(painted.clip(0,255).astype(np.uint8)).save(output, quality=94, subsampling=0)

    def turf(self, lo, hi, density):
        rng = self.np
        # Variations in water / shade across the verge.
        w, h = self.image.size
        grass = _noise(rng, (w, h), w//51, h//34) * 5
        grass += _noise(rng, (w, h), w//20, h//12) * 7
        grass += _noise(rng, (w, h), w//4, h//3) * 8
        base = (grass[:, :, None] + np.array([110, 140, 76], dtype=np.float32))
        field = Image.fromarray(base.clip(0,255).astype(np.uint8))
        top, bottom = self.point(0, hi)[1], self.point(0, lo)[1]
        self.image.paste(field.crop((0, top, w, bottom)), (0, top))
        colors = ['#739554', '#aab867', '#999b45', '#6e8746', '#5c7739', '#718946', '#52713c']
        for index, (x, y, bend, length) in enumerate(rng.uniform(
                [0, top, -3, 1], [w, bottom, 3, 6], size=(density, 4))):
            self.draw.line((x, y, x+bend, y-length), fill=colors[index % len(colors)])

    def shadow(self, mask, x, y, rx, ry, value):
        mask.ellipse((self.point(x-rx, y+ry), self.point(x+rx, y-ry)), fill=value)


def _asphalt(output):
    s = Pavement(-ROAD_HALF, ROAD_HALF, '#475059', 477)
    white = '#ede9dc'
    rng = s.np
    # Slightly lighter worn wheel paths, mostly continuous but with visible repairs.
    for side in (-1, 1):
        for centre in (.96, 2.36):
            for i in range(201):
                y = side * (centre + rng.normal()*.145)
                x = rng.uniform(-27, 26)
                s.line([(x, y), (x+rng.uniform(.4, 7.2), y+rng.normal()*.03)],
                       '#545961' if i % 2 else '#40474f', .01)
        for x in (-20, -9, 10, 21):
            # Tapered direction arrows are outside the pedestrian crossing.
            z = side * x
            pts = ((.98, -.078), (-.28, -.078), (-.11, -.39), (-1.24, 0),
                   (-.11, .39), (-.28, .078), (.98, .078))
            s.draw.polygon([s.point(z+side*u, side*1.73+v) for u, v in pts], fill=white)
        y = side*3.18
        s.rect(-27, y-.044, 27, y+.044, white)
        for x in range(-24, 25, 6):
            # Storm grates in cast iron frames at the gutter.
            yp = side*3.36
            s.rect(x-.34, yp-.125, x+.34, yp+.125, '#20272c')
            s.rect(x-.31, yp-.102, x+.31, yp+.102, '#716f69')
            for dx in range(-28, 30, 5):
                s.rect(x+dx*.01, yp-.077, x+dx*.01+.024, yp+.077, '#20272a')
        for x in (-16.5, 6.4):
            centre = (x*side, side*2.92)
            for r, col in ((.286,'#35383b'),(.257,'#797473'),(.239,'#383c40'),(.21,'#5e5f5f')):
                s.draw.ellipse((s.point(centre[0]-r, centre[1]+r),s.point(centre[0]+r, centre[1]-r)),fill=col)
            for i in range(10):
                a = i*pi/5
                s.line([(centre[0]+r*cos(a), centre[1]+r*sin(a)) for r in (.07,.185)],'#31373c',.025)
    # Eastbound traffic travels along the south lane. The stop bars face the crossing.
    for x in (-2.02, 2.02):
        side = 1 if x>0 else -1
        s.rect(x-.11, min(.18*side, 3.18*side), x+.11, max(.18*side, 3.18*side), white)
    for x in range(-24, 25, 4):
        if x:
            s.rect(x-.9, -.054, x+.9, .054, '#f4b955')
    for i in range(8):
        y = -3+i*.8
        s.rect(-1.15, y-.21, 1.15, y+.21, white)
    for x, y in rng.uniform([-26, -3.1], [25, 3.1], (33,2)):
        points = [(x,y)]
        for _ in range(13):
            x += rng.uniform(.01,.11)
            y += rng.normal()*.061
            points.append((x,y))
        s.line(points,'#353a40',.01)
    s.save(output, 13)


def _sidewalk(output, side):
    s = Pavement(ROAD_HALF, 8, '#b9b8af', 468+side)
    s.turf(6.47, 8, 46000)
    s.stones(-27, 3.5, 27, 3.71, (203,202,190), 54, 1)
    s.stones(-27, 3.71, 27, 4.03, (102,111,117), 90, 1)
    s.stones(-27, 4.03, 27, 6.25, (191,188,177), 90, 7, stagger=True)
    s.stones(-27, 6.25, 27, 6.5, (117,124,126), 90, 1)
    s.rect(-27, 6.48, 27, 6.52, '#e2dacc')
    # Tactile ceramic paving. The warning dots line up with the actual crosswalk.
    s.stones(-27, 4.35, 27, 4.67, (211,168,93), 180, 1, noise=3)
    for x in np.arange(-27, 26.99, .30):
        if abs(x+.15) > .3:
            for j in range(4):
                y = 4.409 + .067*j
                s.line([(x+.025, y), (x+.265, y)], '#9b7942', .031)
                s.line([(x+.025, y+.01), (x+.265, y+.01)], '#ffda86', .012)
    for i in range(-4, 4):
        x = i*.3
        for j in range(1 + 3*int(i in (-1,0))):
            y = 3.51+j*.30
            s.rect(x+.01,y+.01,x+.29,y+.29,'#d9ae5a')
            for a in range(4):
                for b in range(4):
                    p, q = x+.045+a*.07, y+.045+b*.07
                    s.rect(p-.015, q-.015, p+.015, q+.015, '#886840')
                    s.rect(p-.015, q, p+.015, q+.015, '#ffe39c')
    shade = Image.new('L', s.image.size, 255)
    pen = ImageDraw.Draw(shade)
    for x in LOTS:
        store = side==1 and x==18
        if store:
            s.stones(x-4,6.5,x+4,8,(160,159,145),10,3)
            for j in range(-2,3):
                s.rect(x+j*.78-.29,6.65,x+j*.78+.29,6.89,'#c3bb96')
        else:
            # The driveway is west of the parcel station on both sides of the avenue.
            s.stones(x-3.73,6.5,x-.07,8,(152,148,137),11,6,stagger=True)
            s.stones(x+.72,6.5,x+2.96,8,(207,199,178),4,3)
            s.shadow(pen,x+1.28,7.64,.52,.24,150)
            s.shadow(pen,x+1.26,7.64,.28,.15,66)
        if side<0:
            # Main roof shadow, projected along the district sun.
            pen.polygon([s.point(x+u,v) for u,v in
                         ((-4,8),(-3.34,6.72),(4.86,6.72),(4.86,8))],fill=171)
            s.shadow(pen,x+1.28,7.64,.52,.24,112)
        elif store:
            pen.rectangle((s.point(x-3.65,8),s.point(x+4.18,7.39)),fill=167)
        pen.rectangle((s.point(x-4.08,8),s.point(x+4.08,7.86)),fill=113)
        pen.rectangle((s.point(x-4,8),s.point(x+4,7.99)),fill=74)
    for x,y in TREES:
        if side*y<0:
            continue
        # Broken shade from the crowns, with tight occlusion at the trunk.
        for dx,dy,r in s.np.normal(size=(70,3)):
            s.shadow(pen, x+.47+dx*.72, 7+side*.62+dy*.55, .26+abs(r)*.12,.24+abs(r)*.1,157)
        s.shadow(pen,x,7,.40,.34,148)
        s.shadow(pen,x,7,.21,.19,58)
        for i in range(80):
            px,py = x+s.np.normal()*.92, 7+s.np.normal()*.64
            s.line([(px,py),(px+s.np.uniform(-.06,.06),py+.04)],
                   ('#bc7d38','#e6ae55','#c09646','#795b2d')[i%4],.028)
    if side<0:
        for x in (-22,22):
            s.shadow(pen,x+.1,6.95,1.17,.39,151)
    s.save(output, 6, shade)


def _lawn(output):
    s = Pavement(8, 22, '#73904e', 490, width=2048)
    s.turf(8, 22, 135000)
    shade = Image.new('L', s.image.size, 255)
    pen = ImageDraw.Draw(shade)
    for x in LOTS:
        pen.rectangle((s.point(x-3.33,14.76),s.point(x+4.85,8)),fill=183)
        pen.rectangle((s.point(x-4.21,14.27),s.point(x+4.21,8)),fill=169)
        pen.rectangle((s.point(x-4.07,14.13),s.point(x+4.07,8)),fill=108)
    pen.rectangle((s.point(-27,22),s.point(27,18.5)),fill=151)
    s.save(output, 9, shade)


def paving(kit, link, out):
    def band(name, texture, spans):
        mesh = kit.Mesh()
        for south, north, z, flip in spans:
            uv = (0,.996,1,.004) if flip else (0,.004,1,.996)
            if name.startswith('sidewalk'):
                # Carry door paving into recessed ground-floor reveals.
                for x in LOTS:
                    a,b = ((-8.32,-8) if flip else (8,8.32))
                    v0,v1 = (.072,.026) if flip else (.026,.072)
                    mesh.quad([(x-4,a,.012),(x+4,a,.012),(x+4,b,.012),(x-4,b,.012)],
                              ((x+23)/54,v0,(x+31)/54,v1))
            mesh.quad([(-27,south,z),(27,south,z),(27,north,z),(-27,north,z)],uv)
            # Match distant paving to each street edge outside the playable grid.
            if name!='verge':
                for x,x0,x1 in ((-42,.023,.30),(27,.70,.977)):
                    mesh.quad([(x,south,z),(x+15,south,z),(x+15,north,z),(x,north,z)],
                              (x0,uv[1],x1,uv[3]))
        mesh.emit(link,out,name,texture,rough=.94)

    _asphalt(out/'street_asphalt.jpg')
    band('asphalt','street_asphalt.jpg',[(-3.5,3.5,.009,False)])
    for side,name in ((1,'north'),(-1,'south')):
        tex = 'street_'+name+'.jpg'
        _sidewalk(out/tex, side)
        a,b = sorted((side*3.5,side*8))
        band('sidewalk_'+name,tex,[(a,b,.009,side<0)])
    _lawn(out/'street_lawn.jpg')
    band('verge','street_lawn.jpg',[(-22,-8,.009,True),(8,22,.009,False)])
