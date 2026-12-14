"""Second floor. Six double-sided department islands and a recessed perimeter.

The original 15 collisions, scanner proxies, floor height, lift opening and guest
paths stay in their original links. Accessories are clipped to the footprints
of the counters. The canopy only exists in the independent display-head mask.
"""
from math import cos, pi, sin, tau
import random

from PIL import Image

from .upper_surfaces import Atlas, ceiling, flooring


ISLANDS = tuple((x, y) for y in (3, -3) for x in (-7, 0, 7))
METAL = {'brass', 'steel', 'silver'}
LEAVES = ('pine', 'olive', 'green', 'sage', 'mint')
SPINES = ('berry', 'ice', 'pine', 'denim', 'chalk', 'peach', 'olive', 'honey', 'latte')


class Hall:
    def __init__(self, kit, uv):
        self.uv = uv
        self.mesh, self.metal, self.light, self.prints = (kit.Mesh() for _ in range(4))
        self.rng = random.Random(272)

    def batch(self, key):
        if key == 'lamp':
            return self.light, (0, 0, 1, 1)
        if key.startswith('header') or key in ('menu', 'banner', 'cup', 'lift', 'screen', 'poster'):
            return self.prints, self.uv[key]
        return (self.metal if key in METAL else self.mesh), self.uv[key]

    def block(self, key, x, y, z, w, d, h, yaw=0):
        m, uv = self.batch(key)
        m.box((x, y, z), (w, d, h), uv, yaw)

    def card(self, key, x, y, z, w, h, angle=0):
        """A print in a vertical plane, read looking along +y at angle zero."""
        dx, dy = cos(angle)*w/2, sin(angle)*w/2
        m, uv = self.batch(key)
        m.quad([(x-dx, y-dy, z-h/2), (x+dx, y+dy, z-h/2),
                (x+dx, y+dy, z+h/2), (x-dx, y-dy, z+h/2)], uv)

    def radius(self, key, x, y, z, w, d, h, r, steps=3, top=None):
        """Horizontal solid with a radiused footprint, for trim and work surfaces."""
        m, uv = self.batch(key)
        a, b = w/2-r, d/2-r
        rim = []
        for i, (u, v) in enumerate(((a, b), (-a, b), (-a, -b), (a, -b))):
            for j in range(steps+1):
                theta = (i+j/steps) * pi/2
                rim.append((x+u+r*cos(theta), y+v+r*sin(theta)))
        def sample(p, coords):
            l, t, right, bottom = coords
            return (l+(right-l)*(.5+(p[0]-x)/w), bottom-(bottom-t)*(.5+(p[1]-y)/d))
        lo, hi = z-h/2, z+h/2
        top_uv = self.uv[top] if top else uv
        for i, p in enumerate(rim):
            q = rim[i-1]
            m.quad([(*q, lo), (*p, lo), (*p, hi), (*q, hi)], uv)
            m.tri([(x, y, hi), (*q, hi), (*p, hi)], [sample(v, top_uv) for v in ((x, y), q, p)])
            m.tri([(x, y, lo), (*p, lo), (*q, lo)], [sample(v, uv) for v in ((x, y), p, q)])

    def lathe(self, key, x, y, z, profile, n=12, stretch=(1., 1.)):
        """Turn a (radius, elevation) path around the vertical axis."""
        m, uv = self.batch(key)
        # A single broad albedo swatch avoids stripes along short profile segments.
        u, v, s, t = uv
        uv = (u, .52*v+.48*t, s, .48*v+.52*t)
        ring = [(stretch[0]*cos(i*tau/n), stretch[1]*sin(i*tau/n)) for i in range(n)]
        lower = None
        for radius, up in profile:
            line = [(x+radius*a, y+radius*b, z+up) for a, b in ring]
            if lower is not None:
                for i in range(n):
                    if not radius:
                        m.tri((lower[i-1], lower[i], (x, y, z+up)), uv)
                    elif not last_radius:
                        m.tri((lower[i], line[i], line[i-1]), uv)
                    else:
                        m.quad((lower[i-1], lower[i], line[i], line[i-1]), uv)
            last_radius, lower = radius, line

    def drum(self, key, x, y, base, r, height, n=12):
        self.lathe(key, x, y, base, [(0, 0), (r, 0), (r, height), (0, height)], n)

    def ball(self, key, x, y, z, r, stretch=(1., 1., 1.), n=10):
        profile = [(0, -r*stretch[2])]
        for theta in (-1.08, -.56, 0, .56, 1.08):
            profile.append((r*cos(theta), r*sin(theta)*stretch[2]))
        self.lathe(key, x, y, z, profile+[(0, r*stretch[2])], n, stretch[:2])

    def pot(self, x, y, z, size=1, color='white'):
        scale = size
        self.lathe(color, x, y, z, [(0, 0), (.103*scale, 0), (.15*scale, .213*scale),
                                   (.15*scale, .24*scale), (.137*scale, .24*scale),
                                   (.13*scale, .215*scale)], 14)
        self.drum('soil', x, y, z+.208*scale, .134*scale, .01*scale)
        # Radially arranged folded leaves. The reverse side has its own colour.
        for i in range(20):
            angle = i*2.399
            dx, dy = cos(angle), sin(angle)
            height = .18+.020*i
            spread = self.rng.uniform(.17, .25) * (1-i*.022)
            def point(reach, side, dz):
                return (x+scale*(spread*reach*dx-side*dy), y+scale*(spread*reach*dy+side*dx),
                        z+scale*(.214+dz*height))
            a, b = point(.08, 0, 0), point(.57, 0, .86)
            p, q = point(.50, -.037, .64), point(.5, .037, .64)
            tip = point(1., 0, 1.0 if i>8 else .72)
            for j, face in enumerate(((a, p, b), (b, p, tip), (a, b, q), (b, tip, q))):
                self.mesh.tri(face, self.uv[LEAVES[(i+j//2) % 5]])
                self.mesh.tri(face[::-1], self.uv[LEAVES[(i+2) % 5]])

    def garden(self, mid, span, xy, panel, yaw):
        """Living wall modules recessed behind the original wall face."""
        panel('ribs', mid, .106, 1.866, span-.12, .038, 2.068)
        panel('brass', mid, .041, .887, span-.17, .062, .098)
        for i in range(22):
            u = mid+(i-10.5)*(span-.41)/21
            height = self.rng.uniform(1.18, 1.87)
            for j in range(12):
                h = 2.806 - j*height/11
                v = .046+.014*cos(i*.71+j*.82)
                sign = (-1)**j
                length = self.rng.uniform(.088, .15)
                root = (*xy(u, v+.022), h)
                tip = (*xy(u+length*sign, v-.019), h-.195)
                left = (*xy(u-.027*sign, v+.006), h-.141)
                right = (*xy(u+.149*sign, v-.005), h-.068)
                centre = (*xy(u+.061*sign, v-.024), h-.104)
                for k, (start, end) in enumerate(((root, left), (left, tip), (tip, right), (right, root))):
                    face = (start, end, centre)
                    key = ('green', 'pine', 'sage', 'olive', 'pine')[(i*13+j*2+k//2)%5]
                    self.mesh.tri(face if sign > 0 else face[::-1], self.uv[key])
        self.card('poster', *xy(mid, .003), 1.91, .716, .716, yaw)

    def walls(self):
        # Local y is measured from the room-facing plane back INTO the 22 cm wall.
        # Six-metre stretches are broken into recessed panels and brass mullions.
        for x, y, yaw, width, bays in ((0, 9.89, 0, 23.78, 9),
                                      (-11.89, 0, pi/2, 19.78, 8),
                                      (11.89, 0, -pi/2, 19.78, 8),
                                      (-7, -9.89, pi, 10, 4),
                                      (7, -9.89, pi, 10, 4)):
            def xy(u, v):
                return x+u*cos(yaw)-v*sin(yaw), y+u*sin(yaw)+v*cos(yaw)
            def panel(key, u, v, h, a, b, c):
                self.block(key, *xy(u, v), h, a, b, c, yaw)
            panel('stone', 0, .173, 1.5, width, .094, 3)
            panel('ink', 0, .071, .086, width, .14, .172)
            panel('brass', 0, .073, .175, width, .14, .021)
            panel('green', 0, .084, 2.963, width, .163, .08)
            panel('oak', 0, .12, 3.24, width, .147, .48)
            panel('lamp', 0, .037, 3.02, width, .02, .04)
            span = width/bays
            for k in range(bays):
                mid = -width/2 + (k+.5)*span
                panel('ribs', mid, .067, .47, span-.01, .105, .56)
                panel('ash', mid, .06, .789, span-.01, .115, .076)
                panel('lamp', mid, .035, .734, span-.065, .06, .022)
                if not yaw and abs(mid) < 3:
                    continue
                for u in (mid-span*.5+.035, mid+span*.5-.035):
                    panel('brass', u, .06, 1.87, .028, .11, 2.092)
                if (not yaw and k in (2, 6)) or (abs(yaw) == pi/2 and k in (0, 5)):
                    self.garden(mid, span, xy, panel, yaw)
                elif k % 3 == 1:
                    panel('oak', mid, .095, 1.87, span-.12, .064, 2.075)
                    panel('green', mid, .047, 1.87, 1.21, .066, 1.80)
                    self.card(f'art{(k+int(x>0))%2}', *xy(mid, .011), 1.87, 1.14, 1.73, yaw)
                else:
                    panel('linen', mid, .10, 1.87, span-.115, .068, 2.08)
                    for j in range(7):
                        u = mid+(j-3)*(.106*span)
                        panel('ash' if j%2 else 'oak', u, .047, 1.88, .061, .089, 2.072)
                    panel('ink', mid, .032, 2.67, span*.88, .052, .116)
                    panel('lamp', mid, .028, 2.604, span*.87, .05, .028)
                # Clerestory lighting above the sound-absorbing wall panels.
                panel('steel', mid, .025, 3.266, span-.06, .018, .354)
                panel('lamp', mid, .012, 3.264, span-.115, .015, .211)
            if not yaw:
                panel('brass', 0, .060, 1.858, span*3-.05, .09, 2.095)
                self.card('banner', *xy(0, .01), 1.858, span*3-.12, 2.03, yaw)

    def lift(self):
        b = self.block
        # Brushed-steel finish and call panel entirely within the two lift walls.
        b('ink', 9, -8.948, 1.50, 3, .054, 3)
        b('oak', 10.476, -7.80, 1.5, .068, 2.40, 3)
        for side in (-1, 1):
            b('steel', 9+side*.444, -8.899, 1.22, .875, .07, 2.43)
            b('steel', 9+side*1.201, -8.903, 1.50, .554, .09, 3)
            b('brass', 9+side*.903, -8.881, 1.25, .036, .082, 2.50)
            b('lamp', 9+side*1.424, -8.85, 1.5, .028, .022, 2.74)
        b('lamp', 9, -8.877, 2.503, 1.74, .09, .027)
        self.card('lift', 9, -8.912, 2.736, .40, .40, pi)
        b('coal', 7.838, -8.847, 1.28, .206, .034, .47)
        b('lamp', 7.838, -8.829, 1.205, .093, .008, .077)
        for z in (.155, 2.808):
            b('brass', 10.427, -7.80, z, .036, 2.39, .055)
        self.card('lift', 10.403, -7.80, 1.69, 1.16, 1.16, -pi/2)
        b('ink', 10.427, -7.80, 1.69, .034, 1.25, 1.25)

    def counter(self, i, x, y):
        b, r = self.block, self.radius
        r('ink', x, y, .11, 3.34, 1.04, .22, .09)
        r('brass', x, y, .22, 3.39, 1.09, .052, .086)
        if i==5:
            # Café panelling below the worktop. Avoid shelves behind the espresso bar.
            b('ribs', x, y, .76, 3.30, 1.04, 1.04)
            for sign in (-1, 1):
                self.card('cup', x, y+sign*.526, .753, .716, .72, pi if sign==1 else 0)
                for n in (-1, 1):
                    b('brass', x+n*.73, y+sign*.523, .755, .028, .025, .96)
        else:
            b('walnut', x, y, .72, 3.27, .088, 1.08)
            for yy in (-.48, .48):
                for dx in (-.556, .556):
                    b('oak', x+dx, y+yy/2, .758, .039, .455, 1.01)
            for z in (.273, .764):
                b('ash', x, y, z, 3.28, 1.066, .064)
                for sign in (-1, 1):
                    for dx in (-1.086, 0, 1.086):
                        self.card('tag'+str(i), x+dx, y+sign*.538, z, .233, .060, pi if sign==1 else 0)
            for z in (.724, 1.236):
                for sign in (-1, 1):
                    b('lamp', x, y+sign*.483, z, 3.23, .044, .012)
            self.cubbies(i, x, y)
        for sign in (-1, 1):
            b('oak', x+sign*1.651, y, .753, .094, 1.07, 1.025)
            key = ('poster', 'screen', 'art0', 'poster', 'poster', 'art1')[i]
            self.card(key, x+sign*1.699, y, .827, .58, .67, sign*pi/2)
            self.card(f'header{i}', x+sign*1.699, y, .365, .712, .158, sign*pi/2)
        r('walnut', x, y, 1.269, 3.40, 1.1, .054, .079)
        r('brass', x, y, 1.315, 3.4, 1.1, .042, .071)
        r('stone', x, y, 1.358, 3.4, 1.1, .046, .074, top=f'top{i}')
        self.header(i, x, y)
        self.display(i, x, y, 1.381)

    def header(self, i, x, y):
        # Twin-sided light box on short brass uprights. Lamps sit over the products.
        b, turn = self.block, self.lathe
        for dx in (-1.573, 1.573):
            self.drum('brass', x+dx, y, 1.381, .036, .857)
            self.drum('ink', x+dx, y, 1.381, .079, .057)
        self.radius('ink', x, y, 2.34, 3.36, .214, .584, .081)
        for zz in (2.048, 2.636):
            self.radius('brass', x, y, zz, 3.34, .222, .026, .087)
        for sign in (-1, 1):
            self.card(f'header{i}', x, y+sign*.112, 2.34, 2.79, .523, pi if sign==1 else 0)
            for dx in (-1.469, 1.469):
                b('lamp', x+dx, y+sign*.109, 2.34, .026, .021, .39)
        for dx in (-1.053, 0., 1.053):
            self.drum('ink', x+dx, y, 1.957, .015, .089, 8)
            turn('brass', x+dx, y, 1.873, [(.135, 0), (.060, .077), (.041, .099), (0, .099)])
            self.drum('lamp', x+dx, y, 1.864, .130, .018)

    def book(self, x, y, z, w, h, color, sign):
        self.block(color, x, y, z+h/2, w, .256, h)
        self.block('chalk', x, y, z+h-.001, w-.009, .235, .004)
        self.block('brass', x, y+sign*.128, z+.072, w*.9, .006, .012)
        self.block('white', x, y+sign*.129, z+h*.81, w*.7, .004, .032)

    def cubbies(self, i, x, y):
        b, rng = self.block, self.rng
        for side in (-1, 1):
            for row, z in enumerate((.305, .796)):
                for col in (-1, 0, 1):
                    xx, yy = x+1.087*col, y+side*.294
                    if i == 3:
                        for n in range(15):
                            self.book(xx+(n-7)*.065, yy, z, .061, rng.uniform(.23, .363),
                                      rng.choice(SPINES), side)
                    elif i == 2 and row == 1:
                        for n in (-1, 0, 1):
                            self.basketball(xx+n*.318, yy, z, .136, ('peach', 'chalk', 'mint')[n])
                    elif i == 0 and row == 1:
                        for n in (-1, 0, 1):
                            self.vase(xx+n*.314, yy, z, ('sage', 'white', 'ice')[n])
                    else:
                        for n in range(4):
                            h = (.33 if row else .35) - .028*(col % 2)
                            u = xx+(n-1.5)*.248
                            b(('chalk', 'ice', f'd{i}', 'chalk')[(n+col+row)%4], u, yy, z+h/2, .237, .354, h)
                            self.card(f'pack{i}', u, yy+side*.179, z+h*.62, .221, .156, pi if side==1 else 0)
                            b('walnut' if i%2 else 'green', u, yy+side*.179, z+.04, .232, .004, .019)

    def vase(self, x, y, z, key):
        self.lathe(key, x, y, z, [(.072, 0), (.105, .045), (.117, .153), (.099, .218),
                                   (.052, .257), (.05, .311), (.044, .316), (.039, .293)])
        self.drum('brass', x, y, z+.264, .052, .013)
        self.drum('ink2', x, y, z+.293, .041, .008)

    def cup(self, x, y, z, key, coffee=False):
        self.lathe(key, x, y, z, [(.076, 0), (.090, .025), (.097, .157), (.088, .162),
                                   (.084, .152), (.079, .025), (0, .023)])
        if coffee:
            self.drum('walnut', x, y, z+.137, .085, .006)
            self.lathe('latte', x, y, z+.144, [(.077, 0), (.068, .0006)])
        for up in (.031, .125):
            self.block(key, x+.109, y, z+up, .068, .029, .026)
        self.block(key, x+.143, y, z+.077, .025, .029, .110)

    def basketball(self, x, y, z, r, key):
        # Three longitudinal channels sit just proud of the ball at the facets.
        self.ball(key, x, y, z+r, r, n=16)
        self.drum('coal', x, y, z+r-.004, r*1.012, .008, 16)
        for theta in (0, pi/2):
            rim = [(cos(theta)*r*1.016*cos(a*tau/12), sin(theta)*r*1.016*cos(a*tau/12),
                    z+r+r*1.016*sin(a*tau/12)) for a in range(12)]
            def edge(j, delta):
                u, v, h = rim[j]
                return x+u-sin(theta)*delta, y+v+cos(theta)*delta, h
            for j in range(12):
                self.mesh.quad((edge(j-1, -.005), edge(j-1, .005), edge(j, .005), edge(j, -.005)),
                               self.uv['coal'])

    def speaker(self, x, y, z):
        self.block('oak', x, y, z+.185, .268, .236, .37)
        self.block('coal', x, y-.121, z+.185, .253, .019, .353)
        for up, size in ((.261, .116), (.119, .195)):
            self.card('speaker', x, y-.132, z+up, size, size)

    def laptop(self, x, y, z, color):
        b = self.block
        self.radius(color, x, y, z+.025, .526, .336, .045, .022)
        b('coal', x, y+.15, z+.204, .53, .030, .328)
        self.card('screen', x, y+.133, z+.205, .501, .289)
        b('steel', x, y+.169, z+.208, .505, .018, .304)
        for row in range(4):
            for n in range(12):
                b('coal', x+(n-5.5)*.035, y+.102-row*.036, z+.049, .029, .030, .006)
        b('silver', x, y-.095, z+.049, .14, .087, .006)

    def bear(self, x, y, base, fur, bib):
        # A seated soft toy, built independently of the pedestrian meshes.
        sphere = self.ball
        sphere(fur, x, y, base+.151, .134, (1, .83, 1.12), 16)
        sphere('chalk', x, y-.071, base+.147, .084, (1, .61, 1.15))
        sphere(fur, x, y, base+.347, .154, (1, .87, .84), 18)
        for side in (-1, 1):
            sphere(fur, x+side*.122, y, base+.44, .055, (1, .67, 1), 8)
            sphere('peach', x+side*.122, y-.026, base+.441, .032, (1, .51, 1), 8)
            sphere('coal', x+side*.059, y-.126, base+.366, .016, n=10)
            sphere('white', x+side*.059-.004, y-.139, base+.372, .005, n=6)
            sphere(fur, x+side*.139, y-.013, base+.154, .062, (1., 1., 1.35), 8)
            sphere(fur, x+side*.086, y-.093, base+.067, .066, (1.08, 1.12, 1.), 8)
        sphere('chalk', x, y-.109, base+.313, .077, (1., .68, .65))
        sphere('soil', x, y-.159, base+.33, .023, (1., .68, .76), 8)
        self.drum(bib, x, y, base+.223, .131, .041)
        sphere(bib, x-.066, y-.117, base+.225, .04, (1., .44, 1.2), 8)

    def rings(self, x, y, z):
        self.drum('ash', x, y, z, .135, .04)
        for n, color in enumerate(('denim', 'mint', 'honey', 'peach', 'berry')):
            radius = .139-n*.016
            self.lathe(color, x, y, z+.04+n*.056, [(.9*radius, 0), (radius, .011),
                       (radius, .045), (.9*radius, .056), (0, .056)])
        self.ball('white', x, y, z+.359, .05)

    def espresso(self, x, y, z):
        b = self.block
        r = self.radius
        r('coal', x, y, z+.036, 1.026, .521, .07, .047)
        b('steel', x, y+.134, z+.203, 1.006, .198, .327)
        for dx in (-.467, .467):
            b('green', x+dx, y, z+.189, .085, .388, .298)
        for j in range(21):
            b('silver', x+(j-10)*.04, y-.116, z+.073, .024, .217, .012)
        r('green', x, y, z+.356, 1.08, .50, .164, .055)
        r('brass', x, y, z+.439, 1.09, .51, .023, .055)
        for dx in (-.265, .055):
            self.drum('steel', x+dx, y-.133, z+.214, .079, .063)
            self.drum('coal', x+dx, y-.133, z+.192, .032, .027)
            b('walnut', x+dx+.101, y-.133, z+.242, .196, .044, .044)
            self.drum('chalk', x+dx, y-.133, z+.081, .061, .09)
            for n in (-1, 0, 1):
                b('lamp', x+dx+n*.063, y-.254, z+.366, .030, .014, .03)
        b('steel', x+.367, y-.161, z+.21, .026, .026, .16)
        self.card('cup', x+.347, y-.254, z+.355, .137, .136)

    def display(self, i, x, y, z):
        b, rng = self.block, self.rng
        if i == 0:
            for j, color in enumerate(('chalk', 'ice', 'peach', 'mint', 'rose', 'ink2')):
                xx = x+(j-2.5)*.473
                self.vase(xx, y+.23, z, color)
                self.cup(xx, y-.327, z, color)
            for side in (-1, 1):
                self.pot(x+side*1.39, y+.352, z, .72, 'sage')
        elif i == 1:
            for n in (-1, 0, 1):
                self.laptop(x+n*.836, y-.29, z, 'silver')
            for dx in (-1.349, 1.349, -.415, .415):
                self.speaker(x+dx, y+.164, z)
        elif i == 2:
            for j, color in enumerate(('peach', 'mint', 'honey', 'peach', 'white', 'peach')):
                xx = x+(j-2.5)*.47
                self.basketball(xx, y-.247, z, .179, color)
                for dx in (-.096, .096):
                    key = 'denim' if dx<0 else 'olive'
                    self.drum(key, xx+dx, y+.24, z, .071, .213, 10)
                    self.drum('silver', xx+dx, y+.24, z+.201, .070, .022, 10)
                    self.drum('ink', xx+dx, y+.24, z+.222, .047, .036, 10)
        elif i == 3:
            for dx in (-.89, 0, .89):
                for j in range(10):
                    self.book(x+dx+(j-4.5)*.074, y+.219, z, .072, rng.uniform(.246, .345),
                              rng.choice(SPINES), 1)
                for j in range(6):
                    b(rng.choice(SPINES), x+dx, y-.237, z+.026+j*.052, .348, .276, .052)
                    b('white', x+dx, y-.371, z+.026+j*.052, .327, .02, .038)
                self.card('pack3', x+dx, y-.385, z+.18, .253, .156)
            for side in (-1, 1):
                self.pot(x+side*1.39, y-.274, z, .78)
        elif i == 4:
            for n, fur in enumerate(('latte', 'ice', 'rose', 'latte')):
                self.bear(x+(n-1.5)*.708, y-.283, z, fur, ('mint', 'denim', 'berry', 'honey')[n])
            for n in range(6):
                self.rings(x+(n-2.5)*.472, y+.255, z)
        elif i == 5:
            self.espresso(x-.355, y-.043, z)
            b('ink', x+.658, y+.134, z+.244, .532, .038, .488)
            self.card('menu', x+.658, y+.111, z+.244, .502, .47)
            for j in range(3):
                self.cup(x+.301+.29*j, y-.26, z, 'white', coffee=True)
            self.pot(x-1.29, y-.284, z, .741, 'chalk')
            self.pot(x+1.252, y+.316, z, .736, 'chalk')
            for up in range(3):
                self.drum('chalk', x-1.231, y+.243, z+up*.056, .152, .051)

    def cafe_table(self):
        # The single stock table has a 1.5 by 1.2 m top, with its upper side at .78.
        self.radius('walnut', 9, -5.5, .694, 1.46, 1.16, .068, .10)
        self.radius('brass', 9, -5.5, .731, 1.50, 1.20, .020, .102)
        self.radius('ash', 9, -5.5, .759, 1.50, 1.20, .042, .102)
        self.lathe('ink', 9, -5.5, 0, [(.34, 0), (.34, .046), (.108, .082), (.092, .61), (.266, .66)], 18)
        self.pot(9, -5.5, .78, .76)
        for side in (-1, 1):
            x, y = 9+side*.404, -5.50+side*.212
            self.drum('white', x, y, .78, .164, .016, 20)
            self.cup(x, y, .796, 'ice', coffee=True)


def check_layout(link):
    # A mismatched future district must not silently receive the present baked AO.
    for name, expected in zip(('homeware', 'electronics', 'sports', 'books', 'toys', 'cafe'), ISLANDS):
        body = link.find(f"collision[@name='{name}_cabinet__body__{name}_cabinet_collision']")
        if (body is None or tuple(map(float, body.findtext('pose').split())) != (*expected, .65, 0, 0, 0)
                or tuple(map(float, body.findtext('geometry/box/size').split())) != (3.4, 1.1, 1.3)):
            raise ValueError(f'Unexpected 2F floor plan for {name}')


def upgrade(root, out, kit):
    link = root.find(".//link[@name='fixtures']")
    check_layout(link)
    out.mkdir(exist_ok=True, parents=True)
    kit.hide(link, lambda name: True)
    kit.hide(root.find(".//link[@name='floor']"), lambda name: True)
    flooring(out, ISLANDS)
    ceiling(out)
    atlas = Atlas(out)

    deck = kit.Mesh()
    deck.quad([(-12, -10, .005), (12, -10, .005), (12, 10, .005), (-12, 10, .005)])
    deck.emit(link, out, 'living_floor', 'living_floor.jpg', rough=.47)

    canopy = kit.Mesh()
    for x in range(-12, 12, 3):
        for y in range(-10, 10, 4):
            # Recess the acoustic panel by 9 cm to form a slight coffer shadow.
            rim = [(x, y+4), (x+3, y+4), (x+3, y), (x, y)]
            inset = [(x+.10, y+3.90), (x+2.90, y+3.90), (x+2.90, y+.10), (x+.10, y+.10)]
            canopy.quad([(*p, 3.567) for p in inset])
            for j in range(4):
                canopy.quad([(*rim[j-1], 3.48), (*rim[j], 3.48), (*inset[j], 3.567), (*inset[j-1], 3.567)],
                            (.30, .03, .39, .08))
    canopy.emit(link, out, 'living_canopy', 'living_ceiling.png', flags=8,
                 emission='living_ceiling_light.png', rough=.85)

    hall = Hall(kit, atlas.uv)
    hall.block('ink2', 0, 0, -.10, 25, 21, .193)
    hall.walls()
    hall.lift()
    hall.cafe_table()
    for i, (x, y) in enumerate(ISLANDS):
        hall.counter(i, x, y)
    hall.mesh.emit(link, out, 'living_joinery', 'living_goods.png', rough=.64)
    hall.metal.emit(link, out, 'living_fittings', 'living_goods.png', rough=.32, metal=.46)
    hall.prints.emit(link, out, 'living_signage', 'living_goods.png', emission='living_goods.png', rough=.65)
    Image.new('RGB', (8, 8), '#ffedc1').save(out/'living_led.png')
    hall.light.emit(link, out, 'living_lights', 'living_led.png', emission='living_led.png')
