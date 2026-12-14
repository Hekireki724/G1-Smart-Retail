"""Baked materials for the second-floor shop. All dimensions are in metres."""
from functools import lru_cache
from math import pi, sin
from pathlib import Path
import random

import numpy as np
from PIL import Image, ImageDraw, ImageFont, ImageFilter

FONT = Path(__file__).resolve().parents[1] / 'scene_art_assets' / 'MarketLabels.ttf'
# Indexed in aisle order, starting on the north-west island.
RANGES = (
    ('生活家居', 'HOME  GOODS', '#267661', 'CERAMICS', '36.00'),
    ('数码电器', 'ELECTRONICS', '#315977', 'STEREO', '199.00'),
    ('运动户外', 'SPORTS  CLUB', '#657d38', 'OUTDOOR', '88.00'),
    ('书籍文具', 'BOOKS  &  PAPER', '#865170', 'PAPER', '25.00'),
    ('玩具工坊', 'TOY  SHOP', '#d1603e', 'PLAY', '59.00'),
    ('街角咖啡', 'COFFEE  BAR', '#9b512f', 'ARABICA', '28.00'),
)
CREAM, TEAL, GOLD = '#fff9e6', '#143e3c', '#e8ba72'


@lru_cache(maxsize=48)
def face(size):
    font = ImageFont.truetype(str(FONT), size=size)
    font.set_variation_by_axes([680])
    return font


def text(d, p, label, size, fill=CREAM, anchor='mm'):
    d.text(p, label, fill=fill, font=face(size), anchor=anchor)


def crest(d, x, y, r, ink):
    """The folded leaves on the directory, latte cups and atrium medallion."""
    coords = [(0, -1), (.22, -.33), (.57, -.57), (.51, -.20), (1, -.33),
              (.78, .05), (.92, .19), (.15, .57), (.29, .75), (.06, .68),
              (0, .97), (-.06, .68), (-.29, .75), (-.15, .57), (-.92, .19),
              (-.78, .05), (-1, -.33), (-.51, -.20), (-.57, -.57), (-.22, -.33)]
    d.polygon([(x+a*r, y+b*r) for a, b in coords], ink)


def noise(w, h, rng, scales):
    result = np.zeros((h, w), np.float32)
    for sx, sy, strength in scales:
        sample = rng.normal(0, strength, (sy, sx)).astype(np.float32)
        result += np.asarray(Image.fromarray(sample).resize((w, h), Image.Resampling.BILINEAR))
    return result


def flooring(out, islands):
    """Inlaid oak platforms, terrazzo and soft occlusion in one 128 px/m sheet."""
    scale = 128
    w, h = 24*scale, 20*scale
    floor = Image.new('RGB', (w, h))
    rng = np.random.default_rng(465)
    # Work in metre-square cells to keep generation memory modest on laptops.
    for i in range(24):
        for j in range(20):
            tone = np.array((216, 213, 199)) if not (i in (0, 23) or j in (0, 19)) else np.array((159, 173, 160))
            n = noise(scale, scale, rng, [(5, 7, 2.7), (38, 38, 3), (128, 128, 3.8)])
            n += rng.uniform(-5, 4)
            n[0, :] -= 53
            n[:, 0] -= 53
            n[1, :] += 7
            n[:, 1] += 7
            tile = Image.fromarray((tone+n[..., None]).clip(0, 255).astype(np.uint8))
            floor.paste(tile, (i*scale, j*scale))
    d = ImageDraw.Draw(floor)
    # Broken flecks of aggregate and a double brass threshold.
    flecks = ((146, 137, 116), (172, 156, 136), (244, 241, 229), (233, 223, 207))
    for x, y, r, c in rng.integers((0, 0, 0, 0), (w, h, 3, 4), (30000, 4)).tolist():
        d.polygon([(x-r, y), (x, y-1), (x+1, y), (x, y+r)], flecks[c])
    d.rounded_rectangle((122, 122, w-123, h-123), 62, outline='#37695c', width=12)
    d.rounded_rectangle((136, 136, w-137, h-137), 50, outline='#bb905a', width=3)
    ash = Image.new('RGB', (704, 448))
    # Offset joints, long fibres and individually shaded planks.
    for i in range(16):
        for j in range(-1, 3):
            x = j*304+(i*109) % 304
            delta = noise(304, 28, rng, [(8, 28, 7.5), (32, 13, 6), (304, 28, 3.6)])
            delta += rng.uniform(-15, 13)
            delta[:, 0] -= 45
            delta[0, :] -= 42
            delta[1, :] += 12
            plank = Image.fromarray((np.array((182, 137, 92))+delta[..., None]).clip(0, 255).astype(np.uint8))
            ash.paste(plank, (x, i*28))
    mask = Image.new('L', ash.size, 0)
    ImageDraw.Draw(mask).rounded_rectangle((0, 0, 703, 447), 70, fill=255)
    # Contact, ambient and directional shadows are baked below the stationary furniture only.
    shade = Image.new('L', (w, h), 0)
    shadow = ImageDraw.Draw(shade)
    indirect = Image.new('L', (w, h), 0)
    daylight = ImageDraw.Draw(indirect)
    for i, (x, y) in enumerate(islands):
        u, v = (12+x)*scale, (10-y)*scale
        floor.paste(ash, (u-352, v-224), mask)
        d.rounded_rectangle((u-352, v-224, u+351, v+223), 70, outline='#745c3f', width=5)
        d.rounded_rectangle((u-346, v-218, u+345, v+217), 64, outline='#eed39a', width=3)
        for side in (-1, 1):
            tag = Image.new('RGB', (284, 46), RANGES[i][2])
            td = ImageDraw.Draw(tag)
            text(td, (34, 20), f'{i+1:02}', 24)
            td.line((64, 8, 64, 38), fill=GOLD, width=2)
            text(td, (174, 22), RANGES[i][1], 18)
            if side == -1:
                tag = tag.transpose(Image.Transpose.ROTATE_180)
            floor.paste(tag, (u-142, v+side*165-23))
        shadow.rounded_rectangle((u-221, v-74, u+221, v+74), 10, fill=195)
        daylight.rounded_rectangle((u-202, v-126, u+258, v+58), 19, fill=43)
        daylight.rectangle((u-159, v-113, u+276, v-28), fill=59)
    # The café table sits on a slim central pedestal.
    shadow.ellipse((2662, 1958, 2716, 2010), 175)
    daylight.rounded_rectangle((2606, 1889, 2805, 2044), 22, fill=53)
    shadow.rectangle((0, 0, w-1, h-1), outline=180, width=15)
    shadow.rectangle((2495, 2407, 2873, 2428), fill=165)
    shadow.rectangle((2864, 2125, 2880, 2426), fill=165)
    u, v = w//2, h//2
    for radius, color in ((136, '#bda16d'), (131, TEAL), (123, GOLD), (120, TEAL)):
        d.ellipse((u-radius, v-radius, u+radius, v+radius), color)
    crest(d, u, v-70, 26, GOLD)
    text(d, (u, v-4), '2F', 72)
    text(d, (u, v+55), 'LIVING  HALL', 24, GOLD)
    for sign in (-1, 1):
        for x in range(168, 1282, 32):
            d.ellipse((u+sign*x-3, v-3, u+sign*x+3, v+3), '#b9995a')
    # Blend at several radii, then give the clerestory a broad stripe of daylight.
    shades = [shade.filter(ImageFilter.GaussianBlur(n)) for n in (7, 30, 74)]
    shades.append(indirect.filter(ImageFilter.GaussianBlur(18)))
    for iy in range(0, h, scale):
        region = (0, iy, w, iy+scale)
        ao = sum(np.asarray(m.crop(region), np.float32)*q for m, q in zip(shades, (.45, .42, .55, .85)))
        xx = np.arange(w, dtype=np.float32)[None, :]
        yy = np.arange(iy, iy+scale, dtype=np.float32)[:, None]
        window = np.clip((xx+yy*.28) % 192, 0, 192)
        light = np.clip((26-np.abs(window-96)*.35), 0, 1)
        light = light * np.clip((530-yy)/180, 0, 1) * np.clip((yy-36)/78, 0, 1)
        pixels = np.asarray(floor.crop(region), np.float32)
        pixels *= (.965 - np.minimum(ao[..., None]/285, .84) + light[..., None]*.115)
        floor.paste(Image.fromarray(pixels.clip(0, 255).astype(np.uint8)), region)
    floor.save(out/'living_floor.jpg', quality=96, subsampling=0)


def mountain(size, banner=False, evening=False, desktop=False):
    """Original paper-cut landscape art for the north wall and end caps."""
    w, h = size
    im = Image.new('RGB', size, '#e8e2c6' if not evening else '#efd4ae')
    d = ImageDraw.Draw(im)
    rng = random.Random(1890+int(evening))
    x, y, r = w*(.76 if banner else .65), h*.30, h*.125
    d.ellipse((x-r, y-r, x+r, y+r), '#d37a49')
    palette = ('#b8c3a9', '#8aaba1', '#618984', '#376963', '#1d4d48', '#133c3d')
    if evening:
        palette = ('#dab587', '#c68763', '#985744', '#854736', '#723833', '#4d2f2e')
    for k, color in enumerate(palette):
        phase = rng.uniform(0, 6)
        def profile(i):
            return .38+.10*k + .09*sin(i*7+phase) + .04*sin(i*17+phase*2) + .018*sin(i*45+phase)
        ridge = [(i, h*profile(i/w)) for i in range(0, w+1, 2)]
        d.polygon([(0, h), *ridge, (w, h)], fill=color)
        if k in (2, 4):
            for xx, yy in ridge[::4]:
                t = rng.uniform(7, 32)
                d.polygon([(xx-6, yy+6), (xx, yy-t), (xx+6, yy+6)], fill=color)
    if desktop:
        d.rounded_rectangle((152, 439, 360, 496), radius=20, fill=TEAL)
        for j, c in enumerate((GOLD, CREAM, '#9876cf', '#e06756', '#7eaacf')):
            d.rounded_rectangle((167+j*37, 455, 193+j*37, 480), 6, fill=c)
        d.rectangle((0, 0, 511, 35), '#eceddf')
        text(d, (427, 20), '10:23', 19, TEAL)
        crest(d, 45, 18, 15, TEAL)
    elif banner:
        d.rounded_rectangle((410, 97, 1638, 660), radius=32, fill=TEAL, outline=GOLD, width=8)
        crest(d, 1024, 210, 66, GOLD)
        text(d, (1024, 360), '枫林街 · 邻里超市', 105)
        text(d, (1024, 468), 'F E N G   L I N     M A R K E T', 44, GOLD)
        text(d, (1024, 565), '2F     /     生活与休闲', 51)
    else:
        text(d, (w//2, 114), 'COFFEE' if evening else 'WILD', 78, TEAL)
        text(d, (w//2, 188), 'SMALL BATCH' if evening else 'FOREST WALK', 28, TEAL)
        crest(d, w//2, h-80, 40, CREAM)
    return im


COLORS = {
    'ink': '#192e30', 'green': '#1b5351', 'olive': '#769368', 'white': '#fffbed',
    'honey': '#e5a83f', 'silver': '#a3a6a2', 'coal': '#171c22', 'walnut': '#664031',
    'sage': '#a1baa4', 'rose': '#dd9e94', 'denim': '#446789', 'ice': '#98b5c2',
    'brass': '#d9a362', 'peach': '#d8764e', 'berry': '#ab4847', 'brown': '#885332',
    'chalk': '#ede1c8', 'pine': '#297454', 'foam': '#eeeade', 'black': '#0d171a',
    'latte': '#b57f57', 'mint': '#79b8a5', 'ink2': '#243f40', 'soil': '#322922',
}
COLORS.update({f'd{i}': v[2] for i, v in enumerate(RANGES)})


class Atlas:
    """Fixed cell layout. UVs stay within the colour bleed around each printed area."""
    def __init__(self, out):
        self.im = Image.new('RGB', (3072, 3072), '#d7c7a5')
        self.uv = {}
        self.add('banner', 0, 0, mountain((2048, 768), True))
        for i in range(2):
            self.add(f'art{i}', 2048+i*512, 0, mountain((512, 768), evening=bool(i)))
        for j, color in enumerate(((165, 107, 66), (198, 153, 103), (32, 73, 69),
                                   (235, 220, 189), (216, 212, 194), (141, 155, 154))):
            rng = np.random.default_rng(j+540)
            if j in (0, 1):
                n = noise(512, 512, rng, [(129, 8, 9), (39, 4, 9), (512, 18, 6), (512, 512, 2)])
                row, col = np.mgrid[:512, :512]
                n += 6*np.cos(.75*col + .012*row + 1.9*np.sin(.016*row+.01*col))
            elif j in (2, 3):
                n = noise(512, 512, rng, [(512, 512, 2)])
                n += (np.sin(np.arange(512)*pi/16) * 12)[None, :]
                n[:, :4] -= 15
                n[:, 30::32] -= 20
                n[:38] += np.linspace(-26, 0, 38)[:, None]
            elif j == 4:
                n = noise(512, 512, rng, [(5, 8, 7), (22, 35, 4), (512, 512, 4)])
                n[:, :2] -= 35
            else:
                n = noise(512, 512, rng, [(3, 512, 4)])
                n += np.cos(np.arange(512)[None, :]*.014)*34
            self.add(('oak', 'ash', 'ribs', 'linen', 'stone', 'steel')[j], j*512, 768,
                     Image.fromarray((n[..., None]+np.array(color)).clip(0, 255).astype('uint8')))
        self.cards()
        for i, (cn, en, accent, label, price) in enumerate(RANGES):
            sign = Image.new('RGB', (1024, 256), accent)
            d = ImageDraw.Draw(sign)
            d.rounded_rectangle((34, 40, 210, 216), 88, CREAM)
            text(d, (122, 118), f'{i+1:02}', 92, accent)
            text(d, (603, 86), cn, 101)
            text(d, (602, 185), en, 40)
            self.add(f'header{i}', i%3*1024, 1792+i//3*256, sign)
            package = Image.new('RGB', (512, 320), '#f5edda')
            dd = ImageDraw.Draw(package)
            dd.rectangle((0, 0, 173, 320), accent)
            crest(dd, 86, 149, 57, CREAM)
            text(dd, (334, 96), label, 44, TEAL)
            text(dd, (334, 156), cn, 39, accent)
            dd.line((212, 205, 457, 205), GOLD, width=5)
            text(dd, (334, 251), 'FENG LIN', 26, TEAL)
            self.add(f'pack{i}', i*512, 2304, package)
            rail = Image.new('RGB', (512, 128), CREAM)
            rd = ImageDraw.Draw(rail)
            rd.rectangle((0, 0, 24, 128), accent)
            text(rd, (148, 37), label, 26, accent)
            text(rd, (148, 81), price, 50, TEAL)
            for k in range(28):
                rd.rectangle((281+k*7, 24, 283+3*(k%2)+k*7, 104-8*(k%3)), TEAL)
            self.add(f'tag{i}', i*512, 2624, rail)
        for i, (key, color) in enumerate(COLORS.items()):
            # Keep this gentle on small curved solids as the same swatch wraps each facet.
            base = np.asarray(Image.new('RGB', (128, 128), color), np.float32)
            light = np.linspace(1.03, .893, 128)[:, None, None]
            self.add(key, i%24*128, 2752+i//24*128, Image.fromarray((base*light).clip(0, 255).astype('uint8')))
        self.worktops()
        self.im.save(out/'living_goods.png', compress_level=2)

    def worktops(self):
        """Diffuse contact below each display piece, mapped onto the countertop."""
        for i in range(6):
            w, h = 384, 128
            pattern = Image.new('L', (w, h))
            d = ImageDraw.Draw(pattern)
            def contact(x, y, a, b, box=False):
                u, v = round(192+x*108), round(64-y*103)
                dx, dy = round(a*54), round(b*52)
                draw = d.rectangle if box else d.ellipse
                draw((u-dx, v-dy, u+dx, v+dy), 220)
            for sign in (-1, 1):
                contact(sign*1.573, 0, .21, .21)
            if i in (0, 2, 4):
                for j in range(6):
                    contact((j-2.5)*.47, .24, .28, .26)
                    if i != 4:
                        contact((j-2.5)*.47, -.283, .29, .24)
                if i == 4:
                    for j in range(4):
                        contact((j-1.5)*.708, -.283, .41, .31)
            elif i == 1:
                for n in (-1, 0, 1):
                    contact(n*.836, -.29, .53, .35, True)
                for dx in (-1.349, 1.349, -.415, .415):
                    contact(dx, .164, .28, .25, True)
            elif i == 3:
                for dx in (-.89, 0, .89):
                    contact(dx, .219, .75, .27, True)
                    contact(dx, -.237, .36, .28, True)
            else:
                contact(-.355, -.043, 1.067, .55, True)
                contact(-1.231, .243, .33, .33)
                contact(1.252, .316, .29, .29)
                contact(-1.29, -.284, .26, .26)
                for j in range(3):
                    contact(.301+.29*j, -.26, .22, .22)
            shade = np.asarray(pattern.filter(ImageFilter.GaussianBlur(4)), np.float32)
            tone = np.array((238, 230, 210)) - shade[..., None]*.58
            self.add(f'top{i}', 768+i*w, 2880, Image.fromarray(tone.astype('uint8')), 5)

    def add(self, key, x, y, image, margin=None):
        self.im.paste(image, (x, y))
        w, h = image.size
        if margin is None:
            margin = 14 if min(w, h) < 140 else 6
        self.uv[key] = tuple(v/3072 for v in (x+margin, y+margin, x+w-margin, y+h-margin))

    def cards(self):
        for i, name in enumerate(('menu', 'screen', 'cup', 'lift', 'poster', 'speaker')):
            im = Image.new('RGB', (512, 512), TEAL)
            d = ImageDraw.Draw(im)
            if name == 'screen':
                im = mountain((512, 512), desktop=True)
            elif name == 'menu':
                text(d, (256, 78), 'COFFEE BAR', 49)
                d.line((36, 136, 475, 136), GOLD, width=4)
                for j, (drink, price) in enumerate((('Espresso', '16'), ('Latte', '23'),
                                                     ('Cold brew', '25'), ('Hand drip', '28'))):
                    text(d, (46, 193+j*74), drink, 35, anchor='lm')
                    text(d, (439, 193+j*74), price, 35, GOLD)
            elif name == 'cup':
                crest(d, 256, 195, 112, GOLD)
                text(d, (256, 374), 'FENG LIN', 67)
            elif name == 'lift':
                text(d, (278, 188), '2F', 207)
                text(d, (264, 401), 'LIFT   /   1F', 46, GOLD)
                d.polygon(((212, 299), (316, 299), (264, 353)), GOLD)
            elif name == 'poster':
                text(d, (256, 87), '生活与休闲', 74)
                text(d, (256, 184), 'LIVING   HALL', 37, GOLD)
                crest(d, 256, 339, 95, CREAM)
            else:
                d.rectangle((0, 0, 511, 511), '#212b38')
                for j in range(13):
                    r = 196-j*13
                    d.ellipse((256-r, 256-r, 256+r, 256+r), '#151d27', outline='#a48251' if j==0 else '#3a4650', width=6)
                d.ellipse((199, 199, 313, 313), '#7d807b')
            self.add(name, i*512, 1280, im)


def ceiling(out):
    """A coffered ceiling tile. Narrow warm reveals use a separate emission mask."""
    im = Image.new('RGB', (1024, 1024), '#b6ad99')
    d = ImageDraw.Draw(im)
    for x in range(2):
        for y in range(2):
            xx, yy = 512*x, 512*y
            d.rectangle((xx+5, yy+5, xx+505, yy+505), '#dfdbcf', '#efe9dd', width=4)
    for i in range(16):
        d.rectangle((15+i*64, 4, 19+i*64, 1019), '#b2aea2')
    glow = Image.new('RGB', im.size, '#575757')
    g = ImageDraw.Draw(glow)
    for u in (177, 802):
        d.rectangle((u-6, 70, u+44, 954), '#272e30')
        d.rectangle((u, 82, u+38, 941), '#fffbeb')
        g.rectangle((u, 82, u+38, 941), '#fff8e9')
    for r, c in ((77, '#a7ab9f'), (71, '#e5e5de'), (56, '#5c6365'), (49, '#b8bbaa')):
        d.ellipse((512-r, 512-r, 512+r, 512+r), c)
    for u in (80, 944):
        for v in (90, 934):
            d.ellipse((u-22,v-22,u+22,v+22), '#514433')
            g.ellipse((u-16,v-16,u+16,v+16), '#ffe2a9')
    im.save(out/'living_ceiling.png')
    bleed = glow.filter(ImageFilter.GaussianBlur(27))
    emission = np.asarray(glow, np.float32) + np.asarray(bleed, np.float32)*.83 - 54
    Image.fromarray(emission.clip(0, 255).astype('uint8')).save(out/'living_ceiling_light.png')
