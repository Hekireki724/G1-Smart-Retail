"""Prepare camera-only market finishes on the delivered Gazebo scene snapshots."""

import argparse
import math
import random
from pathlib import Path
import xml.etree.ElementTree as ET

from PIL import Image, ImageDraw, ImageFont

APP = Path(__file__).resolve().parents[1]
SCENES = APP / "runtime/district/scenes"
FLOORS = ("store_f1", "store_f2", "outdoor")
FONT = APP / "scripts/scene_art_assets/MarketLabels.ttf"
W, H = 512, 256
PAPER, GREEN, GOLD, RED = "#f0e8cf", "#233e35", "#d5aa62", "#9a4c32"
DEPARTMENTS = {
    "produce": ("时令果蔬", "PRODUCE", "#59764b", "pear"),
    "seafood": ("鲜活水产", "FISH MARKET", "#436e77", "fish"),
    "deli": ("熟食厨房", "DELICATESSEN", "#9f6243", "loaf"),
    "flowers": ("鲜花园艺", "FLORIST", "#8c596c", "flower"),
    "service": ("顾客服务", "CUSTOMER SERVICE", "#506b61", "bag"),
    "homeware": ("生活家居", "HOME GOODS", "#7c7356", "mug"),
    "electronics": ("数码电器", "ELECTRONICS", "#4b6b74", "phone"),
    "sports": ("运动户外", "SPORTS", "#667b4c", "ball"),
    "books": ("书籍文具", "BOOKS & PAPER", "#70566e", "book"),
    "toys": ("玩具工坊", "TOY SHOP", "#a76a48", "blocks"),
    "cafe": ("街角咖啡", "COFFEE BAR", "#80563e", "mug"),
}


def grain(base, seed, amount=4):
    rng = random.Random(seed)
    color = tuple(bytes.fromhex(base.lstrip("#")))
    shades = [
        tuple(max(0, min(255, c + i)) for c in color)
        for i in range(-amount, amount + 1)
    ]
    im = Image.new("RGB", (W, H))
    im.putdata(rng.choices(shades, k=W * H))
    return im


def emblem(d, kind, x, y, radius, ink):
    """Continuous strokes designed to read as product silhouettes at aisle distance."""
    unit = radius / 50

    def pts(coords):
        return [(x + a * unit, y + b * unit) for a, b in coords]

    def line(coords, thick=4):
        d.line(pts(coords), fill=ink, width=max(1, round(thick * unit)), joint="curve")

    def arc(bounds, start, end):
        d.arc(
            pts([bounds[:2], bounds[2:]]),
            start,
            end,
            fill=ink,
            width=max(1, round(4 * unit)),
        )

    def oval(bounds):
        d.ellipse(
            pts([bounds[:2], bounds[2:]]), outline=ink, width=max(1, round(4 * unit))
        )

    if kind == "pear":
        line(
            [
                (0, -32),
                (-11, -26),
                (-14, -10),
                (-29, 9),
                (-30, 23),
                (-21, 34),
                (-7, 39),
                (9, 38),
                (25, 28),
                (28, 14),
                (22, 2),
                (10, -15),
                (6, -29),
                (0, -32),
            ]
        )
        line([(1, -30), (4, -43), (14, -48)])
        line([(5, -39), (17, -41), (26, -37), (15, -33), (5, -39)])
    elif kind == "fish":
        line(
            [
                (-36, 0),
                (-18, -18),
                (2, -24),
                (22, -17),
                (33, -5),
                (45, -17),
                (43, 17),
                (30, 6),
                (13, 17),
                (-6, 20),
                (-22, 13),
                (-36, 0),
            ]
        )
        oval((-22, -6, -18, -2))
        arc((-30, -22, -7, 18), 275, 80)
        line([(-5, -23), (8, -33), (16, -21)])
    elif kind == "loaf":
        arc((-39, -24, 40, 37), 180, 360)
        line([(-39, 7), (-38, 23), (35, 23), (40, 6)])
        for a in (-19, 0, 19):
            line([(a - 5, 1), (a + 4, -12)])
    elif kind == "flower":
        for i in range(5):
            a = i * 2 * math.pi / 5
            q = 14 * math.cos(a)
            r = 14 * math.sin(a)
            oval((q - 10, r - 22, q + 10, r - 2))
        oval((-5, -16, 5, -6))
        line([(1, 7), (0, 37), (-20, 14), (0, 25), (18, 9)])
    elif kind == "mug":
        line(
            [(-28, -14), (17, -14), (14, 12), (6, 23), (-12, 23), (-23, 13), (-28, -14)]
        )
        arc((9, -12, 35, 13), 270, 115)
        line([(-31, 28), (26, 28)])
        for a in (-13, 1):
            line([(a, -21), (a + 4, -28), (a, -34), (a + 4, -41)], 3)
    elif kind == "phone":
        line([(-18, -35), (18, -35), (18, 32), (-18, 32), (-18, -35)])
        line([(-7, -29), (7, -29)])
        line([(-7, 24), (7, 24)])
    elif kind == "ball":
        oval((-31, -31, 31, 31))
        line([(-27, 15), (26, -17)])
        arc((-45, -30, 8, 32), 285, 86)
        arc((-5, -25, 44, 43), 115, 261)
    elif kind == "book":
        line(
            [
                (0, -17),
                (-13, -23),
                (-34, -22),
                (-34, 19),
                (-15, 19),
                (0, 25),
                (16, 19),
                (34, 19),
                (34, -22),
                (13, -23),
                (0, -17),
                (0, 25),
            ]
        )
    elif kind == "blocks":
        line([(-32, 5), (-6, 5), (-6, 31), (-32, 31), (-32, 5)])
        oval((0, 2, 30, 32))
        line([(-15, -5), (0, -31), (16, -5), (-15, -5)])
    else:
        line([(-25, -15), (25, -15), (30, 29), (-30, 29), (-25, -15)])
        arc((-15, -34, 15, 3), 180, 360)


class Atlas:
    def __init__(self, font_path):
        self.im = Image.new("RGB", (2048, 2048), PAPER)
        self.cells = {}
        self.font_path = font_path
        self.fonts = {}

    def font(self, size):
        if size not in self.fonts:
            self.fonts[size] = ImageFont.truetype(str(self.font_path), size)
        return self.fonts[size]

    def add(self, key, im):
        index = len(self.cells)
        x, y = (index % 4) * W, (index // 4) * H
        if y + H > self.im.height:
            raise ValueError("atlas full")
        self.im.paste(im, (x, y))
        self.cells[key] = (x + 2, y + 2, x + W - 2, y + H - 2)

    def label(self, d, x, y, value, size, fill, anchor="lm"):
        d.text((x, y), value, fill=fill, font=self.font(size), anchor=anchor)


def build_atlas(font_path, floor):
    atlas = Atlas(font_path)
    rng = random.Random(431)
    for i, base in enumerate(
        ("#d8d1bf", "#ded8c8", "#d1cbb9", "#d4cebf", "#b3bdab", "#586e62")
    ):
        im = grain(base, 703 + i, 3)
        d = ImageDraw.Draw(im)
        for _ in range(980):
            x, y = rng.randrange(W), rng.randrange(H)
            a = rng.choice([1, 1, 1, 2, 3])
            b = rng.choice([1, 1, 2])
            c = tuple(
                min(255, max(0, v + rng.choice([-13, -7, 8, 14])))
                for v in bytes.fromhex(base[1:])
            )
            d.polygon([(x - a, y), (x, y - b), (x + a, y), (x + 1, y + b)], fill=c)
        d.line([(0, H - 1), (W, H - 1)], fill="#a59e8e", width=3)
        d.line([(0, 0), (0, H)], fill="#a59e8e", width=3)
        atlas.add("tile" + str(i), im)
    im = grain("#a4815c", 792, 4)
    d = ImageDraw.Draw(im)
    for i in range(0, W, 24):
        d.rectangle([i, 0, i + 1, H], fill="#735a43")
        d.line([(i + 3, 0), (i + 3, H)], fill="#b2936f", width=2)
        for j in range(3):
            x = i + rng.randint(4, 19)
            y = rng.randint(-50, 120)
            d.line(
                [(x, y), (x + 1, y + 23), (x - 1, y + 73), (x + 1, y + 100)],
                fill=rng.choice(["#9e7a58", "#ad8b69"]),
                width=1,
            )
    atlas.add("oak", im)
    im = grain("#dcd6c4", 531, 3)
    d = ImageDraw.Draw(im)
    d.rectangle([0, 0, W, 4], fill="#b4a992")
    d.rectangle([0, 218, W, 255], fill=GREEN)
    d.rectangle([0, 218, W, 222], fill=GOLD)
    atlas.add("plaster", im)
    floor_title = "食品与生鲜" if floor == "store_f1" else "生活与休闲"
    english = "FOOD HALL" if floor == "store_f1" else "LIVING HALL"
    for key, cn, en in [
        ("brand", "枫林街 · 邻里超市", "FENG LIN MARKET"),
        ("hall", floor_title, english),
    ]:
        im = grain("#f1e8cd", 777, 2)
        d = ImageDraw.Draw(im)
        d.line([(24, 25), (W - 23, 25)], fill=GOLD, width=3)
        d.line([(24, H - 25), (W - 23, H - 25)], fill=GOLD, width=3)
        atlas.label(d, W / 2, 101, cn, 54, "#132f27", "mm")
        atlas.label(d, W / 2, 179, en, 28, "#315044", "mm")
        atlas.add(key, im)
    for key, (cn, en, color, shape) in DEPARTMENTS.items():
        im = grain(color, 609, 2)
        d = ImageDraw.Draw(im)
        d.line([(26, 28), (W - 25, 28)], fill=GOLD, width=3)
        d.line([(26, 225), (W - 25, 225)], fill=GOLD, width=2)
        emblem(d, shape, 83, 124, 50, PAPER)
        d.line([(148, 65), (148, 183)], fill=GOLD, width=2)
        atlas.label(d, 172, 103, cn, 45, PAPER)
        atlas.label(d, 175, 163, en, 19, PAPER)
        atlas.add(key, im)
    for key, cn, en, color in [
        ("pick", "取货", "PICK UP", "#47664c"),
        ("drop", "交付", "DELIVERY", "#355d72"),
    ]:
        im = grain(color, 924, 2)
        d = ImageDraw.Draw(im)
        atlas.label(d, W / 2, 92, cn, 67, PAPER, "mm")
        atlas.label(d, W / 2, 184, en, 30, PAPER, "mm")
        atlas.add(key, im)
    for k in list(DEPARTMENTS)[5:]:
        cn, en, col, shape = DEPARTMENTS[k]
        im = grain(PAPER, 659, 2)
        d = ImageDraw.Draw(im)
        d.rectangle((0, 0, 143, 255), fill=col)
        emblem(d, shape, 72, 126, 60, PAPER)
        atlas.label(d, 165, 92, cn, 45, col)
        atlas.label(d, 164, 158, en, 24, GREEN)
        d.line([(167, 192), (463, 192)], fill=GOLD, width=4)
        atlas.add("pack_" + k, im)
    colors = {
        "cream": "#eee1bd",
        "ink": "#30483a",
        "berry": "#b75137",
        "leaf": "#709154",
        "lemon": "#d5ad4a",
        "ice": "#8baeb4",
        "bread": "#ac7142",
        "coffee": "#523d30",
        "milk": "#faf0d5",
        "clay": "#aa6651",
        "glow": "#fff2bf",
    }
    im = Image.new("RGB", (W, H))
    d = ImageDraw.Draw(im)
    atlas.add("swatches", im)
    l, t, _, _ = atlas.cells["swatches"]
    for i, (key, color) in enumerate(colors.items()):
        x, y = l + (i % 6) * 80, t + (i // 6) * 100
        ImageDraw.Draw(atlas.im).rectangle((x, y, x + 65, y + 85), fill=color)
        atlas.cells[key] = (x + 6, y + 6, x + 60, y + 80)
    # These are subrectangles of a single cell, so allocate the final card explicitly.
    l, t = 2 * W, 7 * H
    for i, (key, cn, en, color) in enumerate(
        [
            ("A", "饮品乳品", "DAIRY", "#416a70"),
            ("B", "烘焙零食", "BAKERY", "#9c673b"),
            ("C", "家居清洁", "HOME", "#547157"),
            ("D", "方便主食", "PANTRY", "#a45c40"),
        ]
    ):
        x, y = l + (i % 2) * 256, t + (i // 2) * 128
        d = ImageDraw.Draw(atlas.im)
        d.rectangle((x, y, x + 255, y + 127), fill=color)
        atlas.label(d, x + 22, y + 60, key, 55, PAPER)
        d.line((x + 77, y + 20, x + 77, y + 106), fill=GOLD, width=2)
        atlas.label(d, x + 90, y + 48, cn, 30, PAPER)
        atlas.label(d, x + 91, y + 89, en, 16, PAPER)
        atlas.cells["rack_" + key] = (x + 2, y + 2, x + 253, y + 125)
        # Last atlas cell contains aisle/bin numbers for the existing shelf-edge strips.
        xx = x + W
        d.rectangle((xx, y, xx + 255, y + 127), fill="#f6f0de")
        d.rectangle((xx, y, xx + 12, y + 127), fill=color)
        atlas.label(d, xx + 27, y + 40, en, 24, GREEN)
        atlas.label(d, xx + 27, y + 90, "AISLE " + key, 32, "#222b28")
        for bar in range(10):
            d.rectangle((xx + 167 + bar*7, y + 27, xx + 169 + bar*7 + bar%3, y + 96), fill=GREEN)
        atlas.cells["edge_" + key] = (xx + 2, y + 2, xx + 253, y + 125)
    return atlas


class Mesh:
    def __init__(self, atlas):
        self.atlas = atlas
        self.lines = ["# Course market camera-only finishes"]
        self.vertices = 0

    def quad(self, points, material):
        ax, ay, az = (points[1][i] - points[0][i] for i in range(3))
        bx, by, bz = (points[2][i] - points[0][i] for i in range(3))
        n = (ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx)
        norm = math.sqrt(sum(q * q for q in n))
        self.lines.append("vn %.5f %.5f %.5f" % tuple(q / norm for q in n))
        normal = self.vertices // 4 + 1
        x, y, r, b = self.atlas.cells[material]
        for v, uv in zip(points, [(x, b), (r, b), (r, y), (x, y)]):
            self.lines.append("v %.5f %.5f %.5f" % v)
            self.lines.append("vt %.7f %.7f" % (uv[0] / 2048, 1 - uv[1] / 2048))
        face = [
            f"{i}/{i}/{normal}" for i in range(self.vertices + 1, self.vertices + 5)
        ]
        self.lines.extend(
            ("f " + " ".join(face[:3]), "f " + " ".join([face[0], *face[2:]]))
        )
        self.vertices += 4

    def rounded(self, x, y, z, width, depth, profile, material, sides=8):
        for (z0, r0), (z1, r1) in zip(profile, profile[1:]):
            for i in range(sides):
                a, b = (i * 2 * math.pi / sides, (i + 1) * 2 * math.pi / sides)

                def pt(angle, rad, height):
                    return (
                        x + width * rad * math.cos(angle),
                        y + depth * rad * math.sin(angle),
                        z + height,
                    )

                self.quad(
                    [pt(a, r0, z0), pt(b, r0, z0), pt(b, r1, z1), pt(a, r1, z1)],
                    material,
                )

    def wall(self, start, end, z0, z1, material):
        a, b = start, end
        self.quad([(*a, z0), (*b, z0), (*b, z1), (*a, z1)], material)

    def ground(self, x, y, xx, yy, z, material):
        self.quad([(x, y, z), (xx, y, z), (xx, yy, z), (x, yy, z)], material)


def display_goods(mesh, dept, x, y, top):
    # Secondary merchandise behind the original package row, inside each existing counter.
    fruit = [
        (0, 0.40),
        (0.035, 0.88),
        (0.105, 1),
        (0.15, 0.72),
        (0.17, 0.20),
        (0.171, 0.015),
    ]
    cup = [
        (0, 0.48),
        (0.026, 0.62),
        (0.15, 0.78),
        (0.17, 0.83),
        (0.173, 0.61),
        (0.168, 0.015),
    ]
    for i in range(7):
        xx = x - 1.4 + i * 0.46
        yy = y + 0.37
        if dept == "produce":
            for j in range(2):
                mesh.rounded(
                    xx + 0.14 * j - 0.06,
                    yy,
                    top,
                    0.095,
                    0.09,
                    fruit,
                    ("berry", "leaf", "lemon")[(i + j) % 3],
                )
        elif dept == "deli":
            mesh.rounded(xx, yy, top, 0.178, 0.092, fruit, "bread")
        elif dept in ("cafe", "homeware"):
            mesh.rounded(xx, yy, top, 0.107, 0.107, cup, ("milk", "clay", "ink")[i % 3])
            if dept == "cafe":
                mesh.rounded(
                    xx,
                    yy,
                    top + 0.167,
                    0.064,
                    0.064,
                    [(0, 1), (0.002, 0.015)],
                    "coffee",
                )
        elif dept == "sports":
            mesh.rounded(
                xx, yy, top, 0.105, 0.105, fruit, ("clay", "cream", "leaf")[i % 3]
            )
        elif dept == "flowers":
            mesh.rounded(xx, yy, top, 0.10, 0.10, cup, "clay")
            mesh.rounded(
                xx,
                yy,
                top + 0.145,
                0.09,
                0.085,
                [(0, 0.25), (0.09, 0.55), (0.16, 0.2), (0.19, 0.01)],
                "leaf",
            )
            mesh.rounded(
                xx,
                yy,
                top + 0.25,
                0.063,
                0.063,
                [(0, 0.15), (0.04, 1), (0.07, 0.3), (0.071, 0.015)],
                ("berry", "milk", "lemon")[i % 3],
            )
        elif dept == "seafood":
            mesh.rounded(
                xx,
                yy,
                top,
                0.158,
                0.068,
                [(0, 0.1), (0.024, 0.9), (0.05, 1), (0.07, 0.5), (0.072, 0.015)],
                "ice",
            )


def interior_mesh(atlas, floor, original):
    mesh = Mesh(atlas)
    rng = random.Random(620)
    for x in range(-12, 12):
        for y in range(-10, 10):
            tile = "tile" + str(rng.randrange(4))
            if x in (-12, 11) or y in (-10, 9):
                tile = "tile4"
            mesh.ground(x, y, x + 1, y + 1, 0.012, tile)
    # A narrow border reads from overhead without covering aisle markings or goods.
    for x, y, xx, yy in [
        (-11, -9, 11, -8.92),
        (-11, 8.92, 11, 9),
        (-11, -8.92, -10.92, 8.92),
        (10.92, -8.92, 11, 8.92),
    ]:
        mesh.ground(x, y, xx, yy, 0.015, "tile5")
    runs = [
        ((-11.88, 9.879), (11.88, 9.879)),
        ((11.879, 9.88), (11.879, -9.88)),
        ((-11.879, -9.88), (-11.879, 9.88)),
        ((11.88, -9.879), (2.01, -9.879)),
        ((-2.01, -9.879), (-11.88, -9.879)),
    ]
    for a, b in runs:
        count = round(math.dist(a, b) / 1.7)
        for i in range(count):
            aa = tuple(a[k] + (b[k] - a[k]) * i / count for k in range(2))
            bb = tuple(a[k] + (b[k] - a[k]) * (i + 1) / count for k in range(2))
            mesh.wall(aa, bb, 0.05, 0.89, "oak")
            mesh.wall(aa, bb, 0.89, 2.985, "plaster")
    for v in original.findall(".//visual"):
        name = v.get("name").split("__")[0]
        x, y, z, *_ = map(float, v.findtext("pose", "0 0 0 0 0 0").split())
        if (
            name.startswith("rack_")
            and v.get("name").endswith("__top_trim_visual")
            and name[-1:] in "ABCD"
        ):
            dx, dy, dz = map(float, v.findtext("geometry/box/size").split())
            a, b = x - dx / 2, x + dx / 2
            zz = z + dz / 2 + 0.003
            segments = max(1, round(dx / 1.25))
            for i in range(segments):
                mesh.ground(
                    a + dx * i / segments,
                    y - dy / 2,
                    b - dx * (segments - 1 - i) / segments,
                    y + dy / 2,
                    zz,
                    "oak",
                )
            mesh.ground(a, y - dy / 2, b, y - dy / 2 + 0.065, zz + 0.001, "ink")
            mesh.ground(a, y + dy / 2 - 0.065, b, y + dy / 2, zz + 0.001, "ink")
            for xx in (a + 0.46, b - 0.46):
                mesh.ground(
                    xx - 0.44, y - 0.235, xx + 0.44, y + 0.235, zz + 0.002, name
                )
        elif name in ("rack_A", "rack_B", "rack_C", "rack_D") and "__price_rail_" in v.get("name"):
            dx, dy, _ = map(float, v.findtext("geometry/box/size").split())
            front = "_front_" in v.get("name")
            yy = y + (-1 if front else 1) * (dy/2 + .001)
            n = max(2, round(dx/.95))
            for i in range(n):
                xx = x - dx/2 + (i+.5)*dx/n
                a, b = (xx-.065, yy), (xx+.065, yy)
                mesh.wall(a if front else b, b if front else a, z-.031, z+.031, "edge_" + name[-1])
        elif name.endswith("_cabinet") and name[:-8] in DEPARTMENTS:
            dep = name[:-8]
            dx, dy, dz = map(float, v.findtext("geometry/box/size").split())
            display_goods(mesh, dep, x, y, z + dz / 2 + 0.08)
            for side in (-1, 1):
                yy = y + side * (dy / 2 + 0.008)
                left, right = (x - dx / 2 + 0.02, yy), (x + dx / 2 - 0.02, yy)
                a, b = (left, right) if side == -1 else (right, left)
                mesh.wall(a, b, z - dz / 2 + 0.05, z + dz / 2 - 0.06, "oak")
                yy += side * 0.003
                a, b = (x - 0.66, yy), (x + 0.66, yy)
                mesh.wall(
                    a if side == -1 else b,
                    b if side == -1 else a,
                    z - 0.31,
                    z + 0.28,
                    dep,
                )
        elif "_goods" in name and name.split("_goods")[0] in DEPARTMENTS:
            dep = name.split("_goods")[0]
            if dep in ("cafe", "homeware"):
                continue
            skin = "pack_" + dep if "pack_" + dep in atlas.cells else dep
            dx, dy, dz = map(float, v.findtext("geometry/box/size").split())
            for side in (-1, 1):
                yy = y + side * (dy / 2 + 0.003)
                a, b = (x - dx / 2 + 0.002, yy), (x + dx / 2 - 0.002, yy)
                mesh.wall(
                    a if side == -1 else b,
                    b if side == -1 else a,
                    z - dz / 2 + 0.004,
                    z + dz / 2 - 0.004,
                    skin,
                )
            mesh.ground(
                x - dx / 2 + 0.003,
                y - dy / 2 + 0.003,
                x + dx / 2 - 0.003,
                y + dy / 2 - 0.003,
                z + dz / 2 + 0.002,
                skin,
            )
        elif name in ("course_pick_post", "course_drop_post"):
            key = name.split("_")[1]
            mesh.wall((x - 0.063, y - 0.072), (x + 0.063, y - 0.072), 0.29, 0.61, key)
    return mesh


def interior_signs(atlas, original):
    signs = Mesh(atlas)
    # Only the north wall carries the shop name. The east wall identifies the floor.
    signs.wall((-2.8, 9.857), (2.8, 9.857), 1.38, 2.76, "brand")
    signs.wall((11.857, 2.25), (11.857, -2.25), 1.43, 2.72, "hall")
    for v in original.findall(".//visual"):
        name = v.get("name").split("__")[0]
        if not name.endswith("_sign") or name[:-5] not in DEPARTMENTS:
            continue
        x, y, z, *_ = map(float, v.findtext("pose").split())
        dx, dy, dz = map(float, v.findtext("geometry/box/size").split())
        for side in (-1, 1):
            yy = y + side * (dy / 2 + 0.004)
            left, right = (x - dx / 2 + 0.015, yy), (x + dx / 2 - 0.015, yy)
            a, b = (left, right) if side == -1 else (right, left)
            signs.wall(a, b, z - dz / 2 + 0.012, z + dz / 2 - 0.012, name[:-5])
    return signs


def mesh_visual(link, name, pose, folder, mesh, atlas, emission=None):
    v = ET.SubElement(link, "visual", name=name)
    ET.SubElement(v, "pose").text = pose
    g = ET.SubElement(v, "geometry")
    m = ET.SubElement(g, "mesh")
    ET.SubElement(m, "uri").text = str(folder / mesh)
    material = ET.SubElement(v, "material")
    for k in ("ambient", "diffuse"):
        ET.SubElement(material, k).text = "1 1 1 1"
    pbr = ET.SubElement(ET.SubElement(material, "pbr"), "metal")
    for k, val in [
        ("albedo_map", str(folder / atlas)),
        ("roughness", ".93"),
        ("metalness", "0"),
    ]:
        ET.SubElement(pbr, k).text = val
    if emission is not None:
        ET.SubElement(material, "emissive").text = ".35 .35 .35 1"
        ET.SubElement(pbr, "emissive_map").text = str(folder / emission)
    ET.SubElement(v, "visibility_flags").text = "4"
    ET.SubElement(v, "cast_shadows").text = "false"
    return v


def save_xml(tree, path):
    scratch = path.with_suffix(".art-tmp")
    tree.write(scratch, encoding="utf-8", xml_declaration=True)
    scratch.replace(path)


def prepare(scenes, asset_root, floors=FLOORS):
    from scene_art_assets.market_entrance import (
        make_atlas,
        make_entrance_mesh,
    )
    from scene_art_assets.neighborhood import street, wares

    font_path = FONT
    for floor in floors:
        folder = scenes / floor
        textures = folder / "textures"
        paths = asset_root / floor / "textures"
        tree = ET.parse(folder / "environment.sdf")
        fixtures = tree.find(".//link[@name='fixtures']")
        for v in list(fixtures.findall("visual")):
            if v.get("name").startswith("course_finish_"):
                fixtures.remove(v)
        if floor == "outdoor":
            make_atlas(textures, font_path)
            make_entrance_mesh(textures)
            for name, pose, obj in [
                ("facade", "0 0 0 0 0 0", "market_front.obj"),
            ]:
                mesh_visual(
                    fixtures,
                    "course_finish_" + name,
                    pose,
                    paths,
                    obj,
                    "market_atlas.png",
                )
            street(fixtures, textures, paths, mesh_visual)
        else:
            atlas = build_atlas(font_path, floor)
            mesh = interior_mesh(atlas, floor, tree)
            atlas.im.save(textures / "hall_materials.png", optimize=True)
            (textures / "hall_finish.obj").write_text("\n".join(mesh.lines) + "\n")
            mesh_visual(
                fixtures,
                "course_finish_" + floor,
                "0 0 0 0 0 0",
                paths,
                "hall_finish.obj",
                "hall_materials.png",
            )
            signs = interior_signs(atlas, tree)
            (textures / "hall_signs.obj").write_text("\n".join(signs.lines) + "\n")
            atlas.im.resize((1024, 1024), Image.Resampling.LANCZOS).point(
                lambda v: round(0.50 * v)
            ).save(textures / "sign_emission.png", optimize=True)
            mesh_visual(
                fixtures,
                "course_finish_signs",
                "0 0 0 0 0 0",
                paths,
                "hall_signs.obj",
                "hall_materials.png",
                "sign_emission.png",
            )
            wares(fixtures, floor, textures, paths, mesh_visual)
        save_xml(tree, folder / "environment.sdf")
    if "store_f1" in floors:
        refresh_startup_world(scenes)


def refresh_startup_world(scenes):
    world = ET.parse(scenes / "district.sdf")
    w = world.find("world")
    old = w.find("model[@name='scene_environment']")
    i = list(w).index(old)
    w.remove(old)
    w.insert(i, ET.parse(scenes / "store_f1/environment.sdf").find("model"))
    save_xml(world, scenes / "district.sdf")


def remove_finishes(scenes, floors=FLOORS):
    """Restore the baseline visual hierarchy without removing any packaged assets."""
    from scene_art_assets.neighborhood import crockery_proxy, proxy_layers, street_proxy
    for name in floors:
        path = scenes / name / "environment.sdf"
        tree = ET.parse(path)
        fixtures = tree.find(".//link[@name='fixtures']")
        if name == "outdoor":
            proxy_layers(fixtures, street_proxy, False)
        elif name == "store_f2":
            proxy_layers(fixtures, crockery_proxy, False)
        for visual in fixtures.findall("visual"):
            if visual.get("name", "").startswith("course_finish_"):
                fixtures.remove(visual)
        save_xml(tree, path)
    if "store_f1" in floors:
        refresh_startup_world(scenes)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--scenes",
        type=Path,
        default=SCENES,
        help="folder of generated course scene snapshots",
    )
    parser.add_argument(
        "--asset-root",
        type=Path,
        help="final scenes folder for absolute Gazebo material URIs",
    )
    parser.add_argument(
        "--remove",
        action="store_true",
        help="remove only course display finishes for baseline or rollback",
    )
    parser.add_argument("--floor", choices=FLOORS, help="update one camera layer")
    args = parser.parse_args()
    floors = (args.floor,) if args.floor else FLOORS
    if args.remove:
        remove_finishes(args.scenes.resolve(), floors)
    else:
        prepare(args.scenes.resolve(), (args.asset_root or args.scenes).resolve(), floors)
