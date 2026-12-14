"""Geometry in metres, image coordinates from top left. Masks match the G1 display cameras."""
import math
import xml.etree.ElementTree as ET
from pathlib import Path

FULL = (0, 0, 1, 1)


def hide(link, predicate):
    """Remove a previous camera finish, retaining the *original* lidar mesh."""
    for v in link.findall('visual'):
        if not predicate(v.get('name')):
            continue
        mask = int(v.findtext('visibility_flags', '4294967295'))
        if not mask & 1:
            link.remove(v)
        else:
            field = v.find('visibility_flags')
            if field is None:
                field = ET.SubElement(v, 'visibility_flags')
            field.text = '1'


class Mesh:
    """One indexed Wavefront batch per surface. Positions, UVs and normals shared independently."""
    def __init__(self):
        self.v, self.vt, self.vn = {}, {}, {}
        self.faces = []

    def _face(self, points, uv):
        points = tuple(points)
        if len(uv) == 4 and not hasattr(uv[0], '__len__'):
            l, t, r, b = uv
            uv = ((l, b), (r, b), (r, t), (l, t))
        a, b, c = points[:3]
        u, v, w = (b[i]-a[i] for i in range(3))
        x, y, z = (c[i]-a[i] for i in range(3))
        normal = (v*z-w*y, w*x-u*z, u*y-v*x)
        length = math.hypot(*normal)
        if length < 1e-12:
            return
        if not math.isfinite(length):
            raise ValueError('Invalid surface')
        n = self.vn.setdefault(tuple(round(i / length, 6) for i in normal), len(self.vn)+1)
        corners = []
        for p, (s, t) in zip(points, uv):
            pi = self.v.setdefault(tuple(p), len(self.v)+1)
            ti = self.vt.setdefault((s,1-t), len(self.vt)+1)
            corners.append(f'{pi}/{ti}/{n}')
        if len(corners) != len(points):
            raise ValueError('Missing UV')
        self.faces.append('f ' + ' '.join(corners[:3]))
        if len(points) == 4:
            self.faces.append(f'f {corners[0]} {corners[2]} {corners[3]}')

    def tri(self, points, uv=FULL):
        self._face(points, uv)

    def quad(self, points, uv=FULL):
        self._face(points, uv)

    def box(self, center, size, uv=FULL, yaw=0):
        x, y, z = center
        a, b, c = (i * .5 for i in size)
        cs, sn = math.cos(yaw), math.sin(yaw)
        ring = [(x+u*cs-v*sn,y+u*sn+v*cs) for u,v in ((-a,-b),(a,-b),(a,b),(-a,b))]
        lo = [(*p,z-c) for p in ring]
        hi = [(*p,z+c) for p in ring]
        for i in range(4):
            self.quad([lo[i-1],lo[i],hi[i],hi[i-1]],uv)
        self.quad(hi,uv)
        self.quad(lo[::-1],uv)

    def emit(self, link, out, name, texture, rough=.76, metal=0., emission=None, shadows=False,
             flags=4, normal_map=None, roughness_map=None):
        if not self.faces:
            raise ValueError('Empty surface '+name)
        if flags not in (4,8):
            raise ValueError('Decoration must not enter the scan layer')
        out = Path(out).resolve()
        out.mkdir(parents=True,exist_ok=True)
        name = 'market_'+name
        obj = out/(name+'.obj')
        material = out/'market.mtl'
        if not material.exists():
            material.write_text('newmtl surface\nKa 1 1 1\nKd 1 1 1\nKs .08 .08 .08\nNs 22\nillum 2\n')
        with obj.open('w', encoding='ascii') as fp:
            fp.write('mtllib market.mtl\no '+name+'\nusemtl surface\n')
            for values, fmt in [(self.v,'v %.8g %.8g %.8g\n'),(self.vt,'vt %.8g %.8g\n'),(self.vn,'vn %.7g %.7g %.7g\n')]:
                fp.writelines(fmt % item for item in values)
            fp.write('\n'.join(self.faces)+'\n')
        visual = ET.SubElement(link, 'visual', name=name)
        mesh = ET.SubElement(ET.SubElement(visual,'geometry'),'mesh')
        ET.SubElement(mesh,'uri').text = str(obj)
        mat = ET.SubElement(visual,'material')
        color = '1 1 1 1'
        if str(texture).startswith('#'):
            color = ' '.join(f'{c/255:.6f}' for c in bytes.fromhex(texture[1:]))+' 1'
            texture = None
        for key in ['ambient','diffuse']:
            ET.SubElement(mat,key).text = color
        pbr = ET.SubElement(ET.SubElement(mat,'pbr'),'metal')
        for key, val in [('roughness',rough),('metalness',metal)]:
            ET.SubElement(pbr,key).text = str(val)
        if emission:
            ET.SubElement(mat,'emissive').text = '.38 .38 .38 1'
        for key, filename in [('albedo_map',texture),('emissive_map',emission),
                              ('normal_map',normal_map),('roughness_map',roughness_map)]:
            if filename:
                ET.SubElement(pbr,key).text = str(out/filename)
        ET.SubElement(visual,'visibility_flags').text = str(flags)
        ET.SubElement(visual,'cast_shadows').text = str(shadows).lower()
        return visual


def font(size, bold=False):
    """For the optional asset rebuild only. Rendered atlases need no font install."""
    import os
    from PIL import ImageFont
    for path in (os.environ.get('G1_MAP_FONT'),
                 Path(__file__).resolve().parents[2]/'assets/market_v2/FenglinSC.ttf',
                 '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
                 'C:/Windows/Fonts/msyh.ttc'):
        if path and Path(path).is_file():
            face = ImageFont.truetype(path, int(size))
            try:
                face.set_variation_by_axes([760 if bold else 500])
            except (AttributeError, OSError):
                pass
            return face
    raise FileNotFoundError('Set G1_MAP_FONT to a CJK font for rebuilding the market atlases')
