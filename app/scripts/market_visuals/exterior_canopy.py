"""Street trees on the original colliders, plus a lighter tree line outside the map."""
from math import cos, sin, pi, hypot, tau
import random
import xml.etree.ElementTree as ET

from PIL import Image, ImageDraw

from .exterior_paving import TREES


def _leaves(out):
    # Cutouts share one RGBA atlas. Each has a twig structure and two-tone leaves.
    atlas = Image.new('RGBA', (1024,1024), (61,88,44,0))
    rng = random.Random(171)
    uv = []
    for i, base in enumerate(((65,114,47),(112,148,52),(188,94,35),(134,61,42))):
        img = Image.new('RGBA',(512,512),(*base,0))
        d = ImageDraw.Draw(img)
        for j in range(23):
            left = 1 if j%2 else -1
            x0 = 256
            y0 = 462-j*15
            x1 = x0+left*rng.uniform(90,193)*(1-.5*abs(11-j)/11)
            y1 = y0-rng.uniform(30,145)
            d.line((256,497,256,102),fill='#6f522b',width=5)
            d.line((x0,y0,x1,y1),fill='#6f522b',width=3)
            for k in range(14):
                v = k/13
                x = x0+(x1-x0)*v
                y = y0+(y1-y0)*v
                a = rng.uniform(-.6,.65) + (pi if left<0 else 0) + (-.9 if k%2 else .9)
                dx,dy = cos(a),sin(a)
                scale = rng.uniform(26,66)
                def at(u,w):
                    return (x+scale*(u*dx-w*dy),y+scale*(u*dy+w*dx))
                tone = rng.uniform(-32,34)+(256-y)*.08
                for s in (-1,1):
                    col = tuple(max(12,min(244,round(c+tone+s*9))) for c in base)
                    d.polygon([at(0,0),at(.35,s*.27),at(.63,s*.24),at(1,0)],fill=col)
        px,py = (i%2)*512,(i//2)*512
        atlas.paste(img,(px,py))
        uv.append(((px+6)/1024,(py+6)/1024,(px+506)/1024,(py+506)/1024))
    atlas.save(out/'canopy.png')
    return uv


def _branch(mesh, uv, a, b, r, tip, count=6):
    x,y,z = (m-n for m,n in zip(b,a))
    length = hypot(x,y,z)
    x,y,z = x/length,y/length,z/length
    planar = hypot(x,y)
    i,j = (1,0) if planar<.001 else (-y/planar,x/planar)
    # (i,j,0), axis x (i,j,0), axis give a right-handed frame.
    def rim(base, radius):
        points=[]
        for n in range(count):
            theta = n*tau/count
            u,v = radius*cos(theta),radius*sin(theta)
            points.append((base[0]+i*u-z*j*v,base[1]+j*u+z*i*v,base[2]+(x*j-y*i)*v))
        return points
    lo,hi = rim(a,r),rim(b,tip)
    for n in range(count):
        mesh.quad([lo[n-1],lo[n],hi[n],hi[n-1]],uv)


def _spray(mesh, uv, centre, width, yaw, pitch):
    x,y,z = centre
    c,s = cos(yaw),sin(yaw)
    def pt(u,v):
        dx = u*width
        dy = v*width*sin(pitch)
        return x+c*dx-s*dy,y+s*dx+c*dy,z+v*width*cos(pitch)
    mesh.quad([pt(-.5,-.5),pt(.5,-.5),pt(.5,.5),pt(-.5,.5)],uv)


def canopy(kit, link, out, bark_uv):
    rng = random.Random(2482)
    leaves = kit.Mesh()
    wood = kit.Mesh()
    patches = _leaves(out)
    for index,(x,y) in enumerate(TREES):
        amber = index in (1,4)
        # Original stems occupy .30 x .30 m. Lower wood stays in that prism.
        start = (x,y,.01)
        elbow = (x+.01,y-.01,1.85)
        tip = (x-.06,y+.02,3.53)
        _branch(wood,bark_uv,start,elbow,.147,.098,10)
        _branch(wood,bark_uv,elbow,tip,.1,.029,8)
        for n in range(17):
            yaw = n*2.399 + rng.uniform(-.30,.30)
            height = n/16
            reach = (1.-height**3)*rng.uniform(.89,1.25)
            point = (x+cos(yaw)*reach,y+sin(yaw)*reach,2.84+1.29*height+rng.uniform(-.1,.14))
            crotch = (x,y,2.15+.87*height)
            fork = (x+.65*cos(yaw)*reach,y+.65*sin(yaw)*reach,point[2]-.39)
            _branch(wood,bark_uv,crotch,fork,.05,.03)
            _branch(wood,bark_uv,fork,point,.03,.009)
            for j in range(3):
                theta = yaw+(j-1)*1.16
                bud = (point[0]+.26*cos(theta),point[1]+.26*sin(theta),point[2]+rng.uniform(.14,.42))
                _branch(wood,bark_uv,point,bud,.018,.006,4)
                for k in range(3):
                    color = 2*int(amber)+int(rng.random()<(.22 if amber else .41))
                    _spray(leaves,patches[color],bud,rng.uniform(.83,1.22),
                           theta+1.76*k,rng.uniform(-1.42,1.34))
    # Beyond the navigation bounds the distant canopy uses a single stem
    # and fewer branches. Leave the two visible approaches to the road open.
    tree_line = []
    for side in (-1,1):
        for j in range(-9,10):
            tree_line.append((j*3.28+rng.uniform(-.72,.72),side*rng.uniform(21.65,23.24)))
        for y in (-16,-12,-8,8,12,16):
            tree_line.append((side*rng.uniform(29.65,30.5),y+rng.uniform(-1.,1.)))
    for i,(x,y) in enumerate(tree_line):
        h = rng.uniform(4.5,7.8)
        _branch(wood,bark_uv,(x,y,0),(x,y,.84*h),.18,.045,5)
        for j in range(24):
            yaw = 2.4*j
            c = (x+cos(yaw)*1.1,y+sin(yaw)*1.1,h*(.47+.36*j/24))
            _spray(leaves,patches[(j%2)+2*(i%8==0)],c,2.95,yaw,rng.uniform(-.9,1.0))
    wood.emit(link,out,'tree_bark','avenue.jpg',rough=.94)
    visual = leaves.emit(link,out,'canopy','canopy.png',rough=.92)
    # Same Ogre 2 alpha pass as the existing tree assets. Do not paint the lidar.
    ET.SubElement(visual.find('material'),'double_sided').text = 'true'
    ET.SubElement(visual,'transparency').text = '0.001'
