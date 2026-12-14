"""Fenglin Street. Replace RGB finishes, preserving lidar proxies and physical fixtures."""
from math import cos, sin, tau
import random

from . import exterior_surfaces
from .exterior_paving import LOTS, paving
from .exterior_canopy import canopy


class Block:
    """Group walls, hardware, lettering and glazing by PBR finish."""

    def __init__(self,kit,out):
        self.wall, self.metal, self.sign, self.glass = (kit.Mesh() for _ in range(4))
        self.mat = exterior_surfaces.materials(out)
        self.uv = exterior_surfaces.palette(out)
        self.labels = exterior_surfaces.signs(out,kit)
        self.rng = random.Random(1884)

    def box(self,center,size,color):
        if color in self.uv:
            self.metal.box(center,size,self.uv[color])
        else:
            self.wall.box(center,size,self.mat[color])

    def pane(self,center,normal,w,h,color):
        x,y,z = center
        dx,dy = normal
        points=[(x-dy*u*w,y+dx*u*w,z+v*h) for u,v in ((-.5,-.5),(.5,-.5),(.5,.5),(-.5,.5))]
        if color in self.labels:
            self.sign.quad(points,self.labels[color])
        elif color in ('honey','market','blue'):
            self.glass.quad(points,self.mat[color])
        else:
            self.wall.quad(points,self.mat[color])

    def write(self,link,out):
        self.wall.emit(link,out,'townhouses','avenue.jpg',rough=.84)
        self.metal.emit(link,out,'metalwork','enamel.png',rough=.57,metal=.18)
        self.glass.emit(link,out,'fenestration','avenue.jpg',rough=.32,metal=.1)
        self.sign.emit(link,out,'street_signs','avenue_signs.png',rough=.61,emission='avenue_signs.png')


class House:
    """Local x is world east, d projects towards the road on either row."""

    def __init__(self,block,x,side,number):
        self.b,self.x,self.s,self.i = block,x,side,number
        self.type = (number+int(side>0))%4
        self.accent = ('brick','smoke','larch','stone')[self.type]
        self.render = ('plaster','plaster','stone','plaster')[self.type]
        self.reveal = 0.

    def box(self,x,d,z,w,depth,height,color):
        self.b.box((self.x+x,self.s*(8+self.reveal-d),z),(w,depth,height),color)

    def panel(self,x,d,z,w,h,color):
        self.b.pane((self.x+x,self.s*(8+self.reveal-d),z),(0,-self.s),w,h,color)

    def ground_floor(self,height,reveal,color):
        # Recess the ground storey. Finished openings meet the box collider
        # at |y|=8 and the back face stays fixed at |y|=14.
        self.box(0,-3-reveal/2,height/2,8,6-reveal,height,color)
        self.reveal = reveal

    def window(self,x,z,w,h,n=2,tone='blue'):
        self.box(x,.013,z,w+.17,.046,h+.16,'shadow')
        self.box(x,.058,z,w+.055,.076,h+.06,'ink')
        self.panel(x,.099,z,w-.05,h-.03,tone)
        self.box(x,.093,z-h/2-.044,w+.25,.22,.09,'putty')
        for i in range(1,n):
            self.box(x-w/2+i*w/n,.116,z,.033,.049,h,'ink')
        self.box(x,.117,z+h*.25,w,.046,.045,'ink')

    def sides(self):
        for flank in (-1,1):
            for z in (1.61,4.07):
                for dy in (-1.4,1.4):
                    for x, y, normal in ((4*flank,11+dy,(flank,0)),(1.6*dy,14,(0,self.s))):
                        nx,ny = normal
                        xx,yy = self.x+x,y*self.s
                        def trim(depth, height, w, h, z0, color):
                            size = (height,w,h) if nx else (w,height,h)
                            self.b.box((xx+depth*nx,yy+depth*ny,z0),size,color)
                        trim(.005,.036,1.58,1.42,z,'ink')
                        self.b.pane((xx+.025*nx,yy+.025*ny,z),normal,1.43,1.28,'blue')
                        trim(.04,.038,.06,1.28,z,'ink')
                        trim(.043,.095,1.67,.085,z-.74,'putty')

    def porch(self):
        # Doors and garages align to x+2 and x-1.9 on BOTH rows, even when
        # the label faces south. The receiving table occupies x+1.25, d=.38.
        self.box(-1.89,.012,1.19,3.55,.065,2.38,'shadow')
        self.panel(-1.89,.048,1.13,3.31,2.19,'garage')
        self.box(-1.89,.045,2.39,3.77,.18,.093,'putty')
        self.box(-1.89,.007,.058,3.35,.105,.105,'ink')
        self.box(2.01,.022,1.18,1.36,.074,2.36,'ink')
        self.panel(2.01,.066,1.15,1.1,2.2,'wood')
        self.box(2.39,.09,1.14,.059,.063,.62,'gold')
        self.box(1.76,.085,1.49,.21,.038,1.21,'ink')
        self.panel(1.76,.111,1.49,.146,1.14,'blue')
        self.box(2.02,.314,2.51,2.38,.73,.16,'ink')
        self.box(2.02,.676,2.50,2.36,.03,.048,'gold')
        self.box(.87,.04,1.65,.73,.09,.36,'ink')
        self.panel(.87,.094,1.65,.707,.342,(self.s,self.i))
        self.box(3.37,.037,1.84,.2,.094,.49,'ink')
        self.box(3.37,.105,1.84,.152,.072,.27,'honey')
        for x in (.42,3.82):
            self.box(x,.014,1.32,.068,.061,2.64,'gold')
        # Recessed exterior lamp with louvres and narrow timber door jambs.
        for z in (1.79,1.89):
            self.box(3.37,.133,z,.173,.017,.022,'ink')
        for x in (1.327,2.692):
            self.box(x,.077,1.16,.036,.094,2.31,'wood')
        if self.type in (0,3):
            for k in range(8):
                self.box(2.835+k*.118,.067,1.12,.055,.08,2.19,'wood')
        for x in (-3.867,-.019):
            self.box(x,.067,1.175,.175,.136,2.349,'ink')
        self.reveal=0.
        # Keep the actual parcel table and its upper surface. Mark only its front panel.
        self.panel(1.25,.453,.493,.335,.164,(self.s,self.i))

    def balcony(self,x,width):
        self.box(x,.27,2.79,width,.66,.156,'putty')
        self.box(x,.29,2.72,width+.04,.67,.071,'ink')
        self.box(x,.592,3.64,width,.046,.063,'wood')
        count = round(width/.15)
        for j in range(count+1):
            xx = x+width*(j/count-.5)
            self.box(xx,.59,3.244,.024,.029,.77,'ink')
        for a in (-1,1):
            self.box(x+a*width/2,.303,3.64,.052,.59,.064,'ink')
        # Recessed window boxes. Leaves lie entirely above the second-storey slab.
        for planter in (-.29,.29):
            xx = x+planter*width
            self.box(xx,.438,3.04,.93,.229,.358,'clay')
            self.box(xx,.438,3.215,.96,.24,.048,'wood')
            self.box(xx,.438,3.24,.85,.196,.032,'shadow')
            for i in range(18):
                self.plant(xx+i*.046-.4,.443,3.238)

    def plant(self,x,d,z):
        rng = self.b.rng
        for i in range(5):
            theta = tau*i/5 + rng.uniform(-.46,.46)
            dx,dy = cos(theta),sin(theta)
            h = rng.uniform(.098,.275)
            color = rng.choice(('sage','fern','linden','leaf','leaf','leaf','petal'))
            def tip(u,v,t):
                return (self.x+x+u*dx-v*dy,self.s*(8-d)+u*dy+v*dx,z+t*h)
            blade = [tip(0,0,0),tip(.026,-.03,.77),tip(.11,0,1),tip(.026,.03,.77)]
            self.b.metal.quad(blade,self.b.uv[color])
            self.b.metal.quad(blade[::-1],self.b.uv[color])

    def pitched(self):
        # Continuous ridge with returned eaves, glazed roof lights and metal cap.
        z0,z1 = 5.46,6.94
        m = self.b.wall
        tex = 'tiles' if self.type==0 else 'roof'
        for left in (-1,1):
            x0,x1 = self.x+min(0,4.25*left),self.x+max(0,4.25*left)
            low,high = (z0,z1) if left<0 else (z1,z0)
            y0,y1 = self.s*11-3.33,self.s*11+3.33
            for k in range(2):
                a,b = y0+(y1-y0)*k/2,y0+(y1-y0)*(k+1)/2
                m.quad([(x0,a,low),(x1,a,high),(x1,b,high),(x0,b,low)],self.b.mat[tex])
                m.quad([(x0,b,low-.14),(x1,b,high-.14),(x1,a,high-.14),(x0,a,low-.14)],self.b.mat['larch'])
            for y in (y0,y1):
                points=[(x0,y,low-.14),(x1,y,high-.14),(x1,y,high),(x0,y,low)]
                self.b.metal.quad(points if y==y0 else points[::-1],self.b.uv['ink'])
            self.box(left*4.22,-3,5.375,.103,6.78,.188,'ink')
            self.box(left*3.91,.042,2.7,.089,.114,5.4,'steel')
            for yy in (-1.27,1.27):
                def glass(offset,dx,dy):
                    xc = 2.1*left
                    pts=[]
                    for u,v in ((-1,-1),(1,-1),(1,1),(-1,1)):
                        x=xc+u*dx
                        z=z1-(z1-z0)*abs(x)/4.25+offset
                        pts.append((self.x+x,self.s*11+yy+v*dy,z))
                    return pts
                self.b.metal.quad(glass(.032,.71,.55),self.b.uv['ink'])
                self.b.glass.quad(glass(.047,.641,.48),self.b.mat['blue'])
                self.b.metal.quad(glass(.058,.64,.017),self.b.uv['steel'])
        self.box(0,-3,z1,.15,6.71,.087,'steel')
        for y in (8,14):
            pts=[(self.x-4,y*self.s,5.373),(self.x+4,y*self.s,5.373),(self.x,y*self.s,z1-.083)]
            if (y==8) != (self.s==1):
                pts.reverse()
            l,t,r,b = self.b.mat['larch']
            m.tri(pts,[(l,b),(r,b),((l+r)/2,t)])
        for i in range(9):
            self.box(0,.062,5.741+i*.083,1.584-i*.114,.102,.044,'ink')
        self.box(-2.9,-4.88,6.19,.68,.77,1.73,'brick')
        self.box(-2.9,-4.88,7.08,.81,.86,.113,'ink')

    def flat(self):
        self.box(0,-3,5.429,8.21,6.16,.12,'ink')
        self.box(0,-3,5.49,7.96,5.92,.044,'stone')
        for k in (-1,1):
            self.box(3.96*k,-3,5.63,.135,6.11,.327,'putty')
            self.box(0,-3+3*k,5.63,8.04,.115,.327,'putty')
            self.box(3.96*k,-3,5.81,.167,6.18,.042,'ink')
            self.box(0,-3+3*k,5.81,8.11,.156,.042,'ink')
        for row in (1.85,4.17):
            for col in range(3):
                x = 1.25*col-3.07
                self.box(x,-row,5.615,1.21,2.08,.151,'steel')
                self.box(x,-row,5.703,1.134,2.022,.039,'solar')
        if self.s==1 and self.i==3:
            for x in (1.2,2.85):
                for row in (1.42,3.95):
                    self.box(x,-row,5.908,1.26,1.56,.78,'putty')
                    self.box(x,-row,6.27,1.32,1.62,.142,'steel')
                    for j in range(8):
                        self.box(x+.144*j-.52,-row,6.35,.083,1.38,.03,'ink')
        else:
            for x in (.6,3.38):
                for row in (1.16,4.52):
                    self.box(x,-row,6.26,.118,.118,1.52,'wood')
                self.box(x,-2.86,6.99,.157,3.69,.156,'ink')
            for j in range(14):
                self.box(1.99,-1-.286*j,7.13,3.18,.142,.127,'wood')
            self.box(2,-4.66,5.81,2.19,.55,.51,'shale')
            for j in range(25):
                self.plant(1+j*.08,-4.66,6.07)

    def market(self):
        self.ground_floor(5.34,.27,'brick')
        self.box(0,.012,2.05,7.84,.065,4.1,'pine')
        for x in (-2.49,2.49):
            self.window(x,1.385,2.46,2.43,3,'market')
        for x in (-.519,.519):
            self.window(x,1.31,.963,2.51,1)
            direction = -1 if x>0 else 1
            self.box(x+direction*.314,.18,1.29,.045,.087,.733,'gold')
        for x in (-3.76,-1.14,1.14,3.76):
            self.box(x,.126,1.371,.164,.268,2.742,'wood')
        for x in (-3.93,3.93):
            self.box(x,.13,2.67,.14,.273,5.34,'brick')
        self.reveal=0.
        self.box(0,.395,2.895,8.12,1.451,.18,'ink')
        self.box(0,1.085,2.899,8.1,.083,.081,'gold')
        self.box(0,.116,3.976,7.72,.319,1.755,'pine')
        self.panel(0,.288,3.973,6.87,1.681,'store')
        for i in range(30):
            self.box(-3.885+i*.268,.31,5.071,.124,.321,.32,'wood')
        self.sides()
        self.flat()

    def build(self):
        if (self.s,self.i)==(1,3):
            self.market()
            return
        # Exactly 8 x 6 m footprint. Offset second-storey material breaks and bays.
        self.ground_floor(2.7,.135,self.accent)
        self.box(0,-2.9325,.104,8.04,5.905,.203,'steel')
        self.porch()
        self.box(0,-3,4.05,8,6,2.7,self.render)
        self.box(0,-3,2.69,8.1,6.1,.13,'stone')
        self.box(0,-3,5.327,8.08,6.1,.132,'ink')
        self.box(-1.86,-.02,4.015,4.04,.061,2.43,'stone' if self.type==2 else self.accent)
        self.sides()
        if self.type<2:
            self.window(-1.84,4.062,3.29,1.91,4)
            self.window(2.09,4.002,2.13,1.91,2,'honey')
            self.balcony(-1.84,3.736)
        else:
            self.window(1.929,4.035,2.865,1.978,3)
            self.balcony(1.92,3.34)
            for x in (-2.79,-.888):
                self.window(x,4.04,1.31,1.576,2,'honey' if self.type==3 else 'blue')
        for j in range(6):
            self.box(.194+j*.068,.125,4.034,.04,.137,2.302,'wood')
        for x in (-3.91,3.91):
            self.box(x,.061,4.025,.117,.145,2.46,'wood')
        if self.type%2:
            self.flat()
        else:
            self.pitched()


def _background(b):
    # All new solids are behind the playable map: |x|>26 or |y|>18.
    for side in (-1,1):
        for i in range(-5,6):
            x = i*9.53
            y = side*b.rng.uniform(27.51,33.8)
            w = b.rng.uniform(7.5,9.3)
            height = b.rng.uniform(8.7,18.3)
            b.box((x,y,height/2),(w,7.6,height),'city')
            b.box((x,y,height),(w+.22,7.8,.32),'steel')
            b.box((x-1,y,height+.65),(3,3,1.32),'putty')
        for i in (-2,-1,1,2):
            y = i*9.62
            h = b.rng.uniform(7.8,15.)
            b.box((side*36.1,y,h/2),(8.,8.2,h),'city')
            b.box((side*36.1,y,h),(8.1,8.42,.44),'steel')
        # End the vista at the next intersection.
        b.box((side*44,0,6.2),(5.75,12.7,12.4),'city')
        b.box((side*44,0,12.41),(5.86,12.89,.319),'steel')
        for x in range(-26,27,2):
            b.box((x,side*18.95,.46),(1.981,.34,.91),'larch')
            b.box((x,side*18.95,.945),(2.,.36,.091),'ink')
        for y in (-4.19,4.19):
            x=side*28.4
            b.box((x,y,2.8),(.156,.156,5.6),'ink')
            b.box((x,y*.878,5.51),(.133,1.24,.091),'steel')
            b.box((x,y*.752,5.42),(.38,.607,.077),'pearl')
    b.box((0,0,-.123),(115.,92.,.196),'fern')


def upgrade(root,out,kit):
    link = root.find(".//link[@name='fixtures']")
    if link is None:
        raise ValueError('Fenglin Street requires the active fixtures link')
    out.mkdir(exist_ok=True,parents=True)
    # Existing slatted benches and all seven parcel shelves remain in place.
    # For every replaced surface the original ray-casting proxy is preserved.
    kit.hide(link,lambda name: name.startswith(('house_','tree_','main_road','driveway','crosswalk',
                                               'road_dash','sidewalk','curb','paving_')) or
             (name.startswith('course_finish_') and not name.startswith('course_finish_bench_')))
    paving(kit,link,out)
    block = Block(kit,out)
    for side in (-1,1):
        for i,x in enumerate(LOTS):
            House(block,x,side,i).build()
    _background(block)
    block.write(link,out)
    canopy(kit,link,out,block.mat['bark'])
    exterior_surfaces.atmosphere(link,out,kit)
