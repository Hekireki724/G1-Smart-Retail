"""Original procedural surface maps, print artwork and light baking for the grocery hall."""
import math
import random
from functools import lru_cache

import numpy as np
from PIL import Image, ImageColor, ImageDraw, ImageFilter

from . import kit

font = lru_cache(maxsize=50)(kit.font)
RACKS = [
    ('A', 1.30, 3.30, 11.0, '饮品乳品', 'DAIRY  &  DRINKS', '#116673'),
    ('B', -4.45, .45, 4.7, '烘焙零食', 'BAKERY  &  SNACKS', '#ab4e23'),
    ('C', 4.30, .45, 5.0, '日化清洁', 'HOME  &  CARE', '#426946'),
    ('D', -1.35, -2.65, 10.9, '方便食品', 'PANTRY  &  GRAINS', '#9b3334'),
]
STANDS = [
    ('produce',-9,4,'时令果蔬','FARMERS  MARKET','#2b6442'),
    ('seafood',9,4,'海鲜水产','OCEAN  FRESH','#165677'),
    ('deli',-5,7,'熟食工坊','FRESH  DELI','#a23d26'),
    ('flowers',5,7,'花艺坊','FLOWER  STUDIO','#844362'),
    ('service',-8,-7,'服务台','INFORMATION','#115b57'),
]
INK = '#153d38'
BRASS = '#e1ac62'
MILK = '#fff5d9'
PALETTE = ('#46a6c2','#225594','#72a538','#794127','#cf2f21','#338ab8',
           '#f88819','#b53768','#e69b37','#b34420','#e9ae25','#41201c','#78974b',
           '#b03031','#31799e','#258771','#eb8060','#765581','#1165ab','#94ad28',
           '#e85523','#a8251c','#117466','#9c2e1a','#422526','#cd8341')


def label(draw, xy, text, px, color=MILK, bold=True):
    draw.text(xy,text,font=font(px,bold),anchor='mm',fill=color)


def leaves(d, x, y, size, color=BRASS):
    for sign in (-1,1):
        pts = []
        for i in range(24):
            a=i*math.pi/12
            u,v=(.50+.5*math.cos(a))*size, .22*math.sin(a)*size
            pts.append((x+sign*(u+v),y-u+v+sign*.15*size))
        d.polygon(pts,fill=color)


def tilemap(out):
    # 120 texels / m. Shadows are baked from the actual fixture footprints.
    scale = 120
    w,h=24*scale,20*scale
    rng = np.random.default_rng(28)
    rand = random.Random(426)
    base = np.zeros((h,w),dtype=np.float32)
    for pitch,amp in ((120,3.0),(63,2.3),(10,2.3),(2,2.8),(1,2.0)):
        patch = rng.normal(0,amp,(h//pitch,w//pitch)).astype(np.float32)
        base += np.asarray(Image.fromarray(patch).resize((w,h),Image.Resampling.BILINEAR))
    base += rng.uniform(-4,4,(20,24)).repeat(scale,axis=0).repeat(scale,axis=1)
    base[:,::scale] -= 36
    base[::scale] -= 36
    base[:,1::scale] += 9
    base[1::scale] += 9
    # Inlaid perimeter border and softly lit polished porcelain.
    y,x=np.ogrid[:h,:w]
    x=x.astype(np.float32)/scale-12
    y=10-y.astype(np.float32)/scale
    edge=np.minimum(12-np.abs(x),10-np.abs(y))
    base -= 48*np.exp(-edge*4)
    base -= 26*((edge>.67)&(edge<.81))
    base += 12*np.cos(math.pi*(x+.1)/2)*np.cos(math.pi*y/2)
    base += 21*np.exp(-((x-1)**2/9+(y+9)**2/9))
    image=Image.fromarray(np.clip(base[:,:,None]+np.array([207,199,181],np.float32),0,255).astype(np.uint8))
    d=ImageDraw.Draw(image,'RGBA')
    for _ in range(112000):
        u,v=rand.randrange(w),rand.randrange(h)
        s=rand.choice([1,1,1,2,3])
        d.polygon([(u,v),(u+1,v+s),(u+s+1,v+1)],rand.choice([(93,84,68,45),(247,245,233,80),(61,58,57,45)]))
    def p(a,b):return (round((12+a)*scale),round((10-b)*scale))
    def rect(a,b,c,e):return (*p(a,e),*p(c,b))
    for a,b,c,e in [(0,-9.1,3.8,1.45),(9,-8.32,2.48,.89)]:
        d.rounded_rectangle(rect(a-c/2,b-e/2,a+c/2,b+e/2),9,INK)
        for i in range(-round(c*55),round(c*55),4):
            u,v=p(a,b)
            d.line((u+i,v-e*50,u+i,v+e*50),'#25504a',2)
        d.rounded_rectangle(rect(a-c*.48,b-e*.44,a+c*.48,b+e*.44),6,outline=BRASS,width=2)
    label(d,p(0,-8.93),'枫 林 街',51)
    label(d,p(0,-9.37),'F E N G L I N     M A R K E T',20,BRASS)
    label(d,p(9,-8.32),'电 梯   /   2 F',25)
    for code,a,b,length,cn,en,color in RACKS:
        for side in (-1,1):
            u,v=p(a+side*(length/2-.47),b-1.10)
            d.ellipse((u-44,v-44,u+44,v+44),color)
            d.ellipse((u-40,v-40,u+40,v+40),outline=MILK,width=2)
            label(d,(u,v-3),code,49)
        d.rounded_rectangle(rect(a-length*.5,b-.52,a+length*.5,b+.52),9,outline=color,width=5)
    anchors=[(a,b,l,.79) for _,a,b,l,*_ in RACKS]+[(a,b,3.4,1.1) for _,a,b,*_ in STANDS]+[(5.21,-5.48,3,.68)]
    # Several penumbra sizes avoid a uniform hard outline at the toe kick.
    for dx,dy,r,amount in ((.25,.25,32,92),(.062,.08,14,107),(0,0,7,122)):
        shade=Image.new('L',image.size)
        pen=ImageDraw.Draw(shade)
        for a,b,c,e in anchors:
            pen.rectangle(rect(a-c/2+dx,b-e/2+dy,a+c/2+dx,b+e/2+dy),amount)
        image=Image.composite(Image.new('RGB',image.size,'#28251e'),image,shade.filter(ImageFilter.GaussianBlur(r)))
    # Broad pools of light in the aisles, with a darker apron under each cabinet.
    light=Image.new('L',image.size)
    pen=ImageDraw.Draw(light)
    for a,b,c,e in anchors:
        pen.rectangle(rect(a-c/2,b-e/2-.08,a+c/2,b+e/2+.09),72)
    image=Image.composite(Image.new('RGB',image.size,'#483426'),image,light.filter(ImageFilter.GaussianBlur(14)))
    image.save(out/'porcelain.jpg',quality=96,subsampling=0)


class Atlas:
    """Padded regions prevent adjacent art from bleeding into distant mip levels."""
    def __init__(self,w,h,base=INK):
        self.image=Image.new('RGB',(w,h),base)
        self.uv={}

    def add(self,name,x,y,w,h,paint):
        image=Image.new('RGB',(w,h),INK)
        paint(image, ImageDraw.Draw(image))
        self.image.paste(image,(x,y))
        W,H=self.image.size
        self.uv[name]=((x+3)/W,(y+3)/H,(x+w-3)/W,(y+h-3)/H)


def surfaces(out):
    atlas=Atlas(2048,2048)
    rng = np.random.default_rng(159)
    tones=[INK,MILK,BRASS,'#243232','#8e572e','#54645b','#da9953','#82974b','#4a6a32',
           '#d84427','#fdac2c','#f9d770','#968569','#e9c695','#80b3bd','#afd6dd',
           '#f8faf5','#922b37','#647774','#c5d4ce','#295b49','#996247','#837b6e',
           '#4c4234','#201f1f','#bfae85','#d28a43','#b48259','#447681','#ec8f87',
           '#d74758','#f6ce9d',*(r[-1] for r in RACKS),*(s[-1] for s in STANDS),*PALETTE]
    for i,tone in enumerate(dict.fromkeys(tones)):
        x=i%16*128
        y=i//16*128
        def pigment(im,d):
            r,g,b=ImageColor.getrgb(tone)
            for j in range(128):
                gain=.85+.16*math.sin(math.pi*j/145+.15)+.04*math.cos(j/19)
                d.line((0,j,127,j),tuple(round(v*gain) for v in (r,g,b)))
        atlas.add(tone,x,y,128,128,pigment)
    def grain(im,d):
        y,x=np.indices((384,1024))
        wave=y+2*np.sin(.024*x+.076*y)+2*np.sin(.009*x+.25*y)
        knots=np.sin(.54*wave)+.6*np.sin(.21*wave)
        var=knots*6+rng.normal(0,3,x.shape)+rng.normal(0,6,(384,1))
        var += np.where(y%64<2,-32,0)
        im.paste(Image.fromarray(np.clip(var[:,:,None]+np.array([179,119,72]),0,255).astype(np.uint8)))
    atlas.add('oak',0,640,1024,384,grain)
    def slats(im,d):
        for j in range(0,1024,32):
            d.rectangle((j,0,j+31,383),'#563721')
            for u in range(25):
                k=int(19*math.cos(u/11)+10*math.sin(j*.22))
                d.line((j+u,0,j+u,383),fill=(179+k,123+k,78+k))
            d.line((j+1,0,j+1,383),fill='#e6b27d',width=2)
            for k in range(9):
                x=j+int(rng.integers(2,24))
                d.line((x,int(rng.integers(0,352)),x,int(rng.integers(30,384))),fill='#b27b46')
    atlas.add('flute',1024,640,1024,384,slats)
    def tile(im,d):
        for y in range(0,512,128):
            for x in range(0,1024,48):
                c=int(rng.integers(-9,10))
                d.rounded_rectangle((x+1,y+1,x+46,y+126),5,(24+c,84+c,73+c))
                d.line((x+4,y+4,x+4,y+121),fill='#538678',width=2)
                d.line((x+5,y+4,x+42,y+4),fill='#679083',width=2)
    atlas.add('ceramic',0,1024,1024,512,tile)
    def steel(im,d):
        for i in range(1024):
            color=round(138+42*math.sin(i*.009)+22*math.sin(i*.018)+rng.normal(0,5))
            d.line((i,0,i,512),(color,color+6,color+7))
    atlas.add('alloy',1024,1024,1024,512,steel)
    def mountain(im,d):
        d.rectangle((0,0,2048,512),'#efdba5')
        d.ellipse((1390,38,1690,338),'#ee8b49')
        for i,c in enumerate(['#d4b982','#9ea36e','#598473','#256057','#103f39']):
            pts=[(j,235+i*61+50*math.sin(j/157+i*1.6)+21*math.cos(j/83-i*1.8)+6*math.sin(j*.063)) for j in range(0,2060,4)]
            d.polygon(pts+[(2048,512),(0,512)],c)
        for x,y in [(400,100),(500,70),(610,140),(1120,127),(1206,77)]:
            d.line((x-30,y-7,x,y+7,x+32,y-9),fill=INK,width=5)
    atlas.add('hills',0,1536,2048,512,mountain)
    atlas.image.save(out/'finishes.png')
    return atlas.uv


def lettering(out):
    art = Atlas(2048,2048)
    for i, (key,cn,en,color) in enumerate([(v[0],*v[4:]) for v in RACKS]+[(s[0],*s[3:]) for s in STANDS]+[
            ('lift','电梯  ·  二楼','ELEVATOR    /    2F',INK),
            ('pay','自助收银','SELF CHECKOUT',INK), ('entry','欢迎光临','WELCOME',INK)]):
        def sign(im,d):
            d.rectangle((0,0,1024,240),color)
            d.rounded_rectangle((13,13,1010,226),14,outline='#f7d09a',width=4)
            if len(key)==1:
                label(d,(140,112),key,161)
            else:
                leaves(d,144,166,76)
            d.line((267,46,267,194),BRASS,4)
            label(d,(633,85),' '.join(cn),86)
            label(d,(633,177),en,37,BRASS)
        art.add(key,i%2*1024,i//2*240,1024,240,sign)
    def name(im,d):
        leaves(d,283,382,166)
        label(d,(1220,191),'枫 林 街   ·   邻 里 超 市',128)
        label(d,(1220,362),'F E N G L I N      M A R K E T      /      1 F',57,BRASS)
        d.rectangle((19,19,2027,491),outline=BRASS,width=5)
    art.add('logo',0,1440,2048,512,name)
    art.image.save(out/'lettering.png')
    return art.uv


def packaging(out, items):
    art = Atlas(2048,2048,MILK)
    for i,product in enumerate(items):
        c=PALETTE[i]
        def front(im,d):
            d.rectangle((0,0,255,383),c)
            d.polygon([(0,140),(256,166),(256,360),(0,330)],MILK)
            leaves(d,128,70,37)
            label(d,(128,106),'F E N G L I N',26)
            d.ellipse((77,237,181,335),fill=c)
            d.arc((91,246,169,316),0,170,fill=MILK,width=6)
            leaves(d,128,290,23,MILK)
            label(d,(128,193),product['name'],min(53,217//len(product['name'])),INK)
            label(d,(128,353),'MARKET    /    '+str(i+1).zfill(2),18)
            d.rectangle((7,7,248,376),outline=BRASS,width=2)
        def ticket(im,d):
            d.rectangle((0,0,256,128),MILK)
            d.rectangle((0,0,54,128),c)
            label(d,(27,59),str(i+1).zfill(2),30)
            label(d,(154,38),product['name'],min(37,180//len(product['name'])),INK)
            label(d,(154,89),product['source_item'][5]+'   /   '+str(i+1).zfill(2),30,c)
        left=i%8*256
        art.add(product['kind'],left,i//8*384,256,384,front)
        art.add(product['kind']+'_ticket',left,1536+i//8*128,256,128,ticket)
    art.image.save(out/'prints.png')
    return art.uv


def equipment(out):
    """Vertical gradients integrate strip lights and shelf contact shade into pegboard."""
    atlas=Atlas(2048,1024)
    def shelf(im,d):
        for y in range(512):
            k=int(105+46*math.sin(math.pi*(y/510)**.72)-67*math.exp(-((y-510)/50)**2))
            d.line((0,y,1024,y),fill=(k+22,k+14,k))
        for x in range(14,1024,34):
            for y in range(16,512,32):
                d.ellipse((x-3,y-2,x+3,y+5),'#d1ba99')
                d.ellipse((x-3,y-4,x+3,y+3),'#514236')
        for y in [5,490]:
            d.line((0,y,1024,y),fill='#615446',width=8)
    def screen(im,d):
        d.rectangle((0,0,1024,512),'#092e32')
        d.rectangle((0,0,1024,84),'#26645f')
        leaves(d,62,59,28)
        label(d,(218,39),'枫林街   /   收银',32)
        label(d,(902,38),'POS   01',30,BRASS)
        d.rounded_rectangle((34,110,618,475),22,'#f4edd9')
        label(d,(319,197),'自 助 结 账',57,INK)
        label(d,(319,293),'请 扫 描 商 品',37,INK)
        for i in range(41):
            x=140+i*9
            d.rectangle((x,358,x+1+(3*i%7),418),fill=INK)
        for j in range(3):
            for i in range(3):
                u,v=653+i*116,111+j*91
                d.rounded_rectangle((u,v,u+101,v+81),10,'#376160')
                label(d,(u+51,v+36),str(j*3+i+1),42)
        d.rounded_rectangle((653,391,987,475),12,BRASS)
        label(d,(814,430),'确     认',42,INK)
    def led(im,d):
        d.rectangle((0,0,2048,512),'#344442')
        for y in range(0,512,128):
            d.rectangle((0,y+7,2048,y+119),'#84908c')
            for x in range(0,2048,48):
                d.rectangle((x,y+12,x+41,y+114),'#abb5af')
        for x in (320,1728):
            d.ellipse((x-114,142,x+114,370),'#465652',outline='#bec7be',width=7)
            for r in range(15,112,16):
                d.ellipse((x-r,256-r,x+r,256+r),outline='#7e8d82',width=5)
    atlas.add('board',0,0,1024,512,shelf)
    atlas.add('pos',1024,0,1024,512,screen)
    atlas.add('vent',0,512,2048,512,led)
    atlas.image.save(out/'equipment.png')
    return atlas.uv
