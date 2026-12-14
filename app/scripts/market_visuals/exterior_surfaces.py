"""Original materials for Fenglin. No runtime font or external asset lookup."""
import math
import random

import numpy as np
from PIL import Image, ImageDraw

from .exterior_paving import _noise


def _tint(base, delta):
    return tuple(max(0, min(255, int(v+delta))) for v in base)


def _masonry(color, rng, block_width, block_height, joint):
    im = Image.new('RGB', (512,512), joint)
    d = ImageDraw.Draw(im)
    for i,y in enumerate(range(0,512,block_height)):
        for x in range(-block_width//2*(i%2),512,block_width):
            shade = _tint(color,rng.gauss(0,9))
            d.rectangle((x,y,x+block_width-2,y+block_height-2),fill=shade)
            d.line((x+1,y,x+block_width-3,y),fill=_tint(shade,18))
            d.line((x,y+block_height-2,x+block_width-2,y+block_height-2),fill=_tint(shade,-18))
    return im


def _timber(rng, color, spacing):
    im = Image.new('RGB',(512,512),color)
    d = ImageDraw.Draw(im)
    for x in range(0,512,spacing):
        c = _tint(color,rng.gauss(0,10))
        d.rectangle((x,0,x+spacing-1,511),fill=c)
        for j in range(spacing*2):
            a = x+rng.randrange(spacing)
            y = rng.randint(-100,511)
            d.line((a,y,a+rng.randrange(-2,3),y+rng.randrange(30,300)),fill=_tint(c,rng.gauss(0,9)))
        d.rectangle((x,0,x+2,511),fill=_tint(c,-52))
        d.line((x+3,0,x+3,511),fill=_tint(c,31))
    return im


def _window(rng, style):
    """A two-layer glazing material with sheers and reflected tree silhouettes."""
    im = Image.new('RGB',(512,512),'#243335')
    d = ImageDraw.Draw(im)
    if style == 'market':
        # Product display behind the shopfront.
        for y in (160,272,384,492):
            for j in range(18):
                x=j*28+6
                height=rng.randint(35,77)
                d.rounded_rectangle((x,y-height,x+21,y),3,
                    fill=rng.choice(('#ad6747','#d59649','#bfc07b','#9c4a38','#628969','#bdb9a2')))
                d.rectangle((x,y-height+8,x+21,y-height+14),fill='#e0c49a')
            d.rectangle((0,y,511,y+10),fill='#4f4638')
            d.rectangle((0,y,511,y+3),fill='#daa568')
        d.rectangle((15,40,497,49),fill='#f3d6a1')
    else:
        for x in range(512):
            if 114<x<359 and style=='blue':
                continue
            shade = math.sin(x/6)*12 + math.cos(x/13)*14 +math.cos(x/36)*15
            c = (169,135,93) if style=='honey' else (111,121,120)
            d.line((x,0,x,511),fill=_tint(c,shade))
        if style=='blue':
            d.rectangle((0,0,511,57),fill='#53636a')
            for y in range(0,57,11):
                d.line((0,y,511,y),fill='#a79c7c',width=3)
    reflection = Image.new('RGB',(512,512))
    d = ImageDraw.Draw(reflection)
    for v in range(512):
        tone = int(85*math.sin(v/174))
        d.line((0,v,511,v),fill=_tint((85,119,145),tone))
    for x in range(-50,560,22):
        y = 300+65*math.sin(x/80)
        for i in range(24):
            a,b = x+rng.gauss(0,28),y+rng.gauss(0,32)
            r = rng.uniform(4,20)
            d.ellipse((a-r,b-r,a+r,b+r),fill=_tint((53,80,67),rng.gauss(0,12)))
    d.polygon([(0,420),(230,372),(511,407),(511,512),(0,511)],fill='#405558')
    d.rectangle((362,230,369,511),fill='#394d52')
    reflectance = .32 if style=='market' else .63 if style=='blue' else .23
    return Image.blend(im,reflection,reflectance)


def _mechanical(kind, rng):
    im = Image.new('RGB',(512,512),'#27373f')
    d = ImageDraw.Draw(im)
    if kind=='solar':
        for y in range(0,512,64):
            for x in range(0,512,64):
                d.rounded_rectangle((x,y,x+62,y+62),6,fill=_tint((41,69,91),rng.randint(-4,5)),
                                    outline='#99b6c4',width=2)
                for a in range(x+9,x+64,8):
                    d.line((a,y+4,a,y+58),fill='#435e72')
        d.line((0,256,512,256),fill='#bdc2bf',width=5)
    if kind=='garage':
        for y in range(0,512,32):
            d.rectangle((0,y+2,511,y+30),fill=_tint((143,113,86),rng.randrange(-10,12)))
            d.line((0,y+3,511,y+3),fill='#c6a07f',width=2)
            d.line((0,y+30,511,y+30), fill='#554636',width=2)
        for x in range(28,455,116):
            d.rounded_rectangle((x,51,x+104,119),5,fill='#425964',outline='#2b3134',width=8)
            d.line((x+8,61,x+96,61),fill='#9fb1b7',width=3)
    if kind=='roof':
        for x in range(0,512,32):
            d.rectangle((x,0,x+28,511),fill=_tint((69,80,84),rng.randint(-4,4)))
            d.line((x,0,x,511),fill='#72818a',width=2)
            d.line((x+29,0,x+29,511),fill='#1e2b30',width=2)
    if kind=='city':
        for j in range(8):
            y = j*64
            d.rectangle((0,y,511,y+62),fill='#aab3b8')
            d.rectangle((0,y+55,511,y+62),fill='#838d92')
            for x in range(4,511,51):
                d.rectangle((x,y+9,x+38,y+49),
                            fill=rng.choice(('#637a84','#586772','#82929c','#b3a996')),
                            outline='#55656c',width=2)
                d.line((x+14,y+9,x+14,y+47),fill='#a9b2b8',width=3)
                d.line((x,y+9,x+34,y+9),fill='#485962',width=3)
    return im


def materials(out):
    rng = random.Random(761)
    np_rng = np.random.default_rng(62)
    materials = {
        'brick': _masonry((162,93,64),rng,54,18,'#bcaa95'),
        'smoke': _masonry((107,113,115),rng,64,20,'#d1c7b5'),
        'stone': _masonry((197,180,154),rng,96,48,'#766f66'),
        'shale': _masonry((84,96,94),rng,116,32,'#40494b'),
        'wood': _timber(rng,(172,113,65),40),
        'larch': _timber(rng,(114,77,52),20),
        'plaster': Image.new('RGB',(512,512),'#eae4d4'),
        'tiles': _masonry((130,76,59),rng,32,21,'#704d3d'),
        'bark': _timber(rng,(95,75,55),10),
    }
    materials.update((k,_window(rng,k)) for k in ('blue','honey','market'))
    materials.update((k,_mechanical(k,rng)) for k in ('solar','city','garage','roof'))
    atlas = Image.new('RGB',(2048,2048))
    coords = {}
    for i, (key, tile) in enumerate(materials.items()):
        pixels = np.array(tile,dtype=np.float32)
        x,y = i%4*512, i//4*512
        coords[key] = ((x+7)/2048,(y+7)/2048,(x+505)/2048,(y+505)/2048)
        bump = _noise(np_rng,(512,512),512,512)*(2 if key in ('blue','honey','market') else 7)
        bump += _noise(np_rng,(512,512),48,52)*3 + _noise(np_rng,(512,512),8,8)*3
        pixels += bump[:,:,None]
        if key in ('wood','plaster','brick','smoke','stone','blue','honey','market','shale','larch'):
            # Soft contact under roof, at reveals and along building footings.
            j = np.arange(512)
            fade = np.exp(-np.minimum(j,511-j)/25.)
            pixels *= (1.-.36*fade[:,None]-.12*fade[None,:])[:,:,None]
        atlas.paste(Image.fromarray(pixels.clip(0,255).astype(np.uint8)),(x,y))
    atlas.save(out/'avenue.jpg',quality=95,subsampling=0)
    return coords


def palette(out):
    swatches = {
        'ink':'#243135', 'clay':'#a54b34', 'linden':'#9baa52', 'gold':'#d39c57',
        'pine':'#124f45', 'pearl':'#f9f0dc', 'putty':'#b1ada1', 'honey':'#f6ca84',
        'steel':'#64737a','shadow':'#192526','wood':'#946038','stone':'#ded3bc',
        'leaf':'#51703e','fern':'#375840','sage':'#739849','petal':'#df6a3b',
    }
    tex = Image.new('RGB',(128,128))
    pen = ImageDraw.Draw(tex)
    coords = {}
    for i,(name,color) in enumerate(swatches.items()):
        x,y=i%4*32,i//4*32
        pen.rectangle((x,y,x+31,y+31),fill=color)
        coords[name]=((x+10)/128,(y+10)/128,(x+22)/128,(y+22)/128)
    tex.save(out/'enamel.png')
    return coords


def signs(out,kit):
    im = Image.new('RGB',(1024,512),'#144d42')
    d = ImageDraw.Draw(im)
    d.line((16,20,1008,20),fill='#dbb178',width=3)
    d.line((16,235,1008,235),fill='#dbb178',width=3)
    d.ellipse((54,49,210,205),fill='#f4e2ab')
    d.polygon([(148,160),(146,106),(179,82),(179,120)],fill='#417d47')
    d.polygon([(134,165),(90,130),(90,101),(134,127)],fill='#185844')
    d.line((131,179,156,104),fill='#195f40',width=7)
    d.text((487,98),'邻 里 超 市',font=kit.font(92,True),anchor='mm',fill='#fff0ce')
    d.text((488,183),'F E N G L I N   M A R K E T',font=kit.font(29,True),anchor='mm',fill='#e8bf78')
    d.line((760,62,760,194),fill='#d1aa66',width=2)
    d.text((878,102),'枫林街',font=kit.font(53,True),anchor='mm',fill='#fff4cd')
    d.text((878,170),'生鲜 · 日用',font=kit.font(30),anchor='mm',fill='#e8bf78')
    uv = {'store':(.005,.01,.995,.49)}
    for side in (-1,1):
        for i in range(4):
            key = ('N' if side==1 else 'S')+'0'+str(i+1)
            x, y = 256*i, (256 if side==1 else 384)
            d.rectangle((x,y,x+255,y+127),fill='#263338')
            d.rounded_rectangle((x+10,y+10,x+246,y+118),6,outline='#c8a575',width=3)
            d.text((x+128,y+58),key,font=kit.font(68,True),anchor='mm',fill='#ffeecc')
            uv[(side,i)] = ((x+4)/1024,(y+4)/512,(x+252)/1024,(y+124)/512)
    im.save(out/'avenue_signs.png')
    return uv


def atmosphere(link, out, kit):
    # Open, inward-facing band. Orbit cameras can still look down from above.
    # Two continuous repeats around the world avoid texture discontinuities.
    w,h = 2048,512
    rng = np.random.default_rng(625)
    haze = np.linspace(1.,0.,h,dtype=np.float32)[:,None]
    cloud = np.zeros((h,w),np.float32)
    for i, amplitude in enumerate((.68,.38,.25,.13,.067,.043,.023)):
        cloud += _noise(rng, (w,h), 13*2**i, 6*2**i)*amplitude
    cloud = np.clip((cloud-.27)*1.13,0,1)
    cloud *= np.clip((haze-.06)*6.,0,1)
    cloud *= np.sin(np.linspace(0,np.pi,w,dtype=np.float32)[None,:]).clip(0.,1.)**.28
    horizon = np.array((230,237,235),np.float32)
    blue = np.array((72,141,207),np.float32)
    sky = horizon + (blue-horizon)*np.power(haze,.63)[:,:,None]
    wisps = (np.array((250,249,238),np.float32) - sky)*cloud[:,:,None]*.76
    image = Image.fromarray((sky+wisps).clip(0,255).astype(np.uint8))
    image.save(out/'maple_sky.jpg',quality=94)
    sky_mesh = kit.Mesh()
    def point(angle,z):
        return 48*math.cos(angle),48*math.sin(angle),z
    count=192
    for i in range(count):
        a,b = math.tau*i/count, math.tau*(i+1)/count
        u = (i*2/count)%1.
        sky_mesh.quad([point(b,-1),point(a,-1),point(a,45),point(b,45)],(u+2/count,0,u,1))
    sky_mesh.emit(link,out,'avenue_sky','maple_sky.jpg',emission='maple_sky.jpg',rough=1.)
