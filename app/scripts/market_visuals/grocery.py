"""Fenglin grocery hall. The static packages are constructed from the physical SDF."""
import json
import math
from pathlib import Path
import random
import re

from .grocery_art import RACKS, STANDS, MILK, BRASS, INK, PALETTE
from . import grocery_art as art
from codex_g1.shelf_stock import UPPER_DECK_Z


def wall(mesh, uv, x, y, z, width, height, yaw=0):
    a,b=math.cos(yaw)*width/2,math.sin(yaw)*width/2
    lo,hi=z-height/2,z+height/2
    mesh.quad([(x-a,y-b,lo),(x+a,y+b,lo),(x+a,y+b,hi),(x-a,y-b,hi)],uv)


def lathe(mesh, uv, x,y,z, rx,ry, profile, sides=10):
    def ring(h,r):
        return [(x+rx*r*math.cos(math.tau*i/sides),y+ry*r*math.sin(math.tau*i/sides),z+h)
                for i in range(sides)]
    low=ring(*profile[0])
    for layer in profile[1:]:
        high=ring(*layer)
        for i in range(sides):
            mesh.quad([low[i-1],low[i],high[i],high[i-1]],uv)
        low=high
    for i in range(1,sides-1):
        mesh.tri([low[0],low[i],low[i+1]],uv)


def cases(link, material, labels, surfaces, prints, items):
    # No decorative duplicates in the reach volume. Only static facings exist here.
    colors={p['kind']:PALETTE[i] for i,p in enumerate(items)}
    count=0
    for c in link.findall('collision'):
        m=re.fullmatch(r'display_rack_.+_[fr]_\d+_(.+)_display_body_collision',c.get('name'))
        if not m:
            continue
        count+=1
        kind=m.group(1)
        x,y,z,_,_,yaw=map(float,c.findtext('pose').split())
        w,d,h=map(float,c.findtext('geometry/box/size').split())
        base=z-h*.5
        tone=surfaces[colors[kind]]
        bottles=kind.endswith(('_water','_bottle','_soap')) or kind in ('soy_sauce','shampoo','detergent')
        cans=kind.endswith(('_can','_cup')) or kind in ('cup_noodles','canned_beans')
        if bottles or cans:
            if bottles:
                lathe(material,tone,x,y,base,.49*w,.49*d,[(0,.78),(.045*h,1),(.72*h,1),(.84*h,.52),(.9*h,.48)],10)
                lathe(material,surfaces[MILK],x,y,base,.245*w,.245*d,[(.894*h,1),(h,1)],10)
            else:
                lathe(material,tone,x,y,base,.49*w,.49*d,[(0,.84),(.07*h,.93),(.96*h,1)],10)
                lathe(material,surfaces['#c5d4ce'],x,y,base,.49*w,.49*d,[(.96*h,1),(h,.99)],10)
            # Curved wrappers face the aisle, without flat labels hovering in front.
            l,t,r,b=prints[kind]
            rings=[]
            for i in range(5):
                a=yaw+math.pi*(i-2)/5
                px,py=x+w*.5*math.sin(a),y-d*.5*math.cos(a)
                rings.append(((px,py,base+h*.12),(px,py,base+h*(.72 if bottles else .91))))
                if i:
                    lo,hi=rings[i-1]
                    labels.quad([lo,rings[i][0],rings[i][1],hi],(l+(r-l)*(i-1)/4,t,l+(r-l)*i/4,b))
        else:
            material.box((x,y,z),(w*.98,d*.96,h*.98),tone)
            wall(labels,prints[kind],x,y-math.cos(yaw)*d*.499,z,w*.96,h*.96,yaw)
            material.box((x,y,z+h*.435),(w*.985,d*.967,h*.036),surfaces[BRASS])
    if count != 430:
        raise ValueError(f'Review new static shelf stock ({count}) before rebuilding')


def counters(box,mesh,surf,signs,text,glow):
    rng=random.Random(392)
    def fruit(x,y,z,c,r=.074,ratio=1):
        lathe(mesh,surf[c],x,y,z,r*ratio,r,[(0,.58),(.7*r,1),(1.4*r,.83),(1.72*r,.36)],7)
    for kind,x,y,_,_,color in STANDS:
        box(x,y,.65,3.4,1.1,1.30,'flute')
        box(x,y,1.34,3.55,1.2,.08,'alloy' if kind=='seafood' else MILK)
        box(x,y,.12,3.415,1.11,.20,INK)
        for side in (-1,1):
            # Recessed signage and a finned canopy over each service island.
            box(x,y+side*.554,.76,3.34,.014,.83,'ceramic')
            box(x,y+side*.568,.76,1.77,.022,.52,color)
            wall(signs,text[kind],x,y+side*.583,.76,1.72,.45,math.pi if side>0 else 0)
            box(x,y+side*.553,1.23,3.42,.036,.04,BRASS)
            glow.box((x,y+side*.569,1.266),(3.36,.019,.028))
            for a in (-1,1):
                box(x+a*1.63,y+side*.484,1.97,.058,.058,1.22,INK)
        box(x,y,2.57,3.54,1.17,.079,'oak')
        for i in range(13):
            box(x+(i-6)*.276,y,2.619,.13,1.17,.026,'flute')
        for side in (-1,1):
            box(x,y+side*.535,2.31,3.52,.082,.52,color)
            wall(signs,text[kind],x,y+side*.58,2.31,3.46,.51,math.pi if side>0 else 0)
            glow.box((x,y+side*.566,2.046),(3.50,.033,.023))
        if kind=='service':
            for a in (-.94,.94):
                box(x+a,y,1.48,.08,.12,.2,'alloy')
                box(x+a,y,1.71,.62,.09,.40,'#243232')
                wall(signs,text['entry'],x+a,y+.048,1.71,.58,.26,math.pi)
            continue
        for i in range(5):
            cx=x+(i-2)*.613
            box(cx,y,1.40,.59,.87,.04,'oak')
            for s in (-1,1):
                box(cx+s*.283,y,1.456,.025,.88,.116,'oak')
                box(cx,y+s*.426,1.456,.59,.025,.116,'oak')
            if kind=='flowers':
                lathe(mesh,surf['#82974b'],cx,y,1.41,.225,.235,[(0,.68),(.31,1)],12)
                for j in range(14):
                    a=rng.uniform(0,math.tau)
                    dx,dy=.172*math.cos(a),.172*math.sin(a)
                    h=rng.uniform(.21,.41)
                    box(cx+dx,y+dy,1.67+h/2,.016,.016,h,'#4a6a32')
                    for s in (-1,1):
                        mesh.tri([(cx+dx,y+dy,1.71),(cx+dx+.12*s,y+dy,1.87),(cx+dx,y+dy+.06*s,1.78)],surf['#82974b'])
                    fruit(cx+dx,y+dy,1.64+h,rng.choice(['#d74758','#ec8f87','#f9d770',MILK]),.062)
            elif kind=='seafood':
                for j in range(6):
                    cy=y+(j-2.5)*.127
                    fruit(cx,cy,1.436,'#80b3bd',.06,3)
                    for side in (-1,1):
                        mesh.tri([(cx+.13,cy,1.48),(cx+.24,cy-side*.06,1.52),(cx+.24,cy+side*.06,1.52)],surf['#447681'])
                    fruit(cx-.122,cy-.024,1.51,INK,.015)
            elif kind=='deli':
                for j in range(4):
                    for k in (-.17,.17):
                        fruit(cx+k, y+(j-1.5)*.195,1.424,['#996247','#d28a43','#da9953'][i%3],.092,1.36)
            else:
                for j in range(4):
                    for k in (-1,0,1):
                        c=('#d84427','#82974b','#fdac2c','#922b37','#f9d770')[i]
                        fruit(cx+k*.169,y+(j-1.5)*.19,1.42+rng.random()*.03,c,.094)
                for k in range(5):
                    fruit(cx+rng.uniform(-.115,.115),y+rng.uniform(-.31,.31),1.55,c)


def upgrade(root,out,kit):
    out.mkdir(exist_ok=True,parents=True)
    items=json.loads((Path(__file__).resolve().parents[2]/'config/shelf_assortment.json').read_text())['products']
    link=root.find(".//link[@name='fixtures']")
    kit.hide(link,lambda name:not name.startswith(('human_interaction','product_riser')))
    mesh,labels,signs,glow,roof,rooflamp=[kit.Mesh() for _ in range(6)]
    equipment, vent=kit.Mesh(),kit.Mesh()
    equip=art.equipment(out)
    art.tilemap(out)
    surf=art.surfaces(out)
    text=art.lettering(out)
    prints=art.packaging(out,items)
    def box(x,y,z,w,d,h,kind,yaw=0):
        mesh.box((x,y,z),(w,d,h),surf[kind],yaw)
    floor=kit.Mesh()
    floor.quad([(-12,-10,.002),(12,-10,.002),(12,10,.002),(-12,10,.002)])
    floor.emit(link,out,'porcelain','porcelain.jpg',rough=.57)
    dz=UPPER_DECK_Z-1.08
    for code,x,y,length,cn,en,tone in RACKS:
        # Deck and posts follow the physical SDF to the millimetre.
        box(x,y,.05,length-.14,.66,.10,'#243232')
        box(x,y,.35,length,.78,.54,INK)
        box(x,y,.99+dz/2,length-.12,.035,.62+dz,'#4c4234')
        for s in (-1,1):
            for post in (-1,1):
                box(x+post*(length/2-.035),y+s*.355,1.+dz/2,.055,.055,.78+dz,'alloy')
            n=math.ceil(length/.86)
            for j in range(n):
                dx=(j-(n-1)*.5)*length/n
                for z,h in [(.881+dz/2,.34+dz),(1.225+dz,.23)]:
                    wall(equipment,equip['board'],x+dx,y+s*.020,z,length/n-.004,h,math.pi if s>0 else 0)
            for i in range(n):
                dx=(i-(n-1)*.5)*length/n
                box(x+dx,y+s*.399,.36,length/n-.016,.019,.466,'flute')
                box(x+dx,y+s*.411,.537,.179,.012,.022,BRASS)
            box(x,y+s*.402,.109,length,.025,.038,BRASS)
            box(x+s*(length/2+.004),y,.38,.018,.786,.48,tone)
            wall(signs,text[code],x+s*(length/2+.016),y,.386,.761,.214,s*math.pi/2)
        for idx,z in enumerate((.68,UPPER_DECK_Z,1.37+dz)):
            box(x,y,z,length+(.08 if idx==2 else .06),.84 if idx==2 else .83,.055,'oak' if idx==2 else MILK)
            for s in (-1,1):
                box(x,y+s*.422,z,length+.045,.025,.059,tone)
                if idx:
                    glow.box((x,y+s*.405,z-.033),(length,.022,.012))
                if idx<2:
                    count=round(length/.39)
                    for j in range(count):
                        sku=[p for p in items if p['source_item'].startswith('rack_'+code)]
                        dx=(j-(count-1)/2)*length/count
                        product=min(sku,key=lambda p:min(abs(v-x-dx) for v in p['x']))
                        wall(labels,prints[product['kind']+'_ticket'],x+dx,y+s*.436,z,.122,.05,math.pi if s>0 else 0)
        # Keep a generous gap over the accessible row and put identification on the spine.
        n=3 if length>7 else 2
        for i in range(n):
            cx=x+length*((i+1)/(n+1)-.5)
            box(cx,y,1.579+dz,1.36,.084,.326,INK)
            for s in (-1,1):
                wall(signs,text[code],cx,y+s*.044,1.579+dz,1.35,.316,math.pi if s>0 else 0)
                box(cx+s*.55,y,1.422+dz,.04,.054,.066,BRASS)
        for side in (-1,1):
            box(x,y+side*.381,1.401+dz,length,.033,.012,BRASS)
            for k in range(n):
                xx=x+length*((k+1)/(n+1)-.5)
                glow.box((xx,y+side*.436,1.373+dz),(1.33,.004,.009))
    cases(link,mesh,labels,surf,prints,items)
    counters(box,mesh,surf,signs,text,glow)

    # Store shell. All facing panels are within the old wall footprint.
    for x,y,l,angle in [(0,10,24,0),(-12,0,20,math.pi/2),(12,0,20,-math.pi/2),
                          (-7,-10,10,math.pi),(7,-10,10,math.pi)]:
        def local(u,v):
            return (x+math.cos(angle)*u-math.sin(angle)*v,y+math.sin(angle)*u+math.cos(angle)*v)
        box(x,y,1.5,l,.22,3,'oak',angle)
        for j in range(l//2):
            px,py=local(2*j-l/2+1,-.112)
            wall(mesh,surf['ceramic'],px,py,.65,2.,1.30,angle)
            wall(mesh,surf['flute'],px,py,2.11,2.,1.62,angle)
        for j in range(l//8):
            px,py=local(8*j-l/2+4,-.117)
            wall(mesh,surf['hills'],px,py,2.08,7.59,1.30,angle)
        for z,thickness,color in [(.08,.16,INK),(1.29,.07,BRASS),(2.88,.19,INK)]:
            px,py=local(0,-.12)
            box(px,py,z,l,.024,thickness,color,angle)
        glow.box((*local(0,-.136),2.81),(l,.024,.038),yaw=angle)
    wall(signs,text['logo'],0,9.85,2.07,6.1,1.42)
    # On the head stream a coffered ceiling and linear luminaires close the hall.
    # Bit 8 is excluded from the orbit camera to leave the dollhouse view open.
    roof.box((0,0,3.32),(24,20,.09),surf['#c5d4ce'])
    for i in range(-11,12,2):
        roof.box((i,0,3.17),(.11,20,.22),surf['oak'])
        for j in range(-8,9,4):
            rooflamp.box((i+.14,j,3.192),(.094,3.57,.06))
    for i in range(-10,11,4):
        for j in (-7,-3,1,5,9):
            vent.quad([(i-.81,j+.30,3.27),(i+.81,j+.30,3.27),(i+.81,j-.30,3.27),(i-.81,j-.30,3.27)],equip['vent'])
    for j in range(-10,11,2):
        roof.box((0,j,3.225),(24,.048,.067),surf['#54645b'])
    # The lift threshold and receiving surface are kept clear.
    box(9,-8.9,1.5,3,.15,3,'flute')
    box(10.45,-7.8,1.5,.12,2.4,3,'ceramic')
    for a in (-1,1):
        box(9+a*.483,-8.813,1.07,.95,.026,2.14,'alloy')
        box(9+a*1.02,-8.804,1.07,.075,.044,2.14,INK)
    wall(signs,text['lift'],9,-8.785,2.57,2.81,.62,math.pi)
    box(5.21,-5.816,.436,2.97,.014,.69,'flute')
    wall(signs,text['pay'],5.21,-5.83,.434,1.93,.477)
    box(5.21,-5.824,.118,2.98,.022,.061,INK)
    glow.box((5.21,-5.832,.786),(2.94,.016,.022))
    # Stone edge with a clear pickup surface, bracketed payment terminals.
    for side in (-1,1):
        box(5.21+side*1.502,-5.48,.448,.012,.655,.73,'ceramic')
        box(5.21,-5.48+side*.421,.877,3.177,.007,.077,'alloy')
        box(5.21,-5.48+side*.426,.875,3.178,.004,.024,BRASS)
    box(4.19,-5.733,1.08,.732,.007,.278,INK)
    wall(signs,text['entry'],4.19,-5.738,1.08,.70,.176)
    box(5.21,-5.682,.993,.47,.006,.144,'alloy')
    for j in range(5):
        box(5.21,-5.686,.964+j*.013,.25,.005,.006,'#243232')
    # ERP displays on existing tilt stands, oriented with the actual screens.
    for x,y,z,a,w,h,off in [(5.21,-5.63,1.20,.20,.365,.252,.047),(5.96,-5.48,1.28,.18,.4,.268,.043)]:
        equipment.quad([(x+dx,y-math.sin(a)*dz-math.cos(a)*off,z+math.cos(a)*dz-math.sin(a)*off)
                    for dx,dz in [(-w/2,-h/2),(w/2,-h/2),(w/2,h/2),(-w/2,h/2)]],equip['pos'])
    mesh.emit(link,out,'fixtures','finishes.png',rough=.69)
    labels.emit(link,out,'packages','prints.png',rough=.54)
    signs.emit(link,out,'signage','lettering.png',rough=.65,emission='lettering.png')
    for batch,name,flags in ((glow,'linear',4),(rooflamp,'lights',8)):
        vis=batch.emit(link,out,name,'#fff3d7',flags=flags)
        from xml.etree import ElementTree as ET
        ET.SubElement(vis.find('material'),'emissive').text='.86 .78 .55 1'
    equipment.emit(link,out,'shelf_details','equipment.png',rough=.62)
    vent.emit(link,out,'ducts','equipment.png',flags=8)
    roof.emit(link,out,'ceiling','finishes.png',flags=8)

