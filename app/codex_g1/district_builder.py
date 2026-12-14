"""Reproducible B-owned street and two-floor store scenes and navigation maps."""
from pathlib import Path
import copy, hashlib, json, math
import xml.etree.ElementTree as E
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from .course_arms import STOCK, add_stations, product_sdf
from .pedestrians import routes as pedestrian_routes
from .geometry import GridMap, Footprint, PLANNER_VERSION
from .map_builder import _collision_footprints

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'runtime/district/scenes'

def text(parent, tag, value, **attrs):
    el=E.SubElement(parent,tag,attrs);el.text=str(value);return el

def pose_matrix(element):
    values=list(map(float,(element.findtext('pose') or '0 0 0 0 0 0').split()))
    x,y,z,r,p,a=values;cr,sr=math.cos(r),math.sin(r);cp,sp=math.cos(p),math.sin(p);ca,sa=math.cos(a),math.sin(a)
    out=np.eye(4);out[:3,3]=[x,y,z]
    out[:3,:3]=[[ca*cp,ca*sp*sr-sa*cr,ca*sp*cr+sa*sr],[sa*cp,sa*sp*sr+ca*cr,sa*sp*cr-ca*sr],[-sp,cp*sr,cp*cr]]
    return out

def matrix_pose(matrix):
    return ' '.join(map(str,[*matrix[:3,3],math.atan2(matrix[2,1],matrix[2,2]),math.asin(float(np.clip(-matrix[2,0],-1,1))),math.atan2(matrix[1,0],matrix[0,0])]))

class Scene:
    def __init__(self, key, name, bounds, spawn, camera):
        self.key,self.name,self.bounds,self.spawn,self.camera=key,name,bounds,spawn,camera
        self.world=E.Element('world',name='classroom')
        self.places=[];self.portals=[];self.npcs=[];self.counter=[0,0]
    def box(self,name,pos,size,color,collision=True,rpy=(0,0,0),texture=None):
        m=E.SubElement(self.world,'model',name=name);text(m,'static','true')
        text(m,'pose',' '.join(map(str,[*pos,*rpy])));link=E.SubElement(m,'link',name='body')
        for kind in ['visual']+(['collision'] if collision else []):
            el=E.SubElement(link,kind,name=name+'_'+kind)
            text(E.SubElement(E.SubElement(el,'geometry'),'box'),'size',' '.join(map(str,size)))
            if kind=='visual':
                mat=E.SubElement(el,'material');text(mat,'ambient',color);text(mat,'diffuse',color)
                if texture:
                    metal=E.SubElement(E.SubElement(mat,'pbr'),'metal');text(metal,'albedo_map',str(texture));text(metal,'roughness',.85)
        return m
    def sphere(self,name,pos,radius,color):
        m=self.box(name,pos,(radius*2,)*3,color,False)
        geo=m.find('link/visual/geometry');geo.clear();text(E.SubElement(geo,'sphere'),'radius',radius)
        return m
    def sign(self,name,label,x,y,z,width=3,color='#245851'):
        folder=OUT/self.key/'textures';folder.mkdir(parents=True,exist_ok=True)
        fontfile=next((p for p in [ROOT/'runtime/district/fonts/NotoSansSC.ttf',Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'),Path('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf')] if p.exists()))
        im=Image.new('RGB',(1024,256),color);d=ImageDraw.Draw(im);font=ImageFont.truetype(str(fontfile),85)
        d.text((512,125),label,font=font,fill='white',anchor='mm');path=folder/(name+'.png');im.save(path)
        self.box(name,[x,y,z],[width,.07,.70],'1 1 1 1',False,texture=path)
    def place(self,key,name,pos,aliases=(),kind='zone'):
        self.places.append(dict(location_id=key,name=name,position=list(pos),aliases=list(aliases),kind=kind,scene_id=self.key))
    def portal(self,key,name,pos,to,arrival,aliases=()):
        self.place(key,name,pos,aliases,'portal')
        self.portals.append(dict(portal_id=key,name=name,position=list(pos),target_scene=to,arrival=list(arrival),radius=1.05))
    def save(self,products=None):
        folder=OUT/self.key;folder.mkdir(parents=True,exist_ok=True)
        # Moving a legacy model into a portal scene changes its relative resource base.
        for node in self.world.iter():
            if node.tag in ('albedo_map','normal_map','roughness_map','metalness_map','uri') and node.text:
                candidate=ROOT/'runtime/worlds'/node.text
                if not Path(node.text).is_absolute() and candidate.is_file():node.text=str(candidate.resolve())
        # Static objects and physics collision footprints derive from exactly the same SDF.
        footprints,_=_collision_footprints(self.world)
        lo,hi,bot,top=self.bounds
        grid=GridMap.create(lo,hi,bot,top,.1,.30,footprints)
        version=hashlib.sha256(E.tostring(self.world)+json.dumps(self.places).encode()).hexdigest()[:16]
        for item in self.places:
            ix,iy=grid.grid_index(*item['position'])
            if not grid.inside(ix,iy) or not grid.reachable[iy,ix]:
                raise ValueError(f"Unreachable place {self.key}/{item['location_id']}: {item['position']}")
        for npc in self.npcs:
            for a,b in zip(npc['route'],npc['route'][1:]):
                for t in np.linspace(0,1,max(2,int(math.dist(a,b)/.1))):
                    ix,iy=grid.grid_index(a[0]*(1-t)+b[0]*t,a[1]*(1-t)+b[1]*t)
                    if not grid.inside(ix,iy) or not grid.reachable[iy,ix]:raise ValueError('NPC route intersects scenery: '+npc['id'])
        sdf=E.Element('sdf',version='1.9');group=E.SubElement(sdf,'model',name='scene_environment')
        # DART 7 cannot reliably remove nested models. Fixtures form one flat static
        # model; G1 and collidable pedestrians remain separate physics entities.
        text(group,'static','true')
        fixtures=E.SubElement(group,'link',name='fixtures')
        floor_link=E.SubElement(group,'link',name='floor')
        for m in self.world.findall('model'):
            assert not m.findall('model'),'Nested scene asset must be flattened explicitly'
            for original_link in m.findall('link'):
                link=floor_link if m.get('name')=='floor' else fixtures
                for original_shape in original_link:
                    if original_shape.tag not in ('collision','visual'):continue
                    shape=copy.deepcopy(original_shape)
                    shape.set('name',m.get('name')+'__'+original_link.get('name')+'__'+shape.get('name'))
                    pose=shape.find('pose')
                    if pose is None:pose=E.SubElement(shape,'pose')
                    pose.text=matrix_pose(pose_matrix(m)@pose_matrix(original_link)@pose_matrix(original_shape));pose.attrib.clear()
                    link.append(shape)
        E.indent(sdf);E.ElementTree(sdf).write(folder/'environment.sdf.tmp',encoding='utf-8',xml_declaration=True)
        (folder/'environment.sdf.tmp').replace(folder/'environment.sdf')
        collision_world=E.Element('sdf',version='1.9');collision_world.append(copy.deepcopy(self.world))
        E.ElementTree(collision_world).write(folder/'geometry.sdf',encoding='utf-8',xml_declaration=True)
        np.savez_compressed(folder/'occupancy.npz',blocked=grid.blocked,free=grid.free,reachable=grid.reachable,xs=grid.xs,ys=grid.ys)
        image=np.where(grid.free[...,None],np.array([239,243,239]),np.array([50,61,69])).astype(np.uint8)
        Image.fromarray(np.flipud(image)).save(folder/'occupancy.png')
        manifest=dict(schema_version=2,scene_id=self.key,scene_name=self.name,map_version=version,world_name='classroom',
            bounds_m=dict(min_x=lo,max_x=hi,min_y=bot,max_y=top),resolution_m=.1,
            robot=dict(radius_m=.26,safety_margin_m=.04,required_clearance_m=.30,execution_backend='joint_policy'),
            counter=dict(position=self.counter),racks={},spawn=self.spawn,camera=self.camera,source_sdf=str(folder/'geometry.sdf'),
            portals=self.portals,npcs=self.npcs,semantics=dict(scene=self.name,floor=2 if self.key=='store_f2' else 1 if self.key=='store_f1' else 0))
        for name,payload in [('manifest.json',manifest),('locations.json',dict(map_version=version,locations=self.places)),
                             ('products.json',dict(products=products or [])),('routes.json',dict(map_version=version,planner_version=PLANNER_VERSION,routes={}))]:
            (folder/name).write_text(json.dumps(payload,ensure_ascii=False,indent=2)+'\n')
        return manifest

def house(s,key,x,y,tint,store=False):
    facing=-1 if y>0 else 1
    s.box(key,[x,y,2.7],[8,6,5.4],tint)
    # Paired sloping roof slabs, garage, porch and repeated windows.
    for side in [-1,1]:s.box(key+f'_roof{side}',[x+side*2.1,y,5.8],[4.5,6.7,.20],'0.28 0.25 0.23 1',False,rpy=(0,side*.34,0))
    front=y+facing*3.03
    s.box(key+'_garage',[x-1.9,front,1.25],[3.5,.08,2.4],'0.83 0.82 0.75 1',False)
    for row in range(6):s.box(key+f'_garage_line{row}',[x-1.9,front+facing*.05,.3+row*.38],[3.3,.02,.025],'0.45 0.45 0.42 1',False)
    for xx in [-2.5,0,2.5]:
        s.box(key+f'_window{xx}',[x+xx,front+facing*.02,4.1],[1.1,.07,1.25],'0.18 0.38 0.49 1',False)
        s.box(key+f'_trim{xx}',[x+xx,front+facing*.07,4.1],[.05,.06,1.3],'0.94 0.94 0.88 1',False)
    s.box(key+'_door',[x+2,front+facing*.06,1.2],[1.1,.10,2.4],'0.20 0.32 0.31 1',False)
    if store:
        s.box(key+'_awning',[x,front+facing*.7,3.1],[8,1.5,.17],'0.16 0.48 0.39 1',False)
        s.sign(key+'_sign','邻里超市 · MARKET',x,front+facing*.15,2.9,7)

def outdoor():
    s=Scene('outdoor','枫林街 · 室外住宅区',[-26,26,-18,18],[0,-5,0],dict(az=-math.pi/2,el=1.05,radius=34,target=[0,0,0]))
    s.box('floor',[0,0,-.12],[58,42,.24],'0.31 0.49 0.24 1')
    s.box('main_road',[0,0,.004],[54,7,.008],'0.24 0.27 0.29 1',False)
    for sign in [-1,1]:
        s.box('sidewalk'+str(sign),[0,sign*5,.008],[54,3,.016],'0.77 0.77 0.70 1',False)
        s.box('curb'+str(sign),[0,sign*3.55,.014],[54,.18,.028],'0.88 0.87 0.78 1',False)
        for x in range(-24,25,2):s.box(f'paving_{sign}_{x}',[x,sign*5,.018],[.025,3,.006],'0.54 0.57 0.55 1',False)
    for x in range(-24,25,4):s.box('road_dash'+str(x),[x,0,.014],[1.8,.09,.009],'0.95 0.84 0.40 1',False)
    for y in np.arange(-3,3.1,.8):s.box('crosswalk'+str(y),[0,float(y),.025],[2.3,.42,.01],'0.94 0.95 0.90 1',False)
    for i,x in enumerate([-18,-6,6,18]):
        for side in [-1,1]:
            store=i==3 and side==1
            house(s,f'house_{side}_{i}',x,side*11,'0.72 0.66 0.52 1' if i%2 else '0.78 0.76 0.67 1',store)
            s.box(f'driveway{side}_{i}',[x-1.9,side*7,.012],[3.7,3,.02],'0.73 0.73 0.67 1',False)
            if not store:s.place(f'house_{side}_{i}',f'{"北" if side>0 else "南"}侧{i+1}号住宅',[x,side*5],(f'{"北" if side>0 else "南"}{i+1}号房屋',))
    for x,y in [(-24,7),(-12,-7),(12,-7),(24,7),(-12,7),(12,7)]:
        s.box(f'tree_trunk{x}_{y}',[x,y,1.2],[.3,.3,2.4],'0.36 0.24 0.14 1')
        s.sphere(f'tree_crown{x}_{y}',[x,y,3.1],1.1,'0.15 0.38 0.17 1')
    for x in [-22,22]:
        s.box(f'bench{x}',[x,-7,.45],[2,.6,.18],'0.55 0.34 0.18 1')
        s.box(f'bench_back{x}',[x,-7.25,.85],[2,.13,.7],'0.55 0.34 0.18 1')
    from .residential import add_receiving_shelves
    add_receiving_shelves(s)
    s.place('street_start','街区起点',[0,-5],['室外起点'])
    s.place('crosswalk','中央斑马线',[0,0],['斑马线','人行横道'])
    s.place('west_plaza','西侧休息长椅',[-22,-5],['西侧长椅','休息区'])
    s.place('east_plaza','东侧休息长椅',[22,-5],['东侧长椅'])
    s.portal('market_entrance','超市入口',[18,6.4],'store_f1',[0,-8,math.pi/2],['进入超市','超市门','超市大门'])
    s.npcs = pedestrian_routes()['outdoor']
    return s.save()

def store(floor):
    key=f'store_f{floor}'
    s=Scene(key,f'邻里超市 · {floor}F '+('食品与生鲜' if floor==1 else '生活与休闲'),[-12,12,-10,10],[0,-8,math.pi/2],dict(az=-math.pi/2,el=1.12,radius=25,target=[0,0,0]))
    s.box('floor',[0,0,-.10],[25,21,.20],'0.84 0.86 0.81 1')
    # Cutaway roof makes both independent floor interiors observable from above.
    for name,pos,size in [('rear',[0,10,1.5],[24,.22,3]),('west',[-12,0,1.5],[.22,20,3]),('east',[12,0,1.5],[.22,20,3]),('front_left',[-7,-10,1.5],[10,.22,3]),('front_right',[7,-10,1.5],[10,.22,3])]:s.box('wall_'+name,pos,size,'0.82 0.86 0.84 1')
    for x in range(-11,12):s.box('tile_x'+str(x),[x,0,.005],[.012,20,.008],'0.67 0.71 0.68 1',False)
    for y in range(-9,10):s.box('tile_y'+str(y),[0,y,.005],[24,.012,.008],'0.67 0.71 0.68 1',False)
    products=[]
    if floor==1:
        original=E.parse(ROOT/'runtime/worlds/g1_supermarket_walking.sdf').find('world')
        for m in original.findall('model'):
            if m.get('name').startswith(('rack_','good_rack_','display_rack_','section_sign_')) or m.get('name')=='human_interaction_counter':s.world.append(copy.deepcopy(m))
        old=json.loads((ROOT/'data/locations.json').read_text())['locations']
        # Legacy planar-proxy docks were too close to counters for a physical
        # rectangular body to turn away after arriving. Keep the same named
        # shelf side, with 20–30 cm more space for turning and settling.
        physical_docks={'checkout_front':[5.05,-4.35],'beverages_dairy':[1.3,2.15],
                        'bakery_snacks':[-4.45,-.65],'household_cleaning':[4.3,-.65],
                        'convenience_staples':[-1.35,-1.55]}
        for place in old:s.places.append({**place,'position':physical_docks.get(place['location_id'],place['position']),'scene_id':key})
        products=json.loads((ROOT/'data/products.json').read_text())['products']
        add_stations(s, products)
        s.counter=physical_docks['checkout_front']
        departments=[('produce','蔬果区',-9,4,'0.29 0.57 0.24 1'),('seafood','生鲜冷藏区',9,4,'0.23 0.57 0.67 1'),('deli','熟食区',-5,7,'0.70 0.39 0.18 1'),('flowers','鲜花区',5,7,'0.67 0.35 0.55 1'),('service','服务台',-8,-7,'0.23 0.48 0.58 1')]
        s.portal('exit_market','超市出口',[0,-8],'outdoor',[18,5.4,-math.pi/2],['出超市','室外','回街道'])
    else:
        departments=[('homeware','家居用品区',-7,3,'0.65 0.46 0.28 1'),('electronics','小家电区',0,3,'0.20 0.43 0.64 1'),('sports','运动用品区',7,3,'0.72 0.32 0.19 1'),('books','图书文具区',-7,-3,'0.30 0.51 0.39 1'),('toys','玩具区',0,-3,'0.73 0.53 0.17 1'),('cafe','咖啡休息区',7,-3,'0.50 0.31 0.22 1')]
        s.place('upper_lobby','二层大厅',[0,0],['二楼大厅','二层','二楼'])
        s.box('cafe_table',[9,-5.5,.72],[1.5,1.2,.12],'0.50 0.34 0.21 1')
    for ident,name,x,y,color in departments:
        s.box(ident+'_cabinet',[x,y,.65],[3.4,1.1,1.3],color)
        s.box(ident+'_top',[x,y,1.34],[3.55,1.2,.08],'0.93 0.91 0.80 1',False)
        for i in range(7):
            s.box(ident+f'_goods{i}',[x-1.4+i*.46,y,1.52],[.27,.45,.3],['0.82 0.25 0.18 1','0.90 0.76 0.22 1','0.30 0.60 0.36 1'][i%3],False)
        s.sign(ident+'_sign',name,x,y-.58,2.25,3.5)
        s.place(ident,name,[x,y-1.45],[name.replace('区','')])
    # Elevator is a portal, not a claim that the locomotion policy climbs stairs.
    s.box('elevator_back',[9,-8.9,1.5],[3,.15,3],'0.31 0.37 0.41 1')
    s.box('elevator_side',[10.45,-7.8,1.5],[.12,2.4,3],'0.31 0.37 0.41 1')
    s.sign('elevator_sign',f'{floor}F  电梯  → {3-floor}F',9,-8.75,2.55,2.8)
    s.portal('elevator_up' if floor==1 else 'elevator_down',f'{floor}楼电梯',[9,-7.3],f'store_f{3-floor}',[8.7,-7.3,math.pi],['上楼','去二楼'] if floor==1 else ['下楼','去一楼'])
    s.npcs = pedestrian_routes()[key]
    return s.save(products)

def build():
    OUT.mkdir(parents=True,exist_ok=True)
    scenes=[outdoor(),store(1),store(2)]
    (OUT/'catalog.json').write_text(json.dumps({'scenes':scenes},ensure_ascii=False,indent=2)+'\n')
    original=E.parse(ROOT/'runtime/worlds/g1_supermarket_walking.sdf').find('world')
    sdf=E.Element('sdf',version='1.9');w=E.SubElement(sdf,'world',name='classroom')
    for el in original:
        if el.tag!='model' and not (el.tag=='light' and el.get('name')!='sun'):w.append(copy.deepcopy(el))
    # A permanent support plane remains while scene models are exchanged.
    ground=Scene('support','support',[],[],{});ground.box('ground_plane',[0,0,-.2],[200,200,.2],'0.25 0.32 0.25 1')
    w.append(ground.world.find('model'))
    w.append(E.parse(OUT/'store_f1/environment.sdf').find('model'))
    for product_id in STOCK:
        w.append(E.fromstring(product_sdf(product_id)).find('model'))
    E.indent(sdf);E.ElementTree(sdf).write(OUT/'district.sdf',encoding='utf-8',xml_declaration=True)
    print(json.dumps({'scenes':[(x['scene_id'],x['scene_name']) for x in scenes],'world':str(OUT/'district.sdf')},ensure_ascii=False))
    return scenes
