#!/usr/bin/env python3
"""Convert the reference rigid bodies to a floating-base Gazebo G1."""
from pathlib import Path
import sys, argparse, math, copy, json
import xml.etree.ElementTree as E
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from codex_g1.locomotion_policy import LocomotionPolicy

MESH=Path('@G1_MESH@')
def text(parent,name,value,**attrs):
    child=E.SubElement(parent,name,attrs);child.text=str(value);return child
def floats(value,default):
    return [float(x) for x in value.split()] if value else default
def rpy(q):
    w,x,y,z=q
    return [math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)),
        math.asin(max(-1,min(1,2*(w*y-z*x)))),
        math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))]
def pose(parent,element,relative=None,zero=False):
    p=[0,0,0] if zero else floats(element.get('pos'),[0,0,0])
    values=p+rpy(floats(element.get('quat'),[1,0,0,0]))
    return text(parent,'pose',' '.join(map(str,values)),**({'relative_to':relative} if relative else {}))
def build(implicit=False):
    policy=LocomotionPolicy()
    source=E.parse(ROOT/'locomotion/vendor/g1_29dof.xml')
    mesh={x.get('name'):x.get('file') for x in source.findall('asset/mesh')}
    sdf=E.Element('sdf',version='1.9')
    model=E.SubElement(sdf,'model',name='g1')
    text(model,'static','false');text(model,'self_collide','false')
    def body(item,parent=None):
        name=item.get('name');link=E.SubElement(model,'link',name=name)
        pose(link,item,parent,zero=parent is None)
        inertial=item.find('inertial')
        target=E.SubElement(link,'inertial')
        pose(target,inertial)
        text(target,'mass',inertial.get('mass'))
        inertia=E.SubElement(target,'inertia')
        ix,iy,iz=floats(inertial.get('diaginertia'),None)
        for key,value in [('ixx',ix),('iyy',iy),('izz',iz),('ixy',0),('ixz',0),('iyz',0)]:
            text(inertia,key,value)
        for i,g in enumerate(item.findall('geom')):
            kind=g.get('type','sphere')
            visual=E.SubElement(link,'visual',name=f'{name}_visual_{i}')
            pose(visual,g)
            geo=E.SubElement(visual,'geometry')
            size=floats(g.get('size'),[])
            if kind=='mesh':
                m=E.SubElement(geo,'mesh');text(m,'uri',(MESH/mesh[g.get('mesh')]).as_uri())
            elif kind=='sphere':
                text(E.SubElement(geo,'sphere'),'radius',size[0])
            elif kind=='cylinder':
                cylinder=E.SubElement(geo,'cylinder');text(cylinder,'radius',size[0]);text(cylinder,'length',size[1]*2)
            elif kind=='box':
                text(E.SubElement(geo,'box'),'size',' '.join(str(v*2) for v in size))
            else:raise ValueError(kind)
            material=E.SubElement(visual,'material')
            for tag in ['ambient','diffuse']:text(material,tag,g.get('rgba','0.5 0.5 0.5 1'))
            if g.get('contype')!='0' or g.get('conaffinity')!='0':
                collision=E.SubElement(link,'collision',name=f'{name}_collision_{i}')
                collision.append(copy.deepcopy(visual.find('pose')))
                collision.append(copy.deepcopy(geo))
                surface=E.SubElement(collision,'surface')
                ode=E.SubElement(E.SubElement(surface,'friction'),'ode')
                text(ode,'mu',1.0);text(ode,'mu2',1.0)
        j=item.find('joint')
        if j is not None and j.get('type')!='free':
            n=j.get('name');index=policy.names.index(n)
            joint=E.SubElement(model,'joint',name=n,type='revolute')
            text(joint,'parent',parent);text(joint,'child',name)
            text(joint,'pose','0 0 0 0 0 0',relative_to=name)
            axis=E.SubElement(joint,'axis');text(axis,'xyz',j.get('axis','0 0 1'))
            limit=E.SubElement(axis,'limit')
            lo,hi=floats(j.get('range'),None)
            for k,v in [('lower',lo),('upper',hi),('effort',policy.limits[index]),('velocity',32)]:
                text(limit,k,v)
            dynamics=E.SubElement(axis,'dynamics')
            text(dynamics,'damping',.05+(policy.kd[index] if implicit and (index >= 15 or index in (5,11)) else 0.))
            text(dynamics,'friction',.2 if 'wrist' not in n else .1)
        for child in item.findall('body'):body(child,name)
    body(source.find('worldbody/body'))
    # Preserve camera APIs without retaining any planar base joints.
    legacy_path=ROOT/'runtime/models/g1_navigation_planar.sdf'
    if not legacy_path.exists():legacy_path=ROOT.parent/'navigation/g1_navigation_planar.sdf'
    legacy=E.parse(legacy_path).find('model')
    model.append(copy.deepcopy(legacy.find("link[@name='d435_link']")))
    model.append(copy.deepcopy(legacy.find("joint[@name='d435_joint']")))
    for component in legacy.findall('plugin'):
        if component.findtext('joint_name')=='d435_joint':
            model.append(copy.deepcopy(component))
    lidar=copy.deepcopy(legacy.find("link[@name='pelvis']/sensor[@name='navigation_lidar']"))
    lidar.find('pose').text='0.30 0 -0.40 0 0 0'
    # Each scanner covers its own half plane at one-degree resolution.
    lidar.find('update_rate').text='25'
    lidar.find('lidar/scan/horizontal/samples').text='181'
    lidar.find('lidar/scan/horizontal/min_angle').text=str(-np.pi/2)
    lidar.find('lidar/scan/horizontal/max_angle').text=str(np.pi/2)
    pelvis=model.find("link[@name='pelvis']")
    pelvis.append(lidar)
    rear=copy.deepcopy(lidar)
    rear.set('name','rear_navigation_lidar')
    rear.find('pose').text='-0.24 0 -0.40 0 0 3.141592653589793'
    rear.find('topic').text='/model/g1/rear_scan'
    pelvis.append(rear)
    for link in model.findall('link'):
        collisions=link.findall('collision')
        if collisions:
            sensor=E.SubElement(link,'sensor',name=link.get('name')+'_contact',type='contact')
            text(sensor,'always_on','true');text(sensor,'update_rate',20)
            contact=E.SubElement(sensor,'contact')
            text(contact,'topic','/g1/walking/contacts/'+link.get('name'))
            for collision in collisions:text(contact,'collision',collision.get('name'))
    plugin=E.SubElement(model,'plugin',filename='gz-sim-python-system-loader-system',name='gz::sim::systems::PythonSystemLoader')
    text(plugin,'module_name','locomotion_system')
    text(plugin,'course_floor','store_f1')
    text(plugin,'implicit_damping',str(implicit).lower())
    text(plugin,'test_profile','false')
    return sdf

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--implicit-damping',action='store_true')
    parser.add_argument('--dt',type=float,default=.002)
    parser.add_argument('--from-course-model', action='store_true', help='embed the exact deployed G1 SDF in the test world')
    args=parser.parse_args()
    sdf=(E.parse(ROOT/'runtime/locomotion/models/g1_walking.sdf').getroot() if args.from_course_model else build(args.implicit_damping))
    out=ROOT/'runtime/benchmarks/models'
    out.mkdir(parents=True,exist_ok=True)
    E.indent(sdf)
    E.ElementTree(sdf).write(out/'g1_walking.sdf',encoding='utf-8',xml_declaration=True)
    root=E.Element('sdf',version='1.9');world=E.SubElement(root,'world',name='classroom')
    physics=E.SubElement(world,'physics',name='physical',type='ignored')
    text(physics,'max_step_size',args.dt);text(physics,'real_time_factor',0)
    for filename,name in [('physics','Physics'),('user-commands','UserCommands'),('scene-broadcaster','SceneBroadcaster')]:
        E.SubElement(world,'plugin',filename=f'gz-sim-{filename}-system',name=f'gz::sim::systems::{name}')
    ground=E.SubElement(world,'model',name='ground_plane')
    text(ground,'static','true');link=E.SubElement(ground,'link',name='ground')
    for kind in ['collision','visual']:
        el=E.SubElement(link,kind,name='ground')
        plane=E.SubElement(E.SubElement(el,'geometry'),'plane')
        text(plane,'normal','0 0 1');text(plane,'size','50 50')
        if kind=='collision':
            ode=E.SubElement(E.SubElement(E.SubElement(el,'surface'),'friction'),'ode')
            text(ode,'mu',1.);text(ode,'mu2',1.)
    model=copy.deepcopy(sdf.find('model'))
    text(model,'pose','0 0 0.786 0 0 0')
    model.find('plugin/test_profile').text='true'
    world.append(model)
    E.indent(root)
    E.ElementTree(root).write(out/'walking_test.sdf',encoding='utf-8',xml_declaration=True)
    print(json.dumps({'model':str(out/'g1_walking.sdf'),'joints':len(model.findall('joint')),
                      'links':len(model.findall('link')),'implicit_damping':args.implicit_damping}))
if __name__=='__main__':main()
