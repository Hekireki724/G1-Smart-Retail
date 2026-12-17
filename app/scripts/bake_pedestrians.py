"""Bake metric, in-place retail walks directly on HuNav bind skeletons.

Usage: python app/scripts/bake_pedestrians.py DIR_WITH_HUNAV_MODELS
Supply media/models from the revision in app/assets/crowd/SOURCES.md.
Only the build needs NumPy and Pillow. No Blender or network at run time.
"""
import argparse
import gzip
import hashlib
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image

APP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(APP))
from codex_g1.crowd_appearance import CHARACTERS, STRIDES, STREET_FACTOR, IDLE, PIVOT, BLEND, PHASES

OUT = APP/'assets/crowd'
SKINS = ('elegant_woman', 'casual_man', 'elegant_man', 'regular_man', 'worker_man', 'elegant_woman')
NS = 'http://www.collada.org/2005/11/COLLADASchema'
ET.register_namespace('', NS)
TAU = math.tau
SIN, COS = math.sin, math.cos


def rx(x):
    c, s = COS(x), SIN(x)
    return np.array([[1,0,0], [0,c,-s], [0,s,c]])


def ry(x):
    c, s = COS(x), SIN(x)
    return np.array([[c,0,s], [0,1,0], [-s,0,c]])


def rz(x):
    c, s = COS(x), SIN(x)
    return np.array([[c,-s,0], [s,c,0], [0,0,1]])


def unit(x):
    return x / np.linalg.norm(x)


def align(a, b):
    """Shortest arc rotation between two non-opposite anatomical axes."""
    a, b = unit(a), unit(b)
    x,y,z = np.cross(a, b)
    k = np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    return np.eye(3) + k + k @ k / (1 + a @ b)


def ease(x):
    x = min(1.,max(0.,x))
    return x*x*(3-2*x)


def foot(phase, stride):
    """Ankle x, lift and pitch. The planted foot cancels travel until toe-off."""
    support = .585
    if phase < support:
        x = (.236-phase)*stride + .065*ease((phase-.48)/.105)
        tilt = -.13*(1-ease(phase/.09)) + .57*ease((phase-.38)/.205)
        return x, 0., tilt
    u = (phase-support)/(1-support)
    x = stride*(.236-phase+ease(u)) + .065*(1-ease(u))
    tilt = .57 + .12*SIN(math.pi*u)*(1-u) - .70*ease((u-.08)/.80)
    return x, .061*SIN(math.pi*u)**1.5*(1.2-.45*u), tilt


def read_rig(tree):
    # All joint offsets are taken from the artist's own rest pose (Z up, +X forward).
    rest, parent = {}, {}
    def visit(node, previous):
        key = node.get('name')
        m = np.fromstring(node.findtext('{*}matrix'),sep=' ').reshape(4,4)
        rest[key] = rest[previous] @ m if previous else m
        parent[key] = previous
        for child in node.findall('{*}node'):
            if child.get('type') == 'JOINT':
                visit(child, key)
    visit(tree.find('.//{*}visual_scene//{*}node[@name="Hips"]'), None)
    shoes = next(g for g in tree.findall('.//{*}geometry') if 'shoes' in g.get('name'))
    verts = np.fromstring(shoes.find('.//{*}float_array').text,sep=' ').reshape(-1,3)
    return rest, parent, verts


def pose(rig, slot, phase, stride, weight=1., idle=0., pivot=False):
    """Solve both knees in world space, then express every joint in its parent basis."""
    rest, parent, shoes = rig
    p = {n:m[:3,3] for n,m in rest.items()}
    a, b = TAU*phase, TAU*idle
    swing = weight*COS(a-.05)
    sway = weight*SIN(a-.16)
    walk = weight if not pivot else .30*weight
    look = (1-weight)*(.32*SIN(b)+.10*SIN(2*b))
    hips = rz(-.075*swing) @ rx(-.027*sway)
    chest = rz(.079*swing+.23*look) @ ry(.04+.041*walk) @ rx(-.028*sway)
    delta = dict(Hips=hips, LowerBack=ry(.026), Spine=chest, Spine1=chest,
                 Neck=chest, Neck1=rz(.55*look) @ ry(.022),
                 Head=rz(look+.042*SIN(a-.7)*walk) @ ry(.012+.08*(1-weight)*(1-COS(b))))
    shift = np.array([-p['Hips'][0], .018*sway+.014*(1-weight)*SIN(b), 0.])
    # Keep each stride centred on the pelvis, including asymmetric bind poses.
    center = .5*(p['LeftUpLeg'][0]+p['RightUpLeg'][0])-p['Hips'][0]
    targets = {}
    top = []
    for side, sign in [('Left',1), ('Right',-1)]:
        hip, knee, ankle = (side+suffix for suffix in ('UpLeg','Leg','Foot'))
        q = (phase + (0 if sign==1 else .5))%1
        x,lift,tilt = foot(q,stride)
        if pivot:
            x, lift, tilt = 0., .044*max(0.,-SIN(q*TAU)), 0.
        orientation = rz(.064*sign) @ ry(tilt*weight)
        # Use the actual shoe geometry, including heels. Contact height varies with roll.
        sole = (shoes[shoes[:,1]*sign>0]-p[ankle]) @ orientation[2]
        target = np.array([center + weight*x + (1-weight)*sign*.028,
                           sign*(.101-.036*walk), .004-sole.min()+lift*weight])
        h = hips @ (p[hip]-p['Hips']) + p['Hips'] + shift
        upper, lower = np.linalg.norm(p[knee]-p[hip]), np.linalg.norm(p[ankle]-p[knee])
        reach = (upper+lower-.005)**2 - np.sum((target[:2]-h[:2])**2)
        top.append(target[2] + math.sqrt(reach) - h[2])
        targets[side] = h, target, orientation, upper, lower
        delta['LHipJoint' if sign==1 else 'RHipJoint'] = hips
        # Shoulder and pelvis counter-rotate. A bent elbow and relaxed wrist follow the arm.
        drop = rx(-sign*(1.46 if slot!=0 else 1.48))
        arm_swing = sign * walk * COS(a - .18 - slot*.032)
        arc = .125 + arm_swing*(.24, .31, .23, .29, .26, .27)[slot]
        bend = .255 - .115*arm_swing + .028*sign*SIN(a)*walk
        # The wrist trails the elbow and the two arms swing slightly differently.
        arc += .018*sign + .02*(1-weight)*SIN(b+sign*.3)
        delta[side+'Shoulder'] = chest
        delta[side+'Arm'] = ry(arc) @ drop
        delta[side+'ForeArm'] = ry(arc-bend) @ rx(-sign*1.58)
        delta[side+'Hand'] = ry(arc-bend+.06+.036*sign*walk*SIN(a)) @ rx(-sign*1.68)
    # Smooth minimum keeps the pelvis continuous at double support.
    shift[2] = .5*(sum(top)-math.hypot(top[0]-top[1],.018)) - .0065*walk*(1-COS(2*a))
    for side,(h,target,orientation,u,v) in targets.items():
        hip, knee, ankle = (side+suffix for suffix in ('UpLeg','Leg','Foot'))
        h[2] += shift[2]
        direction = target-h
        d = np.linalg.norm(direction)
        axis = direction/d
        along = (u*u-v*v+d*d)/(2*d)
        forward = np.array([1., .05 if side=='Left' else -.05, 0.])
        pole = unit(forward-axis*(forward@axis))
        bend = h + along*axis + math.sqrt(max(0.,u*u-along*along))*pole
        delta[hip] = align(p[knee]-p[hip], bend-h)
        delta[knee] = align(p[ankle]-p[knee], target-bend)
        delta[ankle] = delta[side+'ToeBase'] = orientation
    frames = {}
    world = {}
    for joint,matrix in rest.items():
        par = parent[joint]
        if joint not in delta:
            delta[joint] = delta[par]
        world[joint] = delta[joint] @ matrix[:3,:3]
        frame = np.eye(4)
        if par:
            frame[:3,:3] = world[par].T @ world[joint]
            frame[:3,3] = rest[par][:3,:3].T @ (p[joint]-p[par])
        else:
            frame[:3,:3] = world[joint]
            frame[:3,3] = p[joint]+shift-[0,0,1]
        frames[joint] = frame
    return frames


def clips(rig, slot):
    # Each clip has independent endpoints, sampled explicitly by the actor plugin.
    for index, factor in enumerate((1., STREET_FACTOR)):
        stride = STRIDES[slot]*factor
        for i in range(49):
            yield index*2+i/48, pose(rig, slot, i/48, stride)
    for i in range(49):
        yield IDLE+i/48, pose(rig,slot,0,0,weight=0,idle=i/48)
    for i in range(33):
        yield PIVOT+i/32, pose(rig,slot,i/32,0,pivot=True)
    # Gazebo accepts one animation time, so bake a small transition fan.
    # Entry and exit use the same poses in reverse, with the nearest walking phase.
    for street in (0,1):
        stride = STRIDES[slot]*(STREET_FACTOR if street else 1.)
        for k in range(PHASES):
            for j in range(6):
                yield BLEND+2*(k+street*PHASES)+j/5, pose(rig,slot,k/PHASES,stride,ease(j/5))


def animate(tree, keys):
    tracks = tree.find('{*}library_animations')
    tracks.clear()
    times, frames = zip(*keys)
    for joint in frames[0]:
        name = '_6_15_t_'+joint
        track = ET.SubElement(tracks, 'animation', id=name+'-action', name='_6_15_t')
        source_id = name+'-action-'
        for suffix, stride, kind, values in (
                ('input', 1, 'float', times),
                ('output', 16, 'float4x4', np.array([f[joint] for f in frames]).ravel()),
                ('interpolation', 1, 'name', None)):
            key = source_id+suffix
            src = ET.SubElement(track, 'source', id=key)
            arr = ET.SubElement(src, 'Name_array' if values is None else 'float_array',
                                id=key+'-array',count=str(len(times)*stride))
            arr.text = (' '.join(['LINEAR']*len(times)) if values is None
                        else ' '.join('%.7g' % v for v in values))
            acc = ET.SubElement(ET.SubElement(src,'technique_common'), 'accessor',
                                source='#'+key+'-array',count=str(len(times)),stride=str(stride))
            ET.SubElement(acc, 'param', type=kind, name='TIME' if suffix=='input' else 'TRANSFORM' if suffix=='output' else 'INTERPOLATION')
        sampler = ET.SubElement(track,'sampler',id=source_id+'sampler')
        for part in ('input','output','interpolation'):
            ET.SubElement(sampler,'input',semantic=part.upper(),source='#'+source_id+part)
        ET.SubElement(track,'channel',source='#'+source_id+'sampler',target=name+'/transform')


def prepare_textures(tree, folder, slot):
    for ref in tree.findall('.//{*}image/{*}init_from'):
        path = folder/ref.text
        tag = path.name.split('.png')[0].lower()
        image = Image.open(path)
        image.thumbnail((1024,1024),Image.Resampling.LANCZOS)
        if slot==5 and 'female_casualsuit' in tag:
            # Keep the seams and fabric texture, vary the palette for the street visitor.
            rgb = np.asarray(image.convert('RGB'),dtype=float)
            rgb = rgb[:,:,[2,1,0]] * [1.10,.75,.69]
            image = Image.fromarray(rgb.clip(0,255).astype('uint8'))
            tag = 'resident_warm'
        if image.mode=='RGBA' and image.getextrema()[3][0]==255:
            image = image.convert('RGB')
        digest = hashlib.sha256(image.tobytes()).hexdigest()[:10]
        out = OUT / (tag+'-'+digest+('.png' if image.mode=='RGBA' else '.jpg'))
        if not out.exists():
            image.save(out,quality=95,subsampling=0)
        ref.text = '@TEXTURES@/'+out.name


def build(folder):
    OUT.mkdir(exist_ok=True)
    for i, key in enumerate(CHARACTERS):
        path = folder/(SKINS[i]+'.dae')
        tree = ET.parse(path)
        rig = read_rig(tree)
        prepare_textures(tree,folder,i)
        animate(tree,clips(rig,i))
        payload = ET.tostring(tree.getroot(),encoding='utf-8',xml_declaration=True)
        output = OUT/(key+'.dae.gz')
        output.write_bytes(gzip.compress(payload,compresslevel=6,mtime=0))
        print(key,len(rig[0]),'joints',output.stat().st_size,'bytes',flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('models',type=Path)
    build(parser.parse_args().models)
