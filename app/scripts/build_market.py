"""Rebuild portable, collision-free market assets into a fresh output directory."""
import argparse
from collections import Counter
import copy
import hashlib
import importlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from PIL import Image

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from codex_g1 import market_scene as market
from market_visuals import kit

MODULES = dict(store_f1='grocery',store_f2='upper',outdoor='exterior')


def physical(root):
    """Everything except visuals, plus the exact sequence of lidar-visible shapes."""
    root=copy.deepcopy(root)
    for link in root.iter('link'):
        for v in link.findall('visual'):
            if int(v.findtext('visibility_flags','4294967295')) & 1:
                f=v.find('visibility_flags')
                if f is not None:
                    v.remove(f)
            else:
                link.remove(v)
    return ET.canonicalize(ET.tostring(root),strip_text=True)


def build(scene,out,preview=False):
    out.mkdir(parents=True,exist_ok=False)
    src=market.SCENES/scene/'environment.sdf'
    base=ET.parse(src).getroot()
    candidate=copy.deepcopy(base)
    builder=importlib.import_module('market_visuals.'+MODULES[scene])
    builder.upgrade(candidate,out,kit)
    if physical(base)!=physical(candidate):
        raise ValueError(scene+' changed collider, lidar, plugin or kinematics')
    recipe=ET.Element('market',layout=market.layout_hash(base.find('model')))
    for link in candidate.findall('model/link'):
        name=link.get('name')
        part=ET.SubElement(recipe,'part',link=name)
        new={v.get('name'):v for v in link.findall('visual')}
        removed=[]
        for old in base.find("model/link[@name='%s']"%name).findall('visual'):
            label=old.get('name')
            current=new.pop(label,None)
            if current is None or current.findtext('visibility_flags')!=old.findtext('visibility_flags'):
                removed.append(label)
        ET.SubElement(part,'retire').text='\n'.join(removed)
        for v in new.values():
            visual=copy.deepcopy(v)
            for node in visual.iter():
                if node.tag=='uri' or node.tag.endswith('_map'):
                    p=Path(node.text)
                    if p.parent != out.resolve() or not p.is_file():
                        raise FileNotFoundError(p)
                    node.text=p.name
            part.append(visual)
    files={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(out.iterdir())}
    recipe.set('assets',hashlib.sha256(json.dumps(files,sort_keys=True).encode()).hexdigest())
    ET.indent(recipe)
    ET.ElementTree(recipe).write(out/'finish.xml',encoding='utf-8',xml_declaration=True)
    applied=copy.deepcopy(base)
    market.compose(applied,ET.parse(out/'finish.xml').getroot(),out)
    def canonical(r):return ET.canonicalize(ET.tostring(r),strip_text=True)
    if canonical(applied)!=canonical(candidate):
        raise ValueError(scene+' replay differs from original build')
    if preview:
        ET.ElementTree(applied).write(out/'environment.sdf',encoding='utf-8',xml_declaration=True)
    texels=tris=0
    for path in out.iterdir():
        if path.suffix=='.obj':
            tris+=sum(line.startswith('f ') for line in path.open())
        elif path.suffix.lower() in ('.png','.jpg','.jpeg'):
            with Image.open(path) as image:
                image.verify()
                texels+=image.width*image.height
    print(scene, 'batches',len(recipe.findall('part/visual')),'triangles',tris,'texels',texels,flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('--scene',choices=market.FLOORS,action='append')
    parser.add_argument('--preview',action='store_true',help='add a full SDF for isolated comparison')
    args=parser.parse_args()
    for sid in args.scene or market.FLOORS:
        build(sid,args.output.resolve()/sid,args.preview)
