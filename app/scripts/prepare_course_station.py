"""Extend the actual delivered district snapshot, retaining its latest geometry and catalog."""
from pathlib import Path
import argparse
import json
import xml.etree.ElementTree as ET
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from codex_g1.course_arms import STOCK, add_stations, product_sdf
from codex_g1.district_builder import Scene, OUT
from codex_g1.residential import add_receiving_shelves


def prepare_doorsteps():
    folder = OUT/'outdoor'
    meta = json.loads((folder/'manifest.json').read_text())
    b = meta['bounds_m']
    scene = Scene('outdoor', meta['scene_name'], [b['min_x'], b['max_x'], b['min_y'], b['max_y']],
                  meta['spawn'], meta['camera'])
    scene.world = ET.parse(folder/'geometry.sdf').find('world')
    for model in scene.world.findall('model'):
        if model.get('name').startswith('parcel_house_'):
            scene.world.remove(model)
    scene.places = [p for p in json.loads((folder/'locations.json').read_text())['locations']
                    if not p['location_id'].startswith('parcel_house_')]
    scene.npcs, scene.portals, scene.counter = meta['npcs'], meta['portals'], meta['counter']['position']
    add_receiving_shelves(scene)
    return scene.save(json.loads((folder/'products.json').read_text())['products'])


def main(store_only=False):
    folder=OUT/'store_f1'
    meta=json.loads((folder/'manifest.json').read_text())
    b=meta['bounds_m']
    scene=Scene('store_f1',meta['scene_name'],
                [b['min_x'],b['max_x'],b['min_y'],b['max_y']],meta['spawn'],meta['camera'])
    scene.world=ET.parse(folder/'geometry.sdf').find('world')
    scene.places=json.loads((folder/'locations.json').read_text())['locations']
    scene.npcs=meta['npcs']
    scene.portals=meta['portals']
    scene.counter=meta['counter']['position']
    keys={p['location_id'] for p in scene.places if p['location_id'].startswith(('course_pick','course_drop'))}
    for model in scene.world.findall('model'):
        if any(model.get('name') in (k+'_top',k+'_post') for k in keys):scene.world.remove(model)
    scene.places=[p for p in scene.places if p['location_id'] not in keys]
    products=json.loads((folder/'products.json').read_text())['products']
    add_stations(scene,products)
    new=scene.save(products)
    cat=OUT/'catalog.json'
    catalog=json.loads(cat.read_text())
    updates={'store_f1':new}
    if not store_only:
        updates['outdoor']=prepare_doorsteps()
    catalog['scenes']=[updates.get(s['scene_id'],s) for s in catalog['scenes']]
    cat.write_text(json.dumps(catalog,ensure_ascii=False,indent=2)+'\n')
    world=ET.parse(OUT/'district.sdf')
    w=world.find('world')
    for name in ['scene_environment',*STOCK]:
        old=w.find(f"model[@name='{name}']")
        if old is not None:w.remove(old)
    w.append(ET.parse(folder/'environment.sdf').find('model'))
    for product_id in STOCK:
        w.append(ET.fromstring(product_sdf(product_id)).find('model'))
    world.write(OUT/'district.sdf',encoding='utf-8',xml_declaration=True)

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--store-only',action='store_true',help='Preserve the existing residential scene')
    main(parser.parse_args().store_only)
