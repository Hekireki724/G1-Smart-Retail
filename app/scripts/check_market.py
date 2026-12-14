"""Audit installed static art without running Gazebo, connecting, or writing any caches."""
import argparse
import copy
from hashlib import sha256
import importlib
import json
from pathlib import Path
from statistics import median
import xml.etree.ElementTree as ET

from PIL import Image

from build_market import market, MODULES, physical


def require(ok, message):
    if not ok:
        raise ValueError(message)


def digest(file):
    return sha256(file.read_bytes()).hexdigest()


def canonical(root):
    return ET.canonicalize(ET.tostring(root), strip_text=True)


def compare_capture(scene, evidence, preview, root, assets):
    def pair(name):
        return [json.loads((evidence/side/(name+'.json')).read_text()) for side in ('before','after')]
    old, new = pair(scene)
    old_scan, new_scan = pair(scene+'-lidar')
    for key in ('width','height','hfov','district_sha256','stock'):
        require(old[key] == new[key], scene+' '+key)
    require(old['cameras'].keys() == new['cameras'].keys(), 'Unmatched views')
    for view in new['cameras']:
        for key in ('pose','mask','frames'):
            require(old['cameras'][view][key] == new['cameras'][view][key], view+' '+key)
        for side, data in [('before',old),('after',new)]:
            filename = evidence/side/(view+'.png')
            require(digest(filename) == data['cameras'][view]['sha256'], str(filename))
            with Image.open(filename) as image:
                require(image.size == (data['width'],data['height']), str(filename))
    for key in ('poses','rays'):
        require(old_scan[key] == new_scan[key], 'Lidar mismatch '+scene)
    require(old_scan['source_sha256'] == old['source_sha256']
            and new_scan['source_sha256'] == new['source_sha256'], 'Sensor version mismatch')
    values = [r for row in new_scan['rays'].values() for r in row]
    result = dict(matched_views=list(new['cameras']), exact_rays=len(values),
                  hits=sum(x is not None for x in values), poses=len(new_scan['poses']),
                  ms_per_frame_median_of_view_medians=[round(median(c['median_ms'] for c in d['cameras'].values()),3)
                                                       for d in (old,new)],
                  visuals=[d['visual_count'] for d in (old,new)])
    if preview:
        folder = (preview/scene).resolve()
        file = folder/'environment.sdf'
        require(digest(file) == new['source_sha256'], 'Unexpected preview SDF')
        require(digest(market.SCENES/scene/'environment.sdf') == old['source_sha256'], 'Baseline changed')
        normalized = ET.fromstring(file.read_text().replace(str(folder)+'/',str(assets)+'/'))
        require(canonical(normalized) == canonical(root), scene+' preview differs')
        for path in assets.iterdir():
            require(digest(path) == digest(folder/path.name), path.name)
        result['installed_matches_captured_sdf_and_resources'] = True
    return result


def check(evidence=None, preview=None):
    market.verify_install()
    report = dict(layers={})
    if evidence:
        old = json.loads((evidence/'original-physics.json').read_text())
        for name, checksum in old.items():
            require(digest(market.APP.parent/name) == checksum, 'Changed source '+name)
        report['unchanged_baseline_files'] = len(old)
    for scene in market.FLOORS:
        assets = market.ASSETS/scene
        source = ET.parse(market.SCENES/scene/'environment.sdf').getroot()
        root = copy.deepcopy(source)
        recipe = ET.parse(assets/'finish.xml').getroot()
        market.compose(root, recipe, assets)
        require(physical(source) == physical(root), scene+' collision, lidar or nonvisual changes')
        test = importlib.import_module('market_visuals.check_'+MODULES[scene])
        data = dict(physics_and_lidar_equal=True, clearance=test.check(root,assets),
                    batches=len(recipe.findall('.//visual')), texture_pixels=0, triangles=0, bytes=0)
        for path in assets.iterdir():
            data['bytes'] += path.stat().st_size
            if path.suffix.lower() in ('.png','.jpg','.jpeg'):
                with Image.open(path) as image:
                    image.verify()
                    data['texture_pixels'] += image.width*image.height
            if path.suffix == '.obj':
                with path.open() as stream:
                    data['triangles'] += sum(line.startswith('f ') for line in stream)
        if evidence:
            data['capture'] = compare_capture(scene,evidence,preview,root,assets)
        report['layers'][scene] = data
    startup = ET.parse(market.SCENES/'district.sdf').getroot()
    baseline = physical(startup)
    folder = market.ASSETS/'store_f1'
    market.compose(startup,ET.parse(folder/'finish.xml').getroot(),folder)
    require(physical(startup) == baseline, 'Startup world changed')
    report['startup_physics_and_lidar_equal'] = True
    if evidence:
        from codex_g1.shelf_stock import STOCK
        report['vision'] = {}
        for side in ('before','after'):
            results = json.loads((evidence/side/'shelf-camera.json').read_text())
            require({c['id'] for c in results['checks']} == set(STOCK)
                    and results['detected'] == results['within_pick_gate'] == len(STOCK), 'Shelf regression')
            report['vision'][side] = {k:v for k,v in results.items() if k!='checks'}
        for sample in json.loads((evidence/'native/jpeg.json').read_text())['samples']:
            name = Path(sample['capture']).stem
            folder = evidence/'native'/name
            capture = json.loads((folder/'store_f1.json').read_text())['cameras'][name]
            require(digest(folder/sample['capture']) == sample['sha256'] == capture['sha256'], name)
    return report


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--evidence', type=Path, help='Also check original project hashes and paired capture records')
    cli.add_argument('--preview', type=Path, help='Cross-check the exact precomposed inputs used by the recorder')
    args = cli.parse_args()
    if args.preview and not args.evidence:
        cli.error('--preview requires --evidence')
    print(json.dumps(check(args.evidence, args.preview),indent=2,ensure_ascii=False))
