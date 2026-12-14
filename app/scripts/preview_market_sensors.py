"""Sample physical G1 sensor models in a private Gazebo world without a robot.

Run once per scene set. Pass --baseline /path/to/previous/results when testing a
candidate. A sensor comparison failure returns a nonzero exit code.
"""
import argparse
import copy
import json
import math
import os
from pathlib import Path
import shutil
import sys
import tempfile
import threading
import time
import xml.etree.ElementTree as ET

from preview_market import APP, BASE, VIEWS, environment, make_scene, renderer, simulate


# The established checkout, approach, upstairs and residential lidar probes.
POSES = {
    'store_f1': [(5.316219, 1.601507, .788507, -.02, .028, 1.642),
                 (5.25, 2.46, .78, 0, 0, 1.57), (5.73, -6.32, .78, 0, 0, 1.57)],
    'store_f2': [(8, -5, .755, 0, 0, -.4), (7, -4.52, .755, 0, 0, 1.57),
                 (-7, 1.3, .755, 0, 0, 1.57)],
    'outdoor': [(-11.1, 4.75, .755, 0, 0, 1.95), (-6.1, 5.6, .755, 0, 0, 1.3),
                (22, -5.5, .755, 0, 0, -1.23)],
}
MODEL = APP / 'runtime/locomotion/models/g1_walking.sdf'


def lidar(folder, scene, args):
    from gz.msgs10.laserscan_pb2 import LaserScan
    from gz.transport13 import Node
    report = make_scene(folder, scene, {}, args)
    sdf = folder / (scene + '.sdf')
    graph = ET.parse(sdf)
    world = graph.find('world')
    parts = ET.parse(MODEL).findall("model/link[@name='pelvis']/sensor[@type='gpu_lidar']")
    if len(parts) != 2 or any(p.findtext('lidar/visibility_mask') != '1' for p in parts):
        raise RuntimeError('Unexpected G1 lidar setup')
    seen = {}
    scan = {}
    changed = threading.Condition()
    node = Node()

    def collect(topic, message):
        with changed:
            seen[topic] += 1
            scan[topic] = list(message.ranges)
            changed.notify_all()

    for i, coords in enumerate(POSES[scene]):
        model = ET.SubElement(world, 'model', name='rig_' + str(i))
        ET.SubElement(model, 'static').text = 'true'
        ET.SubElement(model, 'pose').text = ' '.join(map(str, coords))
        link = ET.SubElement(model, 'link', name='pelvis')
        for source in parts:
            sensor = copy.deepcopy(source)
            topic = f"/preview_scan/{scene}/{i}/{sensor.get('name')}"
            sensor.find('topic').text = topic
            link.append(sensor)
            seen[topic] = 0
            if not node.subscribe(LaserScan, topic, lambda msg, k=topic: collect(k, msg)):
                raise RuntimeError('Failed to subscribe to private scan')
    graph.write(sdf, encoding='utf-8')
    with simulate(folder, scene, args.output / (scene + '-scan.log')) as proc:
        with changed:
            end = time.monotonic() + 90
            while min(seen.values()) < 3 and time.monotonic() < end and proc.poll() is None:
                changed.wait(1.)
            if min(seen.values()) < 3:
                raise RuntimeError(f'Missing scan messages {seen}')
            readings = copy.deepcopy(scan)
    rays = {}
    for topic, distances in sorted(readings.items()):
        values = [d if math.isfinite(d) else None for d in distances]
        if len(values) != 181 or any(math.isnan(v) for v in distances):
            raise RuntimeError(f'Invalid scan {topic}')
        rays[topic] = values
        node.unsubscribe(topic)
    if not any(v is not None for row in rays.values() for v in row):
        raise RuntimeError('No finite returns in this scene')
    report.update(poses=POSES[scene], rays=rays, gl_renderer=renderer(folder, args),
                  total=sum(len(r) for r in rays.values()), passed=True)
    name = scene + '-lidar.json'
    if args.baseline:
        base = json.loads((args.baseline / name).read_text())
        if base['poses'] != json.loads(json.dumps(report['poses'])) or set(base['rays']) != set(rays):
            raise RuntimeError('Incompatible lidar baseline')
        errors = []
        changed_misses = 0
        for topic, values in rays.items():
            for a, b in zip(values, base['rays'][topic], strict=True):
                if a is None or b is None:
                    changed_misses += int(a != b)
                else:
                    errors.append(abs(a - b))
        report.update(finite_hits=len(errors), changed_misses=changed_misses, max_error_m=max(errors),
                      passed=not changed_misses and max(errors) < 1.e-5)
    (args.output / name).write_text(json.dumps(report, indent=2) + '\n')
    print(scene, {k:v for k,v in report.items() if k not in ('rays','poses')}, flush=True)
    return report['passed']


def inventory(folder, args):
    # Use the existing 52-pose optical test, with an isolated fixture tree so that
    # its source paths can be switched without touching the working simulator.
    from codex_g1 import render_batches
    from codex_g1.camera_profiles import head_display_model, media_profile
    import verify_product_camera as sweep
    import cv2
    cv2.setNumThreads(1)
    os.environ['G1_MEDIA_PROFILE'] = args.profile
    profile, config = media_profile()
    cam = head_display_model(MODEL, config).find('.//camera')
    if (cam.findtext('horizontal_fov') != ET.parse(MODEL).findtext(
            ".//link[@name='d435_link']/sensor[@type='rgbd_camera']/camera/horizontal_fov")):
        raise RuntimeError('Head camera optics changed')
    render_batches.CACHE_ROOT = folder / 'batches'
    sweep.ROOT = folder
    model = folder / 'runtime/locomotion/models/g1_walking.sdf'
    model.parent.mkdir(parents=True)
    model.symlink_to(MODEL)
    root = folder / 'runtime/district/scenes'
    (root / 'store_f1').mkdir(parents=True)
    (root / 'store_f1/environment.sdf').symlink_to(args.scenes / 'store_f1/environment.sdf')
    district = args.scenes / 'district.sdf'
    (root / 'district.sdf').symlink_to(district if district.is_file() else BASE / 'district.sdf')
    sweep.run(folder, args.output)
    shutil.copyfile(folder / 'gazebo.log', args.output / 'shelf-camera.log')
    path = args.output / 'shelf-camera.json'
    data = json.loads(path.read_text())
    data.update(profile=profile, mask=cam.findtext('visibility_mask'), hfov=cam.findtext('horizontal_fov'),
                gl_renderer=renderer(folder, args),
                passed=data['total'] == len(sweep.STOCK) == data['within_pick_gate'])
    if args.baseline:
        old = json.loads((args.baseline / path.name).read_text())
        if (old['size'],old['hfov']) != (data['size'],data['hfov']):
            raise RuntimeError('Not the same optics and resolution')
        previous = {row['id']:row for row in old['checks']}
        data['max_delta_m'] = max(abs(c['error_m'] - previous[c['id']]['error_m'])
                                  for c in data['checks'] if 'error_m' in c and 'error_m' in previous[c['id']])
    path.write_text(json.dumps(data, indent=2) + '\n')
    return data['passed']


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--scenes', type=Path, default=BASE)
    parser.add_argument('--software', action='store_true')
    parser.add_argument('--baseline', type=Path)
    parser.add_argument('--profile', default=os.environ.get('G1_MEDIA_PROFILE', 'local'))
    parser.add_argument('--only', choices=[*VIEWS, 'inventory', 'lidar'])
    args = parser.parse_args()
    args.scenes = args.scenes.resolve()
    args.output = args.output.resolve()
    if args.baseline and args.baseline.resolve() == args.output:
        parser.error('Use separate output directories')
    args.output.mkdir(exist_ok=True, parents=True)
    modules = [str(APP), str(APP / 'runtime/locomotion/python')]
    sys.path[:0] = modules
    os.environ['PYTHONPATH'] = os.pathsep.join(modules + [os.environ.get('PYTHONPATH', '')])
    ok = True
    for check in [*VIEWS, 'inventory']:
        if args.only not in (None, check) and not (args.only == 'lidar' and check in VIEWS):
            continue
        with tempfile.TemporaryDirectory(prefix='market_probes_') as tmp:
            folder = Path(tmp)
            environment(folder, args)
            ok &= inventory(folder,args) if check == 'inventory' else lidar(folder,check,args)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
