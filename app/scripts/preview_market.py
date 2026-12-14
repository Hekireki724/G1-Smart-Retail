"""Offline Gazebo/Ogre2 scene comparisons, using isolated static cameras only.

From an activated Gazebo 8 environment:
    G1_SCENE_STYLE=original python -B app/scripts/preview_market.py /tmp/market/before
    G1_SCENE_STYLE=market python -B app/scripts/preview_market.py /tmp/market/after
    python -B app/scripts/preview_market.py /tmp/market/entry --observer-profile local

Use --scenes /path/to/candidate for a precomposed directory instead of the
installed asset set. The side-by-side presets use a common 1.35 radian lens,
mask 6 for the roofless observer and 14 for indoor detail below 2.25 metres.
One subscribed virtual sensor at a time is sampled after three warmup frames.
Output FPS measures callback cadence, not the complete walking simulation.

Use --software with a Mesa EGL vendor file to require software rendering.
No ROS, course services, agents, robot models or controller commands are used.
"""
import argparse
from contextlib import contextmanager
import hashlib
import json
import os
from pathlib import Path
import signal
import statistics
import subprocess
import sys
import tempfile
import threading
import time
import uuid
import xml.etree.ElementTree as ET

APP = Path(__file__).resolve().parents[1]
BASE = APP / 'runtime/district/scenes'
# World X, Y, Z in metres, pitch and yaw in radians. Roll is always zero.
VIEWS = {
    'store_f1': {
        'hall': (-2.5, -8.5, 1.75, .104, 1.18),
        'orchard': (-6.65, .87, 1.69, .059, 2.20),
        'counter': (2.75, -7.9, 2.05, .334634, .80179),
        'shelf': (5.8, 1.73, .96, .080801, 1.65999),
        'produce': (-5.95, 1.5, 1.75, .054, 1.33),
        'aisle': (-.6, -1.38, 1.70, .135, .41),
        'overview': (-7.7, -14.8, 15.4, .785, 1.13),
    },
    'store_f2': {
        'upper': (2.1, -8, 2.1, .09444, .75448),
        'books': (-4.3, -7.5, 1.55, .06, 2.02),
        'toys': (.1, -6.4, 1.42, .07, 1.53),
        'appliances': (-1.8, -.30, 1.52, .08, 1.04),
        'gallery': (-7.7, -14.8, 15.4, .785, 1.13),
    },
    'outdoor': {
        'street': (-14, -3, 3.2, .083014, .982794),
        'house': (-2.65, -.25, 2.0, -.069, 1.914),
        'shop': (14.5, -.65, 2.2, -.035, 1.24),
        'bench': (18.6, -3.1, 1.95, .254681, -.868539),
        'boulevard': (15.8, -4.6, 1.61, .02, 2.925),
        'district': (-22, -17, 19, .701, .65),
    },
}


def environment(folder, args):
    os.environ.update(
        HOME=str(folder), GZ_HOMEDIR=str(folder / 'gz'),
        GZ_LOG_PATH=str(folder / 'logs'), GZ_PARTITION='g1_preview_' + uuid.uuid4().hex,
        GZ_IP='127.0.0.1', ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='227',
        XDG_CONFIG_HOME=str(folder / 'config'), XDG_RUNTIME_DIR=str(folder / 'xdg'),
        XDG_CACHE_HOME=str(folder / 'cache'), XDG_DATA_HOME=str(folder / 'data'),
        G1_RUNTIME_DIR=str(folder), TMPDIR=str(folder),
        OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', LP_NUM_THREADS='3',
    )
    for name in ('gz', 'logs', 'config', 'xdg', 'data', 'cache'):
        (folder / name).mkdir(mode=0o700)
    for name in ('G1_COURSE_INSTANCE', 'G1_STACK_GENERATION', 'DISPLAY', 'WAYLAND_DISPLAY',
                 'GZ_SIM_SYSTEM_PLUGIN_PATH', 'GZ_SIM_RESOURCE_PATH'):
        os.environ.pop(name, None)
    from codex_g1 import market_scene
    market_scene.CACHE = folder / 'scene-cache'
    if args.software:
        vendor = Path(os.environ.get('__EGL_VENDOR_LIBRARY_FILENAMES',
                                     '/usr/share/glvnd/egl_vendor.d/50_mesa.json'))
        if 'libEGL_mesa' not in json.loads(vendor.read_text())['ICD']['library_path']:
            raise RuntimeError('Software preview requires the Mesa EGL vendor file')
        os.environ.update(__EGL_VENDOR_LIBRARY_FILENAMES=str(vendor.resolve()),
                          LIBGL_ALWAYS_SOFTWARE='1', GALLIUM_DRIVER='llvmpipe',
                          EGL_PLATFORM='surfaceless', CUDA_VISIBLE_DEVICES='')


def make_scene(folder, scene_id, views, args):
    from codex_g1 import render_batches
    from codex_g1.course_arms import STOCK, product_sdf
    render_batches.CACHE_ROOT = folder / 'batches'
    src = args.scenes / scene_id / 'environment.sdf'
    district = args.scenes / 'district.sdf'
    if not district.exists():
        district = BASE / 'district.sdf'
    graph = ET.parse(district)
    world = graph.find('world')
    world.set('name', 'market_preview')
    # Keep the project lighting, scene settings and ground. Drop all live systems.
    for part in list(world):
        if part.tag in ('physics', 'gravity', 'scene', 'light'):
            continue
        if part.tag == 'model' and part.get('name') == 'ground_plane':
            continue
        world.remove(part)
    for name in ('Physics', 'Sensors'):
        plugin = ET.SubElement(world, 'plugin', filename='gz-sim-'+name.lower()+'-system',
                               name='gz::sim::systems::'+name)
        if name == 'Sensors':
            ET.SubElement(plugin, 'render_engine').text = 'ogre2'
    model = ET.parse(render_batches.render_scene(src)).find('model')
    if model.get('name') != 'scene_environment' or model.findtext('static') != 'true':
        raise RuntimeError('Expected a static course environment')
    world.append(model)
    if scene_id == 'store_f1':
        for key, data in STOCK.items():
            item = ET.fromstring(product_sdf(key)).find('model')
            item.find('static').text = 'true'
            item.find('pose').text = ' '.join(map(str, (*data['pick_center'], 0, 0, 0)))
            world.append(item)
    for m in world.findall('model'):
        if any(m.find('.//' + t) is not None for t in ('plugin', 'include', 'sensor')):
            raise RuntimeError('Unexpected system in preview geometry')
    for field in world.iter():
        if field.tag == 'uri' or field.tag.endswith('_map'):
            path = (field.text or '').strip()
            if path:
                asset = Path(path.removeprefix('file://'))
                if not asset.is_absolute():
                    asset = (src.parent / asset).resolve()
                if not asset.is_file():
                    raise FileNotFoundError(asset)
                field.text = str(asset)
    for name, params in views.items():
        x, y, z, pitch, yaw = params['pose']
        rig = ET.SubElement(world, 'model', name='rig_' + name)
        ET.SubElement(rig, 'static').text = 'true'
        ET.SubElement(rig, 'pose').text = f'{x} {y} {z} 0 {pitch} {yaw}'
        link = ET.SubElement(rig, 'link', name='lens')
        sensor = ET.SubElement(link, 'sensor', name='rgb', type='camera')
        ET.SubElement(sensor, 'always_on').text = 'true'
        ET.SubElement(sensor, 'update_rate').text = str(args.hz)
        ET.SubElement(sensor, 'topic').text = '/preview/' + name
        camera = ET.SubElement(sensor, 'camera')
        ET.SubElement(camera, 'horizontal_fov').text = str(args.fov)
        ET.SubElement(camera, 'visibility_mask').text = str(params['mask'])
        image = ET.SubElement(camera, 'image')
        ET.SubElement(image, 'width').text = str(args.width)
        ET.SubElement(image, 'height').text = str(args.width * 3 // 4)
        ET.SubElement(image, 'format').text = 'R8G8B8'
        clip = ET.SubElement(camera, 'clip')
        ET.SubElement(clip, 'near').text = '0.1'
        ET.SubElement(clip, 'far').text = '80'
    sdf = folder / (scene_id + '.sdf')
    graph.write(sdf, encoding='utf-8', xml_declaration=True)
    return dict(source_sha256=hashlib.sha256(src.read_bytes()).hexdigest(),
                district_sha256=hashlib.sha256(district.read_bytes()).hexdigest(),
                visual_count=len(world.findall('.//visual')), stock=len(STOCK) if scene_id == 'store_f1' else 0)


@contextmanager
def simulate(folder, scene_id, log_path):
    with log_path.open('wb') as log:
        proc = subprocess.Popen(['gz', 'sim', '-s', '-r', '--headless-rendering',
                                 str(folder / (scene_id + '.sdf'))], cwd=folder,
                                start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
        try:
            yield proc
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait(timeout=4)


def renderer(folder, args):
    report = {}
    for ogre in folder.rglob('*.log'):
        for line in ogre.read_text(errors='replace').splitlines():
            if 'GL_RENDERER' in line:
                report['gl_renderer'] = line.strip()
    if args.software and 'llvmpipe' not in report.get('gl_renderer', '').lower():
        raise RuntimeError('Unable to confirm llvmpipe in Ogre log')
    return report.get('gl_renderer', 'unknown')


def run(folder, scene_id, views, args):
    from gz.transport13 import Node
    from gz.msgs10.image_pb2 import Image
    from PIL import Image as Pil
    scene = make_scene(folder, scene_id, views, args)
    report = dict(scene_id=scene_id, width=args.width, height=args.width * 3 // 4,
                  hfov=args.fov, sensor_hz=args.hz, software=args.software, cameras=views, **scene)
    log_path = args.output / (scene_id + '.log')
    node = Node()
    start = time.monotonic()
    with simulate(folder, scene_id, log_path) as proc:
        for name, params in views.items():
            topic = '/preview/' + name
            serial = []
            frame = []
            cond = threading.Condition()

            def receive(message, frames=frame, samples=serial, signal_frame=cond):
                stamp = message.header.stamp
                with signal_frame:
                    samples.append((time.monotonic(), stamp.sec + stamp.nsec * 1e-9))
                    frames[:] = [message]
                    signal_frame.notify_all()

            if not node.subscribe(Image, topic, receive):
                raise RuntimeError(f'Cannot subscribe to {topic}')
            end = time.monotonic() + 90
            warm = 3
            with cond:
                while len(serial) < warm + args.frames and proc.poll() is None and time.monotonic() < end:
                    cond.wait(1)
                if len(serial) < warm + args.frames:
                    raise RuntimeError('Missing Gazebo frames, see ' + str(log_path))
                sample = serial[warm:warm + args.frames]
                msg = frame[-1]
            node.unsubscribe(topic)
            if (msg.width, msg.height) != (args.width, args.width * 3 // 4):
                raise RuntimeError('Wrong camera output size')
            raw = 'RGBA' if msg.step == 4 * msg.width else 'RGB'
            im = Pil.frombytes(raw, (msg.width, msg.height), msg.data).convert('RGB')
            if max(b - a for a, b in im.getextrema()) < 8:
                raise RuntimeError('No image contrast, inspect Ogre log')
            target = args.output / (name + '.png')
            im.save(target, compress_level=2)
            wall = sample[-1][0] - sample[0][0]
            simulated = sample[-1][1] - sample[0][1]
            dt_ms = [round((b[0]-a[0])*1000, 3) for a, b in zip(sample, sample[1:])]
            params.update(frames=len(sample), wall_s=wall, sim_s=simulated,
                          fps=(len(sample) - 1) / wall, rtf=simulated / wall,
                          intervals_ms=dt_ms, median_ms=statistics.median(dt_ms),
                          sha256=hashlib.sha256(target.read_bytes()).hexdigest())
            if 'startup_s' not in report:
                report['startup_s'] = serial[0][0] - start
            print(f'{name} {params["fps"]:.2f} fps, {target}', flush=True)
    report['gl_renderer'] = renderer(folder, args)
    (args.output / (scene_id + '.json')).write_text(json.dumps(report, indent=2) + '\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--scenes', type=Path, default=BASE)
    parser.add_argument('--scene', choices=tuple(VIEWS), action='append')
    parser.add_argument('--view', choices=[key for rows in VIEWS.values() for key in rows], action='append')
    parser.add_argument('--width', type=int, default=1440)
    parser.add_argument('--observer-profile', choices=['local_smooth', 'local', 'local_detail'],
                        help='Use the native local launch camera instead of the comparison presets')
    parser.add_argument('--frames', type=int, default=12)
    parser.add_argument('--fov', type=float, default=1.35)
    parser.add_argument('--software', action='store_true')
    args = parser.parse_args()
    args.hz = 30
    if args.observer_profile:
        if args.view or args.scene:
            parser.error('Use a profile or explicit scene/pose presets, not both')
        cfg = json.loads((APP / 'config/media_defaults.json').read_text())
        observer = cfg['profiles'][args.observer_profile]['observer']
        args.width = observer['width']
        args.hz = observer['hz']
        args.scene = ['store_f1']
        args.fov = 1.35
        if args.width * 3 != observer['height'] * 4:
            parser.error('Native camera must use a 4:3 aspect ratio')
    args.scenes = args.scenes.resolve()
    args.output = args.output.resolve()
    if args.width % 4 or not 320 <= args.width <= 3840 or not 2 <= args.frames <= 200 or not .5 <= args.fov <= 2.:
        parser.error('Check width, field of view and frame count')
    args.output.mkdir(parents=True, exist_ok=True)
    sys.path.insert(0, str(APP))
    for scene in args.scene or VIEWS:
        views = {name: dict(pose=p, mask=14 if scene != 'outdoor' and p[2] < 2.25 else 6)
                 for name, p in VIEWS[scene].items() if args.view is None or name in args.view}
        if args.observer_profile:
            views = {args.observer_profile: dict(pose=(0, -12.7, 14.4, .93, 1.57079632679), mask=6)}
        if views:
            with tempfile.TemporaryDirectory(prefix='market_preview_') as tmp:
                folder = Path(tmp)
                environment(folder, args)
                run(folder, scene, views, args)


if __name__ == '__main__':
    main()
