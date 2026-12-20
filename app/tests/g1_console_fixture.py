"""Produce an isolated browser fixture from the actual page and archived G1 samples.

Invoked by g1_console_fixture.cjs. No listeners, control clients, chat sessions or
running course state are needed. Motion/task status and NPC positions are test inputs.
"""
import base64
import io
import json
import sys
import threading
from pathlib import Path
from types import SimpleNamespace

APP = Path(__file__).resolve().parents[1]
EVIDENCE = APP.parent / 'evidence'
WEB = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else APP / 'web'
MISSION = APP / 'runtime/course/missions/66c9cd6a955b42b582a173b4774a02e7'


def encode(raw):
    return base64.b64encode(raw).decode('ascii')


def static_assets(view):
    # For a pre-change web/ snapshot only, relocate the evidence allowlist.
    view.EVIDENCE = EVIDENCE
    for path, (file, mime) in view.ACCEPTANCE_FILES.items():
        view.ACCEPTANCE_FILES[path] = EVIDENCE / file.relative_to(view.APP.parent / 'evidence'), mime

    class Capture(view.Handler):
        def __init__(self, path):
            self.path = path
            self.wfile = io.BytesIO()
            self.do_GET()

        def send_response(self, code, message=None):
            self.code = code

        def send_header(self, key, value):
            if key.lower() == 'content-type':
                self.mime = value

        def end_headers(self):
            pass

        def send_error(self, code, *args):
            self.code = code

    files = {}
    paths = ['/', '/?video=webrtc', '/course.js', '/course.css', '/camera-http.js',
             '/chat-ui.js', '/district-ui.js', '/media-ui.js']
    paths.extend(getattr(view, 'CONSOLE_FILES', {}))
    for path in paths:
        result = Capture(path)
        if result.code == 200:
            files[path] = dict(contentType=result.mime, base64=encode(result.wfile.getvalue()))
    published = {**view.ACCEPTANCE_FILES, **view.accepted_arm_images(EVIDENCE)}
    for path, (file, mime) in published.items():
        if file.is_file():
            files[path] = dict(contentType=mime, path=str(file))
    return files


def read_sample(stock):
    # Runtime is gitignored. For a clean copy use an earlier archived checkout
    # and fill its limited SKU catalog from today's shelf layout, for tests only.
    folder = MISSION
    if not (folder / 'result.json').is_file():
        folder = EVIDENCE / 'c1fedda142284ef492584abe448647ca'
        print('Using archived checkout fixture', folder, file=sys.stderr)
    if not (folder / 'result.json').is_file():
        # A published checkout contains the read-only capture instead of raw order logs.
        replay = APP.parent / 'tools/readonly/sample'
        data = json.loads((replay/'state.json').read_text())
        return dict(pose=data['robot'], arm=data['state']['arm']), replay
    sample = json.loads((folder / 'result.json').read_text())['measurements'][1]
    if folder != MISSION:
        sample['arm'] = json.loads((EVIDENCE / 'gait-recovery/dish-soap.json').read_text())['selected']
        for key, item in stock.items():
            sample['arm']['inventory'].setdefault(key, {'position': item['pick_center']})
    return sample, folder


def materialize():
    # Only load the static page handler. The real chat module would start a manager.
    sys.path[:0] = [str(WEB), str(APP), str(APP / 'web')]
    sys.modules['g1_chat'] = SimpleNamespace(manager=None, remote=None)
    sys.modules['b_config'] = SimpleNamespace(API_BASE=None, OBSERVER_BASE=None, WEB_PORT=None)
    import g1_live_view as view
    from g1_map import render_live_map
    from codex_g1.course_tasks import CourseMissions, ShelfInventory, STOCK
    from codex_g1.district import District

    # Read one recorded stance. Never instantiate CourseMissions, which normally
    # reconciles unfinished orders on disk. No District.connect() or transport.
    sample, folder = read_sample(STOCK)
    env = SimpleNamespace(root=APP, controller=None, ui_motion_lock=threading.Lock())
    district = env.district = District(env)
    env.controller = SimpleNamespace(pose=lambda: sample['pose'])
    people = [dict(id=n['id'], position=n['route'][0]) for n in district.scenes[district.active]['npcs']]
    district.pedestrians = lambda: people
    missions = CourseMissions.__new__(CourseMissions)
    missions.env, missions.lock = env, threading.RLock()
    missions.inventory = ShelfInventory(STOCK)
    missions.task = {'status': 'idle'}
    missions.arm_state = lambda: sample['arm']
    state = missions.state()
    state['arm'].pop('token', None)
    state['motion'] = dict(mode='articulated', status='idle', busy=False, id=None,
                           operation=None, error=None, started_at=0)
    robot = dict(sample['pose'], scene_id=district.active, scene_epoch=district.epoch)
    info = dict(env.oracle.map_info(), named_locations=env.locations.named(), npcs=people)
    raw = (env.oracle.data_dir / 'occupancy.png').read_bytes()
    png = render_live_map(raw, dict(info, product_position=state['arm']['product_position']), robot, [])
    files = static_assets(view)
    files['/chat/map.png'] = dict(contentType='image/png', base64=encode(png))
    files['/api/oracle/map.png'] = dict(contentType='image/png', base64=encode(raw))
    if (folder/'state.json').is_file():
        frames = {'/overhead': [folder/'overhead.jpg', EVIDENCE/'shopping-20261130/doorstep.jpg'],
                  '/camera': [folder/'source.jpg', APP/'tests/samples/course_detergent.jpg']}
    else:
        frames = {'/overhead': [folder/'at_pickup-observer.jpg', folder/'locating-observer.jpg'],
                  '/camera': [EVIDENCE/'shop-vision/shelf-overlay.jpg', EVIDENCE/'shop-vision/detergent-camera.jpg']}
    return dict(files=files, state=state, district=district.state(), robot=robot,
                locations=district.search(), map=info, local=env.locations.search(),
                frames={key: list(map(str, pair)) for key, pair in frames.items()})


if __name__ == '__main__':
    # Fail closed even if a future import or page render starts using HTTP.
    def offline(event, args):
        if event in ('socket.connect', 'socket.bind', 'socket.getaddrinfo'):
            raise RuntimeError('Network access is disabled for the G1 console fixture')

    sys.addaudithook(offline)
    print(json.dumps(materialize(), ensure_ascii=False))
