import json
import re
import time
import threading
from contextlib import nullcontext
import urllib.request
import urllib.error
from urllib.parse import parse_qs, urlsplit
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from b_config import API_BASE as BASE, OBSERVER_BASE, WEB_PORT
from pathlib import Path
from codex_g1.motion_operations import pending_switch
from g1_chat import manager, remote
from media_client import signaling

APP = Path(__file__).resolve().parents[1]
EVIDENCE = APP.parent / 'evidence'
ACCEPTED_TASK = '623d7c4e35a9439c81854fe6a07c5d08'
ACCEPTANCE_LABEL = ('原集成版回放' if ACCEPTED_TASK == 'cacb0cb4d0ec4b37b4b33fa75cd17cdf' else '跨层订单回放')
ACCEPTANCE_FILES = {
    '/acceptance/replay.mp4': (EVIDENCE / ('browser-' + ACCEPTED_TASK) / 'real-task-replay.mp4', 'video/mp4'),
    '/acceptance/result.json': (EVIDENCE / ACCEPTED_TASK / 'result.json', 'application/json; charset=utf-8'),
}

ARM_ROUTES = {
    'articulated': '/acceptance/arms/articulated.jpg',
    'locked': '/acceptance/arms/locked.jpg',
}
SHOPPING_FILES = {
    '/acceptance/shopping/grasp.jpg': ('shelf-grasp.jpg','image/jpeg'),
    '/acceptance/shopping/checkout.json': ('checkout.json','application/json; charset=utf-8'),
    '/acceptance/shopping/doorstep.jpg': ('doorstep.jpg','image/jpeg'),
    '/acceptance/shopping/delivery.json': ('delivery.json','application/json; charset=utf-8'),
}
for route, (filename, mime) in SHOPPING_FILES.items():
    ACCEPTANCE_FILES[route] = (EVIDENCE/'shopping-20261130'/filename, mime)


def shopping_links():
    names = ('货架实拍','收银单实测','住宅交付实拍','配送单实测')
    links = [f'<a href="{url}" target="_blank" rel="noopener">{name}</a>'
             for url,name in zip(SHOPPING_FILES,names) if ACCEPTANCE_FILES[url][0].is_file()]
    if not links:
        return ''
    return '<details class="measurements"><summary>购物与配送实测</summary><nav>' + ' · '.join(links) + '</nav></details>'

ARM_STAGES = ('approach', 'grasp', 'lift', 'carry', 'release', 'after')


def accepted_arm_images(evidence):
    """Resolve explicitly published, audited orders to the two fixed public URLs."""
    review = evidence / 'arm-posture-review'
    try:
        orders = json.loads((review/'accepted-orders.json').read_text())
    except (OSError, ValueError):
        return {}
    if not isinstance(orders, dict):
        return {}
    images = {}
    for mode, route in ARM_ROUTES.items():
        ident = orders.get(mode)
        if not isinstance(ident, str) or not re.fullmatch('[0-9a-f]{32}', ident):
            continue
        order, photos = evidence/ident, review/ident
        try:
            delivery = json.loads((order/'delivery-audit.json').read_text())
            posture = json.loads((order/'arm-audit.json').read_text())
            camera = json.loads((photos/'camera.json').read_text())
            if (delivery['passed'] is not True or delivery['id'] != ident
                    or (delivery['task_status'], delivery['task_stage']) != ('success', 'placed')
                    or posture['passed'] is not True or posture['missing_phases']
                    or Path(posture['trace']).parent.name != ident
                    or camera['id'] != ident or camera['mode'] != mode or camera['missing']
                    or camera['task_status'] != 'success' or camera['task_stage'] != 'placed'):
                continue
            if not all(camera['frames'][key]['image'] == key+'.jpg' and (photos/(key+'.jpg')).is_file()
                       for key in ARM_STAGES):
                continue
            photo = photos/'stages.jpg'
            if photo.resolve(strict=True) != photo.absolute():
                continue
            from PIL import Image
            with Image.open(photo) as image:
                if image.format != 'JPEG':
                    continue
                image.load()
            images[route] = (photo, 'image/jpeg')
        except (OSError, ValueError, KeyError, TypeError):
            continue
    return images


def arm_links(images):
    labels = {'articulated':'腿部可动', 'locked':'腿部锁定'}
    links = [f'<a href="{route}" target="_blank" rel="noopener">{labels[mode]} · 六阶段实拍</a>'
             for mode, route in ARM_ROUTES.items() if route in images]
    if not links:
        return ''
    return ('<details class="measurements arm-evidence"><summary>双臂动作实拍</summary>'
            '<nav aria-label="双臂取放验收">' + ''.join(links) + '</nav></details>')

CONSOLE = Path(__file__).with_name('console')
PAGE = (CONSOLE / 'index.html').read_text(encoding='utf-8')
CONSOLE_FILES = {
    '/console/' + name: CONSOLE / name for name in (
        'motion.css', 'motion.js', 'lucide.min.js', 'lucide.LICENSE.txt',
        'console.css', 'frost.css', 'detection.css', 'detection.js', 'ui.js', 'scene.js', 'tasks.js', 'map.js', 'chat.js', 'verify.js',
    )
}


def page_html(rtc=False):
    camera = ('<video id="overhead" autoplay muted playsinline draggable="false"></video>'
              if rtc else '<img id="overhead" alt="等待 Gazebo 场景画面" draggable="false">')
    script = '<script src="/media-ui.js"></script>' if rtc else ''
    links = shopping_links() + arm_links(accepted_arm_images(EVIDENCE))
    return (PAGE.replace('CAMERA_ELEMENT', camera).replace('RTC_SCRIPT', script)
            .replace('REPLAY_LABEL', ACCEPTANCE_LABEL).replace('ARM_ACCEPTANCE', links))


class Handler(BaseHTTPRequestHandler):
    chat_submission = threading.Lock()

    def handle_one_request(self):
        try:
            super().handle_one_request()
        except (BrokenPipeError,ConnectionResetError):
            self.close_connection = True

    def serve_evidence(self, head_only=False):
        files = ACCEPTANCE_FILES if self.path in ACCEPTANCE_FILES else accepted_arm_images(EVIDENCE)
        if self.path not in files:
            self.send_error(404)
            return
        path, mime = files[self.path]
        try:
            stream = path.open('rb')
        except FileNotFoundError:
            self.send_error(404)
            return
        with stream:
            size = path.stat().st_size
            start, end = 0, size - 1
            requested = self.headers.get('Range')
            if requested:
                match = re.fullmatch(r'bytes=(\d*)-(\d*)',requested)
                try:
                    if not match or not any(match.groups()):
                        raise ValueError()
                    left,right = match.groups()
                    if left:
                        start = int(left)
                        if right:
                            end = min(end,int(right))
                    else:
                        start = max(0,size-int(right))
                    if start > end:
                        raise ValueError()
                except ValueError:
                    self.send_response(416)
                    self.send_header('Content-Range',f'bytes */{size}')
                    self.send_header('Content-Length','0')
                    self.end_headers()
                    return
            self.send_response(206 if requested else 200)
            self.send_header('Content-Type',mime)
            self.send_header('Accept-Ranges','bytes')
            if requested:
                self.send_header('Content-Range',f'bytes {start}-{end}/{size}')
            length = end-start+1
            self.send_header('Content-Length',str(length))
            self.send_header('Cache-Control','private, no-cache')
            self.end_headers()
            if head_only:
                return
            stream.seek(start)
            while length:
                data = stream.read(min(length,64*1024))
                if not data:
                    break
                self.wfile.write(data)
                length -= len(data)

    def do_HEAD(self):
        if self.path in ACCEPTANCE_FILES or self.path in ARM_ROUTES.values():
            self.serve_evidence(head_only=True)
        else:
            self.send_error(404)

    def send_json(self, data, status=200):
        raw = json.dumps(data, ensure_ascii=False).encode()
        self.send_response(status)
        self.send_header('Content-Type','application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(raw)))
        self.send_header('Cache-Control','no-store')
        self.end_headers()
        try:
            self.wfile.write(raw)
        except (BrokenPipeError,ConnectionResetError):
            pass

    def do_POST(self):
        origin = self.headers.get('Origin')
        host = self.headers.get('Host')
        if host not in (f'127.0.0.1:{WEB_PORT}', f'localhost:{WEB_PORT}') or (origin and origin != 'http://' + host):
            self.send_json({'error':'请使用本机课程页面操作'},403)
            return
        if self.headers.get_content_type() != 'application/json':
            self.send_json({'error':'需要 JSON 请求'},415)
            return
        try:
            length = int(self.headers.get('Content-Length', '0'))
            if length < 0 or length > 120000:
                raise ValueError('request too large')
        except ValueError as exc:
            self.send_json({'error':str(exc)},400)
            return
        if self.path in ('/course/mode','/course/recover','/course/speed','/course/task','/course/arm','/course/cancel','/district/interact','/district/npcs'):
            try:
                if length > 4096:
                    raise ValueError('request too large')
                body = json.loads(self.rfile.read(length) or b'{}')
                if not isinstance(body, dict):
                    raise ValueError('expected an object')
                control = self.path in ('/course/mode', '/course/recover')
                with self.chat_submission if control else nullcontext():
                    if control:
                        field, choices = (('mode', ('articulated', 'locked')) if self.path == '/course/mode'
                                          else ('action', ('spawn', 'posture', 'unstick')))
                        if body.get(field) not in choices:
                            raise ValueError('未知的运动模式或复位操作')
                        current = remote('/course/state', timeout=5).get('motion', {})
                        if current.get('busy'):
                            raise RuntimeError('机器人正在切换模式或复位')
                        if field == 'action' or current.get('mode') != body[field]:
                            manager.interrupt_for_recovery()
                    request = urllib.request.Request(BASE+self.path, data=json.dumps(body).encode(),
                                                     headers={'Content-Type':'application/json'})
                    with urllib.request.urlopen(request,timeout=90) as response:
                        self.send_json(json.load(response),response.status)
            except RuntimeError as exc:
                self.send_json({'error':str(exc)},409)
            except urllib.error.HTTPError as exc:
                self.send_json(json.loads(exc.read()),exc.code)
            except ValueError as exc:
                self.send_json({'error':str(exc)},400)
            except OSError as exc:
                self.send_json({'error':str(exc)},502)
            return
        if self.path == '/media/offer':
            try:
                size=int(self.headers.get('Content-Length','0'))
                if size>120000:raise ValueError('offer too large')
                body=json.loads(self.rfile.read(size));self.send_json(signaling('offer',body,OBSERVER_BASE))
            except Exception as exc:self.send_json({'error':str(exc)},502)
            return
        if self.path in ('/chat/message', '/chat/stop', '/agent/tool'):
            try:
                body=json.loads(self.rfile.read(int(self.headers.get('Content-Length','0'))) or b'{}')
                if self.path=='/agent/tool':
                    result=manager.tool(body.get('token'),body.get('tool'),body.get('args',{}))
                elif self.path=='/chat/stop':
                    result=manager.submit('停止当前任务',stop_only=True)
                else:
                    with self.chat_submission:
                        state = remote('/course/state', timeout=5)
                        if state.get('motion', {}).get('busy'):
                            raise PermissionError('机器人正在切换模式或复位，请完成后重新发送')
                        result = manager.submit(body.get('text', ''))
                self.send_json(result,200)
            except PermissionError as exc:
                self.send_json({'error':str(exc)},409)
            except Exception as exc:
                self.send_json({'error':str(exc)},400)
            return
        if self.path != '/pose':
            self.send_error(404)
            return
        try:
            data = self.rfile.read(int(self.headers['Content-Length']))
            req = urllib.request.Request(OBSERVER_BASE+'/pose', data=data, headers={'Content-Type':'application/json'})
            with urllib.request.urlopen(req, timeout=5) as response:
                result = response.read()
            self.send_response(200)
            self.send_header('Content-Type','application/json')
            self.send_header('Content-Length',str(len(result)))
            self.end_headers()
            self.wfile.write(result)
        except Exception as exc:
            self.send_json({'error':str(exc)},502)

    def do_GET(self):
        try:
            if self.path in ACCEPTANCE_FILES or self.path in ARM_ROUTES.values():
                self.serve_evidence()
                return
            if self.path == '/pose/status':
                with urllib.request.urlopen(OBSERVER_BASE+'/pose/status',timeout=3) as response:
                    self.send_json(json.load(response),200)
                return
            if self.path == '/course/state':
                try:
                    course = remote('/course/state',timeout=5)
                except (OSError, RuntimeError):
                    switch = pending_switch(APP)
                    if not switch or switch['status'] not in ('failed', 'running'):
                        raise
                    self.send_json(dict(motion=dict(switch, mode=None, available=False), busy=True, task={'status':'idle'},
                                        arm={'available':False}, scene_id=None, products=[],
                                        destinations=[], arm_actions=[]))
                    return
                manager.set_course_overlay(course)
                self.send_json(course)
                return
            if self.path in CONSOLE_FILES:
                asset = CONSOLE_FILES[self.path]
                data = asset.read_bytes()
                mime = {'.js': 'text/javascript', '.css': 'text/css', '.txt': 'text/plain'}[asset.suffix] + '; charset=utf-8'
            elif self.path in ('/course.js','/course.css','/camera-http.js'):
                name = self.path.lstrip('/')
                data = Path(__file__).with_name(name).read_bytes()
                mime = ('text/css' if name.endswith('.css') else 'text/javascript') + '; charset=utf-8'
            elif self.path in ('/media/config','/media/status'):
                self.send_json(signaling(self.path.rsplit('/',1)[-1],observer_base=OBSERVER_BASE))
                return
            elif self.path == '/media-ui.js':
                data=Path(__file__).with_name('g1_media.js').read_bytes();mime='text/javascript; charset=utf-8'
            elif self.path == '/district-ui.js':
                data=Path(__file__).with_name('g1_district.js').read_bytes();mime='text/javascript; charset=utf-8'
            elif self.path == '/chat/state':
                self.send_json(manager.snapshot())
                return
            elif self.path == '/chat-ui.js':
                data=Path(__file__).with_name('g1_chat_ui.js').read_bytes()
                mime='text/javascript; charset=utf-8'
            elif self.path == '/chat/map.png':
                data,mime=manager.live_map(),'image/png'
            elif self.path in ('/', '/?video=webrtc'):
                data = page_html(self.path.endswith('webrtc')).encode()
                mime = 'text/html; charset=utf-8'
            elif urlsplit(self.path).path in ('/overhead','/camera'):
                lens=urlsplit(self.path)
                tier=parse_qs(lens.query).get('tier',['full'])
                if len(tier)!=1 or tier[0] not in ('full','economy'):
                    self.send_error(400,'Unknown JPEG tier')
                    return
                route = '/frame.jpg' if lens.path == '/overhead' else '/head.jpg'
                request = urllib.request.Request(OBSERVER_BASE+route+'?tier='+tier[0])
                if self.headers.get('If-None-Match'):
                    request.add_header('If-None-Match',self.headers['If-None-Match'])
                try:
                    source=urllib.request.urlopen(request,timeout=6)
                except urllib.error.HTTPError as exc:
                    if exc.code not in (304,503):raise
                    source=exc
                with source:
                    data=source.read()
                    self.send_response(source.status)
                    for key in ('Content-Type','ETag','X-Gazebo-Sim-Time','X-Frame-Sequence','X-Frame-Tier','X-Frame-Service-Ms','X-Observer-Pose-Seq',
                                'X-Frame-Captured-Unix-Ns','X-Head-Tracking-Entity','X-G1-Detection'):
                        if key in source.headers:self.send_header(key,source.headers[key])
                    sent_ns=time.time_ns()
                    captured_ns=source.headers.get('X-Frame-Captured-Unix-Ns')
                    if captured_ns:
                        self.send_header('X-Frame-Age',f'{max(0,sent_ns-int(captured_ns))/1e9:.4f}')
                    elif 'X-Frame-Age' in source.headers:
                        self.send_header('X-Frame-Age',source.headers['X-Frame-Age'])
                    self.send_header('X-Frame-Sent-Unix-Ns',str(sent_ns))
                    self.send_header('Cache-Control','no-store')
                    if source.status!=304:self.send_header('Content-Length',str(len(data)))
                    self.end_headers()
                    if data:self.wfile.write(data)
                return
            elif self.path.startswith('/api/'):
                with urllib.request.urlopen(BASE+self.path[4:], timeout=10) as r:
                    data, mime = r.read(), r.headers.get('Content-Type','application/json')
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header('Content-Type',mime)
            self.send_header('Content-Length',str(len(data)))
            self.send_header('Cache-Control','no-store')
            self.end_headers()
            self.wfile.write(data)
        except (BrokenPipeError,ConnectionResetError):
            self.close_connection = True
        except Exception as e:
            self.send_json({'error':str(e)},502)
    def log_message(self,*args):
        pass

if __name__=='__main__':
    ThreadingHTTPServer(('127.0.0.1',WEB_PORT),Handler).serve_forever()
