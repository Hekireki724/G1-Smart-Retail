"""Live Gazebo observer camera with orbit controls; isolated from robot control."""
import urllib.request
from urllib.parse import parse_qs, urlsplit
import json
import os
from single_instance import acquire
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
from camera_frames import GazeboFrames, TrackedHeadFrames
from camera_pose_queue import PoseMailbox
from codex_g1.camera_profiles import HEAD_TRACKING_TOPIC, media_profile, observer_start
from gz.transport13 import Node
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.image_pb2 import Image

node = Node()
cv2.setNumThreads(1)
profile_name, settings = media_profile()
display = dict(jpeg_444=settings.get('jpeg_444', False), native_only=settings.get('native_only', False))
initial_view, initial_orbit = observer_start(display['native_only'])
observer = GazeboFrames(settings['jpeg_quality'], **display)
head = (GazeboFrames if profile_name=='legacy' else TrackedHeadFrames)(
    settings['jpeg_quality'], economy_width=480, **display)
from codex_g1.product_vision import HeadOverlay
from codex_g1.course_arms import STOCK
head.overlay = HeadOverlay(STOCK)
poses = PoseMailbox()


def call(service, request, response_type):
    result, response = node.request(service, request, type(request), response_type, 3000)
    if not result or not response.data:
        raise RuntimeError('Gazebo service failed: ' + service)


def pose_worker():
    # gz.transport's blocking Python binding holds the interpreter lock.
    # Keep HTTP delivery and sensor callbacks in this process while Gazebo applies an orbit.
    import subprocess
    import sys
    from pathlib import Path

    command = [sys.executable, '-Bu', str(Path(__file__).with_name('observer_pose_worker.py'))]
    while True:
        with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              text=True, bufsize=1) as worker:
            def apply(view):
                worker.stdin.write(json.dumps(view) + '\n')
                worker.stdin.flush()
                answer = worker.stdout.readline()
                if not answer:
                    raise RuntimeError('Observer pose worker disconnected')
                error = json.loads(answer).get('error')
                if error:
                    raise RuntimeError(error)
            while worker.poll() is None:
                poses.apply_one(apply, lambda: observer.status()['sequence'])


class Handler(BaseHTTPRequestHandler):
    def proxy_rtc(self):
        data=self.rfile.read(int(self.headers.get('Content-Length','0'))) if self.command=='POST' else None
        req=urllib.request.Request('http://127.0.0.1:9283'+self.path,data=data,headers={'Content-Type':'application/json'})
        try:
            with urllib.request.urlopen(req,timeout=20) as response:payload=response.read()
            self.send_response(200);self.send_header('Content-Type','application/json')
            self.send_header('Content-Length',str(len(payload)));self.send_header('Cache-Control','no-store')
            self.end_headers();self.wfile.write(payload)
        except Exception as exc:self.send_error(502,str(exc))

    def do_GET(self):
        if self.path.startswith('/rtc/'):
            return self.proxy_rtc()
        if self.path == '/pose/status':
            status = poses.status(observer.status()['sequence'])
            if display['native_only'] and not status['requested_seq']:
                status['initial_pose'] = initial_orbit
            data=json.dumps(status).encode()
            self.send_response(200);self.send_header('Content-Type','application/json')
            self.send_header('Cache-Control','no-store')
            self.send_header('Content-Length',str(len(data)));self.end_headers()
            self.wfile.write(data)
            return
        if self.path in ('/frames/status','/metrics'):
            data=json.dumps(dict(profile=profile_name, observer=observer.status(), head=head.status())).encode()
            self.send_response(200)
            self.send_header('Content-Type','application/json')
            self.send_header('Content-Length',str(len(data)))
            self.end_headers()
            self.wfile.write(data)
            return
        route=urlsplit(self.path)
        source = {'/frame.jpg': observer, '/frame': observer, '/head.jpg': head, '/': observer}.get(route.path)
        if source is None:
            self.send_error(404)
            return
        try:
            tier=parse_qs(route.query).get('tier',['full'])
            if len(tier)!=1 or tier[0] not in ('full','economy'):
                self.send_error(400,'Unknown JPEG tier')
                return
            started=time.monotonic()
            data, headers = source.jpeg(self.headers.get('If-None-Match'),tier=tier[0])
            headers['X-Frame-Service-Ms']=f'{(time.monotonic()-started)*1000:.2f}'
            if source is observer:
                seq=int(headers['X-Frame-Sequence'].rsplit('-',1)[1])
                applied=poses.status(seq)
                if applied['ready']:
                    headers['X-Observer-Pose-Seq']=str(applied['applied_seq'])
            self.send_response(200 if data is not None else 304)
            if data is not None:
                self.send_header('Content-Type', 'image/jpeg')
                self.send_header('Content-Length',str(len(data)))
            for name, value in headers.items():
                self.send_header(name,value)
            self.send_header('X-Frame-Sent-Unix-Ns',str(time.time_ns()))
            self.send_header('Cache-Control','no-store')
            self.end_headers()
            if data is not None:self.wfile.write(data)
        except (BrokenPipeError,ConnectionResetError):
            pass
        except (ValueError,RuntimeError,TimeoutError) as exc:
            self.send_error(503,str(exc))

    def do_POST(self):
        if self.path.startswith('/rtc/'):
            return self.proxy_rtc()
        try:
            state = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
            data = json.dumps(poses.submit(state)).encode()
            self.send_response(200)
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        except Exception as exc:
            self.send_error(400, str(exc))

    def log_message(self, *args):
        pass


if __name__ == '__main__':
    if os.environ.get('GZ_PARTITION') != 'g1_course_acceptance_216':
        raise RuntimeError('Use the isolated B runtime configuration')
    acquire('observer')
    port = int(os.environ.get('G1_B_OBSERVER_PORT', '9281'))
    if port != 9281:
        raise ValueError('B observer port is reserved as 9281')
    # Replace only B's observer camera so a camera-rate upgrade does not reset physics.
    from gz.msgs10.entity_pb2 import Entity
    try:call('/world/classroom/remove',Entity(name='g1_observer_camera',type=Entity.MODEL),Boolean)
    except RuntimeError:pass
    time.sleep(.5)
    camera_config=settings['observer']
    sdf = '''<sdf version="1.9"><model name="g1_observer_camera"><static>true</static>
    <pose>{initial_view}</pose><link name="camera_link">
    <sensor name="observer" type="camera"><always_on>true</always_on><update_rate>{hz}</update_rate>
    <topic>/g1_observer/image</topic><camera><horizontal_fov>1.35</horizontal_fov><visibility_mask>6</visibility_mask>
    <image><width>{width}</width><height>{height}</height><format>R8G8B8</format></image>
    <clip><near>0.1</near><far>80</far></clip></camera></sensor></link></model></sdf>'''.format(initial_view=initial_view, **camera_config)
    node.subscribe(Image, '/g1_observer/image', observer.on_image)
    if isinstance(head,TrackedHeadFrames):node.subscribe(Pose_V,HEAD_TRACKING_TOPIC,head.on_tracking)
    node.subscribe(Image, settings['head_topic'], head.on_image)
    from gz.msgs10.empty_pb2 import Empty
    from gz.msgs10.scene_pb2 import Scene
    deadline = time.monotonic() + 60
    while True:
        try:
            ok,scene=node.request('/world/classroom/scene/info',Empty(),Empty,Scene,3000)
            if not ok:raise RuntimeError('Waiting for current Gazebo world')
            if any(m.name=='g1_observer_camera' for m in scene.model):break
            call('/world/classroom/create', EntityFactory(sdf=sdf, allow_renaming=False), Boolean)
            time.sleep(1)
        except RuntimeError:
            if time.monotonic() >= deadline:
                raise
            time.sleep(1)
    threading.Thread(target=pose_worker, daemon=True).start()
    print(f'B observer service listening on 127.0.0.1:{port}', flush=True)
    ThreadingHTTPServer(('127.0.0.1', port), Handler).serve_forever()
