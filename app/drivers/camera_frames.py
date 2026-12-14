"""Newest Gazebo image with lazy, shared JPEG encoding and fresh-frame cursors."""
from collections import deque
import json
import logging
import threading
import time
import uuid

import cv2
import numpy as np


def detection_header(sequence, report):
    """Bound the HTTP metadata independently of how many boxes are drawn in RGB."""
    products, people = report['products'], report['people']
    # Metadata uses source coordinates even when the entire annotated frame is downsampled.
    return json.dumps(dict(frame=sequence, size=report['size'],
                           total=len(products)+len(people), products=products[:12], people=people[:12]),
                      allow_nan=False, ensure_ascii=True, separators=(',', ':'))


class GazeboFrames:
    def __init__(self, quality, economy_width=960, *, jpeg_444=False, native_only=False):
        self.quality = quality
        self.native_only = native_only
        self.jpeg_444 = jpeg_444
        self.economy_width = economy_width
        self.condition = threading.Condition()
        self.encode_lock = threading.Lock()
        self.session = uuid.uuid4().hex[:12]
        self.sequence = 0
        self.message = None
        self.sim_ns = None
        self.wall = 0.
        self.capture_unix_ns = 0
        self.arrivals = deque(maxlen=90)
        self.encoded = {}
        self.encodes = 0
        self.overlay = None
        self.overlay_cache = None
        self.overlay_failed = False

    def on_image(self, message):
        stamp = message.header.stamp
        sim_ns = stamp.sec*1_000_000_000 + stamp.nsec
        with self.condition:
            if sim_ns == self.sim_ns:
                return
            self.message, self.sim_ns = message, sim_ns
            self.sequence += 1
            self.wall = time.monotonic()
            self.capture_unix_ns = time.time_ns()
            self.arrivals.append(self.wall)
            self.condition.notify_all()

    def etag(self, tier='full'):
        return f'"{self.session}-{self.sequence}-{tier}"'

    def jpeg(self, previous=None, wait=1.4, tier='full'):
        if tier not in ('full','economy'):
            raise ValueError('Unknown JPEG tier')
        # Also covers a tab left in the remote economy tier before a restart.
        if self.native_only:
            tier = 'full'
        with self.condition:
            self.condition.wait_for(lambda: self.message is not None and self.etag(tier) != previous,
                                    timeout=wait)
        with self.encode_lock:
            with self.condition:
                now = time.monotonic()
                if self.message is None or now-self.wall > 10.:
                    raise TimeoutError('Gazebo camera has no fresh image')
                tag, message, wall, sim_ns = self.etag(tier), self.message, self.wall, self.sim_ns
                sequence = f'{self.session}-{self.sequence}'
                captured_ns = self.capture_unix_ns
            headers = {'ETag': tag, 'X-Frame-Age': f'{now-wall:.4f}',
                       'X-Gazebo-Sim-Time': f'{sim_ns/1e9:.9f}', 'X-Frame-Sequence': sequence,
                       'X-Frame-Tier': 'native' if self.native_only else tier,
                       'X-Frame-Captured-Unix-Ns': str(captured_ns)}
            if tag == previous:
                return None, headers
            cached = self.encoded.get(tier)
            if cached is None or cached[0] != tag:
                channels = message.step // message.width
                if channels not in (3,4):
                    raise ValueError('Expected RGB or RGBA camera input')
                data = np.frombuffer(message.data, np.uint8).reshape(message.height, message.step)
                rgb = data[:, :message.width*channels].reshape(message.height, message.width, channels)
                if self.overlay is not None:
                    if self.overlay_cache is None or self.overlay_cache[0] != sequence:
                        if hasattr(type(self.overlay), 'annotate'):
                            try:
                                annotated, report = self.overlay.annotate(rgb)
                                info = detection_header(sequence, report)
                                self.overlay_failed = False
                            except Exception:
                                # This is a display-only path. Keep the original camera frame,
                                # never reuse old detections or report a false negative.
                                if not self.overlay_failed:
                                    logging.exception("Head display object detection failed")
                                self.overlay_failed = True
                                annotated, info = rgb, json.dumps(dict(frame=sequence, error=True))
                        else:
                            annotated, info = self.overlay(rgb), None
                        self.overlay_cache = (sequence, annotated, info)
                    rgb = self.overlay_cache[1]
                quality = self.quality
                if tier == 'economy':
                    quality = min(80,quality)
                    if message.width > self.economy_width:
                        height = round(message.height*self.economy_width/message.width)
                        rgb = cv2.resize(rgb,(self.economy_width,height),interpolation=cv2.INTER_AREA)
                bgr = cv2.cvtColor(rgb, cv2.COLOR_RGBA2BGR if channels==4 else cv2.COLOR_RGB2BGR)
                options = [cv2.IMWRITE_JPEG_QUALITY, quality]
                if self.jpeg_444 and tier == 'full' and hasattr(cv2, 'IMWRITE_JPEG_SAMPLING_FACTOR_444'):
                    options += [cv2.IMWRITE_JPEG_SAMPLING_FACTOR, cv2.IMWRITE_JPEG_SAMPLING_FACTOR_444]
                ok, encoded = cv2.imencode('.jpg', bgr, options)
                if not ok:
                    raise RuntimeError('Gazebo camera JPEG encoding failed')
                info = self.overlay_cache[2] if self.overlay_cache and self.overlay_cache[0] == sequence else None
                cached = self.encoded[tier] = (tag, encoded.tobytes(), info)
                self.encodes += 1
            if cached[2] is not None:
                headers['X-G1-Detection'] = cached[2]
            headers['X-Frame-Age'] = f'{time.monotonic()-wall:.4f}'
            return cached[1], headers

    def status(self):
        with self.condition:
            span = self.arrivals[-1]-self.arrivals[0] if len(self.arrivals)>1 else 0.
            return dict(sequence=self.sequence, sim_time=self.sim_ns/1e9 if self.sim_ns is not None else None,
                        source_fps=(len(self.arrivals)-1)/span if span else 0.,
                        age_s=time.monotonic()-self.wall if self.wall else None,
                        width=self.message.width if self.message else None,
                        height=self.message.height if self.message else None,
                        jpeg_encodes=self.encodes)


class TrackedHeadFrames(GazeboFrames):
    """Accept a camera frame only within a continuous valid d435 tracking interval."""
    def __init__(self,quality,economy_width=480,**options):
        super().__init__(quality,economy_width,**options)
        self.identity=None
        self.valid_after_ns=0
        self.tracking_ns=0
        self.tracking_wall=0.
        self.tracking_info={}

    def on_tracking(self,report):
        from math import acos, degrees, dist
        stamp=report.header.stamp
        ns=stamp.sec*1_000_000_000+stamp.nsec
        identity=None
        info={}
        if len(report.pose)==2:
            eye,mount=report.pose
            source=[eye.position.x,eye.position.y,eye.position.z]
            display=[mount.position.x,mount.position.y,mount.position.z]
            dot=sum(getattr(eye.orientation,k)*getattr(mount.orientation,k) for k in 'wxyz')
            angle=2*degrees(acos(min(1.,abs(dot))))
            distance=dist(source,display)
            info=dict(d435_xyz=source,display_xyz=display,position_error_m=distance,angle_error_deg=angle)
            if distance<=.045 and angle<=7.:
                identity=eye.name
        with self.condition:
            if self.tracking_ns>ns or self.identity!=identity:
                self.valid_after_ns=ns+12_000_000
                self.message=None;self.wall=0.;self.sim_ns=None;self.arrivals.clear()
                self.condition.notify_all()
            self.identity=identity
            self.tracking_ns=ns
            self.tracking_wall=time.monotonic()
            self.tracking_info=info

    def valid_stamp(self,ns):
        return (self.identity is not None and time.monotonic()-self.tracking_wall<2.5
                and ns>=self.valid_after_ns and abs(ns-self.tracking_ns)<=200_000_000)

    def on_image(self,message):
        stamp=message.header.stamp
        with self.condition:
            if self.valid_stamp(stamp.sec*1_000_000_000+stamp.nsec):
                super().on_image(message)

    def jpeg(self,previous=None,wait=1.4,tier='full'):
        with self.condition:
            if self.identity is None or time.monotonic()-self.tracking_wall>=2.5:
                raise TimeoutError('Waiting for the current G1 d435 camera mount')
        data,headers=super().jpeg(previous,wait,tier)
        ns=round(float(headers['X-Gazebo-Sim-Time'])*1e9)
        with self.condition:
            if not self.valid_stamp(ns):
                raise TimeoutError('Waiting for the current G1 d435 camera mount')
            headers['X-Head-Tracking-Entity']=self.identity
        return data,headers

    def status(self):
        with self.condition:
            available=self.sim_ns is not None and self.valid_stamp(self.sim_ns)
            return dict(**super().status(),tracking=bool(available),tracking_entity=self.identity,
                        tracking_sim_time=self.tracking_ns/1e9,**self.tracking_info)
