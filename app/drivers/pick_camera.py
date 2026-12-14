"""Timestamped physical head-camera measurement used before both stationary and walking picks."""
from collections import deque

import numpy as np
from gz.msgs10.double_pb2 import Double
from gz.msgs10.image_pb2 import Image
from gz.sim8 import Joint, Link, Model
from gz.transport13 import Node

from codex_g1.camera_profiles import HEAD_LINK, HEAD_MODEL, media_profile
from codex_g1.locomotion_policy import rotation_matrix
from codex_g1.product_vision import CV_TO_GZ, ProductDetector, message_rgb


class PickCamera:
    def __init__(self, model, ecm, world, stock):
        self.eye = Link(model.link_by_name(ecm,'d435_link'))
        self.joint = Joint(model.joint_by_name(ecm,'d435_joint'))
        self.joint.enable_position_check(ecm,True)
        self.world = world
        self.node = Node()
        self.tilt = self.node.advertise('/model/g1/camera_tilt_cmd',Double)
        self.detector = ProductDetector(stock)
        self.profile, config = media_profile()
        self.topic = config['head_topic']
        self.active = False
        self.latest = None
        self.restore_angle = None

    def begin(self, ecm, t, tilt=.76):
        self.close()
        self.history = deque(maxlen=40)
        self.samples = deque(maxlen=3)
        self.last_detection = -1.
        self.last_frame = None
        self.latest = None
        self.start = t
        value = self.joint.position(ecm)
        self.restore_angle = float(value[0]) if value else 0.
        self.active = self.node.subscribe(Image,self.topic,self.on_image)
        self.tilt.publish(Double(data=tilt))

    def on_image(self, message):
        self.latest = message

    def close(self, restore_tilt=True):
        if self.active:
            self.node.unsubscribe(self.topic)
            self.active = False
        self.latest = None
        if restore_tilt and self.restore_angle is not None:
            self.tilt.publish(Double(data=self.restore_angle))
            self.restore_angle = None

    def sample(self, ecm, t, product):
        if not self.active:
            return None
        pose = self.eye.world_pose(ecm)
        if self.profile != 'legacy':
            display = self.world.model_by_name(ecm,HEAD_MODEL)
            if not display:
                return None
            entity = Model(display).link_by_name(ecm,HEAD_LINK)
            if not entity:
                return None
            mount = Link(entity).world_pose(ecm)
            if mount is None or pose is None or (mount.pos()-pose.pos()).length()>.035:
                return None
            pose = mount
        if pose is None:
            return None
        p,q = pose.pos(),pose.rot()
        self.history.append((t,np.array([p.x(),p.y(),p.z()]),rotation_matrix([q.w(),q.x(),q.y(),q.z()])))
        msg = self.latest
        if msg is None or t-self.last_detection < .09:
            return None
        stamp = msg.header.stamp.sec + msg.header.stamp.nsec*1.e-9
        if stamp == self.last_frame or stamp < self.start+.30 or not -.03 <= t-stamp <= .23:
            return None
        self.last_detection,self.last_frame = t,stamp
        pose_time, origin, basis = min(self.history,key=lambda s:abs(s[0]-stamp))
        if abs(pose_time-stamp)>.045:
            return None
        target = self.detector.detect(message_rgb(msg),selected=product)
        if not target or target[0]['quality'] < .55:
            self.samples.clear()
            return None
        obs = target[0]
        center = origin + basis @ CV_TO_GZ @ obs['center_camera_m']
        self.samples.append((stamp,center))
        if len(self.samples)<3 or self.samples[-1][0]-self.samples[0][0]>.85:
            return None
        centers = np.array([s[1] for s in self.samples])
        median = np.median(centers,axis=0)
        if max(np.linalg.norm(centers-median,axis=1))>.016:
            return None
        # Keep the head aimed at the grasp but release its RGB subscription once locked.
        self.close(restore_tilt=False)
        return dict(**obs,center_world_m=median.tolist(),sensor=self.topic,sim_time=stamp,
                    samples=len(centers),sample_spread_m=float(max(np.linalg.norm(centers-median,axis=1))))
