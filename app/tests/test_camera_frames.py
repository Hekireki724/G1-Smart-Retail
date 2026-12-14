"""Source-frame identity, native colour/shape, and collision-neutral display profiles."""
import json
import os
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from camera_frames import GazeboFrames, TrackedHeadFrames
from codex_g1.camera_profiles import HEAD_MODEL, media_profile, world_with_head_display

ROOT=Path(__file__).resolve().parents[1]


def rgb(ns, red):
    raw=np.zeros((36,48,3),np.uint8)
    raw[:,:,0]=red
    return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=1,nsec=ns)),
                           data=raw.tobytes(),width=48,height=36,step=144)


class CameraFramesTests(unittest.TestCase):
    def test_native_rgb_is_encoded_once_per_requested_sensor_stamp(self):
        cache=GazeboFrames(90)
        cache.on_image(rgb(20,220))
        self.assertEqual(cache.encodes,0)
        first,headers=cache.jpeg()
        duplicate,_=cache.jpeg()
        self.assertIs(first,duplicate)
        decoded=cv2.imdecode(np.frombuffer(first,np.uint8),cv2.IMREAD_COLOR)
        self.assertEqual(decoded.shape,(36,48,3))
        self.assertGreater(float(decoded[:,:,2].mean()),210)
        self.assertLess(float(decoded[:,:,0].mean()),5)
        cache.on_image(rgb(20,80))
        unchanged,_=cache.jpeg(headers['ETag'],wait=0.)
        self.assertIsNone(unchanged)
        self.assertEqual(cache.encodes,1)
        cache.on_image(rgb(30,75))
        next_jpeg,next_headers=cache.jpeg(headers['ETag'])
        self.assertNotEqual(first,next_jpeg)
        self.assertNotEqual(headers['ETag'],next_headers['ETag'])
        self.assertEqual(cache.encodes,2)

    def test_costly_encoding_is_included_in_server_frame_age(self):
        cache=GazeboFrames(85)
        with patch('camera_frames.time.monotonic',side_effect=[2.,2.01,2.16]):
            cache.on_image(rgb(44,150))
            _,headers=cache.jpeg()
        self.assertAlmostEqual(float(headers['X-Frame-Age']),.16)
        self.assertGreater(int(headers['X-Frame-Captured-Unix-Ns']),0)

    def test_cache_without_a_gazebo_image_returns_unavailable(self):
        with self.assertRaises(TimeoutError):
            GazeboFrames(85).jpeg(wait=0.)

    def test_economy_is_per_request_and_reuses_two_native_frame_encodes(self):
        cache=GazeboFrames(90,economy_width=32)
        cache.on_image(rgb(100,200))
        full,fh=cache.jpeg()
        reduced,rh=cache.jpeg(fh['ETag'],tier='economy')
        self.assertEqual(cv2.imdecode(np.frombuffer(reduced,np.uint8),1).shape[:2],(24,32))
        self.assertEqual(cv2.imdecode(np.frombuffer(full,np.uint8),1).shape[:2],(36,48))
        self.assertEqual(fh['X-Frame-Sequence'],rh['X-Frame-Sequence'])
        self.assertNotEqual(fh['ETag'],rh['ETag'])
        self.assertEqual(rh['X-Frame-Tier'],'economy')
        self.assertIs(cache.jpeg()[0],full)
        self.assertIs(cache.jpeg(tier='economy')[0],reduced)
        self.assertEqual(cache.encodes,2)
        with self.assertRaises(ValueError):
            cache.jpeg(tier='invalid')

    def test_each_profile_changes_only_the_added_display_sensor(self):
        path=ROOT/'runtime/locomotion/models/g1_walking.sdf'
        canonical=path.read_bytes()
        original=ET.parse(path).find(".//link[@name='d435_link']/sensor[@type='rgbd_camera']")
        profiles=json.loads((ROOT/'config/media_defaults.json').read_text())['profiles']
        with tempfile.TemporaryDirectory() as folder:
            (Path(folder)/'config').symlink_to(ROOT/'config', target_is_directory=True)
            self.enterContext(patch('codex_g1.camera_profiles.ROOT', Path(folder)))
            source=Path(folder)/'world.sdf'
            scene='<sdf version="1.9"><world name="classroom"><include><uri>chairs/model.sdf</uri></include></world></sdf>'
            source.write_text(scene)
            for name in profiles:
                with self.subTest(profile=name),patch.dict(os.environ,G1_MEDIA_PROFILE=name):
                    result=world_with_head_display(source,path)
                    if name=='legacy':
                        self.assertEqual(result,source)
                        continue
                    self.assertNotEqual(result.parent,source.parent)
                    tree=ET.parse(result)
                    self.assertEqual(tree.findtext('.//include/uri'),str(source.parent/'chairs/model.sdf'))
                    head=tree.find(f".//model[@name='{HEAD_MODEL}']")
                    self.assertEqual(head.findtext('static'),'true')
                    self.assertFalse(head.findall('.//collision'))
                    sensor=head.find(".//sensor[@type='camera']")
                    self.assertEqual(sensor.findtext('pose'),original.findtext('pose'))
                    self.assertEqual(sensor.findtext('camera/horizontal_fov'),original.findtext('camera/horizontal_fov'))
                    self.assertEqual(sensor.findtext('topic'),'/g1_display/head/image')
                    for key in ('width','height'):
                        self.assertEqual(int(sensor.findtext('camera/image/'+key)),media_profile()[1]['head'][key])
            self.assertEqual(source.read_text(),scene)
            self.assertEqual(path.read_bytes(),canonical)

    def test_requires_measured_current_robot_and_rejects_old_frames_after_respawn(self):
        from gz.msgs10.pose_v_pb2 import Pose_V
        frames=TrackedHeadFrames(85)
        def track(ns,entity,offset=0.):
            report=Pose_V()
            report.header.stamp.sec=1
            report.header.stamp.nsec=ns
            if entity:
                eye=report.pose.add(name=entity)
                eye.orientation.w=1.
                mount=report.pose.add(name='optical_mount')
                mount.orientation.w=1.
                mount.position.x=offset
            frames.on_tracking(report)
        frames.on_image(rgb(10_000_000,150))
        self.assertEqual(frames.sequence,0)
        track(20_000_000,'g1/1/d435_link',.5)
        frames.on_image(rgb(40_000_000,150))
        self.assertEqual(frames.sequence,0)
        track(50_000_000,'g1/1/d435_link')
        frames.on_image(rgb(65_000_000,150))
        self.assertEqual(frames.jpeg()[1]['X-Head-Tracking-Entity'],'g1/1/d435_link')
        track(70_000_000,None)
        with self.assertRaises(TimeoutError): frames.jpeg(wait=0.)
        track(95_000_000,'g1/2/d435_link')
        frames.on_image(rgb(65_000_000,150))
        frames.on_image(rgb(97_000_000,150))
        self.assertEqual(frames.sequence,1)
        frames.on_image(rgb(120_000_000,220))
        self.assertEqual(frames.jpeg()[1]['X-Head-Tracking-Entity'],'g1/2/d435_link')
