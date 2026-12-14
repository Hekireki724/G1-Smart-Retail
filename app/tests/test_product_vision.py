"""Pin the printed labels, metric pose convention, negative cases and exact-frame overlay."""
import json
import unittest
from collections import deque
from types import SimpleNamespace
from unittest.mock import Mock

import cv2
import numpy as np

from codex_g1.course_arms import ROOT, STOCK
from codex_g1.product_markers import ASSETS, MODELS, label_geometry
from codex_g1.product_vision import HeadOverlay, ProductDetector, intrinsics, label_points


class ProductVisionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cv2.setNumThreads(1)
        cls.detector = ProductDetector(STOCK)

    def test_all_physical_labels_match_the_correct_unique_instance_and_face(self):
        self.assertEqual(set(MODELS),set(STOCK))
        for ident in range(2*len(STOCK)):
            key=MODELS[ident//2]
            face=('front','top')[ident%2]
            with self.subTest(product=key,face=face):
                asset=cv2.imread(str(ASSETS/f'{ident}.png'))
                frame=np.full((480,640,3),190,np.uint8)
                frame[176:304,256:384,:]=asset
                found=self.detector.detect(frame)
                self.assertEqual([(r['id'],r['faces']) for r in found],[(key,[face])])

    def test_blank_wrong_instance_and_occluded_marker_return_no_target(self):
        key='course_detergent'
        ident=MODELS.index(key)*2
        frame=np.full((270,400,3),140,np.uint8)
        self.assertFalse(self.detector.detect(frame))
        frame[48:176,110:238]=cv2.imread(str(ASSETS/f'{ident}.png'))
        self.assertFalse(self.detector.detect(frame,selected=key+'_2'))
        frame[74:153,123:226]=140
        self.assertFalse(self.detector.detect(frame,selected=key))

    def test_pnp_corrects_optical_face_offset_at_oblique_angles(self):
        key='course_biscuit_box'
        size=STOCK[key]['size']
        matrix=intrinsics(960,720,self.detector.hfov)
        for i,face in enumerate(('front','top')):
            with self.subTest(face=face):
                _,origin,basis=label_points(size,face)
                width,_,_=label_geometry(size,face)
                full=np.array([[-1,1,0],[1,1,0],[1,-1,0],[-1,-1,0]])*(width/2)
                # At the reference orientation the printed surface faces the camera.
                camera_from_face=cv2.Rodrigues(np.array([.24,-.14,.09]))[0]@np.diag([1.,-1.,-1.])
                camera_from_box=camera_from_face@basis.T
                expected=np.array([.027,-.011,.46])
                pixels=cv2.projectPoints(full@basis.T+origin,cv2.Rodrigues(camera_from_box)[0],expected,matrix,None)[0][:,0]
                image=cv2.imread(str(ASSETS/f'{2*MODELS.index(key)+i}.png'))
                H=cv2.getPerspectiveTransform(np.float32([[0,0],[127,0],[127,127],[0,127]]),pixels.astype(np.float32))
                frame=cv2.warpPerspective(image,H,(960,720),borderValue=(188,188,188))
                found=self.detector.detect(frame,selected=key)
                self.assertEqual(len(found),1)
                np.testing.assert_allclose(found[0]['center_camera_m'],expected,atol=.012)

    def test_real_camera_sample_and_same_frame_annotation(self):
        sample=ROOT.parent/'evidence/shop-vision/course_detergent.jpg'
        image=cv2.cvtColor(cv2.imread(str(sample)),cv2.COLOR_BGR2RGB)
        matches=self.detector.detect(image,selected='course_detergent')
        self.assertEqual(len(matches),1)
        self.assertGreater(matches[0]['quality'],.65)
        result=HeadOverlay(STOCK)(image)
        self.assertEqual(result.shape,image.shape)
        self.assertGreater(int(np.sum(np.any(result!=image,axis=2))),300)

    def test_native_metadata_cached_across_tiers_and_invalidated_on_change(self):
        from camera_frames import GazeboFrames
        frames = GazeboFrames(92, economy_width=480)
        frames.overlay = HeadOverlay(STOCK)
        frames.overlay.annotate = Mock(wraps=frames.overlay.annotate)
        sample = ROOT.parent/'evidence/shop-vision/course_detergent.jpg'
        raw = cv2.cvtColor(cv2.imread(str(sample)), cv2.COLOR_BGR2RGB)
        h,w = raw.shape[:2]
        def put(frame, n):
            frames.on_image(SimpleNamespace(width=w,height=h,step=3*w,data=frame.tobytes(),
                header=SimpleNamespace(stamp=SimpleNamespace(sec=1,nsec=n))))
            _,headers = frames.jpeg()
            info = json.loads(headers['X-G1-Detection'])
            self.assertEqual(info['frame'], headers['X-Frame-Sequence'])
            return info
        first = put(raw, 1)
        self.assertEqual(first['size'], [w,h])
        self.assertEqual(first['products'], self.detector.detect(raw))
        self.assertGreater(first['total'], 1)
        for tier in ('full','economy','full'):
            self.assertEqual(first, json.loads(frames.jpeg(tier=tier)[1]['X-G1-Detection']))
        self.assertEqual(frames.overlay.annotate.call_count, 1)
        with self.assertLogs(level='ERROR'):
            frames.overlay.annotate.side_effect = RuntimeError('test inference failure')
            self.assertTrue(put(raw, 2)['error'])
        frames.overlay.annotate.side_effect = None
        clear = put(np.full_like(raw,120), 3)
        self.assertEqual((clear['total'],clear['products'],clear['people']), (0,[],[]))
        self.assertNotEqual(first['frame'], clear['frame'])
        self.assertEqual(first['products'], put(raw, 4)['products'])

    def test_pick_requires_three_distinct_fresh_frames_and_restores_tilt(self):
        from gz.math7 import Pose3d
        from pick_camera import PickCamera
        camera=PickCamera.__new__(PickCamera)
        camera.node,camera.tilt,camera.eye=Mock(),Mock(),Mock()
        camera.eye.world_pose.return_value=Pose3d()
        camera.active,camera.profile,camera.topic=True,'legacy','/camera/image'
        camera.history,camera.samples=deque(maxlen=40),deque(maxlen=3)
        camera.restore_angle,camera.start,camera.last_detection,camera.last_frame=.16,4.,-1.,None
        camera.detector=Mock()
        camera.detector.detect.return_value=[{'id':'course_milk','quality':.94,
                                              'center_camera_m':[.01,-.015,.59]}]
        def sample(t,stamp):
            image=SimpleNamespace(width=2,height=2,step=6,data=bytes(12))
            ns=round(stamp*1.e9)
            image.header=SimpleNamespace(stamp=SimpleNamespace(sec=ns//10**9,nsec=ns%10**9))
            camera.latest=image
            return camera.sample(None,t,'course_milk')
        self.assertIsNone(sample(4.5,4.01))
        self.assertIsNone(sample(4.5,4.49))
        self.assertIsNone(sample(4.65,4.49))
        self.assertIsNone(sample(4.69,4.68))
        fix=sample(4.85,4.84)
        np.testing.assert_allclose(fix['center_world_m'],[.59,-.01,.015])
        self.assertEqual(fix['samples'],3)
        camera.node.unsubscribe.assert_called_once_with('/camera/image')
        camera.tilt.publish.assert_not_called()
        self.assertFalse(camera.active)
        camera.close()
        self.assertAlmostEqual(camera.tilt.publish.call_args.args[0].data,.16)

    def test_jpeg_stream_uses_matching_frame_and_caches_inference_across_tiers(self):
        from camera_frames import GazeboFrames
        frames=GazeboFrames(91,economy_width=480)
        frames.overlay=Mock(wraps=HeadOverlay(STOCK))
        source=cv2.imread(str(ROOT.parent/'evidence/shop-vision/course_detergent.jpg'))
        rgb=cv2.cvtColor(source,cv2.COLOR_BGR2RGB)
        def put(image,ns):
            h,w=image.shape[:2]
            stamp=SimpleNamespace(sec=1,nsec=ns)
            frames.on_image(SimpleNamespace(width=w,height=h,step=3*w,data=image.tobytes(),
                                            header=SimpleNamespace(stamp=stamp)))
        put(rgb,0)
        full,fh=frames.jpeg()
        economy,eh=frames.jpeg(tier='economy')
        self.assertEqual(fh['X-Frame-Sequence'],eh['X-Frame-Sequence'])
        self.assertEqual(frames.overlay.call_count,1)
        native=cv2.imdecode(np.frombuffer(full,np.uint8),1)
        reduced=cv2.imdecode(np.frombuffer(economy,np.uint8),1)
        self.assertEqual(native.shape,source.shape)
        self.assertEqual(reduced.shape[1],480)
        self.assertGreater(np.max(np.abs(native.astype(float)-source)),100.)
        put(np.full_like(rgb,127),100_000_000)
        blank,_=frames.jpeg(fh['ETag'])
        self.assertEqual(frames.overlay.call_count,2)
        decoded=cv2.imdecode(np.frombuffer(blank,np.uint8),1)
        self.assertLess(int(decoded.max()-decoded.min()),3)


if __name__=='__main__':
    unittest.main()
