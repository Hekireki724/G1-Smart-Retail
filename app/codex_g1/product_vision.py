"""Decode package prints in RGB pixels and recover their metric pose with calibrated PnP."""
from math import exp, tan

import cv2
import numpy as np

from .people_vision import PeopleDetector
from .product_markers import MODELS, label_geometry

# Right/down/forward OpenCV axes expressed in the Gazebo camera link (+X forward).
CV_TO_GZ = np.array([[0.,0.,1.],[-1.,0.,0.],[0.,-1.,0.]])


def message_rgb(message):
    channels = message.step // message.width
    if channels not in (3,4):
        raise ValueError('Expected packed Gazebo RGB or RGBA')
    pixels = np.frombuffer(message.data,np.uint8).reshape(message.height,message.step)
    return pixels[:, :message.width*channels].reshape(message.height,message.width,channels)[:,:,:3]


def intrinsics(width, height, hfov):
    f = width / (2 * tan(hfov/2))
    return np.array([[f,0.,(width-1)/2], [0.,f,(height-1)/2], [0.,0.,1.]])


def sensor_hfov():
    from xml.etree import ElementTree as ET
    from .course_arms import ROOT
    source = ET.parse(ROOT/'runtime/locomotion/models/g1_walking.sdf')
    sensor = source.find(".//link[@name='d435_link']/sensor[@type='rgbd_camera']")
    if sensor.findtext('pose','0 0 0 0 0 0').strip() != '0 0 0 0 0 0':
        raise ValueError('Update D435 optical extrinsics for the changed sensor pose')
    return float(sensor.findtext('camera/horizontal_fov'))


def label_points(size, face):
    width, origin, roll = label_geometry(size, face)
    a = width * 0.75 / 2  # black border occupies 96 of 128 printed pixels
    square = np.array([[-a,a,0.],[a,a,0.],[a,-a,0.],[-a,-a,0.]])
    # Columns are the label's right, up and outward axes in the package frame.
    basis = np.array([[1.,0.,0.],[0.,np.cos(roll),-np.sin(roll)],[0.,np.sin(roll),np.cos(roll)]])
    return square, np.array(origin), basis


class ProductDetector:
    def __init__(self, stock, hfov=None):
        self.stock = stock
        self.hfov = sensor_hfov() if hfov is None else hfov
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_250)
        parameters = cv2.aruco.DetectorParameters()
        parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        parameters.cornerRefinementWinSize = 3
        self.decoder = cv2.aruco.ArucoDetector(dictionary, parameters)

    def detect(self, rgb, selected=None):
        h,w = rgb.shape[:2]
        matrix = intrinsics(w,h,self.hfov)
        corners, ids, _ = self.decoder.detectMarkers(cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY))
        groups = {}
        for quad, ident in zip(corners, () if ids is None else ids.flatten()):
            if ident//2 >= len(MODELS):
                continue
            key = MODELS[ident//2]
            if key not in self.stock or selected is not None and key != selected:
                continue
            face = ('front','top')[ident%2]
            pixel = np.array(quad[0],dtype=float)
            side = float(np.linalg.norm(pixel-np.roll(pixel,1,axis=0),axis=1).min())
            if side < 8:
                continue
            groups.setdefault(key,[]).append((face,pixel,side))
        results = []
        for key, group in groups.items():
            result = self._estimate(matrix, key, group, w,h)
            if result:
                results.append(result)
        return results

    def _estimate(self, matrix, key, group, width, height):
        size = self.stock[key]['size']
        group.sort(key=lambda row:row[2],reverse=True)
        all_model, all_pixel = [], []
        for face, pixels, _ in group:
            square, origin, basis = label_points(size, face)
            all_model.extend(square@basis.T+origin)
            all_pixel.extend(pixels)
        xyz, uv = np.array(all_model), np.array(all_pixel)
        primary, pixels, span = group[0]
        square, origin, basis = label_points(size, primary)
        ok, rv, tv = cv2.solvePnP(square,pixels,matrix,None,flags=cv2.SOLVEPNP_IPPE_SQUARE)
        # IPPE can return the back-facing solution for a perfectly frontal print.
        if not ok or not np.isfinite(tv).all() or cv2.Rodrigues(rv)[0][:,2] @ tv.flatten() >= 0.:
            ok,rv,tv = cv2.solvePnP(square,pixels,matrix,None,flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok or not np.isfinite(tv).all():
            return None
        rotation = cv2.Rodrigues(rv)[0]@basis.T
        rv, tv = cv2.Rodrigues(rotation)[0], tv.flatten()-rotation@origin
        ok,rv,tv = cv2.solvePnP(xyz,uv,matrix,None,rv,tv.reshape(3,1),True,cv2.SOLVEPNP_ITERATIVE)
        center = tv.flatten()
        if not ok or not np.isfinite(center).all() or not .10 < center[2] < 4.:
            return None
        reprojected = cv2.projectPoints(xyz,rv,tv,matrix,None)[0][:,0]
        rms = float(np.sqrt(np.mean(np.sum((uv-reprojected)**2,axis=1))))
        if not np.isfinite(rms) or rms > 2.2:
            return None
        box = np.array([[x,y,z] for x in (-.5,.5) for y in (-.5,.5) for z in (-.5,.5)])*size
        projected = cv2.projectPoints(box,rv,tv,matrix,None)[0][:,0]
        bounds = np.clip(np.r_[projected.min(axis=0),projected.max(axis=0)],0,[width-1,height-1,width-1,height-1])
        # This is a geometric quality score, not a learned probability.
        quality = min(1.,span/21.)*exp(-.23*rms)
        return dict(id=key,name=self.stock[key]['name'],faces=[r[0] for r in group],
                    center_camera_m=center.tolist(),bbox=bounds.round().astype(int).tolist(),
                    quality=round(quality,3),reprojection_px=round(rms,3),short_edge_px=round(span,2))


class HeadOverlay:
    def __init__(self, stock):
        self.products = ProductDetector(stock)
        self.people = PeopleDetector()

    def __call__(self,rgb):
        return self.annotate(rgb)[0]

    def annotate(self, rgb):
        """Return the existing overlay and the *same pass* in native pixel coordinates."""
        items = self.products.detect(rgb[:,:,:3])
        people = [dict(bbox=box, confidence=score) for box,score in self.people.detect(rgb[:,:,:3])]
        h,w = rgb.shape[:2]
        report = dict(size=[w,h], products=items, people=people)
        labels = []
        for item in items:
            label = item['id'].removeprefix('course_').replace('_2',' #2').replace('_',' ')
            labels.append((item['bbox'],f"{label} Q {item['quality']:.2f}",(82,255,121)))
        for person in people:
            labels.append((person['bbox'],f"person {person['confidence']:.2f}",(255,189,54)))
        if not labels:
            return rgb, report
        output = rgb.copy()
        for (x,y,x2,y2),caption,color in labels:
            cv2.rectangle(output,(x,y),(x2,y2),color,max(1,w//500))
            font = max(.4,w/1650)
            (tw,th),baseline = cv2.getTextSize(caption,cv2.FONT_HERSHEY_SIMPLEX,font,1)
            tx = max(0,min(x,w-tw-5))
            ty = max(th+4,y-3)
            cv2.rectangle(output,(tx,ty-th-3),(tx+tw+4,ty+baseline),(15,26,22),-1)
            cv2.putText(output,caption,(tx+2,ty),cv2.FONT_HERSHEY_SIMPLEX,font,color,1,cv2.LINE_AA)
        return output, report
