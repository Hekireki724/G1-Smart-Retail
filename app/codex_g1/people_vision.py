"""CPU NanoDet person detection on RGB frames using the OpenCV Zoo ONNX model."""
from pathlib import Path
import cv2
import numpy as np


class PeopleDetector:
    def __init__(self):
        model = Path(__file__).resolve().parents[1] / 'assets/nanodet/object_detection_nanodet_2022nov.onnx'
        self.net = cv2.dnn.readNetFromONNX(str(model))
        self.outputs = self.net.getUnconnectedOutLayersNames()
        self.mean = np.array([103.53, 116.28, 123.675], dtype=np.float32)
        self.std = np.array([57.375, 57.12, 58.395], dtype=np.float32)
        self.bins = np.arange(8, dtype=np.float32)

    def detect(self, rgb):
        height, width = rgb.shape[:2]
        scale = 416 / max(width, height)
        w, h = max(1, round(width*scale)), max(1, round(height*scale))
        left, top = (416-w)//2, (416-h)//2
        frame = np.zeros((416,416,3), dtype=np.float32)
        frame[top:top+h,left:left+w] = cv2.resize(rgb[:,:,:3], (w,h), interpolation=cv2.INTER_AREA)
        self.net.setInput(cv2.dnn.blobFromImage((frame-self.mean)/self.std))
        # OpenCV versions return the six named output heads in different orders.
        heads = {(out.shape[1],out.shape[2]):out[0] for out in self.net.forward(self.outputs)}
        boxes, scores = [], []
        for stride in (8,16,32):
            size = 416//stride
            confidence = heads[size*size,80][:,0]  # COCO person
            indices = np.flatnonzero(confidence >= .35)
            if not indices.size:
                continue
            logits = heads[size*size,32][indices].reshape(-1,4,8)
            exp = np.exp(logits-logits.max(axis=2,keepdims=True))
            delta = ((exp / exp.sum(axis=2,keepdims=True)) @ self.bins) * stride
            cy, cx = np.divmod(indices, size)
            cx, cy = cx*stride+(stride-1)/2, cy*stride+(stride-1)/2
            for i, (l,t,r,b) in enumerate(delta):
                x1,x2 = np.clip((np.array([cx[i]-l,cx[i]+r])-left)*width/w,0,width-1).round().astype(int)
                y1,y2 = np.clip((np.array([cy[i]-t,cy[i]+b])-top)*height/h,0,height-1).round().astype(int)
                if x2>x1 and y2>y1:
                    boxes.append((int(x1),int(y1),int(x2-x1),int(y2-y1)))
                    scores.append(float(confidence[indices[i]]))
        result = []
        for i in np.asarray(cv2.dnn.NMSBoxes(boxes,scores,.35,.60)).flatten():
            x,y,w,h = boxes[i]
            result.append(([x,y,x+w,y+h],scores[i]))
        return result
