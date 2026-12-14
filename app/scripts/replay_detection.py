"""Run the real G1 detection overlay on an archived frame. No live interfaces.

Example: python -B app/scripts/replay_detection.py input.jpg /tmp/vision
The detector expects G1 display-head RGB for metric estimates. Other camera
angles and intrinsics invalidate the pose, even if visual marks are visible.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import cv2
import numpy as np

APP = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(APP), str(APP/'drivers')]

from camera_frames import detection_header
from codex_g1.product_vision import HeadOverlay
from codex_g1.shelf_stock import STOCK


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def replay(frame, output, detector, sample=None):
    data = frame.read_bytes()
    sha = hashlib.sha256(data).hexdigest()
    if sample is None:
        sample = 'frame-' + sha[:12]
    bgr = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    if bgr is None:
        raise ValueError('Expected a readable image')
    annotated, report = detector.annotate(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
    raw = output / (sample + '-raw' + frame.suffix)
    result = output / (sample + '-result.png')
    raw.write_bytes(data)
    ok, encoded = cv2.imencode('.png', cv2.cvtColor(annotated, cv2.COLOR_RGB2BGR))
    if not ok:
        raise RuntimeError('Could not encode result')
    result.write_bytes(encoded.tobytes())
    return dict(id=sample, sha256=sha, result_sha256=digest(result),
                raw=raw.name, result=result.name, header=detection_header(sample, report), **report)


def versions():
    return dict(opencv=cv2.__version__, numpy=np.__version__,
                product='ArUco DICT_4X4_250 + PnP · 原始传感器像素框 · Q 为几何质量',
                person='NanoDet-Plus-m-1.5x 416 COCO person · OpenCV DNN CPU · 置信度门限 0.35',
                source_sha256={f:digest(APP/f) for f in [
                    'codex_g1/product_vision.py', 'codex_g1/product_markers.py',
                    'codex_g1/people_vision.py', 'config/shelf_assortment.json',
                    'assets/nanodet/object_detection_nanodet_2022nov.onnx']})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('frame', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    cv2.setNumThreads(1)
    detector = HeadOverlay(STOCK)
    args.output.mkdir(parents=True, exist_ok=False)
    result = replay(args.frame, args.output, detector)
    (args.output/'manifest.json').write_text(
        json.dumps(dict(versions=versions(), samples=[result]), ensure_ascii=False, indent=2)+'\n',
        encoding='utf-8')


if __name__ == '__main__':
    main()
