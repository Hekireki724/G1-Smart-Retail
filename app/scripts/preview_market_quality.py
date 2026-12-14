"""Exercise the production full-quality JPEG path on lossless Gazebo captures.

Provide the directory containing local/local.png and local_smooth/local_smooth.png
from preview_market.py --observer-profile. Each encoder sees identical unscaled RGB.
"""
import argparse
import hashlib
import io
import json
import os
from pathlib import Path
import sys
import time
from types import SimpleNamespace

APP = Path(__file__).resolve().parents[1]


def compare(source, config, runs):
    import cv2
    import numpy as np
    from PIL import Image, JpegImagePlugin
    from camera_frames import GazeboFrames
    photo = source.with_suffix('.png')
    actual = hashlib.sha256(photo.read_bytes()).hexdigest()
    capture = json.loads((source.parent / 'store_f1.json').read_text())
    if actual != capture['cameras'][source.name]['sha256']:
        raise ValueError('Capture hash mismatch')
    raw = cv2.imread(str(photo), cv2.IMREAD_COLOR)
    if raw is None:
        raise RuntimeError(f'Cannot decode {photo}')
    h, w = raw.shape[:2]
    if (w, h) != (capture['width'], capture['height']):
        raise ValueError('Capture dimensions changed')
    rgb = cv2.cvtColor(raw, cv2.COLOR_BGR2RGB)
    message = SimpleNamespace(width=w, height=h, step=w*3, data=rgb.tobytes(),
                              header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nsec=0)))
    encoders = {name: GazeboFrames(cfg['jpeg_quality'], jpeg_444=cfg.get('jpeg_444', False),
                                   native_only=cfg.get('native_only', False))
                for name, cfg in config.items()}
    elapsed = {name: [] for name in encoders}
    last = {}
    warmup = 3
    for i in range(warmup + runs):
        message.header.stamp.nsec = i+1
        # Alternate order to avoid always warming CPU caches for the same profile.
        names = list(encoders)
        if i % 2:
            names.reverse()
        for name in names:
            engine = encoders[name]
            engine.on_image(message)
            t = time.perf_counter_ns()
            body, headers = engine.jpeg(tier='full')
            dt = (time.perf_counter_ns()-t) / 1.e6
            if not body or engine.status()['jpeg_encodes'] != i+1:
                raise RuntimeError('The measured frame was not newly encoded')
            if i >= warmup:
                elapsed[name].append(dt)
            last[name] = body, headers['X-Frame-Tier']
    profiles = {}
    for name, (body, tier) in last.items():
        decoded = cv2.imdecode(np.frombuffer(body, np.uint8), cv2.IMREAD_COLOR)
        if decoded.shape != raw.shape:
            raise RuntimeError('Full quality output was rescaled')
        with Image.open(io.BytesIO(body)) as image:
            chroma = {0:'4:4:4', 1:'4:2:2', 2:'4:2:0'}.get(JpegImagePlugin.get_sampling(image), 'unknown')
        if config[name].get('jpeg_444') and chroma != '4:4:4':
            raise RuntimeError('Requested JPEG 4:4:4 was not produced by this codec')
        profiles[name] = {
            'quality':config[name]['jpeg_quality'], 'sampling':chroma, 'tier':tier,
            'bytes':len(body), 'psnr_db_rgb':round(cv2.PSNR(raw, decoded), 3),
            'median_ms':round(float(np.median(elapsed[name])), 3),
            'p95_ms':round(float(np.percentile(elapsed[name], 95)), 3),
            'elapsed_ms':[round(v, 3) for v in elapsed[name]],
        }
    return {'capture':photo.name,'sha256':actual,'width':w,'height':h,'profiles':profiles}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('native', type=Path)
    parser.add_argument('--runs', type=int, default=30)
    args = parser.parse_args()
    if not 5 <= args.runs <= 500:
        parser.error('Use 5 to 500 samples')
    sys.path.insert(0, str(APP / 'drivers'))
    os.environ.update(OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
    import cv2
    cv2.setNumThreads(1)
    config = json.loads((APP / 'config/media_defaults.json').read_text())['profiles']
    data = {
        'method':'GazeboFrames.jpeg, interleaved fresh full-size RGB frames. Three warmups per profile. Encoding time excludes capture, HTTP and decoding.',
        'opencv':cv2.__version__, 'threads':cv2.getNumThreads(), 'runs_per_profile':args.runs,
        'samples':[compare(args.native / name / name, {k:config[k] for k in ('showcase','local_smooth','local')}, args.runs)
                   for name in ('local_smooth','local')],
    }
    (args.native / 'jpeg.json').write_text(json.dumps(data,indent=2)+'\n')
    for sample in data['samples']:
        print(sample['capture'], [(n, c['sampling'], c['psnr_db_rgb'], c['bytes'],
                                  c['median_ms'], c['p95_ms']) for n, c in sample['profiles'].items()])


if __name__ == '__main__':
    main()
