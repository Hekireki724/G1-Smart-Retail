"""Run only the product path on DET-01. No ROS, NanoDet weights or live data."""
import hashlib
import json
from pathlib import Path
import sys

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"app"))
from codex_g1.product_vision import ProductDetector
from codex_g1.shelf_stock import STOCK


def main():
    cv2.setNumThreads(1)
    sample = ROOT / "tools/readonly/sample"
    frame = (sample / "source.jpg").read_bytes()
    saved = json.loads((sample/"state.json").read_text(encoding="utf-8"))["detector"]
    if hashlib.sha256(frame).hexdigest() != saved["sha256"]:
        raise SystemExit("DET-01 raw frame mismatch")
    rgb = cv2.cvtColor(cv2.imdecode(np.frombuffer(frame,np.uint8),cv2.IMREAD_COLOR),cv2.COLOR_BGR2RGB)
    if list(rgb.shape[1::-1]) != saved["size"]:
        raise SystemExit("DET-01 resolution mismatch")
    products = ProductDetector(STOCK, hfov=saved["camera_hfov"]).detect(rgb)
    by_id = {item["id"]:item for item in products}
    print(json.dumps(dict(frame=saved["id"], sim_time=saved["stamp_s"],
                          opencv=cv2.__version__, products=products), indent=2, ensure_ascii=False))
    if set(by_id) != {item["id"] for item in saved["products"]}:
        raise SystemExit("Different product IDs from DET-01")
    for ref in saved["products"]:
        observed = by_id[ref["id"]]
        # Offline comparison tolerance only. Production thresholds are unchanged.
        if max(abs(a-b) for a,b in zip(observed["bbox"],ref["bbox"],strict=True))>2:
            raise SystemExit("Box shifted more than two pixels for "+ref["id"])


if __name__=="__main__":
    main()
