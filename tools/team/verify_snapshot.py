"""Check the original export hashes and replay pairing. This is a read-only operation."""
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[2]


def check(value, reason):
    if not value:
        raise SystemExit(str(reason))


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    inventory = json.loads((ROOT/"tools/team/snapshot.json").read_text(encoding="utf-8"))
    total = 0
    for rel, reference in inventory.items():
        file = ROOT / rel
        check(file.resolve() == file and file.is_relative_to(ROOT) and file.is_file(), "Missing or linked: "+rel)
        check(digest(file)==reference, "Changed: "+rel)
        total += file.stat().st_size
    from configure_instance import unpack
    unpack()
    sample = ROOT/"tools/readonly/sample"
    record = json.loads((sample/"state.json").read_text(encoding="utf-8"))
    det = record["detector"]
    check(digest(sample/"source.jpg")==det["sha256"], "Wrong raw frame")
    check(digest(sample/"head.png")==det["result_sha256"], "Wrong annotated frame")
    check(len(record["state"]["products"])==52,"Expected 52 products")
    sys.path.insert(0, str(ROOT/"app"))
    from codex_g1 import market_scene
    market_scene.verify_install()
    model = ET.parse(ROOT/"app/runtime/locomotion/models/g1_walking.sdf")
    hfov = model.findtext(".//link[@name='d435_link']/sensor[@type='rgbd_camera']/camera/horizontal_fov")
    check(det["camera_hfov"]==float(hfov),"Wrong camera FOV")
    print(f"Verified {len(inventory)} files ({total} bytes), three scene recipes, 52 inventory slots and {det['id']}.")


if __name__=="__main__":
    main()
