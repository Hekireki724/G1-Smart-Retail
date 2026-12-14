"""Smoke-test a prepared instance with no ROS, simulator, network or hardware calls."""
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
import numpy as np
import cv2

app = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(app), str(app/'web'), str(app/'drivers')]
from codex_g1.locomotion_policy import LocomotionPolicy
from codex_g1.motion_model import select_model
from codex_g1.map_oracle import SupermarketMapOracle
from codex_g1.people_vision import PeopleDetector
from codex_g1.product_vision import ProductDetector
from codex_g1.shelf_stock import STOCK
from codex_g1.render_batches import render_scene
from codex_g1.camera_profiles import world_with_head_display
from codex_g1.market_scene import verify_install


def main():
    cv2.setNumThreads(1)
    verify_install()
    base=app/'runtime/district/scenes'
    crowd={s['scene_id']:s['npcs'] for s in json.loads((base/'catalog.json').read_text())['scenes']}
    assert sum(map(len,crowd.values()))==16 and len(STOCK)==52
    for name in ('store_f1','store_f2','outdoor'):
        oracle=SupermarketMapOracle(app,base/name)
        assert np.any(oracle.grid.reachable)
        assert render_scene(base/name/'environment.sdf').is_file()
    start=render_scene(base/'district.sdf')
    for mode in ('articulated','locked'):
        robot=select_model(app/'runtime/locomotion/models/g1_walking.sdf',mode)
        world=world_with_head_display(start,robot,crowd=crowd)
        for element in ET.parse(world).iter():
            if element.tag in ('filename','uri','albedo_map','normal_map'):
                value=(element.text or '').removeprefix('file://')
                if value.startswith('/'):
                    assert Path(value).is_file(),value
    print('OK: three maps, 16 NPCs, 52 slots, walking and locked models, display world')
    policy=LocomotionPolicy()
    action=policy.step(policy.default,np.zeros(29),[1.,0.,0.,0.],[0.,0.,0.],[0.,0.,0.])
    assert action.shape==(29,) and np.isfinite(action).all()
    image=cv2.imread(str(app/'tests/samples/course_detergent.jpg'))
    rgb=cv2.cvtColor(image,cv2.COLOR_BGR2RGB)
    people=PeopleDetector().detect(rgb)
    items=ProductDetector(STOCK).detect(rgb)
    assert 'course_detergent' in [x['id'] for x in items]
    print('OK: CPU policy 480 -> 29, NanoDet ran, products',len(items),'people',len(people))
    from g1_live_view import ACCEPTANCE_FILES, accepted_arm_images, EVIDENCE
    assert all(f.is_file() for f,_ in ACCEPTANCE_FILES.values())
    assert len(accepted_arm_images(EVIDENCE))==2
    print('OK: replay, checkout, delivery, two arm audits')


if __name__=='__main__':
    main()
