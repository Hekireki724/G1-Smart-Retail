#!/usr/bin/env python3
"""Run after sourcing scripts/use_b.sh. Exercise the physical G1 at an isolated copy of the actual dairy shelf."""
import argparse
import gzip
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import threading
import time
import uuid
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]


def fixture(runtime, setback, mode="articulated", product_id="course_milk",lateral=0.,occlusion=None):
    from codex_g1.course_arms import STOCK, product_sdf
    dock = STOCK[product_id]["pick_dock"]
    root=ET.Element('sdf',version='1.9')
    world=ET.SubElement(root,'world',name='arm_fixture')
    ph=ET.SubElement(world,'physics',name='walking',type='ignored')
    ET.SubElement(ph,'max_step_size').text='.002'
    ET.SubElement(ph,'real_time_factor').text='1'
    ET.SubElement(world,'plugin',filename='gz-sim-physics-system',name='gz::sim::systems::Physics')
    ET.SubElement(world,'plugin',filename='gz-sim-contact-system',name='gz::sim::systems::Contact')
    if occlusion:
        ET.SubElement(world,'plugin',filename='gz-sim-user-commands-system',name='gz::sim::systems::UserCommands')
        stock=STOCK[product_id]
        cover=ET.SubElement(world,'model',name='fixture_label_cover')
        ET.SubElement(cover,'static').text='true'
        ET.SubElement(cover,'pose').text=' '.join(map(str,(*stock['pick_center'],0,0,0)))
        link=ET.SubElement(cover,'link',name='cover')
        if occlusion in ('retained','jammed'):
            # A five-sided mechanical test jig lets the real camera see both
            # labels, while physically blocking extraction until the jig is removed.
            for axis in range(3):
                for sign in ((1,) if axis==2 else (-1,1)):
                    collision=ET.SubElement(link,'collision',name=f'stop_{axis}_{sign}')
                    pos=[0.,0.,0.]
                    pos[axis]=sign*(stock['size'][axis]/2+.007)
                    ET.SubElement(collision,'pose').text=' '.join(map(str,(*pos,0,0,0)))
                    dims=[d+.02 for d in stock['size']]
                    dims[axis]=.009
                    box=ET.SubElement(ET.SubElement(collision,'geometry'),'box')
                    ET.SubElement(box,'size').text=' '.join(map(str,dims))
        else:
            visual=ET.SubElement(link,'visual',name='opaque')
            box=ET.SubElement(ET.SubElement(visual,'geometry'),'box')
            ET.SubElement(box,'size').text=' '.join(str(d+.018) for d in stock['size'])
    district=ET.parse(ROOT/'runtime/district/scenes/district.sdf').find('world')
    for item in district:
        if item.tag in ('light','scene') or item.get('filename') in ('gz-sim-sensors-system','gz-sim-scene-broadcaster-system'):
            world.append(item)
    rack=STOCK[product_id]['rack']
    risers={'product_riser_'+key for key,p in STOCK.items() if p['rack']==rack}
    geometry=ROOT/'runtime/district/scenes/store_f1/geometry.sdf'
    for model in ET.parse(geometry).findall('world/model'):
        if model.get('name') in {v['original'] for v in STOCK.values()}:
            continue
        if model.get('name') in {'floor',rack,'display_'+rack,*risers} or model.get('name','').startswith('good_'+rack+'_'):
            if model.get('name','').startswith('good_'+rack+'_'):
                model.find('static').text='true'
            world.append(model)
    for ident in STOCK:
        if STOCK[ident]['rack']==rack:
            world.append(ET.fromstring(product_sdf(ident)).find('model'))
    from codex_g1.motion_model import select_model
    source=select_model(ROOT/'runtime/locomotion/models/g1_walking.sdf',mode)
    robot=ET.parse(source).find('model')
    for link in robot.findall('link'):
        for sensor in link.findall('sensor'):
            if sensor.get('type') not in ('contact','rgbd_camera'):
                link.remove(sensor)
    robot.find('.//test_profile').text='true'
    ET.SubElement(robot,'pose').text=f'{dock[0]+lateral} {dock[1]-setback} .786 0 0 {dock[2]}'
    world.append(robot)
    from codex_g1.camera_profiles import head_display_model, media_profile
    profile, config=media_profile()
    if profile!='legacy':
        world.append(head_display_model(source,config))
    path=runtime/'stand.sdf';ET.ElementTree(root).write(path)
    return path


def record_joints(runtime, trace, finished):
    previous = None
    with gzip.open(trace, 'wt') as stream:
        while not finished.wait(.035):
            try:
                body = json.loads((runtime/'locomotion/logs/state.json').read_text())
                arm = json.loads((runtime/'locomotion/logs/arms_state.json').read_text())
            except FileNotFoundError:
                continue
            if body['t'] != previous:
                stream.write(json.dumps(dict(t=body['t'], joints=body['joints'], arm_phase=arm['phase'],
                                             held=arm['held'], stage='shelf_pick',
                                             obstacle_contacts=body['obstacle_contacts']))+'\n')
                previous = body['t']


def capture_head_frame(path, product_id):
    from codex_g1.camera_profiles import media_profile
    from codex_g1.course_arms import STOCK
    from codex_g1.product_vision import HeadOverlay, message_rgb
    from gz.msgs10.image_pb2 import Image
    from gz.transport13 import Node
    import cv2
    node=Node()
    topic=media_profile()[1]['head_topic']
    overlay=HeadOverlay(STOCK)
    saved=threading.Event()

    def capture(msg):
        if saved.is_set():
            return
        rgb=message_rgb(msg)
        targets=overlay.products.detect(rgb,selected=product_id)
        if targets and targets[0]['quality']>=.65:
            x,y,x2,y2=targets[0]['bbox']
            if x<3 or y<3 or x2>=rgb.shape[1]-3 or y2>=rgb.shape[0]-3:
                return
            if cv2.imwrite(str(path),cv2.cvtColor(overlay(rgb),cv2.COLOR_RGB2BGR)):
                saved.set()

    node.subscribe(Image,topic,capture)
    return node,topic


def run(runtime,setback,mode="articulated",pick_only=False,product_id="course_milk",camera_frame=None,lateral=0.,occlusion=None):
    from codex_g1.course_arms import ArmClient
    client=ArmClient.for_fixture(runtime)
    path=fixture(runtime,setback,mode,product_id,lateral,occlusion)
    if occlusion:
        from gz.transport13 import Node
        from gz.msgs10.entity_pb2 import Entity
        from gz.msgs10.boolean_pb2 import Boolean
        node=Node()
    uncovered=False
    def monitor():
        nonlocal uncovered
        if occlusion not in ('transient','retained') or uncovered:
            return False
        evidence=client.state().get('evidence',{})
        if evidence.get('failures'):
            req=Entity(name='fixture_label_cover',type=Entity.MODEL)
            ok,reply=node.request('/world/arm_fixture/remove',req,Entity,Boolean,3000)
            if not ok or not reply.data:raise RuntimeError('Fixture cover removal failed')
            uncovered=True
        return False
    capture=capture_head_frame(camera_frame,product_id) if camera_frame else None
    with (runtime/'server.log').open('wb') as log:
        proc=subprocess.Popen(['gz','sim','-s','-r','--headless-rendering','--iterations','40000',str(path)],
                              stdout=log,stderr=log,start_new_session=True)
        try:
            deadline=time.monotonic()+55
            while not (client.state()['available'] and client.state()['sim_time']>=1.5):
                if proc.poll() is not None or time.monotonic()>deadline:
                    log.flush()
                    raise RuntimeError((runtime/'server.log').read_text()[-1200:])
                time.sleep(.1)
            selected=client.perform("select_product",product_id=product_id,timeout=10)
            if selected.get("product_id") != product_id:
                raise RuntimeError("Gazebo did not acknowledge the selected SKU")
            results={"selected":selected}
            actions = ('pick',) if pick_only else ('manual','symmetric_raise','wrist_scan','home','rest','pick')
            for action in actions:
                joints={'left_elbow_joint':1.3,'right_elbow_joint':1.3} if action=='manual' else None
                try:
                    results[action]=client.perform(action,joints=joints,timeout=120,cancel=monitor)
                except RuntimeError:
                    failed=client.state()
                    if occlusion not in ('persistent','jammed') or action!='pick' or failed['status']!='failed':
                        raise
                    assert not failed['held'] and failed['phase']=='idle'
                    codes=[v['code'] for v in failed['evidence']['failures']]
                    assert codes==['vision_timeout']*2 if occlusion=='persistent' else len(codes)==2
                    results['failed']=failed
                    results['next_command']=client.perform('select_product',product_id=product_id,timeout=10)
                    return results
            if occlusion:
                assert uncovered and results['pick']['evidence']['attempt']==2
            end=results['pick']['sim_time']+2
            deadline=time.monotonic()+20
            while client.state()['sim_time']<end:
                if time.monotonic()>deadline:raise RuntimeError('Gazebo clock stopped')
                time.sleep(.08)
            state=client.state()
            if not state['held']:raise RuntimeError('Dynamic carton lost during hold')
            results['hold']=state
            return results
        except Exception:
            print(json.dumps(client.state(),ensure_ascii=False),flush=True)
            raise
        finally:
            if capture:
                capture[0].unsubscribe(capture[1])
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
                try:proc.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGKILL);proc.wait()


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--setback',type=float,default=0.)
    from codex_g1.course_arms import STOCK
    parser.add_argument('--lateral',type=float,default=0.)
    parser.add_argument('--occlusion',choices=('transient','persistent','retained','jammed'))
    parser.add_argument('--product',choices=list(STOCK),default='course_milk')
    parser.add_argument('--motion',choices=['locked','articulated'],default='articulated')
    parser.add_argument('--pick-only',action='store_true')
    parser.add_argument('--trace',type=Path,help='write actual full-body joint samples for the mesh audit')
    parser.add_argument('--output',type=Path)
    parser.add_argument('--camera-frame',type=Path,help='save an actual matched D435 frame with the production overlay')
    args=parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='arm-check-',dir=ROOT/'runtime') as folder:
        os.environ.update(G1_RUNTIME_DIR=folder,GZ_PARTITION='g1_course_acceptance_test_'+uuid.uuid4().hex,ROS_DOMAIN_ID='218',
                          G1_LOCOMOTION_TEST_SEQUENCE='[[200,0,0,0]]',GZ_LOG_PATH=folder)
        finished=threading.Event()
        observer=None
        if args.trace:
            observer=threading.Thread(target=record_joints,args=(Path(folder),args.trace,finished))
            observer.start()
        try:
            result=run(Path(folder),args.setback,args.motion,args.pick_only,args.product,args.camera_frame,args.lateral,args.occlusion)
        finally:
            finished.set()
            if observer:
                observer.join()
    data=json.dumps(result,indent=2)
    if args.output:args.output.write_text(data+'\n')
    print(json.dumps({k:v.get('evidence',{}) for k,v in result.items()},ensure_ascii=False))
