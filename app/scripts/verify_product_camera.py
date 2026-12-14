"""Read one real rendered shelf view per physical facing without running a shopping mission."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import sys
import threading
import uuid
import xml.etree.ElementTree as ET

import cv2
import numpy as np

from codex_g1.camera_profiles import head_display_model, media_profile
from codex_g1.course_arms import ROOT, STOCK, product_sdf
from codex_g1.product_vision import CV_TO_GZ, ProductDetector, message_rgb
from codex_g1.locomotion_policy import rotation_matrix
from codex_g1.render_batches import render_scene


def position_camera():
    # Keep Gazebo's synchronous request out of the interpreter that receives RGB.
    from gz.transport13 import Node
    from gz.msgs10.pose_pb2 import Pose
    from gz.msgs10.boolean_pb2 import Boolean
    node=Node()
    for line in sys.stdin:
        name,origin,quat=json.loads(line)
        pose=Pose(name=name)
        pose.position.x,pose.position.y,pose.position.z=origin
        pose.orientation.w,pose.orientation.x,pose.orientation.y,pose.orientation.z=quat
        ok,result=node.request('/world/product_optics/set_pose',pose,Pose,Boolean,2000)
        print(json.dumps(bool(ok and result.data)),flush=True)


def run(folder,output):
    from gz.transport13 import Node
    from gz.msgs10.image_pb2 import Image
    scenes=ROOT/'runtime/district/scenes'
    graph=ET.parse(scenes/'district.sdf')
    world=graph.find('world')
    world.set('name','product_optics')
    for element in list(world):
        if element.tag in ('model','include','actor'):
            world.remove(element)
    world.append(ET.parse(render_scene(scenes/'store_f1/environment.sdf')).find('model'))
    for key in STOCK:
        item=ET.fromstring(product_sdf(key)).find('model')
        item.find('static').text='true'
        item.find('pose').text=' '.join(map(str,(*STOCK[key]['pick_center'],0.,0.,0.)))
        world.append(item)
    profile=dict(media_profile()[1],head_topic='/product_optics/rgb')
    head=head_display_model(ROOT/'runtime/locomotion/models/g1_walking.sdf',profile)
    head.remove(head.find('plugin'))
    world.append(head)
    sdf=folder/'camera.sdf'
    graph.write(sdf)
    node=Node()
    detector=ProductDetector(STOCK)
    cond=threading.Condition()
    serial=0
    image=None

    def receive(message):
        nonlocal serial,image
        with cond:
            serial+=1
            image=message
            cond.notify_all()

    node.subscribe(Image,profile['head_topic'],receive)
    checks=[]
    with (folder/'gazebo.log').open('wb') as log, subprocess.Popen(
        [sys.executable,__file__,'--pose-worker'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True) as worker:
        proc=subprocess.Popen(['gz','sim','-s','-r','--headless-rendering',str(sdf)],
                              stdout=log,stderr=log,start_new_session=True)
        try:
            with cond:
                if not cond.wait_for(lambda:serial>0,45):
                    raise RuntimeError('Gazebo emitted no fixture camera frames')
            for key, product in STOCK.items():
                x,y,yaw=product['pick_dock']
                # Current D435 offset relative to the standing pelvis; fixed head tilt
                # is chosen once for the entire sweep, independent of SKU and label.
                origin=np.array([x-.01753,y+.05366,1.264])
                pitch=.76
                quat=[math.cos(yaw/2)*math.cos(pitch/2),-math.sin(yaw/2)*math.sin(pitch/2),
                      math.cos(yaw/2)*math.sin(pitch/2),math.sin(yaw/2)*math.cos(pitch/2)]
                command=json.dumps([head.get('name'),origin.tolist(),quat])+'\n'
                for attempt in range(3):
                    worker.stdin.write(command)
                    worker.stdin.flush()
                    if json.loads(worker.stdout.readline()):
                        break
                else:
                    raise RuntimeError('Gazebo failed to position the test camera for '+key)
                with cond:
                    after=serial
                    if not cond.wait_for(lambda:serial>=after+3,4):
                        raise RuntimeError('Missing frames after camera motion')
                    msg=image
                rgb=message_rgb(msg)
                candidates=detector.detect(rgb,selected=key)
                check=dict(id=key,stamp_s=msg.header.stamp.sec+1.e-9*msg.header.stamp.nsec)
                if candidates:
                    detect=candidates[0]
                    center=origin+rotation_matrix(quat)@CV_TO_GZ@detect['center_camera_m']
                    error=float(np.linalg.norm(center-product['pick_center']))
                    check.update(faces=detect['faces'],quality=detect['quality'],error_m=error,
                                 reprojection_px=detect['reprojection_px'])
                if key in ('course_detergent','course_biscuit_box') or not candidates:
                    cv2.imwrite(str(output/f'{key}.jpg'),cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR))
                checks.append(check)
        finally:
            worker.stdin.close()
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
                try:proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGKILL)
                    proc.wait()
    errors=[c['error_m'] for c in checks if 'error_m' in c]
    summary=dict(method='Gazebo head camera at 52 shelf docks, fixed tilt 0.76 rad, static packages; one frame per facing',
                 size=[msg.width,msg.height],detected=len(errors),total=len(checks),
                 within_pick_gate=sum(c.get('quality',0)>=.55 and c['error_m']<=.04 for c in checks),
                 median_m=float(np.median(errors)) if errors else None,max_m=max(errors,default=None),checks=checks)
    (output/'shelf-camera.json').write_text(json.dumps(summary,indent=2)+'\n')
    print({k:v for k,v in summary.items() if k!='checks'})


if __name__=='__main__':
    if sys.argv[1:]==['--pose-worker']:
        position_camera()
        raise SystemExit
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='g1-shelf-camera-') as folder:
        os.environ.update(GZ_PARTITION='g1_course_acceptance_test_'+uuid.uuid4().hex,GZ_LOG_PATH=folder)
        cv2.setNumThreads(1)
        run(Path(folder),args.output)
