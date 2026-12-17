"""A short, isolated Gazebo crossing seen by a real RGB camera and GPU lidar."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import threading
import time
import uuid
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image

from codex_g1.pedestrians import add_walking_skins, npc_sdf

WORLD = """<sdf version="1.9"><world name="crowd_test">
<physics name="step" type="ignored"><max_step_size>0.004</max_step_size><real_time_factor>1</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
<scene><ambient>.75 .75 .75 1</ambient><background>.86 .86 .86 1</background></scene>
<light name="sun" type="directional"><direction>.15 .2 -1</direction><diffuse>.8 .8 .8 1</diffuse></light>
<model name="rig"><static>true</static><link name="sensors">
<sensor name="camera" type="camera"><pose>0 0 .95 0 0 0</pose><always_on>true</always_on><update_rate>10</update_rate><topic>/test/rgb</topic>
<camera><horizontal_fov>1.2</horizontal_fov><visibility_mask>6</visibility_mask><image><width>360</width><height>240</height></image><clip><near>.1</near><far>15</far></clip></camera></sensor>
<sensor name="lidar" type="gpu_lidar"><pose>0 0 .55 0 0 0</pose><always_on>true</always_on><update_rate>10</update_rate><topic>/test/scan</topic>
<lidar><visibility_mask>1</visibility_mask><scan><horizontal><samples>181</samples><min_angle>-1</min_angle><max_angle>1</max_angle></horizontal></scan><range><min>.08</min><max>12</max></range></lidar></sensor>
</link></model></world></sdf>"""


def run(output, circuit=False):
    token = uuid.uuid4().hex
    os.environ.update(GZ_PARTITION='g1_crowd_test_'+token, ROS_DOMAIN_ID='218', GZ_IP='127.0.0.1')
    from gz.transport13 import Node
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.image_pb2 import Image as ImageMsg
    from gz.msgs10.laserscan_pb2 import LaserScan
    from gz.msgs10.odometry_pb2 import Odometry
    from gz.msgs10.stringmsg_pb2 import StringMsg

    spec = dict(id='walker', route=[[3,-1.3],[3,1.3]], speed=.62, phase=0, dwell=.7, scene_id='fixture')
    if circuit:
        spec.update(route=[[3,-1.4],[3,1.35],[4.6,1.55],[5,-.8],[4.25,-1.5]],loop=True,dwell=.45)
    tree = ET.fromstring(WORLD)
    world = tree.find('world')
    add_walking_skins(world, {'fixture':[spec]}, batch=os.environ.get('G1_FAST_SIM') == '1')
    world.append(ET.fromstring(npc_sdf(spec)).find('model'))
    output.mkdir(parents=True, exist_ok=True)
    node = Node()
    odom = node.advertise('/model/g1/odometry', Odometry)
    toggle = node.advertise('/district/npcs_enabled', Boolean)
    lock = threading.Lock()
    positions, scans, frames = [], [], []
    def stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nsec / 1e9
    def rgb(msg):
        arr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width*3].reshape(msg.height, msg.width, 3)
        with lock:
            frames.append((stamp(msg), arr.copy()))
            if len(frames)>150:
                frames.pop(0)
    def scan(msg):
        with lock:
            scans.append((stamp(msg), msg.ranges[len(msg.ranges)//2]))
    def state(msg):
        with lock:
            positions.append(json.loads(msg.data))
    node.subscribe(ImageMsg, '/test/rgb', rgb)
    node.subscribe(LaserScan, '/test/scan', scan)
    node.subscribe(StringMsg, '/district/npc_state', state)
    message = Odometry()
    message.pose.position.x = -5
    with tempfile.TemporaryDirectory(prefix='g1-crowd-') as tmp, (output/'gazebo.log').open('w') as log:
        sdf = Path(tmp)/'crossing.sdf'
        ET.ElementTree(tree).write(sdf)
        process = subprocess.Popen(['gz','sim','-s','-r','--headless-rendering',str(sdf)], stdout=log, stderr=log, start_new_session=True)
        try:
            deadline = time.monotonic()+45
            disabled = False
            while time.monotonic()<deadline and process.poll() is None:
                odom.publish(message)
                with lock:
                    visible_rows = [p for p in positions if p['enabled']]
                    current = positions[-1]['sim_time'] if positions else 0.
                    if visible_rows and frames and current-frames[0][0]>(10. if circuit else 5.3):
                        disabled = True
                    if disabled:
                        toggle.publish(Boolean(data=False))
                    hidden_rows = [p for p in positions if p['behavior']=='disabled']
                    if hidden_rows and frames[-1][0] > hidden_rows[0]['sim_time']+.6:
                        break
                time.sleep(.08)
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try: process.wait(6)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
    if not positions or not frames or not scans:
        raise RuntimeError(f'Missing Gazebo stream. poses={len(positions)}, rgb={len(frames)}, scans={len(scans)}')
    hidden = [row for row in positions if row['behavior']=='disabled']
    if not hidden:
        raise RuntimeError('Did not receive disabled state')
    first_off = hidden[0]['sim_time']
    background = frames[-1][1].astype(float)
    leg_motion = []
    best = None
    for t, arr in frames:
        if t >= first_off-.15:
            continue
        mask = np.max(abs(arr.astype(float)-background),axis=2)>30
        yy, xx = np.nonzero(mask)
        if len(xx)>700 and 1<xx.min() and xx.max()<arr.shape[1]-2:
            # Width of the masked lower shins is invariant to screen translation.
            height = yy.max()-yy.min()
            shins = xx[(yy > yy.min()+.78*height) & (yy < yy.min()+.92*height)]
            row = min(visible_rows, key=lambda p: abs(p['sim_time']-t))
            if len(shins) and row['behavior']=='walking':
                leg_motion.append([round(t,3), int(np.ptp(shins)), row['position']])

        if len(xx)>700 and (best is None or abs(xx.mean()-180)<best[0]):
            best = (abs(xx.mean()-180), arr, t, [int(xx.min()),int(yy.min()),int(xx.max()),int(yy.max())])
    center_hits = [(t,round(r,3)) for t,r in scans if t<first_off and 2.55<r<3.1]
    clear_after = [r for t,r in scans if t>first_off+.3 and (math.isinf(r) or r>10)]
    report = dict(partition=os.environ['GZ_PARTITION'], rgb_frames=len(frames), scans=len(scans), poses=len(positions),
                  x=3., y_span_m=round(max(p['position'][1] for p in visible_rows)-min(p['position'][1] for p in visible_rows),3),
                  center_beam_hits=len(center_hits), nearest_center_hit_m=min((r for _,r in center_hits),default=None),
                  clear_scans_after_disabling=len(clear_after), skin_pixel_box=best[3] if best else None)
    (output/'leg_motion.json').write_text(json.dumps(leg_motion))
    if best:
        Image.fromarray(best[1]).save(output/'crossing.png')
    report['x_span_m']=round(max(p['position'][0] for p in visible_rows)-min(p['position'][0] for p in visible_rows),3)
    if circuit and report['x_span_m']<1.5:
        raise RuntimeError('No physical turn on corner fixture')
    if not circuit:
        straight=[(t,w) for t,w,xy in leg_motion if t<4.]
        contacts=[t for (ta,a),(t,b),(tc,c) in zip(straight,straight[1:],straight[2:]) if a>b<c]
        # Consecutive crossings of the projected shins alternate left and right.
        if len(contacts)>=4:
            report['steps_per_sim_second']=round(1./float(np.median(np.diff(contacts))),3)
    if best and center_hits and clear_after and report['y_span_m']>1.8:
        report['passed']=True
    (output/'crowd.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report),flush=True)
    if not report.get('passed'):
        raise SystemExit(1)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('--circuit',action='store_true')
    args=parser.parse_args()
    run(args.output,args.circuit)
