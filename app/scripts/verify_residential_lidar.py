"""Sample both production G1 GPU lidars at every residential SKU approach in Gazebo."""
import argparse
import copy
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

from codex_g1.adaptive_speed import corridor_limit,load_config,scan_points
from codex_g1.course_arms import STOCK
from codex_g1.render_batches import render_scene
from codex_g1.residential import receiving_site,residences
from codex_g1.station_reverse import REAR_SCAN_OFFSET


def run(root, folder, output):
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_pb2 import Entity
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.empty_pb2 import Empty
    from gz.msgs10.scene_pb2 import Scene
    from gz.msgs10.laserscan_pb2 import LaserScan
    from gz.transport13 import Node

    base=root/'runtime/district/scenes'
    tree=ET.parse(base/'district.sdf')
    world=tree.find('world')
    world.set('name','residential_lidar')
    for m in world.findall('model'):
        if m.get('name')!='ground_plane':world.remove(m)
    for inc in world.findall('include'):world.remove(inc)
    world.append(ET.parse(render_scene(base/'outdoor/environment.sdf')).find('model'))
    rig=ET.SubElement(world,'model',name='lidar_rig')
    ET.SubElement(rig,'static').text='true'
    link=ET.SubElement(rig,'link',name='pelvis')
    source=root/'runtime/locomotion/models/g1_walking.sdf'
    sensors=ET.parse(source).findall("model/link[@name='pelvis']/sensor[@type='gpu_lidar']")
    assert len(sensors)==2
    for sensor in sensors:link.append(copy.deepcopy(sensor))
    path=folder/'street.sdf'
    tree.write(path)
    cfg=load_config()
    rows=json.loads((base/'outdoor/locations.json').read_text())['locations']
    report=dict(partition=os.environ['GZ_PARTITION'],source_sdf=str(source),
                scene='outdoor',rig_height_m=.79,checks=[],passed=False)
    latest={}
    changed=threading.Condition()
    def receive(key,msg):
        p=msg.world_pose.position
        with changed:
            latest[key]=(np.array([p.x,p.y]),msg.header.stamp.sec+msg.header.stamp.nsec/1e9,
                          list(msg.ranges),msg)
            changed.notify_all()
    # Every pose uses unique sensor topics. Compare Gazebo Scene model poses
    # as the GPU lidar can put a link-relative pose in LaserScan.world_pose.
    node=Node()
    node.subscribe(LaserScan,'/model/g1/nav_scan',lambda m:receive('front',m))
    node.subscribe(LaserScan,'/model/g1/rear_scan',lambda m:receive('rear',m))
    with (folder/'gazebo.log').open('wb') as log:
        proc=subprocess.Popen(['gz','sim','-s','-r','--headless-rendering',str(path)],
                              stdout=log,stderr=log,start_new_session=True)
        try:
            with changed:
                if not changed.wait_for(lambda:len(latest)==2,80):raise RuntimeError('未取得两路 Gazebo 扫描')
            rig_name='lidar_rig'
            for address in residences(rows):
                for sku in STOCK:
                    _,dock=receiving_site(address['id'],sku)
                    forward=np.array([math.cos(dock[2]),math.sin(dock[2])])
                    for remaining in (.88,.45,.10,.04):
                        xy=np.asarray(dock[:2])-remaining*forward
                        remove=Entity(name=rig_name,type=Entity.MODEL)
                        ok,reply=node.request('/world/residential_lidar/remove',remove,Entity,Boolean,5000)
                        if not ok or not reply.data:raise RuntimeError('上一对传感器尚未卸载')
                        rig_name='lidar_rig_'+str(len(report['checks']))
                        sdf=ET.Element('sdf',version='1.9')
                        next_rig=copy.deepcopy(rig)
                        next_rig.set('name',rig_name)
                        ET.SubElement(next_rig,'pose').text=f'{xy[0]} {xy[1]} .79 0 0 {dock[2]}'
                        topics={}
                        for sensor in next_rig.findall('link/sensor'):
                            side='rear' if sensor.get('name')=='rear_navigation_lidar' else 'front'
                            topic='/residential_test/'+rig_name+'/'+side
                            sensor.find('topic').text=topic
                            topics[side]=topic
                            node.subscribe(LaserScan,topic,lambda m,key=topic:receive(key,m))
                        sdf.append(next_rig)
                        make=EntityFactory(sdf=ET.tostring(sdf,encoding='unicode'),allow_renaming=False)
                        ok,reply=node.request('/world/residential_lidar/create',make,EntityFactory,Boolean,5000)
                        if not ok or not reply.data:raise RuntimeError('无法加载目标位置的双雷达')
                        with changed:
                            if not changed.wait_for(lambda: all(k in latest for k in topics.values()),12):
                                raise RuntimeError(f'未取得专用采样主题的新一对扫描 {rig_name}')
                            pair={n:latest[k] for n,k in topics.items()}
                        ok,scene=node.request('/world/residential_lidar/scene/info',Empty(),Empty,Scene,5000)
                        placed=next((m.pose for m in scene.model if m.name==rig_name),None) if ok else None
                        if not placed or math.dist(xy,[placed.position.x,placed.position.y])>.005:
                            raise RuntimeError(f'工装位置未获 Gazebo 确认 {rig_name}: {placed}')
                        angle=2*math.atan2(placed.orientation.z,placed.orientation.w)
                        if abs(math.remainder(angle-dock[2],2*math.pi))>.005:raise RuntimeError('工装朝向不符')
                        clouds=[]
                        summary={}
                        for n,offset in [('front',cfg['scan_origin_x']),('rear',REAR_SCAN_OFFSET)]:
                            position,stamp,ranges,msg=pair[n]
                            assert len(ranges)==181
                            hits=scan_points(ranges,msg.angle_min,msg.angle_step,msg.range_min,msg.range_max,offset)
                            if n=='front':assert len(hits)>0
                            clouds.append(hits if n=='front' else -hits)
                            summary[n]=dict(sim_t=stamp,topic=topics[n],reported_scan_pose=position.tolist(),
                                            rays=len(ranges),hits=len(hits))
                            node.unsubscribe(topics[n])
                        assert abs(summary['front']['sim_t']-summary['rear']['sim_t'])<.12
                        points=np.concatenate(clouds)
                        speed=min(.12,.48*remaining)
                        guards=[corridor_limit(points,speed,w,cfg,speed) for w in (-.10,0.,.10)]
                        sample=dict(address=address['id'],product=sku,remaining=remaining,xy=xy.tolist(),
                                    scans=summary,requested_speed=speed,guards=guards)
                        report['checks'].append(sample)
                        if any(g['hard_stop'] or g['limit']<=0. for g in guards):
                            raise RuntimeError(f'住宅靠位的真实雷达触发制动 {sample}')
            report['passed']=len(report['checks'])==7*len(STOCK)*4
        except BaseException as exc:
            report['error']=str(exc)
            raise
        finally:
            output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
                try:proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGKILL)
                    proc.wait()


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    root=Path(__file__).resolve().parents[1]
    with tempfile.TemporaryDirectory(prefix='g1-residential-lidar-',dir=root/'runtime') as tmp:
        os.environ.update(GZ_PARTITION='g1_course_acceptance_test_'+uuid.uuid4().hex,ROS_DOMAIN_ID='219',GZ_LOG_PATH=tmp)
        run(root,Path(tmp),args.output)
