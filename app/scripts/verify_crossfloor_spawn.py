"""Exercise the deployed two-floor scene loader and spawn reset in a private world."""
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
from types import SimpleNamespace
import uuid
import xml.etree.ElementTree as ET

from verify_robot_recovery import ROOT, read, wait_for


def drive_with_obstacle(env, body, result):
    from gz.msgs10.twist_pb2 import Twist

    node=env.district.node
    drive=node.advertise('/g1/walking/cmd_vel',Twist)
    env.controller.drive=drive
    env.controller.stop()
    rows=[]
    result['approach']=rows

    def drive_until(label, command, reached, timeout):
        started=time.monotonic()
        last=None
        try:
            while time.monotonic()-started < timeout:
                msg=Twist()
                msg.linear.x=command
                drive.publish(msg)
                state=body()
                if state and state['t'] != last:
                    last=state['t']
                    row=dict(stage=label,t=last,position=state['p'],requested=state['requested_cmd'][0],
                             command=state['cmd'][0],vx=state['velocity_world'][0],
                             reason=state['speed_control'].get('reason'),contacts=state['obstacle_contacts'])
                    rows.append(row)
                    if state['fault'] or row['contacts']:
                        raise RuntimeError(f'行进中出现故障或实体接触 {row}')
                    if reached(row):
                        return row
                time.sleep(.06)
            raise RuntimeError(f'{label} 超时，末帧 {rows[-1:]}')
        finally:
            env.controller.stop()

    # A static collision with a matching lidar-visible face in the real second-floor aisle.
    barrier=('<sdf version="1.9"><model name="acceptance_barrier"><static>true</static>'
             '<pose>7.65 -7.3 .85 0 0 0</pose><link name="wall">'
             '<collision name="face"><geometry><box><size>.12 1.5 1.7</size></box></geometry></collision>'
             '<visual name="face"><geometry><box><size>.12 1.5 1.7</size></box></geometry></visual>'
             '</link></model></sdf>')
    env.district.create(barrier)
    stopped_since=None
    def braking(row):
        nonlocal stopped_since
        if (row['requested'] > .40 and row['command'] < .012 and abs(row['vx']) < .02
                and row['reason'] in ('body_clearance','braking_clearance')):
            if stopped_since is None:
                stopped_since=row['t']
            return row['t']-stopped_since>=.6
        stopped_since=None
        return False
    result['blocked']=drive_until('wall_present',.42,braking,110)
    assert result['blocked']['position'][0] < 7.65-.06-.20
    assert max(r['vx'] for r in rows) > .20
    env.district.remove('acceptance_barrier')
    result['resumed']=drive_until('wall_removed',.42,lambda r:r['position'][0]>=8.84,80)
    assert result['resumed']['position'][0]-result['blocked']['position'][0]>.7
    assert max(r['vx'] for r in rows if r['stage']=='wall_removed')>.35
    drive_until('stopping',0.,lambda r:abs(r['vx'])<.015,20)
    for portal_id in ('elevator_down','elevator_up'):
        scene=env.district.scenes[env.district.active]
        portal=next(p for p in scene['portals'] if p['portal_id']==portal_id)
        before=body()
        env.district.transition_to(portal)
        after=body()
        entities=env.district.entities()
        result[portal_id]=dict(scene=env.district.active,from_position=before['p'],position=after['p'],
                               target=portal['arrival'],product_present='course_milk' in entities)
        assert env.district.active==portal['target_scene']
        assert math.dist(after['p'][:2],portal['arrival'][:2])<.14
        assert not after['fault'] and not after['obstacle_contacts']
        assert ('course_milk' in entities)==(env.district.active=='store_f1')


def run(adapter_root, mode, output, obstacle_elevator=False):
    from codex_g1.adaptive_speed import load_config
    from codex_g1.course_tasks import CourseMissions
    from codex_g1.district import District
    from codex_g1.motion_model import select_model
    from codex_g1.recovery import recover_robot
    from codex_g1.render_batches import render_scene
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.empty_pb2 import Empty
    from gz.msgs10.scene_pb2 import Scene
    from gz.transport13 import Node

    runtime=adapter_root/'runtime'
    district_dir=runtime/'district'
    district_dir.mkdir(parents=True)
    (district_dir/'scenes').symlink_to(ROOT/'runtime/district/scenes',target_is_directory=True)
    (adapter_root/'config').symlink_to(ROOT/'config',target_is_directory=True)
    (district_dir/'active_scene.json').write_text(json.dumps(dict(scene_id='store_f2',epoch=0)))
    tree=ET.parse(district_dir/'scenes/district.sdf')
    world=tree.find('world')
    for model in world.findall('model'):
        if model.get('name')!='ground_plane':
            world.remove(model)
    # The source world includes g1 separately when launched by ROS.
    for inc in world.findall('include'):
        world.remove(inc)
    world.append(ET.parse(render_scene(district_dir/'scenes/store_f2/environment.sdf')).find('model'))
    g1=ET.parse(select_model(ROOT/'runtime/locomotion/models/g1_walking.sdf',mode)).find('model')
    ET.SubElement(g1,'pose').text='6.10 -7.3 .786 0 0 0' if obstacle_elevator else '1 -7 .786 0 0 .6'
    g1.find('.//course_floor').text='store_f2'
    g1.find('.//test_profile').text='true'
    if obstacle_elevator:
        plugin=next(p for p in g1.findall('plugin') if p.findtext('module_name')=='locomotion_system')
        ET.SubElement(plugin,'test_live_commands').text='true'
    world.append(g1)
    path=runtime/'two_floors.sdf'
    tree.write(path)
    result=dict(mode=mode,partition=os.environ['GZ_PARTITION'],events=[])
    body=lambda: read(runtime/'locomotion/logs/state.json')

    class Controller:
        lock=threading.RLock()
        navigation_cancel=threading.Event()
        speed_config=load_config()
        drive=None

        def _progress(self, event, **kwargs):
            result['events'].append(dict(event=event,**kwargs))

        def wait_ready(self,timeout=80,**kwargs):
            initial=body().get('t',0)
            wait_for(lambda: body().get('t',0)>initial+.25 and body().get('rear_scan_valid'),
                     timeout,'双层场景图像/激光初始化后仍未收到新物理状态')
        def pose(self):
            state=body()
            return dict(position=state['p'],yaw=state['yaw'],linear_velocity=state['velocity_world'])
        control_pose=pose
        def stop(self):
            if self.drive is not None:
                from gz.msgs10.twist_pb2 import Twist
                self.drive.publish(Twist())

    class PrivateDistrict(District):
        def entities(self):
            ok, reply=self.node.request('/world/classroom/scene/info',Empty(),Empty,Scene,8000)
            if not ok:
                raise RuntimeError('私有世界查询超时')
            result['robot_entities'].append(next((m.id for m in reply.model if m.name=='g1'),None))
            return {m.name for m in reply.model}
        def call(self,service,request):
            ok,reply=self.node.request('/world/classroom/'+service,request,type(request),Boolean,15000)
            if not ok or not reply.data:
                raise RuntimeError('私有世界调用失败 '+service)

    env=SimpleNamespace(root=adapter_root, controller=Controller())
    env.district=PrivateDistrict(env)
    env.course=CourseMissions(env)
    env.district.node=Node()
    env.district.npc_pub=env.district.node.advertise('/district/npcs_enabled',Boolean)
    result['robot_entities']=[]
    with (runtime/'server.log').open('wb') as log:
        proc=subprocess.Popen(['gz','sim','-s','--headless-rendering','-r',str(path)],
                              stdout=log,stderr=log,start_new_session=True)
        try:
            env.controller.wait_ready()
            result['before']=dict(scene=env.district.active,body=body(),entities=sorted(env.district.entities()))
            if obstacle_elevator:
                drive_with_obstacle(env,body,result)
            else:
                result['spawn']=recover_robot(env,'spawn')
            result['after']=dict(scene=env.district.active,body=body(),entities=sorted(env.district.entities()))
            if not obstacle_elevator:
                assert env.district.active=='store_f1'
                assert math.dist(result['after']['body']['p'][:2],[0,-8])<.14
                assert not result['after']['body']['fault'] and not result['after']['body']['obstacle_contacts']
                assert 'course_milk' in result['after']['entities'] and 'course_milk' not in result['before']['entities']
            assert len(set(result['robot_entities']))==1 and result['robot_entities'][0]
            result['passed']=True
            print(mode,'passed',flush=True)
        except BaseException as exc:
            result.update(passed=False,error=str(exc))
            print((runtime/'server.log').read_text(errors='replace')[-1500:], flush=True)
            raise
        finally:
            output.write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n')
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
                try:proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGKILL)
                    proc.wait()

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('mode',choices=['articulated','locked'])
    parser.add_argument('output',type=Path)
    parser.add_argument('--obstacle-elevator',action='store_true')
    args=parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='crossfloor-recovery-',dir=ROOT/'runtime') as folder:
        root=Path(folder)
        os.environ.update(G1_RUNTIME_DIR=str(root/'runtime'),GZ_PARTITION='g1_course_acceptance_test_'+uuid.uuid4().hex,ROS_DOMAIN_ID='219',
                          G1_LOCOMOTION_TEST_SEQUENCE='[[100000,0,0,0]]',GZ_LOG_PATH=folder)
        run(root,args.mode,args.output,args.obstacle_elevator)
