"""Physical reset regressions in a private Gazebo partition using the course G1."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import uuid
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]


def wait_for(check, timeout, error):
    deadline = time.monotonic()+timeout
    while time.monotonic()<deadline:
        result = check()
        if result:
            return result
        time.sleep(.05)
    raise RuntimeError(error)


def read(path):
    return json.loads(path.read_text()) if path.exists() else {}


def run(folder, mode, output):
    from codex_g1.course_arms import ArmClient, PICK_DOCK, product_sdf
    from codex_g1.motion_model import select_model
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.transport13 import Node
    import numpy as np

    src = ET.parse(ROOT/'runtime/district/scenes/district.sdf').find('world')
    xml = ET.Element('sdf',version='1.9')
    world = ET.SubElement(xml, 'world',name='reset_fixture')
    for el in [src.find('physics'), *src.findall('plugin')]:
        world.append(el)
    geom=ET.parse(ROOT/'runtime/district/scenes/store_f1/geometry.sdf')
    for model in geom.findall('world/model'):
        if model.get('name')=='floor' or model.get('name','').startswith('course_pick_'):
            world.append(model)
    world.append(ET.fromstring(product_sdf()).find('model'))
    robot=ET.parse(select_model(ROOT/'runtime/locomotion/models/g1_walking.sdf', mode)).find('model')
    for link in robot.findall('link'):
        for sensor in link.findall('sensor'):
            if sensor.get('type') not in ('contact','gpu_lidar'):
                link.remove(sensor)
    robot.find('.//test_profile').text='true'
    ET.SubElement(robot,'pose').text=f'{PICK_DOCK[0]} {PICK_DOCK[1]} .786 0 0 {PICK_DOCK[2]}'
    world.append(robot)
    path=folder/'fixture.sdf'
    ET.ElementTree(xml).write(path)
    client=ArmClient.for_fixture(folder)
    states=folder/'locomotion/logs'
    body=lambda: read(states/'state.json')
    results=dict(mode=mode)

    def save():
        output.write_text(json.dumps(results,indent=2,ensure_ascii=False)+'\n')

    def reset(action, *, label=None, expect_ok=True):
        token=uuid.uuid4().hex
        tmp=states/'request.tmp'
        tmp.write_text(json.dumps(dict(token=token,scene='store_f1',action=action,expires=time.time()+10)))
        tmp.replace(states/'recovery_request.json')
        def response():
            ack=read(states/'recovery_ack.json')
            return ack if ack.get('token')==token else None
        result=wait_for(response,75,'无物理复位回执')
        print(action,result,flush=True)
        result_key=label or action
        results[result_key]=result
        save()
        assert result['ok'] == expect_ok, result
        if not expect_ok:
            return result
        sim=result['sim_time']
        wait_for(lambda: body().get('t',0)>sim+.15,15,'没有后续遥测')
        observed=body()
        arm=client.state()
        delta=np.abs(np.array(observed['joints'])-baseline)
        results[result_key]['max_delta_from_measured_idle_rad']={
            'legs':float(max(delta[:12])), 'waist':float(max(delta[12:15])), 'arms':float(max(delta[15:]))}
        results[result_key]['arm_after']=arm
        save()
        assert not observed['fault'] and arm['available'] and not arm['held'] and arm['phase']=='idle'
        return result

    with (folder/'server.log').open('wb') as log:
        proc=subprocess.Popen(['gz','sim','-s','--headless-rendering','-r',str(path)],
                              stdout=log,stderr=log,start_new_session=True)
        try:
            wait_for(lambda: (client.state().get('sim_time') or 0)>1.5 and body().get('rear_scan_valid'),80,'Gazebo 未就绪')
            baseline=np.array(body()['joints'])
            results['measured_idle_joints']=baseline.tolist()
            results['grasp']=client.perform('pick',timeout=60)
            assert results['grasp']['held']
            save()
            assert reset('posture')['released']
            result=reset('spawn')
            assert math.dist(result['position'][:2], [0,-8])<.14
            # Create a real collision at the right sole. Leave it in place while
            # the actual physics module chooses a new reachable landing.
            foot=body()['feet_position'][1]
            spec=f"""<sdf version="1.9"><model name="blocked_foot_fixture"><static>true</static>
            <pose>{foot[0]+.055} {foot[1]} .11 0 0 0</pose><link name="block">
            <collision name="obstacle"><geometry><box><size>.11 .18 .22</size></box></geometry></collision>
            <visual name="obstacle"><geometry><box><size>.11 .18 .22</size></box></geometry></visual>
            </link></model></sdf>"""
            node=Node()
            ok, reply=node.request('/world/reset_fixture/create',EntityFactory(sdf=spec),EntityFactory,Boolean,5000)
            assert ok and reply.data
            def contact():
                current=body()
                if any('blocked_foot_fixture' in str(pair) for pair in current.get('obstacle_contacts',[])):
                    return current
            results['blocked']=wait_for(contact,10,'没有采到实体障碍接触')
            result=reset('unstick')
            assert result['contacts_before'] and not result['contacts_after']
            assert math.dist(result['origin'][:2],result['position'][:2])>.6
            # The obstacle is created at run time, so it exists in the real
            # lidar scans but is absent from the static navigation map.
            x,y=result['position'][:2]
            walls=ET.Element('sdf',version='1.9')
            wall_model=ET.SubElement(walls,'model',name='escape_enclosure')
            ET.SubElement(wall_model,'static').text='true'
            for i,(dx,dy,sx,sy) in enumerate([(.65,0,.08,1.4),(-.65,0,.08,1.4),
                                              (0,.65,1.4,.08),(0,-.65,1.4,.08)]):
                link=ET.SubElement(wall_model,'link',name=f'wall_{i}')
                ET.SubElement(link,'pose').text=f'{x+dx} {y+dy} .7 0 0 0'
                for kind in ('collision','visual'):
                    mesh=ET.SubElement(ET.SubElement(link,kind,name=kind),'geometry')
                    ET.SubElement(ET.SubElement(mesh,'box'),'size').text=f'{sx} {sy} 1.4'
            spec=ET.tostring(walls,encoding='unicode')
            ok,reply=node.request('/world/reset_fixture/create',EntityFactory(sdf=spec),EntityFactory,Boolean,5000)
            assert ok and reply.data
            stamp=body()['t']
            wait_for(lambda: body()['t']>stamp+1.,15,'雷达未更新')
            denied=reset('unstick',label='enclosed_unstick',expect_ok=False)
            assert '返回出生点' in denied['reason'] and math.dist(body()['p'][:2],(x,y))<.08
            results['passed']=True
            save()
        except BaseException:
            log.flush()
            print((folder/'server.log').read_text(errors='replace')[-3000:],flush=True)
            save()
            raise
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
                try:
                    proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGKILL)
                    proc.wait()


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('mode',choices=['articulated','locked'])
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='recovery-fixture-',dir=ROOT/'runtime') as path:
        os.environ.update(G1_RUNTIME_DIR=path,GZ_PARTITION='g1_course_acceptance_test_'+uuid.uuid4().hex,ROS_DOMAIN_ID='218',
                          G1_LOCOMOTION_TEST_SEQUENCE='[[100000,0,0,0]]',GZ_LOG_PATH=path)
        run(Path(path),args.mode,args.output)
