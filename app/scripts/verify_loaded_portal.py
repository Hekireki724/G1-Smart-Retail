"""Physics regression for a held carton changing portal frames, then settling on a doorstep.

The isolated fixture registers the actual shelf and doorstep as the two ends to
exercise the coordinate change without driving. Use verify_task.py --deliver
for a complete order through the actual store and street.
"""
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

from verify_robot_recovery import ROOT, read, wait_for


def cargo_request(logs,events,phase,scene,coords):
    token = uuid.uuid4().hex
    tmp = logs/'request.tmp'
    tmp.write_text(json.dumps(dict(phase=phase,scene=scene,arrival=coords,cargo=True,token=token)))
    tmp.replace(logs/'portal_request.json')
    def read_reply():
        ack = read(logs/'portal_ack.json')
        return ack if ack.get('token') == token else None
    ack = wait_for(read_reply,45,'物理门户没有回执 '+phase)
    events.append(ack)
    if not ack['ok']:
        raise RuntimeError(str(ack))
    return ack


def run(folder, mode, output, product):
    from codex_g1.course_arms import STOCK, ArmClient
    from test_course_arm_physics import fixture
    from codex_g1.residential import receiving_site, placement_geometry
    address = 'outdoor:house_-1_1'
    center, arrival = receiving_site(address,product)
    pickup = STOCK[product]['pick_dock']
    # Use the same physical packaging, vision, neighboring stock and shelf
    # as a real pick, then exercise the portal and release on the house shelf.
    path = fixture(folder,0.,mode,product)
    tree = ET.parse(path)
    world = tree.find('world')
    robot = world.find("model[@name='g1']")
    body = robot.find("link[@name='pelvis']")
    source = ET.parse(ROOT/'runtime/locomotion/models/g1_walking.sdf')
    for lidar in source.findall("model/link[@name='pelvis']/sensor[@type='gpu_lidar']"):
        body.append(lidar)
    outdoor = ROOT/'runtime/district/scenes/outdoor/geometry.sdf'
    for model in ET.parse(outdoor).findall('world/model'):
        if model.get('name').startswith('parcel_house_-1_1_'):
            world.append(model)
    tree.write(path)
    catalog = folder/'district/scenes/catalog.json'
    catalog.parent.mkdir(parents=True)
    catalog.write_text(json.dumps({'scenes':[{'scene_id':'store_f1','portals':[
        dict(portal_id='exit_market',position=pickup[:2],target_scene='outdoor',arrival=arrival,radius=1.05)]}]}))
    client = ArmClient.for_fixture(folder)
    logs = folder/'locomotion/logs'
    result = dict(scope='isolated portal and placement; shelf dock and house dock registered as endpoints',
                  mode=mode,address=address,product=product, events=[])
    with (folder/'server.log').open('wb') as stream:
        proc = subprocess.Popen(['gz','sim','-s','--headless-rendering','-r',str(path)],stdout=stream,
                                stderr=stream,start_new_session=True)
        try:
            def sensors_ready():
                if proc.poll() is not None:
                    raise RuntimeError('隔离 Gazebo 工装提前退出')
                return (client.state().get('sim_time') or 0)>1.5 and read(logs/'state.json').get('rear_scan_valid')
            wait_for(sensors_ready,60,'仿真传感器未就绪')
            result['select']=client.perform('select_product',product_id=product)
            result['pick']=client.perform('pick',timeout=70)
            hold = cargo_request(logs,result['events'],'hold','store_f1',pickup)
            cargo_request(logs,result['events'],'move','outdoor',arrival)
            release = cargo_request(logs,result['events'],'release','outdoor',arrival)
            assert hold['cargo_link_entity'] == release['cargo_link_entity'] and hold['cargo_link_entity']
            assert hold['robot_entity'] == release['robot_entity'] and client.state()['held']
            placed = client.perform('place',placement=address,timeout=75)
            result['placed']=placed
            assert not placed['held'] and placed['evidence']['settled_seconds']>.40
            assert math.dist(placed['product_position'][:2],center[:2]) < .13
            geom = placement_geometry(address,product,placed['product_position'],placed['product_rpy'])
            result['support']=geom
            assert geom['edge_margin_m'] >= 0. and abs(geom['bottom_gap_m'])<=.006
            assert all(ack['cargo_product_id']==product for ack in result['events'])
            for key in {k for k,p in STOCK.items() if p['rack']==STOCK[product]['rack']}-{product}:
                assert math.dist(placed['inventory'][key]['position'],STOCK[key]['pick_center'])<.01
            result['passed']=True
        except Exception as exc:
            result.update(passed=False,error=str(exc),arm=client.state(),physics=read(logs/'state.json'))
            result['server_tail']=(folder/'server.log').read_text(errors='replace')[-2400:]
            raise
        finally:
            output.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
                try:proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGKILL)
                    proc.wait()


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('mode',choices=['locked','articulated'])
    cli.add_argument('output',type=Path)
    cli.add_argument('--product',default='course_milk')
    args=cli.parse_args()
    with tempfile.TemporaryDirectory(prefix='g1-cargo-gate-') as folder:
        os.environ.update(G1_RUNTIME_DIR=folder,GZ_PARTITION='g1_course_acceptance_test_'+uuid.uuid4().hex,ROS_DOMAIN_ID='218',
                          G1_LOCOMOTION_TEST_SEQUENCE='[[200,0,0,0]]',GZ_LOG_PATH=folder)
        run(Path(folder),args.mode,args.output.resolve(),args.product)
