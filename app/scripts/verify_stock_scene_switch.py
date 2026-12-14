"""Briefly load the first-floor world, check real stock, then unload and restore it."""
import argparse
import json
import math
import multiprocessing
import threading
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import uuid
import xml.etree.ElementTree as ET

from codex_g1.camera_profiles import world_with_head_display
from codex_g1.course_arms import STOCK, ArmClient
from codex_g1.district import District, transport_worker
from codex_g1.pedestrians import routes
from codex_g1.render_batches import render_scene
from codex_g1.shopping_inventory import ShelfInventory

APP = Path(__file__).resolve().parents[1]


def run(tmp, output):
    os.environ.update(G1_RUNTIME_DIR=str(tmp),GZ_LOG_PATH=str(tmp),
                      GZ_PARTITION='g1_course_acceptance_test_'+uuid.uuid4().hex,
                      ROS_DOMAIN_ID='217',GZ_IP='127.0.0.1',
                      G1_LOCOMOTION_TEST_SEQUENCE='[[180,0,0,0]]')
    from gz.transport13 import Node
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.stringmsg_pb2 import StringMsg
    from gz.msgs10.image_pb2 import Image

    scene = 'store_f1'
    crowd = routes()
    base = APP/'runtime/district/scenes'
    robot_src = APP/'runtime/locomotion/models/g1_walking.sdf'
    tree = ET.parse(world_with_head_display(render_scene(base/'district.sdf'),robot_src,crowd=crowd))
    robot = ET.parse(robot_src).find('model')
    robot.find('.//test_profile').text='true'
    ET.SubElement(robot,'pose').text='0 -8 .786 0 0 1.57079632679'
    tree.find('world').append(robot)
    sdf = tmp/'floor.sdf'
    tree.write(sdf)
    client = ArmClient.for_fixture(tmp)
    inventory = ShelfInventory(STOCK)
    district = object.__new__(District)
    ctx = multiprocessing.get_context('spawn')
    district.transport_connection, child = ctx.Pipe()
    district.transport_process = ctx.Process(target=transport_worker,args=(child,os.environ['GZ_PARTITION']),daemon=True)
    district.transport_lock = threading.Lock()
    district.node = Node()
    district.active, district.npc_enabled = scene, True
    district.scenes = {scene:{'npcs':crowd[scene]}}
    district.npc_pub = district.node.advertise('/district/npcs_enabled',Boolean)
    seen = {}
    def person(msg):
        row = json.loads(msg.data)
        if row['behavior']=='walking' and math.hypot(*row['velocity'])>.1:
            seen[row['id']] = row['position']
    district.node.subscribe(StringMsg,'/district/npc_state',person)
    images = []
    district.node.subscribe(Image,'/g1_display/head/image',lambda msg:images.append((msg.width,msg.height)))

    def until(check, label):
        deadline = time.monotonic()+50
        while process.poll() is None and time.monotonic()<deadline:
            val = check()
            if val:
                return val
            time.sleep(.10)
        raise RuntimeError(label+'; '+log_path.read_text(errors='replace')[:1600])
    def complete_stock(after=1.):
        state = client.state()
        return state if state.get('sim_time',0) and set(state.get('inventory',{}))==set(STOCK) and state['sim_time']>after else None

    output.parent.mkdir(parents=True, exist_ok=True)
    log_path = tmp/'gz.log'
    with log_path.open('w') as log:
        process = subprocess.Popen(['gz','sim','-s','-r','--headless-rendering',str(sdf)],
                                   stdout=log,stderr=log,start_new_session=True)
        try:
            district.transport_process.start()
            child.close()
            first=until(complete_stock,'stock did not settle')
            initial_offsets = {i:round(math.dist(s['position'],STOCK[i]['pick_center']),4) for i,s in first['inventory'].items()}
            district.spawn_npcs()
            until(lambda:len(seen)==len(crowd[scene]) and images,'camera or moving crowd missing')
            first=client.state()
            start=time.monotonic()
            inventory.unload(district,first)
            mid=time.monotonic()
            absent = set(STOCK).isdisjoint(district.entities())
            def empty_sensor_state():
                state = client.state()
                return state if state.get('sim_time',0)>first['sim_time'] and state.get('inventory')=={} else None
            empty_reading = until(empty_sensor_state,'inventory did not observe the unloaded shelf')
            restore_start = time.monotonic()
            inventory.load(district,scene)
            loaded=time.monotonic()
            final=until(lambda:complete_stock(empty_reading['sim_time']),'inventory did not rebind to recreated models')
            final_offsets = {i:round(math.dist(s['position'],STOCK[i]['pick_center']),4) for i,s in final['inventory'].items()}
            result=dict(scene=scene, scope='actual initial world, stationary articulated G1, stock unload and restore in place',
                        motion='articulated', initial_stock=len(initial_offsets), restored_stock=len(final_offsets),
                        max_initial_error_m=max(initial_offsets.values()),max_restored_error_m=max(final_offsets.values()),
                        all_absent_after_unload=absent, empty_sensor_sim_s=empty_reading['sim_time'], restored_sensor_sim_s=final['sim_time'], moving_pedestrians=sorted(seen), head_frame=list(images[-1]),
                        unload_wall_s=round(mid-start,3),load_wall_s=round(loaded-restore_start,3))
            result['passed']=absent and result['max_initial_error_m']<.06 and result['max_restored_error_m']<.06
            output.write_text(json.dumps(result,indent=2)+'\n')
            print(json.dumps(result),flush=True)
            if not result['passed']:
                raise RuntimeError('Full-floor stock check failed')
        finally:
            district.transport_connection.close()
            district.transport_process.join(timeout=2)
            if district.transport_process.is_alive():
                district.transport_process.terminate()
                district.transport_process.join(2)
            if process.poll() is None:
                os.killpg(process.pid,signal.SIGINT)
                try:process.wait(8)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid,signal.SIGKILL)
                    process.wait()


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    with tempfile.TemporaryDirectory(prefix='g1-stock-check-',dir=APP/'runtime') as tmp:
        run(Path(tmp),parser.parse_args().output)
