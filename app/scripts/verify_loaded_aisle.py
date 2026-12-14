"""Carry a physical shelf carton along the first-floor checkout route in either motion mode."""
import argparse
import gzip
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

from codex_g1.controller import G1Controller
from codex_g1.course_arms import ArmClient, STOCK
from codex_g1.course_tasks import CourseMissions
from codex_g1.render_batches import render_scene
from codex_g1.station_transfer import transfer
from verify_loaded_portal import cargo_request
from verify_robot_recovery import wait_for
from verify_shelf_approach import ROOT, ShelfRig, ScopePublisher, make_world


class ReversePublisher:
    def __init__(self, node):
        from gz.msgs10.twist_pb2 import Twist
        self.publisher = node.advertise('/g1/walking/station_reverse', Twist)

    def publish(self, ros_twist):
        from gz.msgs10.twist_pb2 import Twist
        msg = Twist()
        msg.linear.x = ros_twist.linear.x
        self.publisher.publish(msg)


class AisleRig(ShelfRig):
    def __init__(self, runtime, mode='articulated'):
        super().__init__(runtime, mode)
        self.command_lock = threading.RLock()
        self.velocity_messages = 0
        self.arrival_radius_m = .20
        self.scan_origin_x = self.speed_config['scan_origin_x']
        self.station_reverse_pub = ReversePublisher(self.node)
        self.transfer_scope_pub = ScopePublisher(self.node,'/g1/walking/loaded_transfer')
        self.delivery_brake_pub = ScopePublisher(self.node,'/g1/walking/loaded_delivery_brake')

    def scan(self, side, message):
        super().scan(side, message)
        if side=='front':
            self.scan_message = message

    def scan_payload(self):
        msg = self.scan_message
        return dict(ranges=[float(d) if math.isfinite(d) else None for d in msg.ranges],
                    angle_min=msg.angle_min, angle_increment=msg.angle_step)

    def control_pose(self):
        previous = self.contact_active
        pose = super().control_pose()
        if self.contact_active and not previous:
            self.collision_events += 1
        return pose

    def pose(self):
        return self.measured_pose

    def wait_ready(self,timeout,need_image=False,need_scan=True):
        wait_for(lambda:self.measured_pose and len(self.scans)==2,timeout,'缺少实际里程计或前后雷达')

    def carry_to_staging(self,source,destination):
        return transfer(self,source,destination,ArmClient.for_fixture(self.logs.parent.parent))

    approach_station = G1Controller.approach_station

    def _progress(self,event,**data):
        if self.measured_pose and 'sim_time' not in data:
            stamp = self.measured_pose['sim_stamp']
            data['sim_time'] = stamp['sec'] + stamp['nanosec'] / 1e9
        super()._progress(event,**data)
        if event!='carry_transfer_progress' or len(self.events)%8==0:
            print(event,data.get('phase',''),data.get('position',data.get('reason','')),flush=True)

    _local_extra_blocked = G1Controller._local_extra_blocked
    _reverse_from_station = G1Controller._reverse_from_station
    leave_station = G1Controller.leave_station


class FixtureOrder(CourseMissions):
    def __init__(self, rig, client, product, runtime):
        self.task=dict(mode='fetch',product=product,legs=[],collision_start=0)
        self.env=SimpleNamespace(controller=rig,root=runtime.parent,oracle=rig.oracle,
                                 district=SimpleNamespace(active='store_f1'),
                                 locations=SimpleNamespace(reachable=lambda xy:rig.oracle.grid.line_is_free(xy,xy)))
        self.arm_client=client
        self.lock=threading.RLock()

    def record(self, **data):
        self.task.update(data)
        self.env.controller._progress('mission',stage=self.task.get('stage'),detail=self.task.get('detail'))


def run(runtime, sku, output, checkout_only=False, staging_brake_only=False, mode='articulated'):
    from codex_g1.camera_profiles import HEAD_MODEL
    stock = STOCK[sku]
    client = ArmClient.for_fixture(runtime)
    path = make_world(runtime,sku,0.,0.,mode)
    tree = ET.parse(path)
    world = tree.find('world')
    for model in world.findall('model'):
        if model.get('name') not in ('g1',HEAD_MODEL,*STOCK):
            world.remove(model)
    env_path = ROOT/'runtime/district/scenes/store_f1/environment.sdf'
    world.append(ET.parse(render_scene(env_path)).find('model'))
    dock = stock['pick_dock']
    world.find("model[@name='g1']/pose").text = f'{dock[0]} {dock[1]} .786 0 0 {dock[2]}'
    # One private Gazebo process supplies all odometry, lidar, contact and arm feedback.
    tree.write(path)
    if checkout_only or staging_brake_only:
        # Move the gripped entities together into the calibration segment.
        arrival = (stock['drop_dock'][0]+.044,stock['drop_dock'][1]-.881,stock['drop_dock'][2]+.02)
        if staging_brake_only:
            # Offset and incoming heading from the last aisle leg of live order 303277dc.
            arrival = (stock['drop_dock'][0]+1.10,stock['drop_dock'][1]-1.44,2.66)
        catalog = runtime/'district/scenes/catalog.json'
        catalog.parent.mkdir(parents=True)
        portal = dict(portal_id='exit_market',position=dock[:2],
                      target_scene='outdoor',arrival=arrival,radius=.35)
        catalog.write_text(json.dumps(dict(scenes=[dict(scene_id='store_f1',portals=[portal])])))
        # The real gate requires its registered scene name. Once it releases
        # the same cargo, bind the driver's speed and station controls to the
        # actual first-floor checkout geometry that the private world contains.
        module = runtime/'checkout_fixture_driver.py'
        module.write_text('''from locomotion_system import LocomotionSystem, ROOT
from codex_g1.station_reverse import FLOOR
import json

class CheckoutFixture(LocomotionSystem):
    def pre_update(self,info,ecm):
        super().pre_update(info,ecm)
        if self.course_floor == 'outdoor' and not self.portal.locked and not self.portal.pending and self.arms.held:
            self.course_floor = self.arms.course_floor = FLOOR
            self.speed_config['max_linear'] = json.loads((ROOT/'config/district.json').read_text())['speed_limits'][FLOOR]

def get_system():
    return CheckoutFixture()
''')
        world.find("model[@name='g1']//plugin[module_name='locomotion_system']/module_name").text = module.stem
        tree.write(path)
        os.environ['PYTHONPATH'] = str(runtime)+os.pathsep+os.environ.get('PYTHONPATH','')
    rig = AisleRig(runtime,mode)
    mission = FixtureOrder(rig, client, sku, runtime)
    result=dict(product=sku,scene='store_f1',motion=mode,starts_at_actual_shelf_dock=list(dock),passed=False)
    with (runtime/'server.log').open('wb') as log:
        server=subprocess.Popen(['gz','sim','-s','-r','--headless-rendering',str(path)],stdout=log,stderr=log,
                                start_new_session=True)
        try:
            def ready():
                if server.poll() is not None:raise RuntimeError('私有 Gazebo 提前退出')
                a=client.state()
                return a['available'] and a['sim_time']>=4 and rig.measured_pose and len(rig.scans)==2
            wait_for(ready,100,'私有 Gazebo 未取得完整反馈')
            actual_mode = json.loads((rig.logs/'state.json').read_text())['motion_mode']
            if actual_mode != mode:
                raise RuntimeError(f'实际仿真运动模式为 {actual_mode}，预期 {mode}')
            client.perform('select_product',product_id=sku)
            result['shelf_stance']=CourseMissions.wait_for_arm_stance(mission,dock)
            result['pick']=client.perform('pick',timeout=90)
            CourseMissions.wait_for_carry_stance(mission)
            if checkout_only or staging_brake_only:
                def initialize_segment(*_, **__):
                    acks=[]
                    result['fixture_portal']=acks
                    for phase,coords in (('hold',dock),('move',arrival),('release',arrival)):
                        cargo_request(rig.logs,acks,phase,'store_f1' if phase=='hold' else 'outdoor',coords)
                    if (not acks[0].get('cargo_link_entity') or acks[0]['cargo_link_entity']!=acks[-1]['cargo_link_entity']
                            or not client.state()['held']):
                        raise RuntimeError('工装未保留源商品实体与夹持状态')
                    return dict(mode='private_fixture_portal',arrival=arrival,cargo=acks[-1]['cargo_link_entity'])
                if checkout_only:
                    result['scope']='private calibration of checkout approach/placement after a measured shelf grasp'
                    initialize_segment()
                else:
                    result['scope']='private calibration of the final loaded aisle leg, staging brake and checkout'
                    rig.leave_station=initialize_segment
            result['leg']=mission.dock(stock['drop_dock'],'carrying')
            result['transit']=result['leg']['execution']
            result['approach']=result['leg']['approach']
            result['checkout_stance']=CourseMissions.wait_for_arm_stance(mission,stock['drop_dock'])
            result['place']=client.perform('place',timeout=90)
            placed=result['place']
            result['passed']=(not placed['held'] and placed['evidence']['settled_seconds']>=.4 and
                              math.dist(placed['product_position'],stock['drop_center'])<.14)
        except Exception as error:
            result['error']=str(error)
            print('failed',repr(error),flush=True)
        finally:
            # Capture the real braking response after the navigation thread returns.
            stop_at=time.monotonic()+7
            while server.poll() is None and time.monotonic()<stop_at:
                rig.stop()
                time.sleep(.1)
            result['mission']=mission.task
            result['final_arm']=client.state()
            result['events']=rig.events
            if server.poll() is None:
                os.killpg(server.pid,signal.SIGINT)
                try:server.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(server.pid,signal.SIGKILL);server.wait()
            files=(rig.logs/'gazebo.1.jsonl',rig.logs/'gazebo.jsonl')
            physics=[json.loads(line) for f in files if f.exists() for line in f.read_text().splitlines() if line]
            result['external_contact_frames']=sum(bool(row['obstacle_contacts']) for row in physics)
            result['fall_frames']=sum(bool(row['fault']) for row in physics)
            result['passed'] &= bool(physics) and not result['external_contact_frames'] and not result['fall_frames']
            with gzip.open(output.with_suffix('.physics.jsonl.gz'),'wt') as file:
                for row in physics:file.write(json.dumps(row)+'\n')
            output.write_text(json.dumps(result,ensure_ascii=False)+'\n')
    return result['passed']


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('--mode',choices=('locked','articulated'),default='articulated')
    parser.add_argument('--product',choices=STOCK,default='course_juice')
    segments=parser.add_mutually_exclusive_group()
    segments.add_argument('--staging-brake-only',action='store_true',help='isolate the last aisle approach and staging stop')
    segments.add_argument('--checkout-only',action='store_true',help='isolate the checkout approach using a fixture-only portal')
    args=parser.parse_args()
    with tempfile.TemporaryDirectory(dir=ROOT/'runtime',prefix='g1-loaded-aisle-') as folder:
        runtime=Path(folder)/'runtime'
        runtime.mkdir()
        os.environ.update(G1_RUNTIME_DIR=str(runtime),GZ_PARTITION='g1_course_acceptance_test_'+uuid.uuid4().hex,
                          ROS_DOMAIN_ID='218',GZ_LOG_PATH=str(runtime))
        raise SystemExit(0 if run(runtime,args.product,args.output,args.checkout_only,args.staging_brake_only,args.mode) else 1)
