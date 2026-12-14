"""Replay the articulated approach and actual two-palm pickup in a private Gazebo world."""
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

from codex_g1.adaptive_speed import load_config, scan_points
from codex_g1.controller import G1Controller
from codex_g1.course_arms import ArmClient, STOCK
from codex_g1.course_tasks import CourseMissions
from codex_g1.map_oracle import SupermarketMapOracle
from codex_g1.station_reverse import REAR_SCAN_OFFSET
from test_course_arm_physics import ROOT, fixture
from verify_robot_recovery import wait_for


def make_world(runtime, product, offset, yaw_deg, mode='articulated'):
    dock = STOCK[product]['pick_dock']
    path = fixture(runtime, 0., mode, product)
    tree = ET.parse(path)
    world = tree.find('world')
    robot = world.find("model[@name='g1']")
    robot.find('pose').text = f'{dock[0]+offset} {dock[1]-.894} .786 0 0 {dock[2]+math.radians(yaw_deg)}'
    driver = robot.find(".//plugin[module_name='locomotion_system']")
    ET.SubElement(driver, 'test_live_commands').text = 'true'
    source = ET.parse(ROOT/'runtime/locomotion/models/g1_walking.sdf')
    body = robot.find("link[@name='pelvis']")
    for sensor in source.findall("model/link[@name='pelvis']/sensor[@type='gpu_lidar']"):
        if body.find(f"sensor[@name='{sensor.get('name')}']") is None:
            body.append(sensor)
    if world.find("plugin[@filename='gz-sim-sensors-system']") is None:
        sensors = ET.SubElement(world, 'plugin', filename='gz-sim-sensors-system', name='gz::sim::systems::Sensors')
        ET.SubElement(sensors, 'render_engine').text = 'ogre2'
    tree.write(path)
    return path


class ScopePublisher:
    def __init__(self, node, topic='/g1/walking/loaded_approach'):
        from gz.msgs10.boolean_pb2 import Boolean
        self.publisher = node.advertise(topic, Boolean)

    def publish(self, message):
        from gz.msgs10.boolean_pb2 import Boolean
        self.publisher.publish(Boolean(data=message.data))


class ShelfRig:
    def __init__(self, runtime, mode='articulated'):
        from gz.msgs10.laserscan_pb2 import LaserScan
        from gz.msgs10.odometry_pb2 import Odometry
        from gz.msgs10.twist_pb2 import Twist
        from gz.transport13 import Node
        self.oracle = SupermarketMapOracle(ROOT, ROOT/'runtime/district/scenes/store_f1')
        self.execution_backend = 'locked_planar' if mode == 'locked' else 'joint_policy'
        self.navigation_cancel = threading.Event()
        self.speed_config = load_config()
        self.logs = runtime/'locomotion/logs'
        self.collision_events = 0
        self.locomotion_fault = self.contact_active = False
        self.measured_pose = None
        self.scans = {}
        self.events = []
        self.node = Node()
        self.commands = self.node.advertise('/g1/walking/cmd_vel', Twist)
        self.approach_scope_pub = ScopePublisher(self.node)
        self.node.subscribe(Odometry, '/model/g1/odometry', self.odom)
        self.node.subscribe(LaserScan, '/model/g1/nav_scan', lambda msg: self.scan('front', msg))
        self.node.subscribe(LaserScan, '/model/g1/rear_scan', lambda msg: self.scan('rear', msg))

    def scan(self, side, msg):
        origin = self.speed_config['scan_origin_x'] if side == 'front' else REAR_SCAN_OFFSET
        points = scan_points(msg.ranges, msg.angle_min, msg.angle_step, msg.range_min, msg.range_max, origin)
        self.scans[side] = (points, msg.header.stamp.sec+msg.header.stamp.nsec/1e9, time.monotonic())

    def odom(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        v, w, t = msg.twist.linear, msg.twist.angular, msg.header.stamp
        self.measured_pose = dict(position=[p.x,p.y,p.z], yaw=math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)),
                         orientation_xyzw=[q.x,q.y,q.z,q.w],
                         linear_velocity=[v.x,v.y,v.z], angular_velocity=[w.x,w.y,w.z],
                         sim_stamp=dict(sec=t.sec,nanosec=t.nsec), execution_backend=self.execution_backend)
        self.odom_time = time.monotonic()

    def control_pose(self):
        body = json.loads((self.logs/'state.json').read_text())
        self.locomotion_fault = bool(body['fault'])
        self.contact_active = bool(body['obstacle_contacts'])
        return self.measured_pose

    def _station_scan_pair(self):
        return self.scans.get('front'), self.scans.get('rear')

    def publish_velocity(self, linear, angular):
        from gz.msgs10.twist_pb2 import Twist
        msg = Twist()
        msg.linear.x = linear
        msg.angular.z = angular
        self.commands.publish(msg)

    def stop(self):
        self.publish_velocity(0.,0.)

    def _progress(self, event, **data):
        self.events.append(dict(event=event, **data))

    motion_arc_is_free = G1Controller.motion_arc_is_free
    pedestrians = staticmethod(list)


def run(runtime, args):
    client = ArmClient.for_fixture(runtime)
    path = make_world(runtime, args.product, args.x_offset, args.yaw_offset)
    rig = ShelfRig(runtime)
    stock = STOCK[args.product]
    dock = stock['pick_dock']
    report = dict(product=stock['id'], x_offset=args.x_offset, yaw_offset_deg=args.yaw_offset, passed=False)
    mission = SimpleNamespace(selected_stock=lambda:stock, env=SimpleNamespace(controller=rig,root=runtime.parent),
                              record=lambda **row:rig._progress('stance',**row))
    with (runtime/'server.log').open('wb') as log:
        server = subprocess.Popen(['gz','sim','-s','-r','--headless-rendering',str(path)], stdout=log, stderr=log,
                                  start_new_session=True)
        try:
            def ready():
                if server.poll() is not None:
                    raise RuntimeError('工装 Gazebo 提前退出')
                state = client.state()
                return len(rig.scans)==2 and rig.measured_pose and state['available'] and state['sim_time']>=4
            wait_for(ready, 70, '未取得独立物理实例的双雷达、里程计或双臂反馈')
            client.perform('select_product',product_id=args.product,timeout=12)
            report['approach'] = G1Controller.approach_station(rig,dock)
            report['stance'] = CourseMissions.wait_for_arm_stance(mission,dock)
            report['grasp'] = client.perform('pick',timeout=65)
            report['passed'] = report['grasp']['held'] and report['grasp']['product_id']==args.product
        except RuntimeError as error:
            report.update(error=str(error), failure_state=client.state())
        finally:
            if server.poll() is None:
                os.killpg(server.pid,signal.SIGINT)
                try:
                    server.wait(timeout=9)
                except subprocess.TimeoutExpired:
                    os.killpg(server.pid,signal.SIGKILL)
                    server.wait()
        report['events'] = rig.events
        trace = rig.logs/'gazebo.jsonl'
        keys = ('t','p','yaw','policy_cmd','velocity_world','speed_control','obstacle_contacts','fault','feet_position')
        report['physics'] = [{key:sample.get(key) for key in keys}
                             for sample in map(json.loads,trace.read_text().splitlines())] if trace.exists() else []
        report['passed'] &= bool(report['physics']) and all(not row['obstacle_contacts'] and not row['fault']
                                                           for row in report['physics'])
        args.output.write_text(json.dumps(report,ensure_ascii=False)+'\n')
        return report['passed']


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('--product',choices=STOCK,default='course_juice')
    parser.add_argument('--x-offset',type=float,default=.066)
    parser.add_argument('--yaw-offset',type=float,default=4.)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='g1-shelf-approach-',dir=ROOT/'runtime') as folder:
        runtime = Path(folder)/'runtime'
        runtime.mkdir()
        os.environ.update(G1_RUNTIME_DIR=str(runtime), ROS_DOMAIN_ID='218', GZ_LOG_PATH=str(runtime),
                          GZ_PARTITION='g1_course_acceptance_test_'+uuid.uuid4().hex)
        raise SystemExit(0 if run(runtime,args) else 1)
