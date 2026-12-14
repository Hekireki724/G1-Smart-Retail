"""Run one short G1 route with a Gazebo pedestrian and no NPC positions supplied to navigation."""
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

from codex_g1.controller import G1Controller, route_observer
from codex_g1.district import npc_sdf
from codex_g1.geometry import GridMap
from verify_shelf_approach import ROOT, make_world


def run(runtime, mode, scenario):
    import rclpy
    from gz.msgs10.stringmsg_pb2 import StringMsg
    from gz.transport13 import Node
    tag = 'g1_course_acceptance_test_'+uuid.uuid4().hex
    os.environ.update(G1_RUNTIME_DIR=str(runtime), GZ_LOG_PATH=str(runtime), GZ_PARTITION=tag,
                      G1_EXECUTION_BACKEND='joint_policy', G1_MOTION_MODE=mode,
                      G1_CMD_VEL_TOPIC='/nav/cmd_vel_sim', G1_VISION_ENABLED='false',
                      G1_MAX_LINEAR='.65', G1_SCAN_ORIGIN_X='.30', ROS_DOMAIN_ID='221',
                      RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',
                      CYCLONEDDS_URI=f'<CycloneDDS><Domain><Discovery><Tag>{tag}</Tag></Discovery></Domain></CycloneDDS>')
    spec = dict(id='crossing_test', scene_id='store_f1', speed=.38, color='0.7 0.4 0.2 1',
                route=[[1.55,-2.25],[1.55,2.25]], phase=0)
    if scenario=='blocked':
        spec.update(route=[[1.55,0.],[1.55,2.25]],speed=0.)
    if scenario=='vehicle':
        spec.update(kind='vehicle', scene_id='outdoor', route=[[-9.,-1.65],[24.,-1.65]], speed=1.8)
    path = make_world(runtime,'course_milk',0.,0.,mode)
    world_tree = ET.parse(path)
    world = world_tree.find('world')
    for model in list(world.findall('model')):
        if model.get('name') not in ('floor','g1'):
            world.remove(model)
    world.find("model[@name='g1']/pose").text='0 0 .786 0 0 0'
    if scenario=='vehicle':
        world.find("model[@name='g1']/pose").text='0 -5 .786 0 0 1.5708'
    world.append(ET.fromstring(npc_sdf(spec)).find('model'))
    world_tree.write(path)
    oracle = SimpleNamespace(manifest={}, grid=GridMap.create(-6,6,-6,6,.10,.3,[]))
    if scenario=='vehicle':
        from codex_g1.map_oracle import SupermarketMapOracle
        oracle=SupermarketMapOracle(ROOT,ROOT/'runtime/district/scenes/outdoor')
    rclpy.init()
    ctrl = G1Controller(oracle,max_linear=.65,max_angular=.30)
    spin = threading.Thread(target=rclpy.spin,args=(ctrl,),daemon=True)
    spin.start()
    audit_node = Node()
    npc = []
    if scenario=='vehicle':
        ctrl.reported_pedestrians=lambda: list(npc)
    def measured(message):
        row = json.loads(message.data)
        if row.get('id') == spec['id']:
            npc[:] = [row]
    audit_node.subscribe(StringMsg,'/district/npc_state',measured)
    observed = []
    def sample(pose):
        t = pose['sim_stamp']['sec']+pose['sim_stamp']['nanosec']/1e9
        if observed and t-observed[-1]['t'] < .075:
            return
        tracks = ctrl.pedestrians()
        row = dict(t=t,xy=pose['position'][:2],velocity=pose['linear_velocity'][0],
                   tracks=tracks,control=pose['pedestrian_control'],npc=npc[0]['position'] if npc else None)
        observed.append(row)
    token=route_observer.set(sample)
    processes=[]
    result=dict(motion=mode,scenario=scenario,source='G1 Gazebo odometry, physical contacts and bridged GPU lidars',samples=observed)
    try:
        with (runtime/'sim.log').open('w') as log:
            for cmd in (['gz','sim','-s','-r','--headless-rendering',str(path)],
                        [str(Path(os.environ['CONDA_PREFIX'])/'lib/ros_gz_bridge/parameter_bridge'),
                         '--ros-args','-p','config_file:='+str(ROOT/'config/walking_bridge.yaml')]):
                processes.append(subprocess.Popen(cmd,stdout=log,stderr=log,start_new_session=True))
            ctrl.wait_ready(42,need_image=False)
            if any(p.poll() is not None for p in processes):
                raise RuntimeError('private server or bridge exited')
            route=[[0.,0.],[3.05,0.]]
            if scenario=='vehicle':
                route=oracle.route([0.,-5.],[0.,5.])['waypoints']
            result['execution']=ctrl.follow_route(route)
    except Exception as exc:
        result['error']=str(exc)
    finally:
        route_observer.reset(token)
        ctrl.stop()
        for proc in processes:
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
        for proc in processes:
            try:
                proc.wait(timeout=7)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid,signal.SIGKILL)
                proc.wait()
        rclpy.shutdown()
        spin.join(timeout=2)
        ctrl.destroy_node()
    true_rows=[r for r in observed if r['npc'] is not None]
    result['matched_track_samples']=sum(any(math.dist(tr['position'],r['npc'])<.45 for tr in r['tracks']) for r in true_rows)
    result['moving_track_samples']=sum(any(math.hypot(*tr['velocity'])>.15 and math.dist(tr['position'],r['npc'])<.45
                                          for tr in r['tracks']) for r in true_rows)
    result['limited_samples']=sum(r['control'].get('action') in ('yield','slow') for r in observed)
    result['minimum_center_distance']=min((math.dist(r['xy'],r['npc']) for r in true_rows),default=None)
    body = runtime/'locomotion/logs/gazebo.jsonl'
    physics=[json.loads(line) for line in body.read_text().splitlines()] if body.exists() else []
    result['contact_frames']=sum(bool(row['obstacle_contacts']) for row in physics)
    result['falls']=sum(bool(row['fault']) for row in physics)
    leg=result.get('execution',{})
    result['max_lateral_excursion']=max((abs(r['xy'][1]) for r in observed),default=0.)
    maneuver = (result['moving_track_samples'] if scenario=='crossing' else
                leg.get('replans',0)>0 and result['max_lateral_excursion']>.65)
    if scenario=='vehicle':
        result['max_lateral_excursion']=max((abs(r['xy'][0]) for r in observed), default=0.)
        result['vehicle_travel_span_m']=max(r['npc'][0] for r in true_rows)-min(r['npc'][0] for r in true_rows)
        maneuver = (result['vehicle_travel_span_m'] > 5 and result['moving_track_samples'] and
                    any(r['control'].get('pedestrian')==spec['id'] for r in observed))
        result['off_crosswalk_frames'] = sum(abs(r['xy'][1])<3.5 and abs(r['xy'][0])>.85 for r in observed)
        maneuver = maneuver and result['off_crosswalk_frames']==0
    result['passed']=bool(physics and true_rows and leg.get('status')=='completed' and
                          leg['final_goal_distance_m']<.13 and result['matched_track_samples'] and maneuver and
                          result['limited_samples'] and result['minimum_center_distance']>.65 and
                          not result['contact_frames'] and not result['falls'])
    if not result['passed']:
        result['sim_log_tail']=(runtime/'sim.log').read_text(errors='replace')[-2000:]
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('--motion',choices=['locked','articulated'],default='locked')
    parser.add_argument('--scenario',choices=['crossing','blocked','vehicle'],default='crossing')
    args=parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='g1-dynamic-crossing-') as folder:
        result=run(Path(folder),args.motion,args.scenario)
    args.output.write_text(json.dumps(result,ensure_ascii=False)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k not in ('samples','execution')},ensure_ascii=False))
    raise SystemExit(0 if result['passed'] else 1)
