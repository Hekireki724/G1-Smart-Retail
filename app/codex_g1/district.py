"""Scene portals, cross-scene missions and predicted pedestrian clearance for B."""
from pathlib import Path
import json,math,os,threading,time,uuid
from http.client import HTTPConnection, HTTPException
import xml.etree.ElementTree as E
from .pedestrians import npc_sdf, pedestrian_yields, vehicle_routes
from .locations import LocationCatalog,norm
from .map_oracle import SupermarketMapOracle
from .render_batches import render_scene
from .adaptive_speed import stopping_speed
from .simulation_speed import SimulationSpeed

ROOT=Path(__file__).resolve().parents[1]

def observer_frame_sequence(timeout):
    """Return the persistent camera's source-frame counter, without encoding an image."""
    if os.environ.get('GZ_PARTITION') != 'g1_course_acceptance_216':
        return None
    connection = HTTPConnection('127.0.0.1', 9281, timeout=timeout)
    try:
        connection.request('GET', '/frames/status')
        response = connection.getresponse()
        if response.status != 200:
            return None
        source = json.loads(response.read(16384))['observer']
        seq = source['sequence']
        return seq if type(seq) is int and seq > 0 and source.get('sim_time') is not None else None
    except (OSError, HTTPException, ValueError, TypeError, KeyError):
        return None
    finally:
        connection.close()


def wait_for_render_frames(stage, timeout=3.0):
    # The scene-info/ECM acknowledgement precedes the separate Sensors render thread.
    deadline = time.monotonic() + timeout
    first = observer_frame_sequence(min(.3, timeout))
    if first is None:  # Independent headless navigation has no course observer.
        return
    last = first
    while time.monotonic() < deadline:
        remaining = deadline - time.monotonic()
        time.sleep(min(.07, max(0., remaining)))
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            break
        seq = observer_frame_sequence(min(.3, remaining))
        if seq is None:
            continue
        if seq < last:  # A restarted observer begins a new sequence.
            first = seq
        last = seq
        if seq - first >= 2:
            print(f'course render boundary {stage}: observer {first} -> {seq}', flush=True)
            return
    raise RuntimeError(f'观察相机在切层边界 {stage} 未推进两帧（{first} → {last}）')


def portal_support_sdf(origin,arrival):
    """Temporary invisible pads just below each scene floor (the base plane is 10 cm lower)."""
    model=E.Element('model',name='portal_support')
    E.SubElement(model,'static').text='true'
    link=E.SubElement(model,'link',name='floor')
    points=[origin] if math.dist(origin[:2],arrival[:2])<.75 else [origin,arrival]
    for i,(x,y,_) in enumerate(points):
        coll=E.SubElement(link,'collision',name='pad_'+str(i))
        E.SubElement(coll,'pose').text=f'{x} {y} -.053 0 0 0'
        box=E.SubElement(E.SubElement(coll,'geometry'),'box')
        E.SubElement(box,'size').text='2 2 .10'
    sdf=E.Element('sdf',version='1.9')
    sdf.append(model)
    return E.tostring(sdf,encoding='unicode')


def transport_worker(connection, fixture_partition=None):
    """Gazebo's blocking Python request holds the GIL: isolate it from HTTP/leases."""
    from gz.transport13 import Node
    from gz.msgs10.empty_pb2 import Empty
    from gz.msgs10.scene_pb2 import Scene
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.pose_pb2 import Pose
    from gz.msgs10.physics_pb2 import Physics
    from gz.msgs10.entity_pb2 import Entity
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.entity_factory_v_pb2 import EntityFactory_V
    if fixture_partition is None:
        assert os.environ.get('GZ_PARTITION')=='g1_course_acceptance_216'
    else:
        assert (fixture_partition.startswith('g1_course_acceptance_test_')
                and os.environ.get('GZ_PARTITION') == fixture_partition
                and os.environ.get('ROS_DOMAIN_ID') != '216')
    node=Node()
    while True:
        try:operation,payload=connection.recv()
        except EOFError:break
        try:
            if operation=='entities':
                ok,reply=node.request('/world/classroom/scene/info',Empty(),Empty,Scene,10000)
                if not ok:raise RuntimeError('Gazebo scene is not responding')
                result=[m.name for m in reply.model]
            else:
                message={'create':EntityFactory,'create_multiple':EntityFactory_V,'remove':Entity,
                         'set_pose':Pose,'set_physics':Physics}[operation]()
                message.ParseFromString(payload)
                if operation=='set_physics':
                    # The nonblocking service only confirms queue insertion.
                    ok,reply=node.request('/world/classroom/set_physics/blocking',message,Physics,Boolean,2000)
                    if not ok or not reply.data:raise RuntimeError('Gazebo 未确认倍速设置')
                else:
                    ok,reply=node.request('/world/classroom/'+operation,message,type(message),Boolean,30000)
                    if not ok or not reply.data:raise RuntimeError('Gazebo '+operation+' failed')
                result=True
            connection.send((True,result))
        except Exception as exc:
            try:connection.send((False,str(exc)))
            except (EOFError,BrokenPipeError):break

def pedestrian_limit(state, linear, angular, pedestrians, cfg):
    """Limit a commanded arc using relative motion and the measured stopping envelope."""
    x,y = state['position'][:2]
    speed = max(0.,linear,float(state['linear_velocity'][0]))
    limit = cfg['max_linear']
    closest_time = threat = source = None
    horizon = min(3.8,max(2.,cfg['reaction_time']+speed/cfg['braking_deceleration']))
    for person in pedestrians:
        px,py = person['position']
        vx,vy = person['velocity']
        radius = person.get('radius',.28)
        rx,ry,heading = x,y,state['yaw']
        for index in range(1,math.ceil(horizon/.1)+1):
            future = index*.1
            heading += angular*.1
            rx += speed*math.cos(heading)*.1
            ry += speed*math.sin(heading)*.1
            if math.hypot(px+vx*future-rx,py+vy*future-ry) > radius+.48:
                continue
            # Leave space for a crossing NPC after the robot has braked.
            room = max(0.,speed*future-.22)
            cap = stopping_speed(room,cfg) if room>.08 else 0.
            if cap < limit:
                limit,threat,closest_time = cap,person['id'],round(future,2)
                source = person.get('source','npc_feedback')
            break
    return dict(limit=float(limit),pedestrian=threat,source=source,conflict_seconds=closest_time,
                action='yield' if limit<=0. else ('slow' if threat and limit<linear else 'clear'),
                reason='pedestrian_prediction' if threat else 'clear')

def scene_route(scenes,start,goal):
    queue=[(start,[])];seen={start}
    while queue:
        key,path=queue.pop(0)
        if key==goal:return path
        for portal in scenes[key]['portals']:
            nxt=portal['target_scene']
            if nxt not in seen:seen.add(nxt);queue.append((nxt,path+[(key,portal)]))
    raise ValueError('No scene portal route')

class District:
    def __init__(self,env):
        self.env=env;self.root=env.root;self.base=self.root/'runtime/district/scenes'
        self.config=json.loads((self.root/'config/district.json').read_text())
        if os.environ.get('G1_PHYSICS_PACER') == '1':
            limits = self.config['speed_limits']
            self.config['speed_limits'] = {scene: min(.5, limit) for scene, limit in limits.items()}
        self.scenes={s['scene_id']:s for s in json.loads((self.base/'catalog.json').read_text())['scenes']}
        self.oracles={key:SupermarketMapOracle(self.root,data_dir=self.base/key) for key in self.scenes}
        self.catalogs={key:LocationCatalog(value) for key,value in self.oracles.items()}
        self.active_file=self.root/'runtime/district/active_scene.json'
        saved=json.loads(self.active_file.read_text()) if env.controller and self.active_file.exists() else {}
        self.active=saved.get('scene_id',self.config.get('initial_scene','store_f1'));self.epoch=saved.get('epoch',0)+1;self.transition=False
        self.lock=threading.RLock();self.npc_rows={};self.npc_enabled=True
        self.mission={'status':'idle'};self.last_lease=0.;self.node=None
        self.simulation=SimulationSpeed(self.call, paced=os.environ.get('G1_PHYSICS_PACER') == '1')
        self.attach(self.active)
    def attach(self,key):
        self.env.oracle=self.oracles[key];self.env.locations=self.catalogs[key]
        if self.env.controller:
            c=self.env.controller;c.oracle=self.env.oracle
            c.max_linear=min(c.speed_config['max_linear'],self.config['speed_limits'][key])
            c.reported_pedestrians=self.pedestrians
            c.reset_obstacle_tracks()
            if hasattr(c,'rotation_footprints'):del c.rotation_footprints
        self.active=key
        if self.env.controller:self.active_file.write_text(json.dumps({'scene_id':key,'epoch':self.epoch}))
    def connect(self):
        import multiprocessing
        context=multiprocessing.get_context('spawn')
        self.transport_connection,child=context.Pipe()
        self.transport_process=context.Process(target=transport_worker,args=(child,),daemon=True)
        self.transport_process.start();child.close();self.transport_lock=threading.Lock()
        self._pending_speed_reply=False
        from gz.transport13 import Node
        from gz.msgs10.stringmsg_pb2 import StringMsg
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.world_stats_pb2 import WorldStatistics
        self.node=Node();self.node.subscribe(StringMsg,'/district/npc_state',self.on_npc)
        self.node.subscribe(WorldStatistics,'/world/classroom/stats',self.simulation.on_stats)
        self.env.controller.simulation_speed=self.simulation
        self.npc_pub=self.node.advertise('/district/npcs_enabled',Boolean)
        def initialize():
            try:
                self.env.controller.wait_ready(timeout=180,need_image=False,need_scan=True)
                self.spawn_npcs()
            except Exception as exc:self.mission={'status':'error','error':'NPC initialization: '+str(exc)}
        threading.Thread(target=initialize,daemon=True).start()
        threading.Thread(target=self.watchdog,daemon=True).start()
    def on_npc(self,msg):
        try:
            row=json.loads(msg.data)
            with self.lock:self.npc_rows[row['id']]=(time.monotonic(),row)
        except (ValueError,KeyError):pass
    def pedestrians(self):
        with self.lock:return [dict(row) for stamp,row in self.npc_rows.values() if row['scene_id']==self.active and row['enabled'] and time.monotonic()-stamp<5]
    def state(self):
        scene=self.scenes[self.active];portals=[]
        try:p=self.env.controller.pose()['position']
        except Exception:p=None
        for item in scene['portals']:
            d=math.dist(p[:2],item['position']) if p else None
            portals.append({**item,'distance_m':round(d,2) if d is not None else None,'available':not self.transition and d is not None and d<=item['radius']})
        return dict(scene_id=self.active,scene_name=scene['scene_name'],epoch=self.epoch,transitioning=self.transition,
                    camera=scene['camera'],portals=portals,npcs=self.pedestrians(),npcs_enabled=self.npc_enabled,
                    mission=self.public_mission(),speed_limit=self.config['speed_limits'][self.active],
                    scenes=[{'scene_id':key,'name':value['scene_name']} for key,value in self.scenes.items()])
    def public_mission(self):
        # Keep dense trajectories in server artifacts, not repeated model/context or UI polling.
        with self.lock:result={**self.mission}
        result['legs']=[{k:leg[k] for k in ('status','location','distance_to_goal_m','navigation_seconds','map_version') if k in leg}
                        | {'execution':{k:v for k,v in leg.get('execution',{}).items() if k not in ('path','waypoints')}}
                        for leg in result.get('legs',[])]
        return result
    def search(self,query='',limit=None):
        needle=norm(query);found=[]
        for key,catalog in self.catalogs.items():
            rows=catalog.search(query,limit=50)['locations'] if needle else catalog.named()
            for row in rows:
                full={**row,'local_id':row['location_id'],'location_id':key+':'+row['location_id'],'scene_id':key,'scene_name':self.scenes[key]['scene_name']}
                exact=needle in [norm(row['name']),norm(row['location_id']),*[norm(a) for a in row.get('aliases',[])]]
                found.append((0 if exact else 1,0 if key==self.active else 1,full))
        found.sort(key=lambda item:item[:2])
        if limit is None and needle:limit=30
        return {'locations':[x[2] for x in found[:limit]],'active_scene':self.active}
    def resolve(self,query):
        import re
        query=re.sub(r'^(请)?(带我|导航)?(前往|去|到)','',query.strip())
        selected=None
        # Models commonly include the building name as well as the floor.
        # Keep the floor constraint: a wrong floor must never silently match.
        # The supermarket entrance and its aliases belong to the street.
        entrance = self.catalogs['outdoor'].get('market_entrance')
        outdoor_name = norm(query) in {norm(v) for v in [entrance['name'], *entrance.get('aliases', [])]}
        indoor=not outdoor_name and bool(re.match(r'^(邻里超市|超市)',query))
        if indoor:query=re.sub(r'^(邻里超市|超市)[的\s·]*','',query)
        for prefixes,key in [(('二楼','二层','2楼','2层','2F'),'store_f2'),(('一楼','一层','1楼','1层','1F'),'store_f1'),(('室外','街区'),'outdoor')]:
            prefix=next((value for value in prefixes if query.startswith(value) and len(query)>len(value)),None)
            if prefix:selected=key;query=query[len(prefix):].lstrip('的 ·');break
        if ':' in query and query.split(':',1)[0] in self.scenes:
            scene,local=query.split(':',1);row=self.catalogs[scene].get(local)
            return {**row,'local_id':local,'scene_id':scene}
        found=self.search(query,50)['locations'];needle=norm(query)
        if indoor:found=[r for r in found if r['scene_id'].startswith('store_')]
        if selected:found=[r for r in found if r['scene_id']==selected]
        exact=[r for r in found if needle in [norm(r['local_id']),norm(r['name']),*[norm(a) for a in r.get('aliases',[])]]]
        choices=exact or found
        if len(choices)!=1:return {'status':'needs_clarification','query':query,'candidates':choices[:12]}
        return choices[0]
    def transport(self,operation,payload=None):
        # A scene operation may take tens of seconds. Never queue a speed
        # change behind it, or the change could take effect after the UI timeout.
        speed=operation=='set_physics'
        if not self.transport_lock.acquire(blocking=not speed):
            raise BlockingIOError('场景正在更新，请稍后再切换倍速')
        try:
            if not self.transport_process.is_alive():raise RuntimeError('Gazebo transport worker exited')
            # Discard any reply that arrived after the speed request timed out.
            # It must never be mistaken for an acknowledgement of a scene change.
            if getattr(self,'_pending_speed_reply',False):
                if not self.transport_connection.poll(0):
                    raise RuntimeError('等待 Gazebo 恢复响应')
                self.transport_connection.recv()
                self._pending_speed_reply=False
            self.transport_connection.send((operation,payload))
            if not self.transport_connection.poll(4 if speed else 40):
                if speed:
                    self._pending_speed_reply=True
                    raise TimeoutError('Gazebo 倍速设置确认超时')
                self.transport_process.terminate()
                raise RuntimeError('Gazebo transport worker timed out')
            ok,result=self.transport_connection.recv()
            if not ok:raise RuntimeError(result)
            return result
        finally:
            self.transport_lock.release()
    def call(self,service,request):
        return self.transport(service,request.SerializeToString())
    def entities(self):
        return set(self.transport('entities'))
    def wait_entities(self, names, present):
        names = set(names)
        if not names:
            return
        deadline = time.monotonic()+90
        missing = names
        while time.monotonic()<deadline:
            try:
                live = self.entities()
                missing = names-live if present else names & live
                if not missing:
                    return
            except RuntimeError:
                pass  # Scene snapshots can time out while the renderer creates meshes.
            time.sleep(.2)
        raise RuntimeError('场景实体状态未确认 '+', '.join(sorted(missing)))

    def wait_entity(self, name, present):
        self.wait_entities([name], present)

    def remove_models(self, names):
        from gz.msgs10.entity_pb2 import Entity
        names = sorted(set(names))
        for name in names:
            try:
                self.call('remove', Entity(name=name,type=Entity.MODEL))
            except RuntimeError:
                # A submitted removal can succeed after its service deadline.
                self.wait_entity(name, False)
        self.wait_entities(names, False)

    def remove(self, name):
        self.remove_models([name])

    def create_models(self, models):
        from gz.msgs10.entity_factory_pb2 import EntityFactory
        from gz.msgs10.entity_factory_v_pb2 import EntityFactory_V
        if not models:
            return
        names = [E.fromstring(sdf).find('model').attrib['name'] for sdf in models]
        requests = [EntityFactory(sdf=sdf,allow_renaming=False) for sdf in models]
        try:
            if len(requests) == 1:
                self.call('create', requests[0])
            else:
                self.call('create_multiple', EntityFactory_V(data=requests))
        except RuntimeError:
            pass  # Observe the actual models, including partially accepted batches.
        self.wait_entities(names, True)

    def create(self, sdf):
        self.create_models([sdf])

    def spawn_npcs(self):
        existing = self.entities()
        specs = self.scenes[self.active]['npcs']
        if self.active == 'outdoor':
            specs = specs + vehicle_routes()
        self.create_models([npc_sdf({**spec,'scene_id':self.active,'enabled':self.npc_enabled})
                            for spec in specs if 'npc_'+spec['id'] not in existing])
        self.set_npcs(self.npc_enabled)
    def set_npcs(self,enabled):
        from gz.msgs10.boolean_pb2 import Boolean
        self.npc_enabled=bool(enabled);self.npc_pub.publish(Boolean(data=self.npc_enabled))
        return {'enabled':self.npc_enabled}
    def transition_to(self,portal, *, cargo=False):
        c=self.env.controller;state=c.control_pose();distance=math.dist(state['position'][:2],portal['position'])
        if distance>portal['radius']:raise ValueError('请先走到门或电梯旁再交互')
        c.stop();deadline=time.monotonic()+12
        while time.monotonic()<deadline:
            if math.hypot(*c.pose()['linear_velocity'][:2])<.08:break
            time.sleep(.1)
        else:raise RuntimeError('Robot has not stopped; scene transition rejected')
        state=c.control_pose()
        if math.dist(state['position'][:2],portal['position'])>portal['radius']:
            raise RuntimeError('停车后已离开门或电梯交互范围')
        target=portal['target_scene'];old=self.active;previous=[*state['position'][:2],state['yaw']]
        course = getattr(self.env, 'course', None)
        if cargo and (course is None or (old,portal['portal_id'],target)!=('store_f1','exit_market','outdoor')
                      or course.task.get('mode')!='delivery' or course.task.get('stage')!='crossing_exit'):
            raise RuntimeError('持货通道只接受已模拟结账的出店配送')
        if course is not None:
            arm = course.arm_state()
            if (not arm.get('available') or arm.get('held') is not cargo or arm.get('status')=='running'
                    or (cargo and arm.get('product_id') != course.task.get('product'))):
                raise RuntimeError('换景前双臂持物或动作状态与任务不符')
        self.cargo_transfer = cargo
        self.transition=True;self.update(stage='switching_scene',detail=portal['name'])
        try:
            hold=self.portal_request('hold',old,previous)
            previous=[*hold['position'][:2],hold['yaw']]
            try:
                receipt=self.load_scene(target,portal['arrival'],previous)
                if cargo: course.inventory.update_locations({course.task['product']:(target,None)})
            except Exception as failure:
                try:self.load_scene(old,previous,portal['arrival'])
                except Exception as recovery:
                    c.stop()
                    self.update(stage='scene_fault',detail='换层恢复失败，机器人物理移动已锁定')
                    raise RuntimeError(f'Scene switch failed ({failure}); recovery failed ({recovery})') from failure
                raise RuntimeError('切换失败，已恢复原场景：'+str(failure)) from failure
        finally:
            self.transition=False
            self.cargo_transfer=False
        if c.navigation_cancel.is_set():raise RuntimeError('navigation cancelled by user')
        result=self.state()
        if cargo:
            result["cargo_transfer"]={"hold":hold,"move":receipt.pop("move"),"release":receipt}
        return result

    def portal_request(self,phase,scene,arrival):
        """The physics plugin acknowledges the supported G1 and cargo at each portal phase."""
        folder=self.root/'runtime/locomotion/logs'
        token=uuid.uuid4().hex
        tmp=folder/('portal-'+token+'.tmp')
        tmp.write_text(json.dumps(dict(token=token,phase=phase,scene=scene,arrival=list(arrival),cargo=getattr(self,'cargo_transfer',False))))
        tmp.replace(folder/'portal_request.json')
        deadline=time.monotonic()+90.
        while time.monotonic()<deadline:
            try:answer=json.loads((folder/'portal_ack.json').read_text())
            except FileNotFoundError:answer={}
            if answer.get('token')==token and answer.get('phase')==phase:
                self.env.controller._progress('portal_physics',scene=scene,**answer)
                if not answer.get('ok'):
                    raise RuntimeError(answer.get('reason','物理控制器拒绝换层'))
                return answer
            time.sleep(.08)
        raise RuntimeError('等待换层步态实际确认超时 '+phase)

    def load_scene(self,target,arrival,origin):
        c=self.env.controller
        course = getattr(self.env, 'course', None)
        entities=self.entities()
        if 'g1' not in entities:
            raise RuntimeError('缺少原有物理 G1，无法换层')
        if 'portal_support' not in entities:
            self.create(portal_support_sdf(origin,arrival))
        if course is not None:
            course.before_scene_unload(self)
        self.remove_models(name for name in self.entities() if name.startswith('npc_'))
        if 'scene_environment' in self.entities():
            self.remove('scene_environment')
        wait_for_render_frames('environment_removed')
        move_receipt=self.portal_request('move',target,arrival)
        self.create(render_scene(self.base/target/'environment.sdf').read_text())
        wait_for_render_frames('environment_created')
        self.attach(target)
        with self.lock:self.npc_rows.clear()
        if course is not None:
            course.after_scene_load(self,target)
        self.remove('portal_support')
        with c.lock:
            c.odom=None;c.scan=None;c.rear_scan=None;c.image=None;c.depth=None;c.points=None;c.front_clearance=None
        c.wait_ready(timeout=120,need_image=True,need_scan=True)
        self.spawn_npcs()
        self.epoch+=1
        self.active_file.write_text(json.dumps({'scene_id':target,'epoch':self.epoch}))
        self.env.path=[];self.env.active=None
        release=self.portal_request('release',target,arrival)
        if getattr(self,'cargo_transfer',False):
            release['move']=move_receipt
        return release
    def update(self,**values):
        with self.lock:self.mission.update(values)
    def walk_to(self, target, interact, update, legs):
        for _,portal in scene_route(self.scenes,self.active,target['scene_id']):
            update(stage='walking_to_portal',detail=portal['name'])
            leg=self.env.navigate_to_location(portal['portal_id']);legs.append(leg)
            if leg['status']!='success':raise RuntimeError('Portal approach failed')
            self.transition_to(portal);update(legs=legs)
        update(stage='walking_to_destination',detail=target['name'])
        leg=self.env.navigate_to_location(target['local_id']);legs.append(leg)
        if leg['status']!='success':raise RuntimeError('Destination approach failed')
        if interact:
            portal=next((p for p in self.scenes[self.active]['portals'] if p['portal_id']==target['local_id']),None)
            if not portal:raise ValueError('This location is not an interactive portal')
            self.transition_to(portal)

    def start(self,query,interact=False,request_id=None):
        if not isinstance(query,str) or not query.strip() or len(query)>200:raise ValueError('destination must contain 1–200 characters')
        target=self.resolve(query.strip())
        if target.get('status')=='needs_clarification':return target
        if interact and not any(p['portal_id']==target['local_id'] for p in self.scenes[target['scene_id']]['portals']):
            raise ValueError('只有门和电梯支持交互切换')
        with self.lock:
            if request_id and self.mission.get('request_id')==request_id:return dict(self.mission)
            if not self.env.ui_motion_lock.acquire(False):raise RuntimeError('another motion is active')
            self.env.controller.navigation_cancel.clear()
            self.mission={'id':uuid.uuid4().hex,'request_id':request_id,'status':'running','stage':'planning','destination':target,'legs':[],'started_at':time.time()}
            self.last_lease=time.monotonic();snapshot=dict(self.mission)
        def work():
            try:
                legs=[]
                self.walk_to(target, interact, self.update, legs)
                self.update(status='success',stage='arrived',legs=legs,scene_id=self.active,robot_state=self.env.controller.pose(),finished_at=time.time())
            except Exception as exc:
                try:final_pose=self.env.controller.pose()
                except Exception:final_pose=None
                error=self.mission.get('error') if self.mission.get('stage')=='lease_expired' else str(exc)
                self.update(status='cancelled' if self.env.controller.navigation_cancel.is_set() else 'failed',
                            error=error,legs=legs,scene_id=self.active,robot_state=final_pose,finished_at=time.time())
            finally:
                try:
                    self.env.controller.stop()
                    out=self.root/'runtime/district/missions';out.mkdir(exist_ok=True)
                    (out/(snapshot['id']+'.json')).write_text(json.dumps(self.mission,ensure_ascii=False,indent=2)+'\n')
                finally:
                    self.env.ui_motion_lock.release()
        threading.Thread(target=work,daemon=True).start();return snapshot
    def poll(self,mission_id):
        with self.lock:
            if mission_id!=self.mission.get('id'):raise ValueError('mission no longer current')
            self.last_lease=time.monotonic()
            return self.public_mission()
    def watchdog(self):
        while True:
            time.sleep(1)
            if self.mission.get('status')=='running' and time.monotonic()-self.last_lease>15:
                self.env.controller.navigation_cancel.set();self.env.controller.stop()
                self.update(stage='lease_expired',error='Client heartbeat expired; stopping')
