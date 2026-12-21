"""Gazebo physics-step locomotion: only joint forces drive the free base."""
from pathlib import Path
import json,math,os,time,threading
import numpy as np
from gz.sim8 import Model,Joint,Link
from gz.transport13 import Node
from gz.msgs10.twist_pb2 import Twist
from gz.msgs10.odometry_pb2 import Odometry
from gz.msgs10.contacts_pb2 import Contacts
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.msgs10.laserscan_pb2 import LaserScan
from course_arm_system import CourseArmSystem
from portal_relocation import PortalRelocation
from locked_base import LockedBase
from codex_g1.motion_model import LEG_JOINTS
from codex_g1.residential import HOUSE_IDS, receiving_site
from codex_g1.adaptive_speed import load_config,CommandSlew,scan_points,corridor_limit
from codex_g1.station_reverse import FLOOR,MAX_SPEED,REAR_SCAN_OFFSET,station_at,reverse_guard,scan_valid
from codex_g1.locomotion_policy import LocomotionPolicy,VelocityTracker,rotation_matrix

ROOT=Path(__file__).resolve().parents[1]
RUNTIME=Path(os.environ.get('G1_RUNTIME_DIR',str(ROOT/'runtime'))).resolve()
if not RUNTIME.is_relative_to(ROOT/'runtime'):raise RuntimeError('Runtime must remain in B')
def is_sole_ground_contact(link_name,contact):
    if link_name not in ('left_ankle_roll_link','right_ankle_roll_link'):
        return False
    names=(contact.collision1.name,contact.collision2.name)
    return any(set(name.split('::')) & {'floor','ground_plane'} for name in names)

GRASP_LINKS = frozenset({'left_wrist_yaw_link', 'right_wrist_yaw_link',
                         'left_wrist_pitch_link', 'right_wrist_pitch_link'})


def clamped_between_palms(arms):
    held, center, palms = arms.held, arms.center, arms.wrist_positions
    if not held or center is None or palms is None:
        return False
    left, right = palms
    span = left-right
    sq = float(span @ span)
    if sq < .04**2:
        return False
    between = float((center-right) @ span)/sq
    extra = getattr(arms,'stock',{}).get('grip_extra',0.)
    return (0. < between < 1. and np.linalg.norm(center-(left+right)/2) <= .06
            and max(np.linalg.norm(center-left), np.linalg.norm(center-right)) <= .11+extra)


def is_held_palm_contact(link_name, contact, clamped, product_id='course_milk'):
    # On this model the pitch housing overlaps the yaw housing; the hand itself
    # is visual. Only these four distal collision shapes can be grasp contacts.
    if not clamped or link_name not in GRASP_LINKS:
        return False
    names=[tuple(v.name.split('::'))[-3:] for v in (contact.collision1,contact.collision2)]
    product=(product_id,'body','graspable_body_collision')
    wrist=('g1',link_name,link_name+'_collision_1')
    return product in names and wrist in names


class LocomotionSystem:
    def configure(self,entity,sdf,ecm,event_mgr):
        if os.environ.get('GZ_PARTITION')!='g1_course_acceptance_216' and not (sdf.get_bool('test_profile') and os.environ.get('GZ_PARTITION','').startswith('g1_course_acceptance_test_')):
            raise RuntimeError('Physical locomotion is restricted to B')
        self.model=Model(entity)
        self.motion_mode = sdf.get_string('motion_mode') if sdf.has_element('motion_mode') else 'articulated'
        self.locked_base = LockedBase(self.model,ecm) if self.motion_mode == 'locked' else None
        self.policy=LocomotionPolicy(inference=self.locked_base is None)
        self.speed_config=load_config()
        if sdf.has_element('scene_speed'):
            self.speed_config['max_linear']=min(self.speed_config['max_linear'],sdf.get_double('scene_speed'))
        elif not sdf.get_bool('test_profile') and (ROOT/'config/district.json').exists():
            district=json.loads((ROOT/'config/district.json').read_text())
            if district.get('enabled'):
                self.speed_config['max_linear']=min(self.speed_config['max_linear'],district['speed_limits'][district['initial_scene']])
        if sdf.get_bool('test_profile'):
            self.speed_config['max_linear']=min(1.0,float(os.environ.get('G1_SPEED_TEST_MAX',self.speed_config['max_linear'])))
        if sdf.has_element('physics_step'):
            self.speed_config['max_linear']=min(.5,self.speed_config['max_linear'])
        self.tracker=VelocityTracker(max_linear=self.speed_config['max_linear'])
        self.slew=CommandSlew(self.speed_config)
        self.scan_info=None
        self.rear_scan_info=None
        self.course_floor=sdf.get_string('course_floor') if sdf.has_element('course_floor') else ''
        self.reverse_request=None
        self.reverse_origin=None
        self.reverse_grid=None
        self.reverse_npcs={}
        self.reverse_active=False
        self.shelf_stop_until=-1.
        self.shelf_stance_rebased=False
        live_commands = sdf.has_element('test_live_commands') and sdf.get_bool('test_live_commands')
        if self.course_floor==FLOOR and (not sdf.get_bool('test_profile') or live_commands):
            from codex_g1.map_oracle import SupermarketMapOracle
            self.reverse_grid=SupermarketMapOracle(ROOT,data_dir=ROOT/'runtime/district/scenes'/FLOOR).grid
        self.speed_status={}
        self.loaded_delivery_brake=False
        self.transfer_scope_at=None
        self.approach_scope_at=None
        self.loaded_approach=False
        self.checkout_error=None
        self.checkout_speed_limit=None
        self.transfer_braking=False
        self.policy_command=np.zeros(3)
        self.base=Link(self.model.link_by_name(ecm,'pelvis'))
        self.base.enable_velocity_checks(ecm,True)
        self.feet=[Link(self.model.link_by_name(ecm,s+'_ankle_roll_link')) for s in ['left','right']]
        self.joints=[]
        for name,default in zip(self.policy.names,self.policy.default):
            joint=Joint(self.model.joint_by_name(ecm,name))
            if self.locked_base and name in LEG_JOINTS:
                # SDF fixed joints have no generalized coordinate or actuator.
                if not joint.valid(ecm) or joint.type(ecm).name != 'FIXED':
                    raise RuntimeError('Missing physical leg lock '+name)
                self.joints.append(None)
                continue
            if not joint.valid(ecm):raise RuntimeError('Missing joint '+name)
            joint.enable_position_check(ecm,True)
            joint.enable_velocity_check(ecm,True)
            joint.reset_position(ecm,[float(default)])  # Initial spawn only.
            self.joints.append(joint)
        self.arms=CourseArmSystem(self.model,ecm,self.policy,RUNTIME,balance_gait=not self.locked_base)
        self.arms.course_floor=self.course_floor
        if sdf.has_element('physics_step'):
            self.arms.pregrasp_duration=2.25
            self.arms.balance_reach=True
            for chain in self.arms.chains:
                chain.elbow_offset = .23
        self.ankle_compensation=0.
        self.waist_compensation=0.
        self.waist_stamp=None
        self.waist_index=self.policy.names.index('waist_pitch_joint')
        self.portal=PortalRelocation(RUNTIME,ROOT)
        from robot_recovery import RobotRecovery
        self.recovery=RobotRecovery(RUNTIME,ROOT)
        self.friction = (np.fromstring(sdf.get_string('joint_friction'),sep=' ')
                         if sdf.has_element('joint_friction') else None)
        self.pacer = None
        self.implicit=sdf.get_bool('implicit_damping')
        if self.implicit:
            # Only apply the share of derivative gain not already in DART.
            self.policy.kd[[5,11,*range(15,29)]]=0.
            if sdf.has_element('implicit_fraction'):
                from codex_g1.simulation_speed import PhysicsPacer
                self.pacer = PhysicsPacer()
                self.policy.kd *= 1. - sdf.get_double('implicit_fraction')
        # A private physics fixture can drive the production command watchdog
        # and real lidar using its own transport partition.
        self.test=sdf.get_bool('test_profile') and not live_commands
        self.test_sequence=json.loads(os.environ.get('G1_LOCOMOTION_TEST_SEQUENCE','[[5,0,0,0],[15,0.3,0,0],[22,0,0,0.2],[30,0,0,0]]')) if self.test else []
        self.node=Node()
        self.emergency=False
        self.link_contacts={}
        self.obstacle_contacts=[]
        self.support_contacts=0
        self.grasp_contacts=0
        self.grasp_pairs=[]
        self.contacts_pub=self.node.advertise('/model/g1/contacts',Contacts)
        self.fault_pub=self.node.advertise('/g1/walking/fault',Boolean)
        self.node.subscribe(Boolean,'/g1/walking/emergency_stop',self.on_emergency)
        for entity in self.model.links(ecm):
            link=Link(entity);name=link.name(ecm)
            self.node.subscribe(Contacts,'/g1/walking/contacts/'+name,
                lambda msg,key=name:self.on_contacts(key,msg))
        self.command=np.zeros(3);self.command_at=0.
        self.node.subscribe(Twist,'/g1/walking/cmd_vel',self.on_command)
        self.node.subscribe(LaserScan,'/model/g1/nav_scan',self.on_scan)
        self.node.subscribe(LaserScan,'/model/g1/rear_scan',self.on_rear_scan)
        self.node.subscribe(Twist,'/g1/walking/station_reverse',self.on_reverse_request)
        self.node.subscribe(Boolean,'/g1/walking/loaded_delivery_brake',self.on_delivery_brake)
        self.node.subscribe(Boolean,'/g1/walking/loaded_transfer',self.on_transfer_scope)
        self.node.subscribe(Boolean,'/g1/walking/loaded_approach',self.on_approach_scope)
        self.node.subscribe(StringMsg,'/district/npc_state',self.on_npc)
        self.odom=self.node.advertise('/model/g1/odometry',Odometry)
        self.next_policy=0.;self.next_log=0.;self.next_odom=0.
        self.fault=None
        (RUNTIME/'locomotion/logs').mkdir(parents=True,exist_ok=True)
        self.log_path=RUNTIME/'locomotion/logs/gazebo.jsonl'
        self.log=self.log_path.open('w',buffering=1)
        print('G1 motion mode:',self.motion_mode,'implicit damping:',self.implicit,flush=True)

    def on_emergency(self,msg):
        self.emergency=bool(msg.data)

    def on_contacts(self,name,msg):
        received=time.monotonic()
        # A cached sensor sample keeps the payload classification it had on receipt.
        clamped=name in GRASP_LINKS and clamped_between_palms(self.arms)
        support=0
        grasp=[]
        obstacles=Contacts()
        for contact in msg.contact:
            if is_sole_ground_contact(name,contact):
                support+=1
            elif is_held_palm_contact(name,contact,clamped,self.arms.product_id):
                grasp.append((contact.collision1.name,contact.collision2.name))
            else:
                obstacles.contact.append(contact)
        self.link_contacts[name]=(received,support,tuple(grasp),obstacles)

    def recent_contacts(self):
        merged=Contacts()
        self.support_contacts=0
        self.grasp_pairs=[]
        now=time.monotonic()
        for stamp,support,grasp,obstacles in list(self.link_contacts.values()):
            if now-stamp<1.:
                self.support_contacts+=support
                self.grasp_pairs.extend(grasp)
                merged.contact.extend(obstacles.contact)
        self.grasp_contacts=len(self.grasp_pairs)
        self.obstacle_contacts=[(c.collision1.name,c.collision2.name) for c in merged.contact]
        return merged

    def on_command(self,msg):
        if self.portal.locked:
            return
        self.reverse_request=None
        self.command=np.array([msg.linear.x,msg.linear.y,msg.angular.z])
        self.command_at=time.monotonic()

    def on_scan(self,msg):
        points=scan_points(msg.ranges,msg.angle_min,msg.angle_step,msg.range_min,msg.range_max,self.speed_config['scan_origin_x'])
        stamp=msg.header.stamp.sec+msg.header.stamp.nsec/1e9
        self.scan_info=(points,stamp,time.monotonic())

    def on_rear_scan(self,msg):
        points=scan_points(msg.ranges,msg.angle_min,msg.angle_step,msg.range_min,msg.range_max,REAR_SCAN_OFFSET)
        self.rear_scan_info=(points,msg.header.stamp.sec+msg.header.stamp.nsec/1e9,time.monotonic())

    def on_npc(self,msg):
        try:
            row=json.loads(msg.data)
            if row['scene_id']==FLOOR:
                self.reverse_npcs[row['id']]=(time.monotonic(),row)
        except (ValueError,KeyError):
            pass

    def on_delivery_brake(self, msg):
        self.loaded_delivery_brake = bool(msg.data)

    def on_transfer_scope(self, msg):
        self.transfer_scope_at = time.monotonic() if msg.data else None

    def on_approach_scope(self, msg):
        self.approach_scope_at = time.monotonic() if msg.data else None

    def loaded_control_scope(self,stamp, *, turning=False):
        now = time.monotonic()
        if (stamp is None or now-stamp > self.speed_config['command_max_wall_age'] or not self.arms.held
                or self.arms.phase != 'carry' or self.loaded_delivery_brake or self.reverse_active
                or self.emergency or self.obstacle_contacts or self.arms.posture_fault):
            return False
        if self.course_floor == FLOOR:
            return True
        if self.course_floor != 'outdoor' or self.locked_base or self.arms.center is None:
            return False
        if not all(scan_valid(scan,self.next_policy,now,self.speed_config) for scan in (self.scan_info,self.rear_scan_info)):
            return False
        # A scoped, stationary departure turn can use the same bounded
        # stance feedback as an indoor pivot. Never enable docking
        # centering or issue a new velocity on account of this flag.
        if turning:
            return True
        # Forward approach feedback remains confined to receiving shelves.
        return any(math.dist(self.arms.center[:2],receiving_site("outdoor:"+house,self.arms.product_id)[1][:2]) < 1.6
                   for house in HOUSE_IDS)

    def empty_pickup_pivot(self, position, requested, command, stamp):
        """Limit stance feedback only for an observed in-place turn at the selected shelf."""
        if (self.test or self.course_floor != FLOOR or self.arms.held or self.arms.phase != 'idle'
                or self.arms.posture_fault or self.reverse_active or self.emergency or self.obstacle_contacts
                or np.linalg.norm(requested[:2]) >= .01 or np.linalg.norm(command[:2]) >= .01
                or abs(requested[2]) < .005 or abs(command[2]) < .005):
            return False
        x, y, _ = self.arms.stock['pick_dock']
        if math.hypot(position[0]-x, position[1]-(y-.85)) > .32:
            return False
        now = time.monotonic()
        return (0. <= now-self.command_at <= self.speed_config['command_max_wall_age']
                and all(scan_valid(scan,stamp,now,self.speed_config)
                        for scan in (self.scan_info,self.rear_scan_info)))

    def checkout_staging_step(self, position, heading_x, speed):
        """Slow, loaded east/west steps before the checkout turn."""
        if (self.course_floor != FLOOR or not .01 <= speed <= .18 or abs(heading_x) < .90
                or not self.loaded_control_scope(self.transfer_scope_at)):
            return False
        x, y, _ = self.arms.stock['drop_dock']
        return abs(x-position[0]) <= .85 and .67 <= y-position[1] <= 1.25

    def empty_pickup_approach(self, position, yaw):
        stamp = self.approach_scope_at
        if (stamp is None or time.monotonic()-stamp > self.speed_config['command_max_wall_age']
                or self.course_floor != FLOOR or self.arms.held or self.arms.phase != 'idle'
                or self.emergency or self.reverse_active or self.obstacle_contacts or self.arms.posture_fault):
            return False
        x, y, heading = self.arms.stock['pick_dock']
        return (abs(x-position[0]) <= .19 and -.08 <= y-position[1] <= 1.45
                and abs(np.arctan2(np.sin(yaw-heading),np.cos(yaw-heading))) <= .5)

    def settle_shelf_departure(self,t,requested,command,p,rot,velocity,omega,feet):
        """Re-anchor an actively loaded shelf departure only in true double support."""
        if t>self.shelf_stop_until or not self.loaded_control_scope(self.transfer_scope_at) or self.course_floor!=FLOOR:
            return
        if np.linalg.norm(requested)>=.01 or np.linalg.norm(command)>=.01:
            self.shelf_stop_until=-1.
            return
        if (self.support_contacts<2 or rot[2,2]<.987 or np.linalg.norm(velocity[:2])>.18
                or abs(omega)>.35 or not all(foot is not None and .014<foot.pos().z()<.055 for foot in feet)):
            return
        middle=np.mean([[f.pos().x(),f.pos().y()] for f in feet],axis=0)
        delta=p[:2]-middle
        heading=rot[:2,0]
        if abs(delta@heading)>.06 or np.linalg.norm(delta)>.09:
            return
        # The first zero was received during a backward-moving step. Restoring
        # that old pelvis location can drive the load past the now-planted feet.
        # Use this measured quiet support and release its old velocity integral.
        self.tracker.anchor=p[:2].copy()
        self.tracker.linear_integral.fill(0.)
        self.tracker.line_anchor=None
        self.shelf_stance_rebased=True

    def guard_center_step(self,command,sim,velocity,omega,empty):
        """Reserve the lateral footstep envelope on both live scans."""
        now = time.monotonic()
        front, rear = self.scan_info, self.rear_scan_info
        guard = dict(hard_stop=True, reason='pickup_scan_expired' if empty else 'checkout_scan_expired', limit=0.)
        if all(scan_valid(scan,sim,now,self.speed_config) for scan in (front,rear)):
            points = np.concatenate((front[0],-rear[0]))
            cfg = dict(self.speed_config, half_width=self.speed_config['half_width']+(.12 if empty else .09))
            guard = corridor_limit(points,float(command[0]),float(command[2]),cfg,float(np.linalg.norm(velocity[:2])),float(omega))
        if guard['hard_stop']:
            self.speed_status = guard
            return self.slew.update([0.,0.,0.],self.policy.dt,emergency=True),guard
        if not empty:
            # The wider two-lidar envelope can demand an earlier slowdown
            # than the ordinary forward guard. Keep the command and its slew
            # memory below that limit on this tick, including after a turn.
            limit = guard['limit']
            command[0] = min(command[0],limit)
            self.slew.value[0] = min(self.slew.value[0],limit)
            if limit < self.speed_status.get('limit',float('inf')):
                self.speed_status = guard
        return command,guard

    def update_transfer_braking(self,ecm,requested,command,p,rot,velocity):
        # Street replanning can keep the commanded speed at zero for a full
        # step. A loaded pelvis still moving beyond the feet must not be
        # pulled back to the old anchor by a growing position integral.
        # Only adjust stance feedback at zero translation. Never reissue a
        # velocity, renew a stale command, or override the lidar guard.
        street = self.course_floor == 'outdoor'
        stamp = self.transfer_scope_at
        indoor = (self.course_floor == FLOOR and stamp is not None
                  and time.monotonic()-stamp <= self.speed_config['command_max_wall_age'])
        # A sidewalk dogleg can brake translation while retaining yaw.
        # Indoors the transfer controller has a separate scoped pivot guard.
        axes = 2 if street else 3
        if (not (indoor or street) or self.loaded_delivery_brake or self.emergency
                or self.obstacle_contacts or not self.arms.held or self.arms.phase != 'carry'
                or np.linalg.norm(requested[:axes])>=.01 or np.linalg.norm(command[:axes])>=.01):
            self.transfer_braking = False
        elif (not self.transfer_braking and self.policy_command[0]<-.05
              and rot[2,2]<(.994 if street else .989)):
            heading = rot[:2,0]
            heading = heading/max(np.linalg.norm(heading),1.e-9)
            feet = [foot.world_pose(ecm) for foot in self.feet]
            if all(foot is not None for foot in feet):
                center = np.mean([[foot.pos().x(),foot.pos().y()] for foot in feet],axis=0)
                self.transfer_braking = bool((p[:2]-center)@heading>.045 and velocity[:2]@heading>.025)
        return self.transfer_braking

    def on_reverse_request(self,msg):
        if self.portal.locked:
            return
        # A malformed dedicated request cancels motion. It cannot widen the ordinary channel.
        twist=(msg.linear.x,msg.linear.y,msg.linear.z,msg.angular.x,msg.angular.y,msg.angular.z)
        now=time.monotonic()
        self.command=np.zeros(3)
        self.command_at=now
        self.reverse_request=((-twist[0],now) if -MAX_SPEED<=twist[0]<0 and all(v==0 for v in twist[1:]) else None)

    def guarded_reverse(self,speed,t,velocity,xy,yaw):
        now=time.monotonic()
        if self.reverse_origin is None:
            station=station_at(self.course_floor,xy,yaw)
            if station is not None:
                self.reverse_origin=(station,tuple(xy),yaw)
        origin=self.reverse_origin
        if origin is None:
            guard=dict(limit=0.,reason='station_reverse_scope',hard_stop=True)
        else:
            pedestrians=[row for stamp,row in list(self.reverse_npcs.values()) if now-stamp<5 and row['enabled']]
            guard=reverse_guard(self.course_floor,*origin,xy,yaw,speed,float(velocity[0]),
                                self.scan_info,self.rear_scan_info,t,now,self.speed_config,self.reverse_grid,pedestrians)
        self.speed_status=guard
        self.reverse_active=not guard['hard_stop']
        if (self.reverse_active and guard['travel_m']>=.35 and not self.locked_base and self.course_floor==FLOOR
                and self.arms.held and self.arms.phase=='carry' and self.transfer_scope_at is not None
                and now-self.transfer_scope_at <= self.speed_config['command_max_wall_age']
                and tuple(origin[0])==tuple(self.arms.stock['pick_dock'][:2])):
            self.shelf_stop_until=t+4.
            self.shelf_stance_rebased=False
        return self.slew.update([-guard['limit'],0.,0.],self.policy.dt,emergency=guard['hard_stop'])

    def guarded_command(self,requested,t,velocity,omega=0.,reverse=None,xy=None,yaw=None):
        cfg=self.speed_config
        stop=self.emergency or bool(self.obstacle_contacts) or not np.isfinite(requested).all()
        reason='emergency_or_contact' if stop else 'clear'
        command=np.nan_to_num(np.array(requested,dtype=float))
        if not self.test:
            if reverse is not None and not stop:
                if time.monotonic()-reverse[1]<=.65:
                    return self.guarded_reverse(reverse[0],t,velocity,xy,yaw)
                stop=True;reason='station_reverse_expired'
            if getattr(self,'reverse_origin',None) is not None or getattr(self,'reverse_active',False):
                # Release the backward gait before applying any ordinary command.
                self.slew.update([0.,0.,0.],self.policy.dt,emergency=True)
            self.reverse_origin=None
            self.reverse_active=False
            scan=self.scan_info
            if time.monotonic()-self.command_at>cfg['command_max_wall_age']:
                stop=True;reason='command_expired'
            if scan is None or t-scan[1]>cfg['scan_max_sim_age'] or time.monotonic()-scan[2]>cfg['scan_max_wall_age']:
                stop=True;reason='scan_expired'
            if not stop and (command[0]<-.001 or abs(command[1])>.001):
                stop=True;reason='direction_unobserved'
            points = scan[0] if scan is not None else None
            if not stop and abs(command[0]) < .015 and abs(command[2]) > .01:
                # A pivot sweeps both rear corners into space outside the front fan.
                rear = self.rear_scan_info
                if not scan_valid(rear,t,time.monotonic(),cfg):
                    stop=True;reason='turn_rear_scan_expired'
                elif points is not None:
                    points=np.concatenate((points,-rear[0]))
            if not stop:
                guard=corridor_limit(points,max(command[0],self.slew.value[0],float(velocity[0]),0.),command[2],cfg,float(velocity[0]),omega)
                # A standing articulated pelvis sways across adjacent 4 cm lidar bins.
                # Latch an actual forward brake for one bin while the same fast,
                # empty, straight command persists. Docking uses at most .16 m/s.
                straight=command[0]>.20 and abs(command[2])<.015 and not self.arms.held
                latched=straight and self.speed_status.get('empty_forward_brake') and guard['free_path']<=cfg['step']
                if latched:
                    guard.update(limit=0.,hard_stop=True,reason='braking_clearance')
                guard['empty_forward_brake']=bool(straight and guard['hard_stop']
                                                   and guard['reason'] in ('body_clearance','braking_clearance'))
                command[0]=min(command[0],guard['limit'])
                stop=guard['hard_stop'];reason=guard['reason']
                self.speed_status=guard
        else:self.speed_status={}
        self.speed_status.update(reason=reason,hard_stop=bool(stop))
        return self.slew.update(command,self.policy.dt,emergency=stop)

    def pre_update(self,info,ecm):
        if info.paused:return
        t=info.sim_time.total_seconds()
        if self.pacer is not None:
            self.pacer.tick(t)
        positions=[j.position(ecm) if j is not None else [0.] for j in self.joints]
        velocities=[j.velocity(ecm) if j is not None else [0.] for j in self.joints]
        pose=self.base.world_pose(ecm)
        av=self.base.world_angular_velocity(ecm)
        lv=self.base.world_linear_velocity(ecm)
        if any(x is None or not len(x) for x in positions+velocities) or pose is None or av is None or lv is None:return
        q=np.array([x[0] for x in positions]);qd=np.array([x[0] for x in velocities])
        orientation, position = pose.rot(), pose.pos()
        quat=np.array([orientation.w(),orientation.x(),orientation.y(),orientation.z()])
        rot=rotation_matrix(quat)
        p=np.array([position.x(),position.y(),position.z()])
        world_omega=np.array([av.x(),av.y(),av.z()])
        world_velocity=np.array([lv.x(),lv.y(),lv.z()])
        if self.recovery and self.recovery.tick(self,t,ecm,p,rot,world_velocity,world_omega):
            return
        if self.portal.tick(self,t,ecm,p,rot,world_velocity,world_omega):
            return
        if self.portal.locked or self.arms.posture_fault:
            command=np.zeros(3)
        elif self.test:
            command=next((row[1:] for row in self.test_sequence if t<float(row[0])),[0.,0.,0.])
        else:
            command=self.command if time.monotonic()-self.command_at<1.5 else np.zeros(3)
        requested_command=np.array(command,dtype=float)
        command=self.slew.value.copy()
        if self.emergency or self.arms.posture_fault:
            command=np.zeros(3)
        if p[2]<.45 or rot[2,2]<.5:
            self.fault='fallen'
        if t+1e-8>=self.next_policy and self.fault is None:
            try:
                reverse=None if self.test else self.reverse_request
                if self.arms.posture_fault:
                    reverse=None
                    self.slew.value.fill(0.)
                if reverse is not None:
                    requested_command=np.array([-reverse[0],0.,0.])
                command=self.guarded_command(requested_command,t,rot.T@world_velocity,float((rot.T@world_omega)[2]),
                                             reverse,p[:2],float(np.arctan2(rot[1,0],rot[0,0])))
                if self.loaded_delivery_brake:
                    drop_dock = self.arms.stock["drop_dock"]
                    stay = (not self.test and self.course_floor == FLOOR and self.arms.held
                            and self.arms.phase == 'carry'
                            and abs(p[0]-drop_dock[0]) <= .35 and abs(p[1]-drop_dock[1]) <= .45)
                    # A later deliberate movement exits this stop. The residual
                    # slew on the very first brake tick may still be nonzero.
                    if not stay or np.linalg.norm(requested_command) >= .01:
                        self.loaded_delivery_brake = False
                if not self.locked_base:
                    if reverse is None and np.linalg.norm(requested_command)>=.01:
                        self.shelf_stop_until=-1.
                    transfer_stop=self.update_transfer_braking(ecm,requested_command,command,p,rot,world_velocity)
                    turn_center=None
                    street_pivot = (self.course_floor == 'outdoor' and abs(command[2]) >= .005
                                    and np.linalg.norm(requested_command[:2]) < .01
                                    and abs(requested_command[2]) >= .005)
                    if np.linalg.norm(command[:2])<.01 and self.loaded_control_scope(
                            self.transfer_scope_at, turning=street_pivot):
                        feet=[foot.world_pose(ecm) for foot in self.feet]
                        self.settle_shelf_departure(t,requested_command,command,p,rot,world_velocity,
                                                    (rot.T@world_omega)[2],feet)
                        if all(foot is not None for foot in feet):
                            midpoint=np.mean([[f.pos().x(),f.pos().y()] for f in feet],axis=0)
                            turn_center=midpoint+.02*rot[:2,0]
                    self.loaded_approach=(command[0]>=.01 and self.loaded_control_scope(self.approach_scope_at))
                    empty_approach = command[0] >= .01 and self.empty_pickup_approach(p, np.arctan2(rot[1,0],rot[0,0]))
                    pickup_error = None
                    self.checkout_error = self.checkout_speed_limit = None
                    checkout_center = False
                    if self.loaded_approach and self.course_floor == FLOOR:
                        dock_x,dock_y,dock_yaw = self.arms.stock['drop_dock']
                        yaw_diff = np.arctan2(rot[1,0],rot[0,0])-dock_yaw
                        checkout_center = (abs(p[0]-dock_x) < .28 and -.08 < dock_y-p[1] < 1.45
                                           and abs(np.arctan2(np.sin(yaw_diff),np.cos(yaw_diff))) < .5)
                    if empty_approach or checkout_center:
                        command,guard = self.guard_center_step(command,t,world_velocity,(rot.T@world_omega)[2],empty_approach)
                        if not guard['hard_stop']:
                            if empty_approach:
                                pickup_error = p[0]-self.arms.stock['pick_dock'][0]
                            else:
                                self.checkout_error = p[0]-dock_x
                                self.checkout_speed_limit = guard['limit']
                    self.policy_command=self.tracker.command(command,p,quat,world_velocity,rot.T@world_omega,self.policy.dt,
                        loaded_stop=self.loaded_delivery_brake,transfer_stop=transfer_stop,
                        street_stop=self.course_floor=='outdoor',
                        turn_center=turn_center,loaded_approach=self.loaded_approach,pickup_error=pickup_error,
                        checkout_error=self.checkout_error,checkout_speed_limit=self.checkout_speed_limit,
                        staging_step=self.checkout_staging_step(p,rot[0,0],command[0]),
                        empty_pivot=self.empty_pickup_pivot(p,requested_command,command,t))
                    if (self.arms.balance_reach and self.arms.phase in ('idle','carry')
                            and requested_command[0] > .01 and command[0] > .01
                            and not self.speed_status.get('hard_stop',False)
                            and world_velocity[:2] @ rot[:2,0] > 0.):
                        # Avoid pulling the feet backwards when both trail
                        # the pelvis. Retain the two-axis checkout envelope.
                        soles = [foot.world_pose(ecm) for foot in self.feet]
                        if all(sole is not None for sole in soles):
                            lag = min((p[0]-f.x())*rot[0,0] + (p[1]-f.y())*rot[1,0] for f in soles)
                            if lag > .035:
                                ceiling = self.speed_status.get('limit',command[0])
                                if self.checkout_speed_limit is not None:
                                    ceiling = min(ceiling, math.sqrt(max(0.,
                                        self.checkout_speed_limit**2-self.policy_command[1]**2)))
                                if self.loaded_approach:
                                    ceiling = min(ceiling,.29)
                                step = min(command[0], ceiling, 5.*(lag-.035))
                                self.policy_command[0] = max(self.policy_command[0],step)
                    # The gait network was trained with its own arm swing. While the
                    # manipulation servo owns those joints, feed the gait network its neutral
                    # arm posture. Balance still uses measured IMU, feet, leg and waist states.
                    gait_q, gait_qd=q,qd
                    if self.arms.qref is not None:
                        gait_q, gait_qd=q.copy(),qd.copy()
                        gait_q[15:]=self.policy.default[15:]
                        gait_qd[15:]=0.
                    self.policy.step(gait_q,gait_qd,quat,rot.T@world_omega,self.policy_command,
                        mirror=bool(np.linalg.norm(command[:2])<.01 and command[2]<-.005))
            except Exception as exc:self.fault=str(exc)
            self.next_policy=t+self.policy.dt
        if self.locked_base:
            self.locked_base.drive(ecm, float(np.arctan2(rot[1,0],rot[0,0])),
                                   np.zeros(3) if self.fault or self.portal.locked else command)
            self.policy.target[:] = self.policy.default
            self.policy.target[:12] = 0.
        previous_arm_phase=self.arms.phase
        stopped=np.linalg.norm(requested_command)<.01
        arm_target=self.arms.tick(t,ecm,q[15:],p,rot,self.fault,self.feet,world_velocity,
                                  self.support_contacts,stopped and not self.obstacle_contacts)
        arm_phase=self.arms.phase
        stationary_handoff=(arm_phase in ('prepare_pick','open','place') and arm_phase!=previous_arm_phase
                            and np.linalg.norm(world_velocity[:2])<.10)
        released_at_table=(previous_arm_phase=='place' and arm_phase=='settle')
        if (stationary_handoff or released_at_table) and stopped:
            # Hold the current measured stance when reaching or unloading at the table.
            self.tracker.anchor=p[:2].copy()
            self.tracker.linear_integral.fill(0.)
            self.tracker.line_anchor=None
            self.tracker.heading_anchor=None
        if arm_target is not None and not self.fault:
            self.policy.target[15:]=arm_target
        if self.fault:
            torques=np.clip(-2.*qd,-self.policy.limits,self.policy.limits)
        else:
            torques=self.policy.torque(q,qd)
        if self.locked_base:
            torques[:12] = 0.
        elif not self.fault:
            # Hand-load reaction reaches the free base via its real waist
            # actuator. Ease the extra torque in and out at 12.5 Nm/s.
            dt=0. if self.waist_stamp is None else max(0.,min(.02,t-self.waist_stamp))
            self.waist_stamp=t
            goal=self.arms.waist_load_torque if self.arms.held or self.arms.balance_reach else 0.
            self.waist_compensation+=float(np.clip(goal-self.waist_compensation,-12.5*dt,12.5*dt))
            j=self.waist_index
            torques[j]=np.clip(torques[j]+self.waist_compensation,-self.policy.limits[j],self.policy.limits[j])
            if self.arms.balance_reach:
                # The arms move the centre of mass forward during a reach.
                # Reject stance drift with a bounded reaction at both ankles.
                correction = 0.
                if (stopped and self.support_contacts >= 4 and self.arms.phase in
                        ('prepare_pick','pregrasp','open','close','lift','place','settle')):
                    feet = [foot.world_pose(ecm) for foot in self.feet]
                else:
                    feet = None
                if feet and all(foot is not None for foot in feet):
                    center = np.array([(feet[0].x()+feet[1].x())*.5,(feet[0].y()+feet[1].y())*.5])
                    lead = float((p[:2]-center) @ rot[:2,0])
                    speed = float(world_velocity[:2] @ rot[:2,0])
                    correction = min(7.,max(-5., 150.*lead + 35.*speed - .35*self.waist_compensation))
                self.ankle_compensation += min(30.*dt,max(-30.*dt,correction-self.ankle_compensation))
                torques[4] += self.ankle_compensation
                torques[10] += self.ankle_compensation
        if self.friction is not None:
            torques -= self.friction * np.tanh(qd / .1)
            np.clip(torques,-self.policy.limits,self.policy.limits,out=torques)
        for joint,tau in zip(self.joints,torques):
            if joint is not None:
                joint.set_force(ecm,[float(tau)])
        if t+1e-8>=self.next_odom:
            msg=Odometry()
            msg.header.stamp.sec=int(t);msg.header.stamp.nsec=int((t%1)*1e9)
            msg.pose.position.x,msg.pose.position.y,msg.pose.position.z=map(float,p)
            msg.pose.orientation.w,msg.pose.orientation.x,msg.pose.orientation.y,msg.pose.orientation.z=map(float,quat)
            linear=rot.T@world_velocity;angular=rot.T@world_omega
            msg.twist.linear.x,msg.twist.linear.y,msg.twist.linear.z=map(float,linear)
            msg.twist.angular.x,msg.twist.angular.y,msg.twist.angular.z=map(float,angular)
            self.odom.publish(msg)
            merged=self.recent_contacts()
            self.contacts_pub.publish(merged)
            self.fault_pub.publish(Boolean(data=bool(self.fault)))
            self.next_odom=t+.02
        if t+1e-8>=self.next_log:
            feet=[link.world_pose(ecm).pos().z() for link in self.feet]
            row={'motion_mode':self.motion_mode,'planar_axes':self.locked_base.positions(ecm) if self.locked_base else None,'t':round(t,4),'p':p.tolist(),'up':float(rot[2,2]),
                 'yaw':float(np.arctan2(rot[1,0],rot[0,0])),
                 'cmd':list(map(float,command)),'requested_cmd':requested_command.tolist(),'velocity_world':world_velocity.tolist(),'speed_control':self.speed_status,'policy_cmd':self.policy_command.tolist(),'joints':q.tolist(),
                 'qd':qd.tolist(),'torques':torques.tolist(),'qd_max':float(np.max(np.abs(qd))),'feet_z':feet,'feet_position':[[l.world_pose(ecm).pos().x(),l.world_pose(ecm).pos().y(),l.world_pose(ecm).pos().z()] for l in self.feet],'fault':self.fault,
                 'obstacle_contacts':self.obstacle_contacts,'support_contacts':self.support_contacts,'grasp_contacts':self.grasp_contacts,'grasp_pairs':self.grasp_pairs,
                 'target':self.policy.target.tolist(),'angular_velocity_body':(rot.T@world_omega).tolist()}
            rear=self.rear_scan_info
            wall_now=time.monotonic()
            row.update(rear_scan_valid=bool(scan_valid(rear,t,wall_now,self.speed_config)),
                       rear_scan_age_s=t-rear[1] if rear else None,
                       rear_scan_wall_age_s=wall_now-rear[2] if rear else None,
                       station_reverse=self.reverse_active,loaded_delivery_brake=self.loaded_delivery_brake,
                       shelf_stance_rebased=self.shelf_stance_rebased,
                       transfer_braking=self.transfer_braking,loaded_approach=bool(self.loaded_approach),
                       loaded_checkout_cross_track_m=self.checkout_error,loaded_checkout_speed_limit=self.checkout_speed_limit,
                       waist_load_compensation_nm=self.waist_compensation)
            if self.log.tell() >= 8 * 1024 * 1024:
                self.log.close()
                self.log_path.replace(self.log_path.with_suffix('.1.jsonl'))
                self.log=self.log_path.open('w',buffering=1)
            self.log.write(json.dumps(row)+'\n')
            state=RUNTIME/'locomotion/logs/state.json'
            temp=state.with_suffix('.tmp');temp.write_text(json.dumps(row));temp.replace(state)
            self.next_log=t+.1

def get_system():return LocomotionSystem()
