"""Manipulate a live Gazebo body using the same physics-step joint writer as the walking policy.

The upstream 23-DOF pinch uses Cartesian palm positions and inward normals.
The 29-DOF SDF supplies joint axes, link transforms and limits for the IK.
Measured Gazebo link poses close the palm tracking and grip checks.
"""
from pathlib import Path
import json
import math
import time
import numpy as np
from gz.sim8 import Model, Link, World, world_entity
from gz.math7 import Vector3d
from codex_g1.course_arms import STOCK, PRODUCT_ID, ROOT
from codex_g1.locomotion_policy import rotation_matrix

from codex_g1.arm_kinematics import PALM, load_chains
from codex_g1.residential import receiving_site
from codex_g1.extraction import load_profile, shelf_target


# Clamps are applied component-wise to each new force/torque, never to
# Gazebo's input vectors. Keep the six numbers off the physics-step path.
_FORCE_UPPER = Vector3d(22., 22., 22.)
_FORCE_LOWER = -_FORCE_UPPER
_TORQUE_UPPER = Vector3d(.4, .4, .4)
_TORQUE_LOWER = -_TORQUE_UPPER


def vector(v):
    return np.array([v.x(),v.y(),v.z()])


def frame(pose):
    quat=pose.rot()
    return vector(pose.pos()), rotation_matrix([quat.w(),quat.x(),quat.y(),quat.z()])


class CourseArmSystem:
    pregrasp_duration = 1.45
    balance_reach = False

    def __init__(self, model, ecm, policy, runtime, balance_gait=False):
        self.logs=runtime/'locomotion/logs'
        self.logs.mkdir(parents=True,exist_ok=True)
        self.command_path=self.logs/'arms_cmd.json'
        self.last_command=self.command_path.stat().st_mtime_ns if self.command_path.exists() else None
        self.world=World(world_entity(ecm))
        self.names=policy.names[15:]
        self.neutral=policy.default[15:].copy()
        self.links=[Link(model.link_by_name(ecm, n.replace('_joint','_link'))) for n in self.names]
        self.chains=load_chains()
        self.palm_surfaces=[PALM-chain.hand_surface for chain in self.chains]
        self.balance_gait=balance_gait
        self.wrists=(self.links[6], self.links[13])
        self.palm_offset=Vector3d(*PALM)
        if self.balance_gait:
            for wrist in self.wrists:
                wrist.enable_velocity_checks(ecm,True)
        self.neutral_arm_moment=None
        self.waist_load_torque=0.
        if self.names != [name for chain in self.chains for name in chain.names]:
            raise ValueError('Controller joint order does not match the two Gazebo arm chains')
        self.limits=np.vstack([chain.limits for chain in self.chains])
        self.torso=Link(model.link_by_name(ecm,'torso_link'))
        self.kp=policy.kp[15:].copy()
        self.last_ik_phase=None
        self.cartesian_bias=np.zeros((2,3))
        self.posture_fault=None
        self.unsafe_since=None
        self.closed_since=None
        self.arm_geometry={}
        self.planned=None
        self.presets=json.loads((ROOT/'config/course_arm_motions.json').read_text())
        self.product_id=PRODUCT_ID
        self.stock=STOCK[self.product_id]
        self.inventory_links={}
        self.item=None
        self.item_rpy=None
        self.qref=None
        self.held=False
        self.verified_carry=False
        self.near_shelf=False
        self.action='rest'; self.status='idle'; self.phase='idle'; self.token=''
        self.reason=''; self.evidence={}; self.next=0.; self.next_write=0.
        self.center=None; self.velocity=None; self.wrist_positions=None; self.wrist_normals=None
        self.started=0.; self.phase_time=0.; self.settled_since=None
        self.frames=None
        self.drop_center=self.stock['drop_center']
        from pick_camera import PickCamera
        self.pick_camera=PickCamera(model,ecm,self.world,STOCK)
        self.visual_center=None

    def finish(self,reason=None):
        camera=getattr(self,'pick_camera',None)
        if camera is not None:
            camera.close()
        self.reason=reason or ''
        self.status='failed' if reason else 'done'
        self.phase='carry' if self.held else ('idle' if reason or self.action in ('pick','place','rest') else self.action)
        if self.held and reason and not getattr(self,'verified_carry',False):
            self.phase='hold_stop'
        if self.phase=='idle': self.qref=None

    def receive(self, t, q, base, ecm=None):
        try:
            mtime=self.command_path.stat().st_mtime_ns
            if self.last_command==mtime:return
            raw=json.loads(self.command_path.read_text())
        except (OSError,ValueError):return
        self.last_command=mtime
        if getattr(self,'portal_locked',False):
            return
        action,token=raw['action'],raw['token']
        if action=='cancel':
            if self.token==token and self.status=='running': self.finish('执行已取消')
            return
        self.action=action; self.token=token; self.evidence={}; self.started=t; self.phase_time=t
        self.reason='';self.status='running'; self.settled_since=None
        self.manual_bias=np.zeros(14)
        if self.qref is None:self.qref=q.copy()
        if self.held and action=='carry' and not self.verified_carry:
            self.finish('尚未确认商品稳定离架，保持当前双臂位置');return
        if self.held and action not in ('place','carry'):
            self.finish('持货时请先放货');return
        if action=='select_product':
            selected=raw.get('product_id')
            if selected not in STOCK:
                self.finish('未知商品实体');return
            self.product_id=selected
            self.stock=STOCK[selected]
            self.item=None
            self.measure_item(ecm)
            self.phase='idle';self.qref=None
            self.status='done'
            return
        if action=='manual':
            values=raw.get('joints')
            if not isinstance(values,dict) or not values or not set(values)<=set(self.names):
                self.finish('手动关节选择无效');return
            self.manual_target=q.copy()
            for name,value in values.items():
                i=self.names.index(name)
                if not isinstance(value,(int,float)) or not self.limits[i,0]<=value<=self.limits[i,1]:
                    self.finish(name+' 目标超出物理关节范围');return
                self.manual_target[i]=value
            self.phase='manual'
        elif action in ('pick','place'):
            dock=self.stock['pick_dock'] if action=='pick' else self.stock['drop_dock']
            self.drop_center=self.stock['drop_center']
            address=raw.get('placement')
            if address is not None:
                if action!='place' or self.course_floor!='outdoor':
                    self.finish('住宅放货需要在室外收货位执行');return
                try:
                    self.drop_center,dock=receiving_site(address,self.product_id)
                except (ValueError, AttributeError):
                    self.finish('未知住宅收货位');return
            if self.center is None or math.dist(base[:2],dock[:2])>.29:
                self.finish('缺少实体商品或机器人超出操作站位');return
            if action=='pick':
                if math.dist(self.center,self.stock['pick_center'])>.14:
                    self.finish('物品不在货架，请恢复场景');return
                # Keep the walking policy in sole control until both feet support the reach.
                self.verified_carry=False
                self.attempt=1
                self.pick_deadline=t+55.
                self.retry_bias=np.zeros((2,3))
                self.evidence.update(attempt=1, failures=[])
                self.qref=None
                self.visual_center=None
                self.pick_camera.begin(ecm,t)
                self.phase='locate_product'
            elif self.held:
                self.place_origin=self.wrist_positions.mean(axis=0).copy()
                self.phase='place'
            else:self.finish('机器人未持有商品')
        elif action=='rest':self.phase='rest'
        elif action=='carry' and not self.held:self.finish('机器人未持有商品')
        elif action in (*self.presets,'carry','reach'):self.phase=action
        else:
            self.finish('未知动作')
            return
        if self.status=='running':
            self.posture_fault=None
            self.unsafe_since=None
            self.last_ik_phase=None
            self.cartesian_bias.fill(0.)
            self.planned=None

    def refresh_frames(self, ecm):
        self.frames=[frame(link.world_pose(ecm)) for link in self.links]
        self.torso_frame=frame(self.torso.world_pose(ecm))
        origin,basis=self.torso_frame
        self.arm_geometry={
            'elbow_outward_m':[float(chain.sign*(basis.T@(self.frames[7*i+3][0]-origin))[1])
                                for i,chain in enumerate(self.chains)],
            'palm_forward':[float(basis[:,0]@self.frames[7*i+6][1][:,0]) for i in range(2)]}
        wrists=[self.frames[6],self.frames[13]]
        self.wrist_positions=np.array([p+r@PALM for p,r in wrists])
        self.wrist_normals=np.array([-wrists[0][1][:,1],wrists[1][1][:,1]])
        self.arm_geometry['signed_palm_span_m']=float((self.wrist_positions[0]-self.wrist_positions[1])@basis[:,1])
        # Project both actual rubber hand meshes on the closing axis. A
        # positive separation proves the two complete surfaces are disjoint.
        self.inward_extents=[float(np.max(surface @ (chain.sign*r.T@basis[:,1])))
                             for surface,chain,(_,r) in zip(self.palm_surfaces,self.chains,wrists)]
        self.arm_geometry['hand_mesh_gap_m']=self.arm_geometry['signed_palm_span_m']-sum(self.inward_extents)
        if self.balance_gait:
            self.measure_waist_load(origin,basis)

    def measure_waist_load(self,origin,basis):
        """Extra sagittal gravity moment from the two physical arms and carton."""
        self.waist_load_torque=0.
        reaching = self.balance_reach and self.phase in ('pregrasp', 'open', 'close', 'withdraw_pick')
        if self.phase!='idle' and not self.held and not reaching:
            return
        forward=basis[:,0].copy()
        forward[2]=0.
        forward/=max(np.linalg.norm(forward),1.e-8)
        arm_moment=0.
        for i,chain in enumerate(self.chains):
            for (pos,rot),com,mass in zip(self.frames[7*i:7*i+7],chain.com,chain.masses):
                arm_moment+=float((pos+rot@com-origin)@forward)*mass*9.81
        if self.phase=='idle' and not self.held:
            self.neutral_arm_moment=arm_moment
        elif self.neutral_arm_moment is not None:
            payload_moment=float((self.wrist_positions.mean(axis=0)-origin)@forward)*self.stock['mass']*9.81
            if not self.held:
                payload_moment = 0.
            self.waist_load_torque=float(np.clip(self.neutral_arm_moment-arm_moment-payload_moment,-16.,0.))

    def track(self, center, lateral, separation, q, max_step=.075):
        origin, basis=self.torso_frame
        for arm,chain in enumerate(self.chains):
            idx=slice(7*arm,7*arm+7)
            sep=max(separation,self.inward_extents[arm]+.023)
            aim=center+chain.sign*sep*lateral
            if self.phase=='close':
                aim += self.retry_bias[arm]
            residual=basis.T@(aim-self.wrist_positions[arm])
            # Correct the physical TCP, including the two lightly powered
            # wrist axes, which can settle far from their unloaded solution.
            self.cartesian_bias[arm]=np.clip(self.cartesian_bias[arm]+.035*np.clip(residual,-.045,.045),-.065,.065)
            feedback=np.clip(.52*residual,-.026,.026)+self.cartesian_bias[arm]
            gap=self.arm_geometry['hand_mesh_gap_m']
            feedback[1]+=chain.sign*max(0.,.044-gap)*.8
            target=basis.T@(aim-origin)+feedback
            solved=chain.solve(target,q[idx],initial=self.last_ik_phase is None)
            # Slew the whole chain on one common clock. Independent per-axis
            # clamping cuts corners near the carton when yaw/roll need much
            # longer to travel than the shoulder and elbow.
            if self.planned is None:self.planned=q.copy()
            delta=solved-self.planned[idx]
            dq=delta*min(1.,max_step/max(1e-8,max(abs(delta))))
            self.planned[idx]+=dq
            bias=chain.gravity_torques(self.frames[idx],self.wrist_positions[arm],self.held,self.stock['mass'])/self.kp[idx]
            # The physics integrator includes kd damping. Feedforward makes the
            # measured joints follow the same trajectory under load.
            self.qref[idx]=np.clip(self.planned[idx]+bias+np.clip(.18*dq/.036,-.25,.25),*chain.limits.T)
        self.last_ik_phase=self.phase

    def valid_branch(self):
        return (min(self.arm_geometry['elbow_outward_m'])>.145
                and min(self.arm_geometry['palm_forward'])>.40)

    def posture_stop(self,reason):
        self.held=False
        self.posture_fault=reason
        self.finish(reason)

    def inventory(self, ecm):
        measured={}
        for product in STOCK:
            link=self.inventory_links.get(product)
            if link is None or not link.valid(ecm):
                entity=self.world.model_by_name(ecm,product)
                if not entity:
                    self.inventory_links.pop(product,None)
                    continue
                link=Link(Model(entity).link_by_name(ecm,'body'))
                self.inventory_links[product]=link
            pose=link.world_pose(ecm)
            if pose is not None:
                rot=pose.rot()
                measured[product]=dict(position=vector(pose.pos()).tolist(),rpy=[rot.roll(),rot.pitch(),rot.yaw()])
        return measured

    def measure_item(self, ecm):
        if self.item is None or not self.item.valid(ecm):
            ent=self.world.model_by_name(ecm,self.product_id)
            self.item=None; self.center=None; self.item_rpy=None; self.velocity=None
            if not ent:return
            self.item=Link(Model(ent).link_by_name(ecm,'body'))
            self.item.enable_velocity_checks(ecm,True)
        pose=self.item.world_pose(ecm)
        vel=self.item.world_linear_velocity(ecm)
        if pose is not None:
            self.center,self.item_rot=frame(pose)
            self.item_rpy=[pose.rot().roll(),pose.rot().pitch(),pose.rot().yaw()]
        self.velocity=vector(vel) if vel is not None else np.zeros(3)

    def apply_hold(self,ecm,t):
        if self.item is None or self.center is None or not self.item.valid(ecm):
            self.held=False;self.finish('商品实体已移除');return
        # This runs on every physics step. Keep the 3-vectors in Gazebo's
        # native format to avoid allocating arrays and full rotation matrices.
        pose = self.item.world_pose(ecm)
        p = pose.pos()
        vel = self.item.world_linear_velocity(ecm)
        if self.balance_gait:
            # Damping is relative to both offset contact points, including
            # angular motion of each wrist. Read both from this same step.
            left, right = self.wrists
            a, b = left.world_pose(ecm), right.world_pose(ecm)
            mid = ((a.pos() + a.rot()*self.palm_offset) +
                   (b.pos() + b.rot()*self.palm_offset)) * .5
            v1 = left.world_linear_velocity(ecm, self.palm_offset)
            v2 = right.world_linear_velocity(ecm, self.palm_offset)
            if v1 is None or v2 is None:
                self.posture_stop('持物时缺少手掌速度反馈，已解除夹持并停车')
                return
            if not v1.is_finite() or not v2.is_finite() or max(v1.length(), v2.length()) > 3.:
                self.posture_stop('持物时手掌速度异常，已解除夹持并停车')
                return
            palm_velocity = (v1 + v2) * .5
        else:
            mid = Vector3d(*(self.wrist_positions[0] + self.wrist_positions[1])) * .5
            palm_velocity = Vector3d.ZERO
        if mid.distance(p) > .23:
            self.held=False
            if self.phase=='lift':
                self.failed_pick(self.next-.035,'slip','提起时商品脱离双掌')
            else:self.finish('搬运时商品滑落，已停止任务')
            return
        # Continuous set point: a closed hand can grip forward of its TCP.
        # Do not apply a step of spring force to erase that measured offset.
        load, bias = load_profile(t - self.grip_start)
        target = mid + Vector3d(*self.grip_offset)*bias
        force = ((target-p)*180. + (palm_velocity-vel)*12. +
                 Vector3d(0., 0., self.stock['mass']*9.81)) * load
        force.min(_FORCE_UPPER)
        force.max(_FORCE_LOWER)
        omega = self.item.world_angular_velocity(ecm)
        torque = pose.rot().z_axis().cross(Vector3d.UNIT_Z)*.6 - omega*.05
        torque.min(_TORQUE_UPPER)
        torque.max(_TORQUE_LOWER)
        self.item.add_world_wrench(ecm, force, torque)
        # Transfer the weight and grip reaction back into the articulated robot.
        reaction = force * (-.5)
        for link in self.wrists:
            link.add_world_force(ecm, reaction)

    def prepare_pick(self,t,q,base,rot,feet,velocity,support_contacts,stopped):
        delta=base[:2]-feet[:,:2].mean(axis=0)
        heading=rot[:2,0]/max(np.linalg.norm(rot[:2,0]),1e-6)
        lead=float(delta@heading)
        speed=float(np.linalg.norm(velocity[:2]))
        supported=(stopped and support_contacts>=4 and np.all((feet[:,2]>=.027)&(feet[:,2]<=.045))
                   and -.05<=lead<=.035 and speed<=.025 and rot[2,2]>=.985)
        if not supported:self.settled_since=None
        elif self.settled_since is None:self.settled_since=t
        steady=0. if self.settled_since is None else t-self.settled_since
        self.evidence['pickup_stance']=dict(sim_time=t,pelvis=base.tolist(),feet=feet.tolist(),
                forward_offset_m=lead,speed_mps=speed,up=float(rot[2,2]),
                support_contacts=support_contacts,stopped=bool(stopped),steady_sim_s=steady)
        if steady>=.85 and t-self.phase_time>=2.5:
            if self.balance_gait:
                support = feet[:,:2].mean(axis=0)
                depth = float((self.center[:2]-support)@heading)
                reach = float((self.center[:2]-base[:2])@heading)
                self.evidence['pickup_stance'].update(support_to_carton_m=depth,pelvis_to_carton_m=reach)
                side=float((self.center[:2]-base[:2])@np.array([-heading[1],heading[0]]))
                self.evidence['pickup_stance']['lateral_offset_m']=side
                # Forward lean and a far product use the same support
                # margin. Keep the nominal envelope in a neutral stance.
                # Near the 35 mm stance limit reserve the last 10 mm of
                # supported reach before the arms leave the idle position.
                reserve = max(0., lead-.025)
                self.evidence['pickup_stance']['reach_reserve_m'] = reserve
                if depth + reserve > .543 or reach > .522 or abs(side)>.075:
                    self.finish('取货前实测商品超出双足支撑下的抓取范围，已停止开臂')
                    return
            self.qref=q.copy()
            self.phase='pregrasp';self.phase_time=self.started=t
            self.pregrasp_start=q.copy()
            self.settled_since=None
        elif t-self.phase_time>(12. if self.balance_reach else 8.):
            self.finish('取货前骨盆与双足支撑未稳定，已停止开臂')

    def failed_pick(self,t,code,reason,*,withdraw=True):
        on_shelf=(self.center is not None and
                  math.dist(self.center,self.stock['pick_center'])<=.04 and
                  self.velocity is not None and np.linalg.norm(self.velocity)<.06)
        self.evidence['failures'].append(dict(attempt=self.attempt,phase=self.phase,
            code=code,reason=reason,sim_time=t,on_shelf=bool(on_shelf),
            palms=self.wrist_positions.tolist(),geometry=self.arm_geometry.copy(),
            alignment=self.evidence.get('palm_check'),vision=self.evidence.get('vision')))
        if not on_shelf:
            self.finish(reason+'；商品已偏离稳定货位，停止重试')
            if self.held:
                # Freeze the last commanded joints. A failed suspended load must
                # never continue the lift or be mistaken for a verified carry.
                self.phase='hold_stop'
            return
        self.held=False  # only release a load measured stationary at its shelf
        self.failure_reason=reason
        self.phase='withdraw_pick' if withdraw else 'reacquire'
        self.phase_time=t
        self.retreat_origin=self.wrist_positions.copy()
        self.retract_joints=None
        self.last_ik_phase=None
        self.planned=None
        self.cartesian_bias.fill(0.)

    def withdraw_pick(self,t,q,forward,lateral):
        age=t-self.phase_time
        origin=self.retreat_origin.mean(axis=0)
        width=float((self.retreat_origin[0]-self.retreat_origin[1])@lateral)/2.
        # Open at the current height, then back both palms into the aisle.
        spread=min(1.,age/.65)
        back=min(1.,max(0.,(age-.65)/1.35))
        shelf_depth=float((self.center-origin)@forward)
        retreat=max(0.,min(.14,.13-shelf_depth))
        if self.retract_joints is None:
            self.track(origin-forward*(retreat*back), lateral,
                       width+spread*(max(width,.135+self.stock['grip_extra'])-width),q,max_step=.045)
            if back==1. and min((self.center-self.wrist_positions)@forward)>.085:
                self.retract_joints=q.copy()
                self.retract_time=t
                self.manual_bias=np.zeros(14)
        else:
            f=min(1.,(t-self.retract_time)/1.5)
            self.qref=self.retract_joints+(self.neutral-self.retract_joints)*f*f*(3.-2.*f)
            if f==1.:
                # Loaded wrist/elbow PD equilibria differ from unloaded targets.
                self.manual_bias=np.clip(self.manual_bias+.05*(self.neutral-q),-.28,.28)
                self.qref=np.clip(self.neutral+self.manual_bias,*self.limits.T)
            error=float(max(abs(q-self.neutral)))
            clear=float(min((self.center-self.wrist_positions)@forward))
            self.evidence['withdraw_check']=dict(joint_error_rad=error,clearance_m=clear)
            if f==1. and error<.16 and clear>.085:
                self.evidence['failures'][-1]['withdraw_check']=self.evidence['withdraw_check']
                self.phase='reacquire'
                return
        if age>7.:
            self.finish(self.failure_reason+'；未确认双掌安全撤回，停止重试')

    def reacquire(self,ecm,t):
        if self.attempt>=2:
            self.finish('两次取货均失败：'+self.failure_reason)
            return
        if self.center is None or math.dist(self.center,self.stock['pick_center'])>.04:
            self.finish('重新取货前商品已偏离货位')
            return
        self.attempt+=1
        self.evidence['attempt']=self.attempt
        self.evidence.pop('vision',None)
        self.evidence.pop('palm_check',None)
        self.qref=None
        self.visual_center=None
        self.settled_since=None
        self.planned=self.last_ik_phase=None
        self.cartesian_bias.fill(0.)
        self.pick_camera.begin(ecm,t,tilt=.68)
        self.phase='locate_product'
        self.phase_time=t

    def progress(self,t,q,base,rot):
        yaw=math.atan2(rot[1,0],rot[0,0]); lateral=np.array([-math.sin(yaw),math.cos(yaw),0.])
        forward=np.array([math.cos(yaw),math.sin(yaw),0.])
        if self.phase in self.presets or self.phase in ('manual','rest'):
            if self.phase=='rest':target=self.neutral
            elif self.phase=='manual':target=self.manual_target
            else:
                motion=self.presets[self.phase]; point=motion['points'][-1]
                target=np.zeros(14)
                for n,v in zip(motion['joint_names'],point['positions']): target[self.names.index(n)]=v
            # Compensate for measured tracking bias under finite joint gains and
            # load, while respecting model limits and the upstream 0.8 rad/s slew.
            near=np.abs(self.qref-target)<.32
            self.manual_bias=np.clip(self.manual_bias+.035*(target-q)*near,-.28,.28)
            desired=np.clip(target+self.manual_bias,self.limits[:,0],self.limits[:,1])
            self.qref+=np.clip(desired-self.qref,-.028,.028)
            error=float(np.max(abs(q-target)))
            self.evidence=dict(max_joint_error_rad=error)
            if self.status=='running' and error<.08 and t-self.started>.6:self.finish()
            return
        if self.phase in ('idle','hold_stop'):return
        if self.phase=='withdraw_pick':
            self.withdraw_pick(t,q,forward,lateral)
            return
        if self.phase=='pregrasp':
            # First swing forward with separated elbows. Reaching in from the
            # walking arm swing can sweep the hand through the same-side thigh.
            goal=np.array([-.72,.36,0.,.68,-.10,0.,0.,-.72,-.36,0.,.68,.10,0.,0.])
            f=min(1.,(t-self.phase_time)/self.pregrasp_duration)
            self.qref=self.pregrasp_start+(goal-self.pregrasp_start)*f*f*(3.-2.*f)
            if f==1 and max(abs(q-goal))<.18:
                self.phase='open';self.phase_time=t
                self.open_origins=self.wrist_positions.copy()
            return
        extra=self.stock['grip_extra']
        if self.phase in ('open','close'):
            if self.center is None:self.finish('缺少商品位姿');return
            # Use the accessible near part of the carton, following the shelf
            # approach in the upstream product_pinch routine.
            if self.visual_center is None or np.linalg.norm(self.center-self.visual_center)>.045:
                self.failed_pick(t,'target_shift','伸臂前商品位置已改变')
                return
            center=self.visual_center.copy()-min(.025,.30*self.stock['size'][1])*forward
            age=t-self.phase_time
            if self.phase=='close':
                # Fuse the visual fix with bounded, measured object offset only at closure.
                center+=np.clip(self.center-self.visual_center,-.012,.012)*min(1.,age/.8)
            if self.attempt>1:
                center-=.012*forward
            if self.phase=='open':
                f=min(1.,age/1.8); blend=f*f*(3.-2.*f)
                start_mid=self.open_origins.mean(axis=0)
                start_sep=float((self.open_origins[0]-self.open_origins[1])@lateral)/2
                reach=(1.-blend)*start_mid+blend*center
                sep=start_sep+blend*(.135+extra-start_sep)
            else:
                f=min(1.,age/1.4);blend=f*f*(3.-2.*f)
                reach=center
                sep=.135+extra+blend*(.072-.135)
            self.track(reach,lateral,sep,q,max_step=.050)
            open_error=np.linalg.norm(self.wrist_positions-np.array([center+(.13+extra)*lateral,center-(.13+extra)*lateral]),axis=1)
            if (self.phase=='open' and t-self.phase_time>2.4 and self.valid_branch()
                    and max(open_error)<.077):
                self.phase='close';self.phase_time=t;self.closed_since=None
            elif self.phase=='close':
                rel=self.wrist_positions-self.center
                d=np.linalg.norm(rel,axis=1)
                align=self.wrist_normals@lateral
                signed=rel@lateral
                side=signed*np.array([1.,-1.])
                inward=align*np.array([-1.,1.])
                ready=(d<.103+extra)&(side>.052+extra)&(side<.086+extra)&(inward>.57)
                mesh_gap=self.arm_geometry['hand_mesh_gap_m']
                gate=(age>=1.4 and self.valid_branch() and mesh_gap>.015 and ready.all() and
                      np.linalg.norm(rel.mean(axis=0))<.054)
                self.evidence['palm_check']=dict(ready=ready.tolist(),side_m=side.tolist(),
                    inward=inward.tolist(),gap_m=mesh_gap,branch=self.valid_branch())
                self.evidence.update(palm_distances_m=d.tolist(),inward_alignment=[-align[0],align[1]],
                                   signed_lateral_m=signed.tolist(),source_position=self.center.tolist())
                if not gate:self.closed_since=None
                elif self.closed_since is None:self.closed_since=t
                if self.closed_since is not None and t-self.closed_since>=.22:
                    self.lift_origin=self.wrist_positions.mean(axis=0).copy()
                    self.grip_start=t
                    self.grip_offset=self.center-self.lift_origin
                    self.evidence['grip_offset_m']=self.grip_offset.tolist()
                    self.near_shelf=True
                    self.held=True;self.phase='lift';self.phase_time=t
                    self.blocked_since=None
                    self.settled_since=None
                elif age>5.5:
                    expected=np.array([center+(.072+extra)*lateral,center-(.072+extra)*lateral])
                    self.retry_bias=np.clip(expected-self.wrist_positions,-.018,.018)
                    label = ('右掌' if ready[0] else '左掌')+'未对准' if sum(ready)==1 else '双掌夹持几何未稳定'
                    self.failed_pick(t,'single_palm' if sum(ready)==1 else 'pinch_geometry',label)
            elif self.phase=='open' and age>6.:
                self.failed_pick(t,'approach','双掌未到达商品两侧的安全接近位')
        elif self.phase in ('lift','carry','reach'):
            center=base+(.34 if self.phase!='reach' else .36)*forward+[0,0,.23]
            if getattr(self,'near_shelf',False) and self.held:
                self.near_shelf=shelf_target(center,base,self.stock)
            if self.phase=='lift':
                # Ease the measured palm midpoint into the body-relative carry pose.
                age=t-self.phase_time
                clearance=self.lift_origin+np.array([0.,0.,.065])
                if age<1.3:
                    f=age/1.3
                    center=self.lift_origin+(clearance-self.lift_origin)*f*f*(3.-2.*f)
                else:
                    # Withdraw below the next shelf before raising the wrists toward
                    # the torso. Make room for the rear face of the deepest pack.
                    withdrawn=clearance-forward*(.075+self.stock['size'][1]/2)
                    if age<2.25:
                        f=(age-1.3)/.95
                        center=clearance+(withdrawn-clearance)*f*f*(3.-2.*f)
                    else:
                        f=min(1.,(age-2.25)/2.)
                        center=withdrawn+(center-withdrawn)*f*f*(3.-2.*f)
            self.track(center,lateral,(.075 if self.phase!='reach' else .125)+extra,q,
                       max_step=.045 if self.phase=='lift' else .075)
            if self.status=='running':
                if self.phase=='lift' and self.held:
                    source=np.array(self.evidence['source_position'])
                    rise=float(self.center[2]-source[2])
                    withdrawal=float((source-self.center)@forward)
                    gap=float(np.linalg.norm(self.wrist_positions.mean(axis=0)-self.center))
                    secure=(age>=4.25 and rise>.045 and withdrawal>self.stock['size'][1]/2
                            and gap<.075 and self.valid_branch())
                    if not secure:self.settled_since=None
                    elif self.settled_since is None:self.settled_since=t
                    dwell=t-self.settled_since if self.settled_since is not None else 0.
                    self.evidence['lift_check']=dict(rise_m=rise,withdrawal_m=withdrawal,
                                                    palm_offset_m=gap,stable_sim_s=dwell)
                    # During the vertical clearance motion detect a carton left
                    # on the shelf before the full extraction wrench loads the waist.
                    blocked=(.65<age<2.25 and rise<.014 and
                             self.wrist_positions[:,2].mean()-self.center[2]>.023)
                    if not blocked:self.blocked_since=None
                    elif self.blocked_since is None:self.blocked_since=t
                    if self.blocked_since is not None and t-self.blocked_since>=.18:
                        self.failed_pick(t,'lift_blocked','双掌上移但商品仍抵住层板')
                    elif dwell>=.36:
                        self.verified_carry=True
                        self.evidence['lift_position']=self.center.tolist();self.finish()
                    elif age>7.:
                        self.failed_pick(t,'lift_blocked','商品未稳定提起并退出层板')
                elif self.phase in ('carry','reach') and np.linalg.norm(self.wrist_positions.mean(axis=0)-center)<.06:
                    self.finish()
        elif self.phase=='place':
            center=np.array(self.drop_center)+.022*forward+[0,0,.038]
            # Lift the load over the front edge as the wrists extend.
            fraction=min(1.,(t-self.phase_time)/2.7)
            blend=fraction*fraction*(3.-2.*fraction)
            center=(1.-blend)*self.place_origin+blend*center
            center[2]+=.075*math.sin(math.pi*fraction)**2
            self.track(center,lateral,.076+extra,q,max_step=.040)
            err=self.center-np.array(self.drop_center)
            # A radial tolerance alone can release in front of the narrow
            # station. Require the measured center of mass over its actual top.
            supported_xy=(abs(err@lateral)<.10 and -.012<err@forward<.12)
            if fraction>=.95 and supported_xy and .01<err[2]<.08:
                self.release_mid=self.wrist_positions.mean(axis=0).copy()
                self.withdraw_start=None
                self.held=False; self.phase='settle';self.phase_time=t
                self.evidence['release_position']=self.center.tolist()
        elif self.phase=='settle':
            age=t-self.phase_time
            if age < .70:
                center=self.release_mid.copy()
                center[2]+=.025*min(1.,age/.70)
                self.track(center,lateral,.076+extra+.050*min(1.,age/.70),q,max_step=.025)
            elif age < 2.9 or self.withdraw_start is None and np.max((self.wrist_positions-self.release_mid)@forward)>-.15:
                # After opening both palms, withdraw horizontally into the aisle
                # above the countertop before allowing the elbows to lower.
                blend=min(1.,(age-.70)/1.9)
                blend=blend*blend*(3.-2.*blend)
                center=self.release_mid-.205*blend*forward+np.array([0.,0.,.025+.045*blend])
                self.track(center,lateral,.126+extra,q,max_step=.030)
            else:
                # Both measured palms have cleared the counter's front edge.
                if self.withdraw_start is None:
                    self.withdraw_start=self.qref.copy(); self.withdraw_time=t
                f=min(1.,(t-self.withdraw_time)/4.)
                blend=f*f*(3.-2.*f)
                self.qref=(1.-blend)*self.withdraw_start+blend*self.neutral
            err=self.center-np.array(self.drop_center)
            ok=np.linalg.norm(err[:2])<.14 and abs(err[2])<.015 and np.linalg.norm(self.velocity)<.045
            self.settled_since=(t if self.settled_since is None else self.settled_since) if ok else None
            rest_error=float(np.max(np.abs(q-self.neutral)))
            if self.withdraw_start is not None and t-self.withdraw_time>4.:
                self.manual_bias=np.clip(self.manual_bias+.06*(self.neutral-q),-.28,.28)
                self.qref=self.neutral+self.manual_bias
            self.evidence['rest_max_joint_error_rad']=rest_error
            if ok and t-self.settled_since>.40 and age>4.9 and rest_error<.10:
                self.evidence.update(settled_position=self.center.tolist(),speed_mps=float(np.linalg.norm(self.velocity)),settled_seconds=t-self.settled_since)
                self.finish()

    def tick(self,t,ecm,q,base,rot,fault,feet_links,velocity,support_contacts,stopped):
        if t+1e-8>=self.next:
            self.next=t+.035
            self.refresh_frames(ecm);self.measure_item(ecm);self.receive(t,q,base,ecm)
            if self.center is None and (self.held or self.phase in ('prepare_pick','open','close','lift','place','settle','withdraw_pick','reacquire')):
                self.held=False;self.finish('商品实体已移除')
            if self.held and self.phase in ('lift','carry','place'):
                if self.valid_branch() and self.arm_geometry['hand_mesh_gap_m']>.003:
                    self.unsafe_since=None
                elif self.unsafe_since is None:
                    self.unsafe_since=t
                elif t-self.unsafe_since>.16:
                    self.posture_stop('实测肘部向内折叠或手掌反向，已解除夹持并停车')
            if fault:
                if self.status=='running' or self.held:
                    self.held=False;self.finish('机器人故障 '+str(fault))
            elif self.action=='pick' and self.status=='running' and t>getattr(self,'pick_deadline',math.inf):
                self.finish('取货恢复超时，停止本次任务')
            elif self.phase=='reacquire':
                self.reacquire(ecm,t)
            elif self.phase=='locate_product':
                fix=self.pick_camera.sample(ecm,t,self.product_id)
                if fix is not None:
                    self.evidence['vision']=fix
                    self.visual_center=np.array(fix['center_world_m'])
                    if self.center is None or math.dist(self.visual_center,self.center)>.04:
                        self.failed_pick(t,'vision_conflict','相机定位与商品位置不一致',withdraw=False)
                    else:
                        self.phase='prepare_pick'
                        self.phase_time=t
                elif t-self.phase_time>8.:
                    self.failed_pick(t,'vision_timeout','相机未确认商品，请检查遮挡和朝向',withdraw=False)
            elif self.phase=='prepare_pick':
                feet=np.asarray([vector(foot.world_pose(ecm).pos()) for foot in feet_links])
                self.prepare_pick(t,q,base,rot,feet,velocity,support_contacts,stopped)
            elif self.phase!='idle':
                if self.balance_gait and self.phase in ('pregrasp','open','close','withdraw_pick'):
                    feet=np.asarray([vector(foot.world_pose(ecm).pos()) for foot in feet_links])
                    heading=rot[:2,0]/max(np.linalg.norm(rot[:2,0]),1.e-6)
                    lead=float((base[:2]-feet[:,:2].mean(axis=0))@heading)
                    if (rot[2,2] < .963 or max(feet[:,2]) > .057 or
                            (lead > .060 and float(velocity[:2]@heading) > .055)):
                        self.evidence['reach_balance_stop']=dict(sim_time=t,lead_m=lead,up=float(rot[2,2]),
                                                               feet=feet.tolist(),velocity=velocity.tolist())
                        self.finish('取货中双足支撑或前倾姿态失稳，已停止伸臂')
                if self.phase!='idle':
                    if self.status=='running' and ((self.action=='pick' and self.phase=='pregrasp' and t-self.phase_time>5.) or
                                                  (self.action!='pick' and t-self.started>14.)):
                        self.finish('预抓取姿态未达到关节门限' if self.phase=='pregrasp' else '动作实测未达到验收门限')
                    else:self.progress(t,q,base,rot)
            if t+1e-8>=self.next_write:
                self.next_write=t+.1
                state=dict(product_id=self.product_id,inventory=self.inventory(ecm),wall_time=time.time(),sim_time=t,token=self.token,action=self.action,status=self.status,
                           phase=self.phase,reason=self.reason,held=self.held,evidence=self.evidence,
                           product_position=self.center.tolist() if self.center is not None else None,
                           product_rpy=self.item_rpy,posture_fault=self.posture_fault,arm_geometry=self.arm_geometry,
                           palms=self.wrist_positions.tolist(),joints=dict(zip(self.names,q.tolist())))
                tmp=self.logs/'arms_state.tmp'
                tmp.write_text(json.dumps(state));tmp.replace(self.logs/'arms_state.json')
        if self.held:self.apply_hold(ecm,t)
        return self.qref
