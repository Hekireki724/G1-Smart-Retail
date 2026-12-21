"""Acknowledge supported scene transfers, preserving a delivery grasp at the store exit."""
import json
import math
import time
from pathlib import Path

import numpy as np
from gz.math7 import Pose3d
from gz.sim8 import Model

from codex_g1.adaptive_speed import load_config
from codex_g1.locomotion_policy import VelocityTracker
from codex_g1.station_reverse import FLOOR, scan_valid


class PortalRelocation:
    def __init__(self, runtime, root):
        self.root = root
        self.folder = runtime / 'locomotion/logs'
        self.file = self.folder / 'portal_request.json'
        info = self.file.stat() if self.file.exists() else None
        self.last_file = (info.st_ino,info.st_mtime_ns) if info else None
        self.pending = None
        self.locked = False
        self.origin = None
        self.allowed = []
        self.destination = None
        self.next_poll = 0.
        self.catalog_path = runtime / "district/scenes/catalog.json"
        if not self.catalog_path.is_file():
            self.catalog_path = root / "runtime/district/scenes/catalog.json"
        self.catalog = None
        self.cargo_entity = None

    def reply(self, ok, t, **details):
        response = {key:self.pending[key] for key in ('token','phase')}
        response.update(ok=ok,sim_time=t,**details)
        tmp = self.folder / 'portal_ack.tmp'
        tmp.write_text(json.dumps(response,ensure_ascii=False))
        tmp.replace(self.folder/'portal_ack.json')
        self.pending = None

    def reject(self, host, t, reason, **details):
        if self.pending['phase'] == 'hold':
            # No scene geometry has been removed before a hold acknowledgement.
            self.locked = host.arms.portal_locked = False
            self.allowed = []
            self.cargo_entity = None
            self.clear_commands(host)
        self.reply(False,t,reason=reason,**details)

    def poll(self, host, t, p, yaw):
        if t < self.next_poll:
            return
        self.next_poll = t+.05
        try:
            info = self.file.stat()
        except FileNotFoundError:
            return
        identity = (info.st_ino,info.st_mtime_ns)
        if identity == self.last_file:
            return
        self.last_file = identity
        request = json.loads(self.file.read_text())
        self.pending = request
        self.since = t
        self.quiet = None
        self.moved = False
        phase, scene, arrival = request['phase'], request['scene'], request['arrival']
        cargo = request.get('cargo') is True
        if phase != 'hold' and cargo != (self.cargo_entity is not None):
            self.reply(False,t,reason='持货标记与进入门户时不符')
            return
        if (host.fault or host.arms.status == 'running' or host.arms.held != cargo
                or (cargo and (host.arms.phase != 'carry' or host.arms.item is None
                               or host.arms.posture_fault))):
            self.reply(False,t,reason='换层需要无步态故障、空手且双臂已停止')
            return
        if phase == 'hold':
            if not self.locked:
                if self.catalog is None:
                    rows = json.loads(self.catalog_path.read_text())['scenes']
                    self.catalog = {r['scene_id']:r['portals'] for r in rows}
                self.allowed = [q for q in self.catalog.get(host.course_floor,[])
                                if math.dist(q['position'],p[:2])<=q['radius']]
                if not self.allowed or scene != host.course_floor:
                    self.reply(False,t,reason='机器人不在当前楼层可用门户')
                    return
                if cargo:
                    self.allowed = [q for q in self.allowed if host.course_floor=='store_f1'
                                    and q['portal_id']=='exit_market' and q['target_scene']=='outdoor']
                    if not self.allowed:
                        self.reply(False,t,reason='持货只能通过一楼已登记的超市出口')
                        return
                    self.cargo_entity = int(host.arms.item.entity())
                self.origin = (host.course_floor,[*p[:2],yaw])
                self.destination = self.origin
            self.locked = True
            host.arms.portal_locked = True
            self.clear_commands(host)
        elif phase == 'move':
            known = [(q['target_scene'],q['arrival']) for q in self.allowed]
            if self.origin:
                known.append(self.origin)
            if not self.locked or not any(key==scene and math.dist(ref[:2],arrival[:2])<.001
                    and abs(math.remainder(ref[2]-arrival[2],2*math.pi))<.001 for key,ref in known):
                self.reply(False,t,reason='目标不属于已进入的门或电梯')
        elif phase == 'release':
            if not self.locked or self.destination is None or scene != self.destination[0]:
                self.reply(False,t,reason='待释放的楼层与实际物理转移不符')
        else:
            self.reply(False,t,reason='未知换层动作')

    @staticmethod
    def clear_commands(host):
        host.command.fill(0.)
        host.command_at = time.monotonic()
        host.slew.value.fill(0.)
        host.reverse_request = host.reverse_origin = None
        host.reverse_active = host.loaded_delivery_brake = host.transfer_braking = False
        host.transfer_scope_at = None
        host.approach_scope_at = None

    def move(self, host, ecm, scene, arrival):
        x,y,yaw = arrival
        base_pose = host.base.world_pose(ecm)
        if self.cargo_entity is not None:
            # Both entities move in the same physics iteration through the same rigid
            # frame change. Preserve measured arm joints and the live grasp controller.
            item = Model(host.arms.world.model_by_name(ecm,host.arms.product_id))
            if not item.valid(ecm) or not host.arms.item.valid(ecm) or int(host.arms.item.entity())!=self.cargo_entity:
                raise RuntimeError('门户中商品实体已更换')
            old_frame = Pose3d(base_pose.pos().x(),base_pose.pos().y(),base_pose.pos().z(),0.,0.,base_pose.rot().yaw())
            new_frame = Pose3d(x,y,.786,0.,0.,yaw)
            transform = new_frame * old_frame.inverse()
            item.set_world_pose_cmd(ecm,transform * host.arms.item.world_pose(ecm))
            # Refresh the palm frames before the next force step (locked wrists
            # cache world positions between IK ticks).
            host.arms.next = 0.
        if getattr(host, 'locked_base', None):
            host.locked_base.relocate(ecm,host.base.world_pose(ecm),arrival)
        else:
            host.model.set_world_pose_cmd(ecm,transform * base_pose if self.cargo_entity is not None else Pose3d(x,y,.786,0.,0.,yaw))
        # Link velocity-command components persist in Gazebo and would pin the
        # pelvis after release. The hold gate measures rest before relocation.
        for joint,q in zip(host.joints,host.policy.default):
            if joint is None:
                continue
            if self.cargo_entity is None:
                joint.reset_position(ecm,[float(q)])
            joint.reset_velocity(ecm,[0.])
        host.policy.history.clear()
        host.policy.mirrored = False
        host.policy.action.fill(0.)
        host.policy.target = host.policy.default.copy()
        host.policy.last_observation = None
        limits = json.loads((self.root/'config/district.json').read_text())['speed_limits']
        host.speed_config['max_linear'] = min(load_config()['max_linear'],limits[scene])
        if getattr(host,'pacer',None) is not None:
            host.speed_config['max_linear'] = min(.5,host.speed_config['max_linear'])
        host.tracker = VelocityTracker(max_linear=host.speed_config['max_linear'])
        host.tracker.anchor = np.array([x,y])
        host.policy_command.fill(0.)
        host.course_floor = host.arms.course_floor = scene
        if scene == FLOOR and host.reverse_grid is None:
            from codex_g1.map_oracle import SupermarketMapOracle
            host.reverse_grid = SupermarketMapOracle(self.root,self.root/'runtime/district/scenes'/FLOOR).grid
        host.reverse_npcs.clear()
        host.scan_info = host.rear_scan_info = None
        host.link_contacts.clear()
        host.obstacle_contacts = []
        host.support_contacts = 0
        if self.cargo_entity is None:
            host.arms.finish()
            host.arms.item = host.arms.center = host.arms.item_rpy = None
            host.arms.action = 'rest'
            host.arms.phase = host.arms.status = 'idle'
            host.arms.qref = None
            host.arms.neutral_arm_moment = None
            host.arms.waist_load_torque = host.waist_compensation = 0.
            host.ankle_compensation = 0.
            host.waist_stamp = None
            host.arms.posture_fault = host.arms.unsafe_since = None
            host.arms.token = ''
            host.arms.evidence = {}
        self.clear_commands(host)
        self.destination = (scene,arrival)

    def tick(self, host, t, ecm, p, rot, vel, omega):
        yaw = math.atan2(rot[1,0],rot[0,0])
        self.poll(host,t,p,yaw)
        if not self.pending:
            return False
        phase = self.pending['phase']
        cargo = self.cargo_entity is not None
        wrong_item = cargo and (host.arms.item is None or int(host.arms.item.entity()) != self.cargo_entity
                                or host.arms.phase != 'carry' or host.arms.posture_fault)
        if host.fault or host.arms.held != cargo or wrong_item or host.obstacle_contacts:
            self.reject(host,t,'换景期间持货状态改变、步态故障或障碍接触')
            return False
        feet = [link.world_pose(ecm).pos().z() for link in host.feet]
        speed = float(np.linalg.norm(vel[:2]))
        ready = (speed<.08 and abs(omega[2])<.20 and rot[2,2]>.955 and host.support_contacts>=2
                 and all(.014<z<.060 for z in feet))
        if phase == 'move' and not self.moved:
            if ready:
                self.move(host,ecm,self.pending['scene'],self.pending['arrival'])
                self.moved = True
                return True  # Gazebo consumes the ECS pose command after pre-update.
            if t-self.since>8.:
                self.reply(False,t,reason='临时地面上的原位支撑未稳定，无法移动',feet_z=feet,speed=speed)
            return False
        if phase != 'hold':
            target = self.destination[1]
            ready = (ready and math.dist(p[:2],target[:2])<.14
                     and abs(math.remainder(yaw-target[2],2*math.pi))<.15)
        if phase == 'release':
            now = time.monotonic()
            ready = ready and all(scan_valid(s,t,now,host.speed_config) and s[1]>=self.since
                                  for s in (host.scan_info,host.rear_scan_info))
        if not ready:
            self.quiet = None
        elif self.quiet is None:
            self.quiet = t
        elif t-self.quiet>=.30:
            if phase == 'hold':
                self.origin = (host.course_floor,[*p[:2],yaw])
                self.destination = self.origin
            entity = self.cargo_entity
            if phase == 'release':
                self.cargo_entity = None
                self.clear_commands(host)
                self.locked = False
                host.arms.portal_locked = False
                self.allowed = []
            self.reply(True,t,position=p.tolist(),yaw=yaw,feet_z=feet,speed=speed,
                       floor=host.course_floor,scene_limit=host.speed_config['max_linear'],
                       robot_entity=int(host.model.entity()),cargo_link_entity=entity, cargo_product_id=host.arms.product_id if cargo else None,
                       product_position=host.arms.center.tolist() if cargo else None)
        if self.pending and t-self.since>8.:
            self.reject(host,t,'物理位姿、足端支撑或双激光未稳定',position=p.tolist(),feet_z=feet,
                       speed=speed,yaw=yaw)
        return False
