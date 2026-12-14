"""Teleport and restore the sole active G1 on Gazebo's physics thread."""
import json
import math
import time

import numpy as np
from gz.sim8 import Model, Link

from codex_g1.map_oracle import SupermarketMapOracle
from codex_g1.station_reverse import scan_valid


def nearest_escape(grid, xy, hits, keepouts, in_contact):
    # Clearance is measured beyond the already inflated grid. The landing
    # must give the robot room to turn and a way into its navigable component.
    origin = grid.nearest_free(*xy, max_radius_m=1.5)
    if origin is None:
        return None
    yy, xx = np.nonzero(grid.reachable & (grid.obstacle_distance >= .32))
    positions = np.column_stack((grid.xs[xx], grid.ys[yy]))
    distances = np.linalg.norm(positions-xy, axis=1)
    indices = np.flatnonzero((distances >= (.85 if in_contact else .65)) & (distances <= 2.))
    obstacles = [*hits, *(center for center, _ in keepouts)]
    if obstacles:
        offsets = np.asarray(obstacles) - xy
        radii = np.asarray([.48]*len(hits) + [radius for _, radius in keepouts])
    for idx in indices[np.argsort(distances[indices], kind='stable')]:
        point = positions[idx]
        if obstacles:
            step = point - xy
            projection = (offsets @ step) / (step @ step)
            closest = offsets - np.clip(projection, 0., 1.)[:,None] * step
            # An obstacle overlapping the starting footprint may be left
            # behind. Do not cross its observed surface to reach a free cell.
            if (np.any(np.linalg.norm(offsets-step, axis=1) < radii)
                    or np.any((projection > 0.) & (np.linalg.norm(closest, axis=1) < radii))):
                continue
        if grid.line_is_free(origin, point):
            return point.tolist()
    return None


class RobotRecovery:
    def __init__(self, runtime, root):
        self.folder = runtime/'locomotion/logs'
        self.file = self.folder/'recovery_request.json'
        self.identity = self.file.stat().st_ino if self.file.exists() else None
        self.root = root
        self.grids = {}
        self.next_poll = 0.
        self.request = None
        self.quiet = None

    def escape(self, host, ecm, xy, yaw, t, scene):
        if scene not in self.grids:
            self.grids[scene] = SupermarketMapOracle(self.root,self.root/'runtime/district/scenes'/scene).grid
        scans = (host.scan_info, host.rear_scan_info)
        if not all(scan_valid(s,t,time.monotonic(),host.speed_config) for s in scans):
            raise ValueError('双激光未提供新鲜观测，无法确认附近安全位置；可选择返回出生点')
        c, s = math.cos(yaw), math.sin(yaw)
        local = np.concatenate((scans[0][0], -scans[1][0]))
        hits = local @ np.array([[c,s],[-s,c]]) + xy
        keepouts = []
        for npc in self.catalog[scene]['npcs']:
            entity = host.arms.world.model_by_name(ecm, 'npc_'+npc['id'])
            if entity:
                link = Link(Model(entity).link_by_name(ecm, 'pedestrian'))
                pose = link.world_pose(ecm)
                if pose is None:
                    raise ValueError('行人位置尚未确认，可选择返回出生点')
                keepouts.append((np.array([pose.pos().x(),pose.pos().y()]),1.55))
        if host.arms.center is not None:
            keepouts.append((host.arms.center[:2],.65))
        target = nearest_escape(self.grids[scene],xy,hits,keepouts,bool(host.obstacle_contacts))
        if target is None:
            raise ValueError('附近两米内没有已确认安全且可达的落点，可选择返回出生点')
        return target

    def reply(self, t, ok, **details):
        result = dict(token=self.request['token'], action=self.request['action'], ok=ok, sim_time=t, **details)
        tmp = self.folder/'recovery_ack.tmp'
        tmp.write_text(json.dumps(result,ensure_ascii=False))
        tmp.replace(self.folder/'recovery_ack.json')
        self.request = None
        self.quiet = None

    def begin(self, host, t, ecm, p, yaw):
        action = self.request['action']
        scene = host.course_floor
        if self.request['scene'] != scene or action not in ('spawn','posture','unstick'):
            raise ValueError('活动场景已改变或复位操作无效')
        if time.time() > self.request['expires']:
            raise ValueError('复位请求已过期，请重试')
        if host.portal.locked or host.portal.pending or getattr(host.arms, 'portal_locked', False):
            raise ValueError('场景切换期间不能复位')
        rows = json.loads((self.root/'runtime/district/scenes/catalog.json').read_text())['scenes']
        self.catalog = {row['scene_id']:row for row in rows}
        self.initial = json.loads((self.root/'config/district.json').read_text())['initial_scene']
        self.cross_floor = action == 'spawn' and scene != self.initial
        self.origin = p.tolist()
        self.was_held = bool(host.arms.held)
        self.before_contacts = list(host.obstacle_contacts)
        self.target = [float(p[0]),float(p[1]),yaw]
        if action == 'spawn' and not self.cross_floor:
            self.target = list(self.catalog[self.initial]['spawn'])
        elif self.cross_floor and (host.obstacle_contacts or host.fault):
            # The registered staging pose is available even if the robot is
            # wedged in a corner where a nearby escape cannot be confirmed.
            self.target = list(self.catalog[scene]['spawn'])
        elif action == 'unstick':
            self.target[:2] = self.escape(host,ecm,p[:2],yaw,t,scene)
        host.portal.locked = host.arms.portal_locked = True
        host.arms.held = False  # Disables the per-step bounded grasp wrench.
        host.fault = None
        try:
            host.portal.clear_commands(host)
            host.portal.move(host,ecm,scene,self.target)
        except Exception as exc:
            # A Gazebo command can fail after resetting only some joints. Latch
            # the executor's existing fault stop and permit a new recovery.
            host.fault = '物理复位未完成，请重新复位：'+str(exc)
            host.portal.locked = host.arms.portal_locked = False
            host.arms.finish(host.fault)
            raise RuntimeError(host.fault) from exc
        host.next_policy = t
        self.start = t

    def tick(self, host, t, ecm, p, rot, vel, omega):
        yaw = math.atan2(rot[1,0],rot[0,0])
        if self.request is None:
            if t < self.next_poll:
                return False
            self.next_poll = t + .06
            try:
                stat = self.file.stat()
            except FileNotFoundError:
                return False
            if stat.st_ino == self.identity:
                return False
            self.identity = stat.st_ino
            self.request = json.loads(self.file.read_text())
            try:
                self.begin(host,t,ecm,p,yaw)
            except (ValueError, RuntimeError, OSError) as exc:
                self.reply(t,False,reason=str(exc))
                return False
            return True
        speed = float(np.linalg.norm(vel[:2]))
        feet = [l.world_pose(ecm).pos().z() for l in host.feet]
        ready = (not host.fault and not host.obstacle_contacts and not host.arms.held
                 and host.arms.phase=='idle' and rot[2,2]>.955 and speed<.08 and abs(omega[2])<.2
                 and host.support_contacts>=2 and all(.012<z<.065 for z in feet)
                 and math.dist(p[:2],self.target[:2])<.13
                 and abs(math.remainder(yaw-self.target[2],2*math.pi))<.15)
        if ready:
            if self.quiet is None:
                self.quiet=t
        else:
            self.quiet=None
        stable=self.quiet is not None and t-self.quiet>=.45
        if not stable and t-self.start<6.:
            return False
        if stable and self.cross_floor:
            # Grant only this specific return to the configured spawn plus
            # rollback to origin. The ordinary portal checks still verify both.
            host.portal.origin = (host.course_floor,[*p[:2],yaw])
            host.portal.destination = host.portal.origin
            host.portal.allowed = [dict(target_scene=self.initial, arrival=self.catalog[self.initial]['spawn'])]
        else:
            host.portal.locked = host.arms.portal_locked = False
        host.portal.clear_commands(host)
        self.reply(t,stable,reason='' if stable else '复位后未测得持续稳定支撑，请选择脱困或返回出生点',
                   scene=host.course_floor, origin=self.origin, target=self.target,
                   position=p.tolist(), yaw=yaw, feet_z=feet, speed=speed, up=float(rot[2,2]),
                   support_contacts=host.support_contacts, contacts_before=self.before_contacts,
                   contacts_after=host.obstacle_contacts, released=self.was_held, held=host.arms.held)
        return False
