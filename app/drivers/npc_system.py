"""Kinematic pedestrian bodies, paced by the simulation clock."""
import json
import math
import time
from gz.sim8 import Link, Model, World, world_entity
from gz.math7 import Pose3d
from gz.transport13 import Node
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.odometry_pb2 import Odometry
from codex_g1.pedestrians import RADIUS, neighbor_specs, route_for


class Pedestrian:
    def configure(self, entity, sdf, ecm, event_mgr):
        self.model = Model(entity)
        self.body = Link(self.model.canonical_link(ecm))
        self.observed = None
        self.spec = json.loads(sdf.get_string('route_json'))
        self.route = route_for(self.spec)
        self.world = World(world_entity(ecm))
        self.peers = neighbor_specs(self.spec)
        self.links = {}
        self.node = Node()
        self.pub = self.node.advertise('/district/npc_state', StringMsg)
        self.enabled = self.spec.get('enabled', True)
        self.visible = self.enabled
        self.node.subscribe(Boolean, '/district/npcs_enabled', self.toggle)
        self.robot = None
        self.node.subscribe(Odometry, '/model/g1/odometry', self.robot_state)
        self.previous = None

    def neighbors(self, ecm):
        # Read the local ECM directly. Do not wait for transport callbacks or use
        # wall-clock telemetry from another scene to move a collision body.
        rows = []
        for name, car in self.peers:
            if name not in self.links:
                entity = self.world.model_by_name(ecm, 'npc_'+name)
                if not entity:
                    continue
                model = Model(entity)
                self.links[name] = model, Link(model.canonical_link(ecm))
            model, link = self.links[name]
            if not model.valid(ecm):
                del self.links[name]
                continue
            pose = link.world_pose(ecm)
            if pose is not None and pose.x() < 250:
                rows.append((name, (pose.x(),pose.y()), pose.yaw(), car))
        return rows

    def toggle(self, msg):
        self.enabled = bool(msg.data)

    def robot_state(self, msg):
        self.robot = (time.monotonic(), (msg.pose.position.x, msg.pose.position.y))

    def pre_update(self, info, ecm):
        if info.paused:
            return
        t = info.sim_time.total_seconds()
        dt = 0 if self.previous is None else t-self.previous
        if self.previous is not None and 0 <= dt < .048:
            return
        self.previous = t
        robot = self.robot
        robot_xy = robot[1] if robot and time.monotonic()-robot[0] <= 3 else None
        # After re-enabling the crowd, wait until a parked G1 clears this body.
        peers = self.neighbors(ecm) if self.enabled else []
        if not self.enabled:
            self.visible = False
        elif not self.visible and robot_xy is not None:
            xy, _ = self.route.pose
            car = self.spec.get('kind') == 'vehicle'
            self.visible = (math.dist(xy, robot_xy) > (3.0 if car else 1.1)
                            and all(math.dist(xy, p) > (2.31 if car else RADIUS)
                                    + (2.31 if other_car else RADIUS) + .1
                                    for _,p,_,other_car in peers))
        vehicle = self.spec.get('kind') == 'vehicle'
        advance = min(.1, max(0., dt))
        xy, yaw, velocity, state = self.route.step(advance, robot_xy, self.visible, peers)
        x = xy[0] if self.visible else 500+xy[0]
        self.model.set_world_pose_cmd(ecm, Pose3d(x, xy[1], 0, 0, 0, yaw))
        pose = self.body.world_pose(ecm)
        if pose is None:
            return
        actual=(pose.x(),pose.y())
        visible=self.visible and math.dist(actual,xy)<.20
        velocity=(0.,0.)
        if visible and self.observed is not None and 0<dt<=.1:
            velocity=tuple((a-b)/dt for a,b in zip(actual,self.observed))
        self.observed=actual if visible else None
        self.pub.publish(StringMsg(data=json.dumps(dict(
            id=self.spec['id'], scene_id=self.spec['scene_id'], position=actual, velocity=velocity,
            radius=2.31 if vehicle else RADIUS, kind=self.spec.get('kind', 'pedestrian'),
            destination=getattr(self.route,'goal',None),
            sim_time=t, enabled=visible, behavior=state, yielding=state=='yielding'))))


def get_system():
    return Pedestrian()
