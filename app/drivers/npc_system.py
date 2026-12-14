"""Kinematic pedestrian bodies, paced by the simulation clock."""
import json
import math
import time
from gz.sim8 import Link, Model
from gz.math7 import Pose3d
from gz.transport13 import Node
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.odometry_pb2 import Odometry
from codex_g1.pedestrians import RADIUS, WalkingRoute


class Pedestrian:
    def configure(self, entity, sdf, ecm, event_mgr):
        self.model = Model(entity)
        self.body = Link(self.model.canonical_link(ecm))
        self.observed = None
        self.spec = json.loads(sdf.get_string('route_json'))
        self.route = WalkingRoute(self.spec)
        self.node = Node()
        self.pub = self.node.advertise('/district/npc_state', StringMsg)
        self.enabled = self.spec.get('enabled', True)
        self.visible = self.enabled
        self.node.subscribe(Boolean, '/district/npcs_enabled', self.toggle)
        self.robot = None
        self.node.subscribe(Odometry, '/model/g1/odometry', self.robot_state)
        self.previous = None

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
        if not self.enabled:
            self.visible = False
        elif not self.visible and robot_xy is not None:
            xy, _ = self.route.point(self.route.distance)
            self.visible = math.dist(xy, robot_xy) > 1.1
        vehicle = self.spec.get('kind') == 'vehicle'
        advance = min(.1, max(0., dt))
        if vehicle and robot_xy:
            center, heading = self.route.point(self.route.distance)
            dx,dy = robot_xy[0]-center[0], robot_xy[1]-center[1]
            ahead = dx*math.cos(heading)+dy*math.sin(heading)
            lateral = abs(dy*math.cos(heading)-dx*math.sin(heading))
            if 0 < ahead < 4.7 and lateral < 1.65:
                advance = 0.
        xy, yaw, velocity, state = self.route.step(advance, robot_xy, self.visible)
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
            sim_time=t, enabled=visible, behavior=state, yielding=state=='yielding'))))


def get_system():
    return Pedestrian()
