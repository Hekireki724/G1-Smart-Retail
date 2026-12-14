"""Drive the rendered skeleton with the actual position of its collision model."""
from datetime import timedelta
import math

from gz.math7 import Pose3d
from gz.sim8 import Actor, Link, Model, World, world_entity


class WalkingSkin:
    def configure(self, entity, sdf, ecm, event_mgr):
        self.actor = Actor(entity)
        self.street = set(sdf.get_string('street_models').split())
        self.world = World(world_entity(ecm))
        self.names = sdf.get_string('models').split()
        self.hidden = Pose3d(0, 0, -90, 0, 0, 0)
        self.actor.set_trajectory_pose(ecm, self.hidden)
        self.current = None
        self.last_xy = None
        self.distance = 0.
        self.next = 0.

    def pre_update(self, info, ecm):
        t = info.sim_time.total_seconds()
        if info.paused or t < self.next:
            return
        self.next = t + .048
        if self.current is None or not Model(self.current).valid(ecm):
            self.current = None
            self.last_xy = None
            self.actor.set_trajectory_pose(ecm, self.hidden)
            for name in self.names:
                entity = self.world.model_by_name(ecm, name)
                if entity:
                    self.current = entity
                    self.stride = .86 if name in self.street else .57
                    self.distance = 0.
                    self.actor.set_animation_name(ecm, 'shop')
                    break
        if self.current is None:
            if self.last_xy is not None:
                self.actor.set_trajectory_pose(ecm, self.hidden)
            self.last_xy = None
            return
        pose = Link(Model(self.current).canonical_link(ecm)).world_pose(ecm)
        if pose is None:
            return
        xy = (pose.x(), pose.y())
        if self.last_xy:
            step = math.dist(xy, self.last_xy)
            if step < .3:
                self.distance += step
        self.last_xy = xy
        self.actor.set_trajectory_pose(ecm, Pose3d(*xy, 1.0, 0, 0, pose.yaw()))
        self.actor.set_animation_time(ecm, timedelta(seconds=(self.distance % self.stride) / self.stride))


def get_system():
    return WalkingSkin()
