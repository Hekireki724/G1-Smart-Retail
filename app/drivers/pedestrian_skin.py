"""Drive the rendered skeleton with the actual position of its collision model."""
from datetime import timedelta
import json
import math

from gz.math7 import Pose3d
from gz.sim8 import Actor, Link, Model, World, world_entity
from codex_g1.crowd_appearance import GaitClock


class WalkingSkin:
    def __init__(self, entity, ecm, world, slot, models, street):
        self.actor = Actor(entity)
        self.street = set(street)
        self.slot = slot
        self.world = world
        self.names = models
        self.hidden = Pose3d(0, 0, -90, 0, 0, 0)
        self.actor.set_trajectory_pose(ecm, self.hidden)
        self.current = None

    def update(self, t, ecm):
        if self.current is None or not Model(self.current).valid(ecm):
            self.current = None
            self.actor.set_trajectory_pose(ecm, self.hidden)
            for name in self.names:
                entity = self.world.model_by_name(ecm, name)
                if entity:
                    self.current = entity
                    self.clock = GaitClock(self.slot, name in self.street)
                    self.actor.set_animation_name(ecm, 'shop')
                    break
        if self.current is None:
            return
        pose = Link(Model(self.current).canonical_link(ecm)).world_pose(ecm)
        if pose is None:
            self.actor.set_trajectory_pose(ecm, self.hidden)
            return
        x, y, yaw = pose.x(), pose.y(), pose.yaw()
        if x > 250 or not all(map(math.isfinite,(x,y,yaw))):
            self.actor.set_trajectory_pose(ecm, self.hidden)
            self.clock.reset()
            return
        clock = self.clock.sample(t, (x,y), yaw)
        dx, dy, dz = self.clock.displacement(clock)
        c, s = math.cos(yaw), math.sin(yaw)
        rendered = Pose3d(x + c*dx - s*dy, y + s*dx + c*dy, 1.+dz, 0, 0, yaw)
        self.actor.set_trajectory_pose(ecm, rendered)
        self.actor.set_animation_time(ecm, timedelta(seconds=clock))


class SkinSystem:
    def configure(self, entity, sdf, ecm, event_mgr):
        self.world = World(world_entity(ecm))
        self.skins = []
        self.pending = {}
        if entity == self.world.entity():
            self.pending = dict(enumerate(json.loads(sdf.get_string('slots_json'))))
        else:
            self.skins.append(WalkingSkin(entity, ecm, self.world, int(sdf.get_string('slot')),
                                          sdf.get_string('models').split(),
                                          sdf.get_string('street_models').split()))
        self.next = 0.

    def pre_update(self, info, ecm):
        t = info.sim_time.total_seconds()
        if info.paused or 0 < self.next-t < .05:
            return
        self.next = t + .024
        for i, spec in list(self.pending.items()):
            actor = self.world.actor_by_name(ecm, spec['actor'])
            if actor:
                self.skins.append(WalkingSkin(actor, ecm, self.world, i, spec['models'], spec['street']))
                del self.pending[i]
        for skin in self.skins:
            skin.update(t, ecm)


def get_system():
    return SkinSystem()
