"""Physics-joint actuation for the constrained planar G1."""
import math

from gz.sim8 import Joint, Link


class LockedBase:
    def __init__(self, model, ecm):
        self.axes = [Joint(model.joint_by_name(ecm, name)) for name in
                     ('world_to_x','x_to_y','y_to_pelvis','planar_support')]
        self.rail = Link(model.link_by_name(ecm,'planar_x'))
        if not all(axis.valid(ecm) for axis in self.axes) or not self.rail.valid(ecm):
            raise RuntimeError('Locked G1 has no physical planar base')
        for axis in self.axes:
            axis.enable_position_check(ecm,True)
            axis.enable_velocity_check(ecm,True)

    def drive(self, ecm, yaw, command):
        heading = yaw - self.rail.world_pose(ecm).rot().yaw()
        forward, lateral, turn = command
        c, s = math.cos(heading), math.sin(heading)
        for joint, speed in zip(self.axes, (forward*c-lateral*s, forward*s+lateral*c, turn)):
            joint.set_velocity(ecm, [float(speed)])

    def relocate(self, ecm, base_pose, arrival):
        x, y, yaw = arrival
        dx, dy = x-base_pose.pos().x(), y-base_pose.pos().y()
        heading = self.rail.world_pose(ecm).rot().yaw()
        c, s = math.cos(heading), math.sin(heading)
        delta = (dx*c+dy*s, -dx*s+dy*c,
                 math.remainder(yaw-base_pose.rot().yaw(), 2*math.pi), .786-base_pose.pos().z())
        for joint, offset in zip(self.axes,delta):
            joint.reset_position(ecm, [joint.position(ecm)[0]+offset])
            joint.reset_velocity(ecm,[0.])
        self.drive(ecm,yaw,(0.,0.,0.))

    def positions(self, ecm):
        return [axis.position(ecm)[0] for axis in self.axes]
