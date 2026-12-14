"""Follow the real d435 link with a display sensor that survives robot respawns."""
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.sim8 import Link, Model, World, world_entity
from gz.transport13 import Node
from codex_g1.camera_profiles import HEAD_LINK, HEAD_TRACKING_TOPIC


def store_pose(message, name, pose):
    row=message.pose.add(name=name)
    pos,rot=pose.pos(),pose.rot()
    row.position.x,row.position.y,row.position.z=pos.x(),pos.y(),pos.z()
    row.orientation.w,row.orientation.x,row.orientation.y,row.orientation.z=rot.w(),rot.x(),rot.y(),rot.z()


class HeadCameraSystem:
    def configure(self,entity,sdf,ecm,event_mgr):
        self.display=Model(entity)
        self.mount=Link(self.display.link_by_name(ecm,HEAD_LINK))
        self.world=World(world_entity(ecm))
        self.robot=None
        self.eye=None
        self.node=Node()
        self.tracking=self.node.advertise(HEAD_TRACKING_TOPIC,Pose_V)
        self.next_update=0.

    def pre_update(self,info,ecm):
        if info.paused:return
        stamp=info.sim_time.total_seconds()
        if stamp+1e-9<self.next_update:return
        self.next_update=stamp+.008
        if self.robot is None or not self.robot.valid(ecm) or self.eye is None or not self.eye.valid(ecm):
            entity=self.world.model_by_name(ecm,'g1')
            self.robot=Model(entity) if entity else None
            link=self.robot.link_by_name(ecm,'d435_link') if self.robot else None
            self.eye=Link(link) if link else None
        report=Pose_V()
        ns=round(stamp*1e9)
        report.header.stamp.sec,report.header.stamp.nsec=divmod(ns,1_000_000_000)
        if self.eye is not None and self.eye.valid(ecm):
            actual=self.eye.world_pose(ecm)
            observed=self.mount.world_pose(ecm)
            if actual is not None and observed is not None:
                self.display.set_world_pose_cmd(ecm,actual)
                # Both poses are measured links, allowing the receiver to reject a stale
                # mount while Gazebo applies a command or a floor loads a new G1 entity.
                store_pose(report,f'g1/{self.robot.entity()}/d435_link',actual)
                store_pose(report,HEAD_LINK,observed)
        self.tracking.publish(report)


def get_system():
    return HeadCameraSystem()
