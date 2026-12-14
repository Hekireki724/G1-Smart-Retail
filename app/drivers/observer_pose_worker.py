"""Run the blocking Gazebo observer pose call independently of both video streams."""
import json
import math
import sys

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_pb2 import Pose
from gz.transport13 import Node


def camera_pose(state):
    az = float(state['az'])
    el = max(0.12, min(1.56, float(state['el'])))
    radius = max(2.0, min(35.0, float(state['radius'])))
    tx, ty, tz = [float(v) for v in state['target']]
    pose = Pose(name='g1_observer_camera')
    pose.position.x = tx + radius * math.cos(el) * math.cos(az)
    pose.position.y = ty + radius * math.cos(el) * math.sin(az)
    pose.position.z = tz + radius * math.sin(el)
    yaw, pitch = az + math.pi, el
    pose.orientation.x = -math.sin(pitch / 2) * math.sin(yaw / 2)
    pose.orientation.y = math.sin(pitch / 2) * math.cos(yaw / 2)
    pose.orientation.z = math.cos(pitch / 2) * math.sin(yaw / 2)
    pose.orientation.w = math.cos(pitch / 2) * math.cos(yaw / 2)
    return pose


def serve():
    node = Node()
    for line in sys.stdin:
        try:
            request = camera_pose(json.loads(line))
            ok, result = node.request('/world/classroom/set_pose/blocking', request, Pose, Boolean, 3000)
            if not ok or not result.data:
                raise RuntimeError('Gazebo observer pose was not acknowledged')
            reply = {'applied': True}
        except (ValueError, KeyError, RuntimeError) as exc:
            reply = {'error': str(exc)}
        print(json.dumps(reply), flush=True)


if __name__ == '__main__':
    serve()
