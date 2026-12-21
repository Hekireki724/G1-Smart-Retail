"""Two seven-axis arms of the 29-DOF G1, in SDK motor order on each side.

The axes are shoulder pitch, roll and yaw, elbow, then wrist roll, pitch and
yaw. Forward and inverse kinematics use torso coordinates, with X forward,
Y left and Z up. The palm offset is in the wrist-yaw link frame. Positions are
in metres, angles in radians, masses in kilograms and torques in newton-metres.
Gravity compensation uses measured Gazebo link poses in the world frame.
"""
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np


JOINTS = (
    'shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow',
    'wrist_roll', 'wrist_pitch', 'wrist_yaw',
)
MODEL = Path(__file__).resolve().parents[1] / 'runtime/locomotion/models/g1_walking.sdf'
PALM = np.array([.116, 0., .005])


def rpy_matrix(roll, pitch, yaw):
    sr, sp, sy = np.sin((roll, pitch, yaw))
    cr, cp, cy = np.cos((roll, pitch, yaw))
    return np.array([
        [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
        [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
        [-sp, cp*sr, cp*cr],
    ])


class ArmChain:
    elbow_offset = .208

    def __init__(self, model, side):
        self.sign = 1 if side == 'left' else -1
        self.names = [f'{side}_{joint}_joint' for joint in JOINTS]
        self.origins = []
        self.rotations = []
        self.com = []
        self.masses = []
        axes = []
        limits = []
        parent = 'torso_link'
        for name in self.names:
            joint = model.find(f"joint[@name='{name}']")
            child = joint.findtext('child')
            link = model.find(f"link[@name='{child}']")
            pose = link.find('pose')
            if joint.findtext('parent') != parent or pose.get('relative_to') != parent:
                raise ValueError('Unexpected arm chain at ' + name)
            transform = np.fromstring(pose.text, sep=' ')
            self.origins.append(transform[:3])
            self.rotations.append(rpy_matrix(*transform[3:]))
            axes.append(np.fromstring(joint.findtext('axis/xyz'), sep=' '))
            limits.append([float(joint.findtext('axis/limit/lower')),
                           float(joint.findtext('axis/limit/upper'))])
            inertial = link.find('inertial')
            self.com.append(np.fromstring(inertial.findtext('pose'), sep=' ')[:3])
            self.masses.append(float(inertial.findtext('mass')))
            parent = child

        hand_link = model.find(f"link[@name='{side}_wrist_yaw_link']")
        visual = next(
            part for part in hand_link.findall('visual')
            if 'rubber_hand' in (part.findtext('geometry/mesh/uri') or '')
        )
        stl = Path(visual.findtext('geometry/mesh/uri').removeprefix('file://'))
        facet_dtype = [('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')]
        facets = np.fromfile(stl, offset=84, dtype=facet_dtype)
        vertices = np.unique(facets['vertices'].reshape(-1, 3), axis=0)
        visual_pose = np.fromstring(visual.findtext('pose'), sep=' ')
        self.hand_surface = vertices @ rpy_matrix(*visual_pose[3:]).T + visual_pose[:3]

        self.axes = np.array(axes)
        self.skews = np.array([
            [[0., -z, y], [z, 0., -x], [-y, x, 0.]] for x, y, z in self.axes
        ])
        self.skew_squares = self.skews @ self.skews
        self.limits = np.array(limits)
        self.last = None

    def gravity_torques(self, actual_frames, palm, held, payload_mass=.32):
        """Project each downstream mass's gravity compensation onto the joint axis."""
        origins = np.asarray([point for point, _ in actual_frames])
        rotations = np.asarray([rotation for _, rotation in actual_frames])
        centers = origins + np.einsum('ijk,ik->ij', rotations, self.com)
        axes = np.einsum('ijk,ik->ij', rotations, self.axes)

        # Entry [i,j] describes link j about joint i. Crossing the lever with
        # a unit upward force gives (dy, -dx, 0) in world coordinates.
        levers = centers[None, :, :] - origins[:, None, :]
        moments = np.stack((levers[:, :, 1], -levers[:, :, 0], np.zeros((7, 7))), axis=2)
        moments_on_axes = np.einsum('ijk,ik->ij', moments, axes)
        weights = np.array(self.masses) * 9.81
        distal_weights = np.triu(np.broadcast_to(weights, (7, 7)))
        torque = np.sum(moments_on_axes * distal_weights, axis=1)
        if held:
            # Both hands share the measured SKU load.
            palm_moments = np.cross(palm - origins, [0, 0, .5 * payload_mass * 9.81])
            torque += np.sum(palm_moments * axes, axis=1)
        return torque

    def frames(self, q):
        """Return joint origins, joint axes and wrist orientation in the torso frame."""
        origin = np.zeros(3)
        orientation = np.eye(3)
        points = []
        axes = []
        # Rodrigues' formula for the seven independent local rotations.
        joint_turns = (np.eye(3) + np.sin(q)[:, None, None] * self.skews
                       + (1. - np.cos(q))[:, None, None] * self.skew_squares)
        for offset, mount, axis, turn in zip(self.origins, self.rotations, self.axes, joint_turns):
            origin = origin + orientation @ offset
            orientation = orientation @ mount
            points.append(origin)
            axes.append(orientation @ axis)
            orientation = orientation @ turn
        return np.array(points), np.array(axes), orientation

    def objective(self, q, target):
        points, axes, hand = self.frames(q)
        palm = points[-1] + hand @ PALM
        palm_jacobian = np.cross(axes, palm - points).T

        # Only the three shoulder joints move the elbow. Keep it on the same
        # side of the body while the hands converge on the carton.
        elbow = points[3]
        elbow_error = self.sign * self.elbow_offset - elbow[1]
        elbow_jacobian = np.zeros(7)
        elbow_jacobian[:3] = np.cross(axes[:3], elbow - points[:3])[:, 1]

        # Wrist +Y aligns with torso +Y on both sides. Applying the signs of
        # the two hands then gives opposing palms. Wrist +X points forward.
        desired_y = np.array([0., 1., 0.])
        desired_x = np.array([1., 0., 0.])
        position_and_orientation = np.r_[target - palm,
                                         .20 * (desired_y - hand[:, 1]),
                                         .10 * (desired_x - hand[:, 0]),
                                         .95 * elbow_error]
        geometric_jacobian = np.vstack((palm_jacobian,
                                        .20 * np.cross(axes, hand[:, 1]).T,
                                        .10 * np.cross(axes, hand[:, 0]).T,
                                        .95 * elbow_jacobian))

        # Resolve the extra wrist axes toward a natural outward-elbow branch.
        reference = np.array([-.9, .40*self.sign, -.70*self.sign, .30, -.7*self.sign, 0., 0.])
        weights = np.array([.012, .010, .021, .010, .016, .075, .095])
        residual = np.r_[position_and_orientation, weights * (reference - q)]
        jacobian = np.vstack((geometric_jacobian, np.diag(weights)))
        return residual, jacobian

    def solve(self, target, current, initial=False):
        lower, upper = self.limits.T
        seeds = [self.last if self.last is not None else current]
        if initial or self.last is None:
            for pitch, elbow in ((-.8, .6), (-1.4, .9), (-1.8, 1.1)):
                seeds.append(np.array([pitch, .32*self.sign, -.30*self.sign, elbow, 0., 0., 0.]))
        iterations = 20 if len(seeds) > 1 else 5
        best_score = None
        best_joints = None
        for seed in seeds:
            q = np.clip(seed, lower, upper)
            for _ in range(iterations):
                residual, jacobian = self.objective(q, target)
                system = jacobian.T @ jacobian + .0008 * np.eye(7)
                step = np.linalg.solve(system, jacobian.T @ residual)
                if max(abs(step)) < .001:
                    break
                limited_step = np.clip(step, -.16, .16)
                q = np.clip(q + limited_step, lower, upper)

            residual, _ = self.objective(q, target)
            # Match the upstream multi-seed pinch. Prefer a geometric fit and
            # penalize a large jump away from the measured posture.
            score = np.linalg.norm(residual) + .0007 * np.linalg.norm(q - current)
            if best_score is None or score < best_score:
                best_score = score
                best_joints = q
        self.last = best_joints
        return self.last.copy()


def load_chains():
    model = ET.parse(MODEL).find('model')
    return [ArmChain(model, side) for side in ('left', 'right')]
