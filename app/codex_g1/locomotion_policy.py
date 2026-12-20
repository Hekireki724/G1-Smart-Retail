"""Unitree G1 velocity policy: explicit SDK joint order and per-term history."""
from collections import deque
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import onnxruntime as ort
import yaml
from .adaptive_speed import load_config

ROOT = Path(__file__).resolve().parents[1]
POLICY_DIR = ROOT / 'locomotion/policies/unitree_g1_29'

def rotation_matrix(wxyz):
    w,x,y,z = np.asarray(wxyz,dtype=float)
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]], dtype=float)

class LocomotionPolicy:
    def __init__(self, *, inference=True):
        self.cfg = yaml.safe_load((POLICY_DIR/'deploy.yaml').read_text())
        model = ET.parse(ROOT/'locomotion/vendor/g1_29dof.xml')
        self.names = [x.get('joint') for x in model.findall('actuator/motor')]
        joints = {j.get('name'):j for j in model.findall('.//joint')}
        self.limits = np.array([max(abs(float(x)) for x in joints[n].get('actuatorfrcrange').split()) for n in self.names])
        self.order = np.asarray(self.cfg['joint_ids_map'],dtype=int)
        self.default_policy = np.asarray(self.cfg['default_joint_pos'],dtype=float)
        self.default = np.zeros(29)
        self.default[self.order] = self.default_policy
        # Official deployment gains use SDK motor order, whereas observations use joint_ids_map.
        self.kp = np.asarray(self.cfg['stiffness'],dtype=float)
        self.kd = np.asarray(self.cfg['damping'],dtype=float)
        self.dt = float(self.cfg['step_dt'])
        self.action_scale = np.asarray(self.cfg['actions']['JointPositionAction']['scale'],dtype=float)
        self.action_offset = np.asarray(self.cfg['actions']['JointPositionAction']['offset'],dtype=float)
        if inference:
            options = ort.SessionOptions()
            options.intra_op_num_threads=1
            options.inter_op_num_threads=1
            self.session = ort.InferenceSession(str(POLICY_DIR/'policy.onnx'),
                sess_options=options,providers=['CPUExecutionProvider'])
            self.input_name=self.session.get_inputs()[0].name
            assert self.session.get_inputs()[0].shape[-1] == 480
        self.history={}
        self.mirrored=False
        self.mirror_order=np.array([*range(6,12),*range(0,6),12,13,14,*range(22,29),*range(15,22)])
        self.mirror_sign=np.array([-1. if ('_roll_' in n or '_yaw_' in n) else 1. for n in self.names])
        self.action=np.zeros(29)
        self.target=self.default.copy()
        self.last_observation=None
        assert sorted(self.order.tolist()) == list(range(29))

    def step(self,q,qd,quaternion,angular_velocity_body,command,*,mirror=False):
        q=np.asarray(q);qd=np.asarray(qd)
        rotation=rotation_matrix(quaternion)
        gravity=rotation.T@np.array([0.,0.,-1.])
        angular_velocity_body=np.asarray(angular_velocity_body)
        command=np.asarray(command)
        if bool(mirror)!=self.mirrored:
            self.history.clear()
            # The actuator target includes the manipulation servo. Reflect
            # the network's own preceding action between the two frames.
            # Reflection is its own inverse.
            previous=np.empty_like(self.target)
            previous[self.order]=self.action*self.action_scale+self.action_offset
            canonical=previous[self.mirror_order]*self.mirror_sign
            self.action=(canonical[self.order]-self.action_offset)/self.action_scale
            self.mirrored=bool(mirror)
        if mirror:
            # Sagittal reflection: polar y flips, axial x/z flip, paired motors swap.
            q=q[self.mirror_order]*self.mirror_sign
            qd=qd[self.mirror_order]*self.mirror_sign
            gravity=gravity*np.array([1.,-1.,1.])
            angular_velocity_body=angular_velocity_body*np.array([-1.,1.,-1.])
            command=command*np.array([1.,-1.,-1.])
        values={
            'base_ang_vel':np.asarray(angular_velocity_body),
            'projected_gravity':gravity,
            'velocity_commands':np.asarray(command),
            'joint_pos_rel':q[self.order]-self.default_policy,
            'joint_vel_rel':qd[self.order],
            'last_action':self.action}
        terms=[]
        for name,cfg in self.cfg['observations'].items():
            value=values[name].copy()
            if cfg.get('clip') is not None:
                value=np.clip(value,*cfg['clip'])
            value=value*np.asarray(cfg['scale'])
            if name not in self.history:
                self.history[name]=deque([value.copy() for _ in range(cfg['history_length'])],maxlen=cfg['history_length'])
            else:
                self.history[name].append(value.copy())
            terms.extend(self.history[name])
        obs=np.concatenate(terms).astype(np.float32)[None,:]
        assert obs.shape==(1,480)
        action=self.session.run(None,{self.input_name:obs})[0].reshape(29)
        if not np.all(np.isfinite(action)):
            raise RuntimeError('Non-finite locomotion action')
        self.action=action.astype(float)
        self.last_observation=obs
        canonical=np.zeros(29)
        canonical[self.order]=self.action*self.action_scale+self.action_offset
        self.target=canonical[self.mirror_order]*self.mirror_sign if mirror else canonical
        return self.target.copy()

    def torque(self,q,qd):
        return np.clip(self.kp*(self.target-np.asarray(q))-self.kd*np.asarray(qd),
                       -self.limits,self.limits)

class VelocityTracker:
    """Compensate policy speed bias using measured base velocity; no base forces."""
    def __init__(self, max_linear=None):
        cfg=load_config()
        self.max_linear=float(cfg['max_linear'] if max_linear is None else max_linear)
        self.policy_forward_max=float(cfg['policy_forward_max'])
        self.anchor=None
        self.yaw_integral=0.
        self.linear_integral=np.zeros(2)
        self.was_moving=False
        self.last_yaw_command=0.
        self.heading_anchor=None
        self.line_anchor=None
        self.approach_yaw_integral=0.
        self.filtered_yaw_rate=0.

    def command(self,desired,position,quaternion,velocity_world,omega_body,dt, *,
                loaded_stop=False,transfer_stop=False,turn_center=None,loaded_approach=False,
                pickup_error=None,checkout_error=None,checkout_speed_limit=None,staging_step=False,empty_pivot=False,street_stop=False):
        desired=np.clip(np.asarray(desired,dtype=float),[-self.max_linear,-.2,-.3],[self.max_linear,.2,.3])
        rotation=rotation_matrix(quaternion)
        initial_integral=self.linear_integral.copy()
        if turn_center is not None and self.anchor is not None and rotation[2,2]<.982:
            # Under pitch, a far fixed anchor pulls the pelvis beyond the feet.
            offset=self.anchor-turn_center
            self.anchor=turn_center+offset*min(1.,.075/max(1.e-9,np.linalg.norm(offset)))
        yaw=np.arctan2(rotation[1,0],rotation[0,0])
        c,s=np.cos(yaw),np.sin(yaw)
        planar=np.array([[c,-s],[s,c]])
        velocity=np.asarray(velocity_world)[:2]
        command=desired.copy()
        # Once the loaded body is escaping its support, the old stop point
        # must not ask the gait to take large steps back against that motion.
        if transfer_stop:
            xy = np.asarray(position)[:2]
            offset = self.anchor-xy if self.anchor is not None else np.zeros(2)
            self.anchor = xy + offset*min(1.,.025/max(np.linalg.norm(offset),1.e-9))
            self.linear_integral *= .80
        moving=np.linalg.norm(desired[:2])>=.01
        if (not moving and abs(desired[2])>=.005 and abs(self.last_yaw_command)<.005):
            self.anchor=np.asarray(position)[:2].copy()
            self.linear_integral[:]=0.
        if moving!=self.was_moving:self.linear_integral[:]=0.
        self.was_moving=moving
        target_world=planar@desired[:2]
        if moving and abs(desired[2])<.005:
            if self.line_anchor is None:
                self.line_anchor=np.asarray(position)[:2].copy()
                self.line_yaw=float(yaw)
            normal=np.array([-np.sin(self.line_yaw),np.cos(self.line_yaw)])
            lateral_error=float(normal@(np.asarray(position)[:2]-self.line_anchor))
            target_world-=normal*float(np.clip(.8*lateral_error,-.20,.20))
        else:
            self.line_anchor=None
        if pickup_error is not None:
            # The shelf faces south. Track its actual X centerline through the
            # step, independently of the heading correction and arm IK.
            target_world[0] = np.clip(-1.65*pickup_error-.30*velocity[0],-.15,.15)
        if checkout_error is not None:
            target_world[0] = np.clip(-1.45*checkout_error-.27*velocity[0],-.09,.09)
            if checkout_speed_limit is not None:
                # The lidar budget applies to the combined forward/lateral
                # velocity after adding the checkout centerline correction.
                target_world *= min(1.,checkout_speed_limit/max(np.linalg.norm(target_world),1.e-9))
        if not moving:
            if self.anchor is None:self.anchor=np.asarray(position)[:2].copy()
            target_world+=1.2*(self.anchor-np.asarray(position)[:2])
        else:
            self.anchor=None
        error_world=target_world-velocity
        next_integral = np.clip(self.linear_integral+.8*error_world*dt,-.4,.4)
        feedback = target_world+.5*error_world+next_integral
        # Only the physical blue-table handoff sets loaded_stop. Limit the
        # standstill correction before it reaches the neural gait, and freeze
        # integration while it is saturated instead of storing another lunge.
        if loaded_stop and np.linalg.norm(desired) < .01 and np.linalg.norm(feedback) > .24:
            feedback = target_world+.5*error_world+self.linear_integral
            feedback *= min(1., .24/max(np.linalg.norm(feedback),1.e-9))
        else:
            self.linear_integral = next_integral
        command[:2] = planar.T@feedback
        if desired[2]*self.last_yaw_command<0:self.yaw_integral=0.
        self.last_yaw_command=float(desired[2])
        if abs(desired[2])<.005:
            self.yaw_integral=0.
            if moving:
                if self.heading_anchor is None:self.heading_anchor=float(yaw)
                error=(self.heading_anchor-yaw+np.pi)%(2*np.pi)-np.pi
                command[2]=float(np.clip(1.8*error-.6*float(omega_body[2]),-.2,.2))
            else:
                self.heading_anchor=None
                command[2]=0.
        else:
            self.heading_anchor=None
            error=desired[2]-float(omega_body[2])
            # After a sustained small steering error, the carry PI can
            # otherwise feed an almost full pivot into the final slow step.
            # Limit yaw feedback only on the cross-aisle checkout approach.
            trimming = staging_step and moving
            bound = .10 if trimming else .35
            self.yaw_integral=float(np.clip(self.yaw_integral+1.5*error*dt,-bound,bound))
            command[2]=2.*desired[2]+error+self.yaw_integral
            if trimming:
                command[2]=np.clip(command[2],-.48,.48)
        command = np.clip(command,[-.5,-.3,-.8],[self.policy_forward_max,.3,.8])
        if transfer_stop:
            command[:2] *= min(1.,.13/max(np.linalg.norm(command[:2]),1.e-9))
        if turn_center is not None:
            # A station pivot is a yaw request. Accumulating the entire
            # stance offset as forward PI feedback can plant both feet
            # even with saturated yaw. Bound the policy input and bleed
            # the integral only during these measured, stationary turns.
            turning = abs(desired[2]) >= .005
            limit = .205 if turning else .23
            if turning:
                self.linear_integral *= .95
            magnitude=np.linalg.norm(command[:2])
            if magnitude>limit:
                command[:2]*=limit/magnitude
                self.linear_integral=initial_integral*.997
            self.linear_integral=np.clip(self.linear_integral,-.21,.21)
        if empty_pivot and not moving and abs(desired[2])>=.005:
            # Keep lateral balance authority, but prevent the old anchor
            # from demanding a long fore/aft step as the pelvis rotates.
            # Freeze only the saturated component in the current body frame.
            if abs(command[0]) > .205:
                command[0] = np.clip(command[0], -.205, .205)
                delta = self.linear_integral - initial_integral
                self.linear_integral -= planar[:,0] * (planar[:,0] @ delta)
        if loaded_approach or pickup_error is not None:
            # Footfalls give the raw yaw rate short alternating spikes. Only
            # integrate tracking error that can still change the limited output.
            self.filtered_yaw_rate+=dt/(.18+dt)*(float(omega_body[2])-self.filtered_yaw_rate)
            desired_yaw=float(desired[2])
            error=desired_yaw-self.filtered_yaw_rate
            if abs(desired_yaw)<.005 or desired_yaw*self.approach_yaw_integral<0.:
                self.approach_yaw_integral=0.
            integral=(float(np.clip(self.approach_yaw_integral+.65*error*dt,-.09,.09))
                      if abs(desired_yaw)>=.005 else 0.)
            proportional=2.1*desired_yaw+.48*error
            if abs(proportional+integral)<=.38 or (proportional+integral)*error<=0.:
                self.approach_yaw_integral=integral
            command[2]=np.clip(proportional+self.approach_yaw_integral,-.38,.38)
            self.yaw_integral=0.
            forward_limit=min(.29,max(.17,.13+1.35*desired[0]))
            bounded=np.clip(command[:2],[-.15,-.105],[forward_limit,.105])
            if pickup_error is not None:
                # An unloaded wide-stance G1 requires a larger initial step.
                # Limit both the integral and its release at the shelf face.
                bounded = np.clip(command[:2],[-.15,-.21],[.40,.21])
            if checkout_error is not None and checkout_speed_limit is not None:
                # Feedback/integration can enlarge a physical step even with a
                # bounded request. Preserve direction and cap its two-axis norm.
                bounded *= min(1.,checkout_speed_limit/max(np.linalg.norm(bounded),1.e-9))
            if pickup_error is not None or checkout_error is not None:
                # Saturation on the lateral axis must not freeze the forward
                # controller (or vice versa) while one foot is firmly planted.
                prior = planar.T@initial_integral
                current = planar.T@self.linear_integral
                outward = (command[:2]-bounded)*(current-prior) > 0.
                self.linear_integral = planar@np.where(outward,prior,current)
            elif np.linalg.norm(command[:2]-bounded)>1.e-6:
                self.linear_integral=initial_integral*.995
            command[:2]=bounded
        else:
            self.approach_yaw_integral=0.
            self.filtered_yaw_rate=float(omega_body[2])
        if transfer_stop and street_stop and not moving and rotation[2,2] < .994:
            # While yielding on the sidewalk a loaded torso may already
            # lead both soles. Do not feed a sustained reverse step to
            # the gait as it tries to recover support. Never add a
            # forward step, or increase a requested turn.
            command[0]=max(command[0],-.025)
            command[2]=np.clip(command[2],-.38,.38)
        return command
