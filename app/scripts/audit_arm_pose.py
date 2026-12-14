"""Offline joint and mesh checks from Gazebo joint telemetry. Run with scripts/use_b.sh."""
import argparse
from collections import Counter
import ctypes
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SIDES = ('left','right')
CHAIN = ('shoulder_pitch','shoulder_roll','shoulder_yaw','elbow','wrist_roll','wrist_pitch','wrist_yaw')


def native_mesh_query():
    source=Path(__file__).with_name('arm_mesh_query.cc')
    folder=ROOT/'runtime/cache/arm-audit'
    folder.mkdir(parents=True,exist_ok=True)
    lib=folder/(hashlib.sha256(source.read_bytes()).hexdigest()[:16]+'.so')
    if not lib.exists():
        prefix=Path(os.environ['CONDA_PREFIX'])
        with tempfile.NamedTemporaryFile(dir=folder) as tmp:
            subprocess.run(['c++','-std=c++17','-O1','-shared','-fPIC',str(source),
                            '-I'+str(prefix/'include'),'-I'+str(prefix/'include/eigen3'),'-L'+str(prefix/'lib'),
                            '-Wl,-rpath,'+str(prefix/'lib'),'-lfcl','-lccd','-o',tmp.name],check=True)
            # An independent reader can begin using this immutable binary immediately.
            try:os.link(tmp.name,lib)
            except FileExistsError:pass
    native=ctypes.CDLL(str(lib))
    pointer=ctypes.c_void_p
    integer=ctypes.c_int
    native.load_mesh.argtypes=[pointer,integer,pointer,integer]
    native.load_cylinder.argtypes=[ctypes.c_double,ctypes.c_double]
    native.intersects.argtypes=[integer,pointer,pointer,integer,pointer,pointer]
    return native


class ArmPoseAudit:
    def __init__(self):
        sdf=ET.parse(ROOT/'runtime/locomotion/models/g1_walking.sdf').find('model')
        meshes=Path(sdf.findtext('.//mesh/uri').removeprefix('file://')).parent
        tree=ET.parse(ROOT/'locomotion/vendor/g1_29dof.xml')
        tree.find('compiler').set('meshdir',str(meshes))
        self.names=[m.get('joint') for m in tree.findall('actuator/motor')]
        self.model=m=mujoco.MjModel.from_xml_string(ET.tostring(tree.getroot(),encoding='unicode'))
        self.data=mujoco.MjData(m)
        self.address=[m.joint(n).qposadr[0] for n in self.names]
        self.ranges=np.asarray([m.joint(n).range for n in self.names[15:]])
        self.library=native_mesh_query()
        groups={side:[] for side in SIDES}
        centers=[]
        self.handle={}
        self.label={}
        self.arm_label={}
        for g in range(m.ngeom):
            kind=m.geom_type[g]
            mesh=m.geom_dataid[g]
            name=m.body(m.geom_bodyid[g]).name
            if kind==mujoco.mjtGeom.mjGEOM_MESH:
                label=m.mesh(mesh).name
            elif kind==mujoco.mjtGeom.mjGEOM_CYLINDER:
                label=name
            else:
                continue
            if not m.geom_contype[g] and not label.endswith('rubber_hand'):
                continue
            side,_,part=name.partition('_')
            if side in SIDES and part.removesuffix('_link') in CHAIN:
                groups[side].append(g)
                self.arm_label[g]=(side,CHAIN.index(part.removesuffix('_link')))
            elif name in ('torso_link','pelvis') or any(x in name for x in ('hip','knee')):
                centers.append(g)
            else:
                continue
            if kind==mujoco.mjtGeom.mjGEOM_MESH:
                va=m.mesh_vertadr[mesh]; fa=m.mesh_faceadr[mesh]
                self.handle[g]=self.library.load_mesh(m.mesh_vert[va:].ctypes.data,int(m.mesh_vertnum[mesh]),
                                                     m.mesh_face[fa:].ctypes.data,int(m.mesh_facenum[mesh]))
            else:
                self.handle[g]=self.library.load_cylinder(m.geom_size[g,0],2*m.geom_size[g,1])
            self.label[g]=label
        arms=sum(groups.values(),[])
        self.pairs=[(g,c) for g in arms for c in centers
                    if self.arm_label[g][1]>=2 or self.label[c]!='torso_link']
        self.pairs.extend((a,b) for a in groups['left'] for b in groups['right'])
        # Adjacent housings in one kinematic chain share joints by design.
        # Check upper arm against wrists/hands folding back across the elbow.
        for group in groups.values():
            self.pairs.extend((a,b) for a in group for b in group if self.arm_label[b][1]-self.arm_label[a][1]>=2)
        self.pairs=np.asarray(self.pairs,dtype=int)
        self.rbound=m.geom_rbound[self.pairs].sum(axis=1)

    def frame(self,joints,body_joints=None):
        m,d=self.model,self.data
        joints=np.asarray(joints,dtype=float)
        if joints.shape!=(14,) or not np.isfinite(joints).all():
            raise ValueError('Expected 14 finite measured arm joint positions')
        if body_joints is not None and not np.isfinite(body_joints).all():
            raise ValueError('Nonfinite whole-body joint measurement')
        d.qpos[self.address]=body_joints if body_joints is not None else np.zeros(29)
        d.qpos[self.address[15:]]=joints
        mujoco.mj_kinematics(m,d)
        torso=d.body('torso_link')
        def offset(name):
            return torso.xmat.reshape(3,3).T @ (d.body(name).xpos-torso.xpos)
        row={'limit_overshoot_rad':float(max(0.,np.max(self.ranges[:,0]-joints),np.max(joints-self.ranges[:,1])))}
        for side,sign in (('left',1),('right',-1)):
            shoulder,elbow,wrist=[offset(side+'_'+name+'_link') for name in ('shoulder_pitch','elbow','wrist_yaw')]
            extension=wrist-shoulder
            u=np.clip((elbow-shoulder)@extension/max(extension@extension,1e-12),0.,1.)
            plane=shoulder+u*extension
            axis=torso.xmat.reshape(3,3).T @ d.body(side+'_wrist_yaw_link').xmat.reshape(3,3)
            palm=wrist+axis@np.array([.116,0.,.005])
            row[side]=dict(shoulder=shoulder.tolist(),elbow=elbow.tolist(),wrist=wrist.tolist(),palm=palm.tolist(),
                           elbow_side_m=float(sign*elbow[1]),elbow_outboard_m=float(sign*(elbow-plane)[1]),
                           finger_forward=float(axis[0,0]),palm_inward=float(axis[1,1]))
        left,right=np.array(row['left']['palm']),np.array(row['right']['palm'])
        row['palm_signed_span_m']=float(left[1]-right[1])
        row['palm_distance_m']=float(np.linalg.norm(left-right))
        hits=[]
        lower=1.
        closest=''
        gaps=np.linalg.norm(d.geom_xpos[self.pairs[:,0]]-d.geom_xpos[self.pairs[:,1]],axis=1)-self.rbound
        for a,b in self.pairs[gaps<.08]:
            if body_joints is None and ('hip' in self.label[b] or 'knee' in self.label[b]):
                continue
            gap=mujoco.mj_geomDistance(m,d,a,b,.08,None)
            pair=self.label[a]+'/'+self.label[b]
            if gap<lower:lower,closest=float(gap),pair
            if gap<=.00001 and self.library.intersects(self.handle[a],d.geom_xmat[a].ctypes.data,d.geom_xpos[a].ctypes.data,
                                                       self.handle[b],d.geom_xmat[b].ctypes.data,d.geom_xpos[b].ctypes.data):
                hits.append(pair)
        row.update(mesh_intersections=hits, hull_gap_m=lower, closest_convex_pair=closest)
        return row


def frames(path):
    if path.suffix=='.json':
        # Physical reset fixture output from verify_robot_recovery.py.
        report=json.loads(path.read_text())
        if not report.get('passed') or not all(a in report for a in ('spawn','unstick','posture')):
            raise ValueError('Expected a complete physical recovery fixture report')
        for action in ('posture','spawn','unstick'):
            event=report[action]
            arm=event['arm_after']
            if not event['ok'] or not arm['available'] or arm['held'] or arm['phase']!='idle':
                raise ValueError('No verified released idle pose for '+action)
            values=[arm['joints'][s+'_'+n+'_joint'] for s in SIDES for n in CHAIN]
            yield arm['sim_time'],action,arm['phase'],values,None,arm.get('palms')
        return
    opener=gzip.open if path.suffix=='.gz' else open
    with opener(path,'rt') as stream:
        last=None
        for line in stream:
            item=json.loads(line)
            arm=item.get('arm',item)
            values=arm.get('joints')
            if not values:
                continue
            if isinstance(values,dict):
                joints=[values[s+'_'+n+'_joint'] for s in SIDES for n in CHAIN]
            else:
                joints=values[-14:]
            t=arm.get('sim_time',arm.get('t'))
            stage=item.get('stage') or ''
            phase=arm.get('phase') or item.get('arm_phase') or stage or 'unspecified'
            if (t,stage,phase)==last:
                continue
            last=(t,stage,phase)
            body=item.get('body',item)
            body_joints=body.get('joints')
            if not isinstance(body_joints,list) or len(body_joints)!=29:
                body_joints=None
            yield t,stage,phase,joints,body_joints,arm.get('palms')


def audit(path, trajectory=None, require_order=False):
    geometry=ArmPoseAudit()
    phases={}
    counts=Counter()
    all_pairs=Counter()
    passed=True
    observed=set()
    measured_errors=[]
    for t,stage,phase,joints,body,palms in frames(path):
        observed.add(phase)
        if stage in ('placed','doorstep_released') and phase=='idle':observed.add('released_idle')
        audit=geometry.frame(np.asarray(joints),body)
        if palms and len(palms)==2:
            measured_errors.append(abs(math.dist(*palms)-audit['palm_distance_m']))
        if trajectory:
            trajectory.write(json.dumps(dict(t=t,stage=stage,phase=phase,**audit))+'\n')
        key=stage+'/'+phase
        summary=phases.setdefault(key,dict(samples=0,mesh_hit_frames=0,limit_frames=0,crossed_elbows=0,folded_inward=0,
                                          reversed_or_inward_branch=0,max_limit_error_rad=0.,min_elbow_side_m=[1.,1.],min_elbow_outboard_m=[1.,1.],
                                          min_finger_forward=[1.,1.],min_palm_inward=[1.,1.],max_mirror_error_rad=0.,mesh_pairs=Counter()))
        summary['samples']+=1
        tolerance=.005  # Small constraint-solver residual (0.29 degrees).
        violated=audit['limit_overshoot_rad']>tolerance
        crossed=any(audit[s]['elbow_side_m']<=0. for s in SIDES)
        folded=any(audit[s]['elbow_outboard_m']<-.025 for s in SIDES)
        poor_branch=phase in ('close','lift','carry','place') and any(
            audit[s]['finger_forward']<=.40 or audit[s]['elbow_side_m']<=.145
            or audit[s]['palm_inward']<=.57 for s in SIDES)
        hits=audit['mesh_intersections']
        summary['mesh_hit_frames']+=bool(hits)
        summary['crossed_elbows']+=crossed
        summary['folded_inward']+=folded
        summary['limit_frames']+=violated
        summary['reversed_or_inward_branch']+=poor_branch
        summary['max_limit_error_rad']=max(summary['max_limit_error_rad'],audit['limit_overshoot_rad'])
        for i,s in enumerate(SIDES):
            for key2,metric in [('min_elbow_side_m','elbow_side_m'),('min_elbow_outboard_m','elbow_outboard_m'),('min_finger_forward','finger_forward'),('min_palm_inward','palm_inward')]:
                summary[key2][i]=min(summary[key2][i],audit[s][metric])
        mirror=np.array([1,-1,-1,1,-1,1,-1])*joints[:7]
        summary['max_mirror_error_rad']=max(summary['max_mirror_error_rad'],float(np.max(np.abs(mirror-joints[7:]))))
        summary['mesh_pairs'].update(hits)
        all_pairs.update(hits)
        counts.update(samples=1,whole_body_samples=int(body is not None),mesh_hit_frames=int(bool(hits)),
                      crossed_elbows=int(crossed),folded_inward=int(folded),limit_frames=int(violated),reversed_or_inward_branch=int(poor_branch))
        passed=passed and not (hits or crossed or violated or folded or poor_branch)
    required={'prepare_pick','pregrasp','open','close','lift','carry','place','settle','released_idle'} if require_order else set()
    return dict(trace=str(path),passed=bool(counts['samples'] and passed and required<=observed),
                fk_palm_distance_max_error_m=max(measured_errors, default=None),
                fk_palm_distance_p95_error_m=float(np.percentile(measured_errors,95)) if measured_errors else None,
                missing_phases=sorted(required-observed), counts=counts,mesh_pairs=all_pairs,phases=phases,
                method='MuJoCo FK from the Unitree 29-joint model used to generate the SDF, FCL triangle surface intersection for nonadjacent tested pairs. Positions expressed in torso frame. Rubber hand visuals included. Adjacent joint housings excluded. Signed convex-hull gap is diagnostic, not the triangle penetration depth. Elbow must stay on its side and its outboard offset from the shoulder-to-wrist line must be at least -25 mm. From closure through release, finger-forward cosine must exceed 0.40, inward palm cosine 0.57, unsigned elbow distance on the correct side 145 mm. Joint limit tolerance is 5 mrad. When not all body joints are available, no leg-mesh test is reported. Finite telemetry sampling cannot certify intervening poses.')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('--trajectory',type=Path)
    parser.add_argument('--order',action='store_true',help='require measured samples from pre-grasp through released idle')
    args=parser.parse_args()
    if args.trajectory:
        with gzip.open(args.trajectory,'wt') as stream:
            result=audit(args.trace,stream,args.order)
    else:
        result=audit(args.trace,require_order=args.order)
    args.output.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(dict(passed=result['passed'],counts=result['counts'],pairs=result['mesh_pairs'].most_common(8)),ensure_ascii=False))
    raise SystemExit(0 if result['passed'] else 1)
