"""Measure each observed palm, hand mesh and wrist collider against the dynamic carton."""
import argparse
from collections import defaultdict
import ctypes
import gzip
import json
from pathlib import Path

import mujoco
import numpy as np

from audit_arm_pose import ArmPoseAudit, CHAIN, ROOT, SIDES


def rotation(rpy):
    roll,pitch,yaw=rpy
    sx,sy,sz=np.sin(rpy);cx,cy,cz=np.cos(rpy)
    return np.array([[cz*cy,cz*sy*sx-sz*cx,cz*sy*cx+sz*sx],
                     [sz*cy,sz*sy*sx+cz*cx,sz*sy*cx-cz*sx],[-sy,cy*sx,cy*cx]])


def box_sdf(local,half):
    q=np.abs(local)-half
    return np.linalg.norm(np.maximum(q,0.),axis=-1)+np.minimum(np.max(q,axis=-1),0.)


class CartonAudit:
    def __init__(self,product_id='course_milk'):
        from codex_g1.course_arms import STOCK
        self.audit=ArmPoseAudit()
        native=self.audit.library
        self.half=np.array(STOCK[product_id]['size'])/2
        native.load_box.argtypes=[ctypes.c_double]*3
        native.separation.argtypes=native.intersects.argtypes
        native.separation.restype=ctypes.c_double
        self.box=native.load_box(*(2*self.half))
        self.shapes={name:g for g,name in self.audit.label.items()}
        self.points={}
        m=self.audit.model
        for side in SIDES:
            name=side+'_rubber_hand'
            mesh=m.geom_dataid[self.shapes[name]]
            addr=m.mesh_vertadr[mesh]
            self.points[name]=m.mesh_vert[addr:addr+m.mesh_vertnum[mesh]].astype(float)

    def frame(self, arm, body):
        a=self.audit;m,d=a.model,a.data
        d.qpos[a.address]=body['joints']
        # The 3-point fit recovers full orientation including gait pitch/roll.
        # Its input uses one physics sample for both leg joints and feet.
        mujoco.mj_kinematics(m,d)
        refs=[d.body(n).xpos for n in ('pelvis','left_ankle_roll_link','right_ankle_roll_link')]
        local=np.array(refs); world=np.array([body['p'],*body['feet_position']])
        u,_,v=np.linalg.svd((local-local.mean(0)).T @ (world-world.mean(0)))
        alignment=(u@np.diag([1.,1.,np.linalg.det(u@v)])@v).T
        q=[arm['joints'][s+'_'+n+'_joint'] for s in SIDES for n in CHAIN]
        d.qpos[a.address[15:]]=q
        mujoco.mj_kinematics(m,d)
        box_p=np.array(arm['product_position'],dtype=float)
        box_r=rotation(arm['product_rpy'])
        rn=box_r.ctypes.data; pn=box_p.ctypes.data
        result={}
        for j,side in enumerate(SIDES):
            palm=np.array(arm['palms'][j])
            local_palm=(palm-box_p)@box_r
            wrist=d.body(side+'_wrist_yaw_link')
            model_palm=wrist.xpos+wrist.xmat.reshape(3,3)@np.array([.116,0.,.005])
            details={}
            for part in ('wrist_pitch_link','wrist_yaw_link','rubber_hand'):
                name=side+'_'+part; g=self.shapes[name]
                # Anchor to the observed palm on that side at the carton sample's
                # timestamp, even when body attitude came from an adjacent step.
                r=np.ascontiguousarray(alignment@d.geom_xmat[g].reshape(3,3))
                p=np.ascontiguousarray(palm+alignment@(d.geom_xpos[g]-model_palm))
                gap=a.library.separation(a.handle[g],r.ctypes.data,p.ctypes.data,self.box,rn,pn)
                details[part+'_gap_m']=float(max(gap,0.))
                if part=='rubber_hand':
                    details['hand_box_intersect']=bool(a.library.intersects(a.handle[g],r.ctypes.data,p.ctypes.data,self.box,rn,pn))
                    if details['hand_box_intersect']:
                        vertices=self.points[name]@(r.T@box_r)+(p-box_p)@box_r
                        details['deepest_hand_vertex_inside_m']=max(0.,-float(np.min(box_sdf(vertices,self.half))))
                    else:details['deepest_hand_vertex_inside_m']=0.
            result[side]=dict(tcp_carton_xyz_m=local_palm.tolist(),tcp_box_signed_distance_m=float(box_sdf(local_palm,self.half)),**details)
        return result


def run(source,output):
    grader=None
    active=None
    phases=defaultdict(list)
    with gzip.open(source,'rt') as stream:
        for line in stream:
            item=json.loads(line); a=item['arm'];b=item['body']
            if not a.get('product_position') or not a.get('product_rpy') or not a['palms']:
                continue
            selected = a.get('product_id','course_milk')
            if active!=selected:
                grader=CartonAudit(selected)
                active=selected
            result=grader.frame(a,b)
            phases[a['phase']].append(dict(t=a['sim_time'],held=a['held'],body_skew_s=abs(b['t']-a['sim_time']),
                                         measured_grasp_contacts=b['grasp_pairs'],**result))
    def summary(items):
        report=dict(n=len(items),held=sum(r['held'] for r in items),
                    max_body_skew_s=max(r['body_skew_s'] for r in items),
                    both_hand_meshes_intersect=sum(all(r[s]['hand_box_intersect'] for s in SIDES) for r in items),
                    frames_with_reported_grasp_contact=sum(bool(r['measured_grasp_contacts']) for r in items),
                    frames_with_bilateral_reported_contacts=sum(
                        all(any(side+'_wrist_' in name for pair in r['measured_grasp_contacts'] for name in pair)
                            for side in SIDES) for r in items))
        for s in SIDES:
            report[s]={}
            for k in ['tcp_box_signed_distance_m','rubber_hand_gap_m','wrist_yaw_link_gap_m','wrist_pitch_link_gap_m','deepest_hand_vertex_inside_m']:
                report[s][k]={'min':min(r[s][k] for r in items),'median':float(np.median([r[s][k] for r in items])),
                              'max':max(r[s][k] for r in items)}
        return report
    report={phase:summary(items) for phase,items in phases.items()}
    all_rows=sorted([r for items in phases.values() for r in items],key=lambda r:r['t'])
    held=[r for r in all_rows if r['held']]
    released=next((r for r in all_rows if held and r['t']>held[-1]['t'] and not r['held']),None)
    result=dict(source=str(source),method='FCL box against measured hand visual and physical wrist meshes, exact carton pose. Hand-vertex box SDF is a vertex intrusion metric. Bounded grasp wrench acts during held. Palm and carton positions use their same Gazebo timestamp. Body tilt comes from nearest foot and joint telemetry.',
                measured=list(report),phases=report,first_held=held[0] if held else None,last_held=held[-1] if held else None,
                first_released=released)
    output.write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n')

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace',type=Path)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    run(args.trace,args.output)
