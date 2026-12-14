"""Offline release audit from named task folder/ID; no HTTP, Gazebo or robot commands."""
import argparse
import gzip
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

BASE=Path(__file__).resolve().parents[2]
EVID=BASE/'evidence'
GEOM=ET.parse(BASE/'app/runtime/district/scenes/store_f1/geometry.sdf')
ITEM=ET.parse(BASE/'app/config/course_milk.sdf')
HALF=[float(v)/2 for v in ITEM.findtext('.//collision/geometry/box/size').split()]
def support(model, collision, geometry_tree=GEOM):
    node=geometry_tree.find(f".//model[@name='{model}']")
    shape=node.find(f".//collision[@name='{collision}']")
    origin=list(map(float,node.findtext('pose').split()))
    local=list(map(float,shape.findtext('pose','0 0 0 0 0 0').split()))
    if any(abs(x)>1e-7 for x in (*origin[3:],*local[3:])):
        raise ValueError('Support bounds require an axis-aligned box')
    x,y,z=(a+b for a,b in zip(origin[:3],local[:3]))
    hx,hy,hz=(float(v)/2 for v in shape.findtext('geometry/box/size').split())
    return [x-hx,x+hx,y-hy,y+hy,z+hz]


SHELF=support('rack_A','shelf_1_collision')
COUNTER=support('human_interaction_counter','countertop_collision')
sys.path.insert(0,str(BASE/'app'))
from codex_g1.course_arms import DROP_CENTER, STOCK, PRODUCT_ID
TARGET=DROP_CENTER
def rotation(rpy):
    sr,sp,sy=map(math.sin,rpy);cr,cp,cy=map(math.cos,rpy)
    return ((cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr),
            (sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr),(-sp,cp*sr,cp*cr))
def geometry(arm,surface=COUNTER,half=HALF):
    p=arm.get('product_position');rpy=arm.get('product_rpy')
    if not(p and rpy):return {}
    rot=rotation(rpy)
    h=[sum(abs(a)*b for a,b in zip(row,half)) for row in rot]
    margin=min(p[0]-h[0]-surface[0],surface[1]-p[0]-h[0],
               p[1]-h[1]-surface[2],surface[3]-p[1]-h[1])
    clearance=p[2]-h[2]-surface[4]
    palms=[]
    for palm in arm.get('palms',[]):
        delta=[a-b for a,b in zip(palm,p)]
        local=[sum(row[i]*v for row,v in zip(rot,delta)) for i in range(3)]
        palms.append(math.sqrt(sum(max(0,abs(v)-half)**2 for v,half in zip(local,half))))
    center_margin=min(p[0]-surface[0], surface[1]-p[0], p[1]-surface[2], surface[3]-p[1])
    return dict(center_margin_m=center_margin,footprint_margin_m=margin,box_bottom_to_top_m=clearance,palm_points_to_box_surface_m=palms)
def supported(geom):
    return bool(geom and geom['footprint_margin_m']>=-.001 and abs(geom['box_bottom_to_top_m'])<.02)
def audit(folder):
    task=json.loads((folder/'result.json').read_text())
    rows=[r for r in map(json.loads,gzip.open(folder/'telemetry.jsonl.gz','rt')) if r.get('arm')]
    snapshots={m['stage']:m for m in task.get('measurements',[])}
    src=snapshots.get('locating',{}).get('arm',{});pick=snapshots.get('grasped',{});at=snapshots.get('at_delivery',{}).get('arm',{})
    # Archived runs from the operating tables lack the shelf-stock measurement.
    # Their recorded support geometry belongs to that scene revision.
    old_tables = ('locating' in snapshots and 'sku' not in snapshots['locating'])
    stock = STOCK[task.get('product') or PRODUCT_ID]
    if old_tables:
        source = [-.22,.22,-6.24,-6.,.86]
    elif stock['riser_height']:
        model = 'product_riser_'+stock['id']
        source = support(model,model+'_collision')
    else:
        source = support(stock['rack'],'shelf_1_collision')
    receiving = [1.78,2.22,-6.365,-6.,.86] if old_tables else COUNTER
    half = [v/2 for v in stock['size']]
    target = [2.,-6.30,.96] if old_tables else stock['drop_center']
    residential = task.get('mode') == 'delivery'
    final_stage = 'doorstep_released' if residential else 'placed'
    if residential:
        from codex_g1.residential import receiving_site
        address = task['destination']
        model = 'parcel_' + address.split(':')[1] + '_top'
        outdoors = ET.parse(BASE/'app/runtime/district/scenes/outdoor/geometry.sdf')
        receiving = support(model,model+'_collision',outdoors)
        target = receiving_site(address,stock['id'])[0]
    end=snapshots.get(final_stage,{}); cmd=end.get('release',{}); ev=cmd.get('evidence',{})
    terminal=rows[-1]['arm'] if rows else {}
    initial=src.get('product_position');pos=terminal.get('product_position')
    final_geom=geometry(terminal,receiving,half); start_geom=geometry(src,source,half)
    frames={}
    for row in rows:
        a=row['arm']
        if a.get('action')=='place' and a.get('sim_time') is not None:
            frames[a['sim_time']]=a
    ordered=sorted(frames.items())
    transitions=[(a[0],b[0]) for a,b in zip(ordered,ordered[1:]) if a[1].get('held') is True and b[1].get('held') is False]
    steady=[];velocities=[]
    for t,a in ordered:
        if a.get('held') is not False or not supported(geometry(a,receiving,half)):
            steady=[];velocities=[];continue
        if steady:
            dt=t-steady[-1][0]
            speed=math.dist(a['product_position'],steady[-1][1])/dt
            if dt>.65 or speed>=.045:
                steady=[];velocities=[]
            else:velocities.append(speed)
        steady.append((t,a['product_position']))
    duration=steady[-1][0]-steady[0][0] if steady else 0.
    dxy=math.dist(initial[:2],pos[:2]) if initial and pos else None
    legs=math.dist(initial[:2],at['product_position'][:2]) if initial and at.get('product_position') else None
    pd=pick.get('pick',{}).get('evidence',{}).get('palm_distances_m',[])
    last=terminal.get('evidence',{})
    rp=ev.get('release_position') or last.get('release_position')
    checks={
        'task_succeeded_after_release':task.get('status')=='success' and task.get('stage')==final_stage,
        'original_unheld_box_on_shelf':src.get('held') is False and bool(start_geom) and (start_geom['center_margin_m']>=0 if old_tables else supported(start_geom)) and abs(start_geom['box_bottom_to_top_m'])<.02,
        'both_measured_palms_at_pick_and_box_held':pick.get('arm',{}).get('held') is True and len(pd)==2 and max(pd)<.106+stock['grip_extra'],
        'arrived_while_held_with_measured_displacement':at.get('held') is True and legs is not None and legs>=.5,
        'place_command_done_and_acknowledged':cmd.get('action')=='place' and cmd.get('status')=='done' and cmd.get('ok') is True and cmd.get('held') is False,
        'single_observed_held_to_free_transition':len(transitions)==1,
        'final_free_and_both_palm_points_outside_carton':terminal.get('held') is False and len(final_geom.get('palm_points_to_box_surface_m',[]))==2 and min(final_geom['palm_points_to_box_surface_m'])>.01,
        'complete_footprint_and_bottom_over_checkout':supported(final_geom),
        'far_from_original_shelf_position':dxy is not None and dxy>=.5,
        'controller_settled_position_velocity_and_duration':bool(pos and ev.get('settled_position') and math.dist(pos,ev['settled_position'])<.02 and ev.get('settled_seconds',0)>=.4 and 0<=ev.get('speed_mps',1)<.045),
        'independent_sampled_steady_interval_on_counter':duration>=.4 and bool(velocities),
        'released_and_within_task_center_tolerance':bool(rp and pos and math.dist(pos[:2],target[:2])<=.14 and abs(pos[2]-target[2])<=.02)}
    if residential:
        scan=snapshots.get('checkout_scanned',{})
        door=snapshots.get('outside_with_order',{})
        portal=door.get('portal') or {}
        receipts=[portal.get(key,{}) for key in ('hold','move','release')]
        before=receipts[0].get('cargo_link_entity')
        final_approach=snapshots.get('at_residence',{})
        checks.update(
            scanned_held_sku_at_register=scan.get('simulated') is True and scan.get('sku')==stock['id']
                and scan.get('scene')=='store_f1' and scan['arm'].get('held') is True,
            same_cargo_link_crossed_door=before is not None and all(item.get('ok') and item.get('cargo_link_entity')==before for item in receipts)
                and door.get('scene')=='outdoor' and door['arm'].get('held') is True,
            selected_sku_at_address_before_release=final_approach.get('scene')=='outdoor' and final_approach['arm'].get('held') is True
                and final_approach['arm'].get('product_id')==stock['id'],
            correct_sku_released=terminal.get('product_id')==stock['id'])
    return dict(id=task.get('id'),task_status=task.get('status'),task_stage=task.get('stage'),task_error=task.get('error'),passed=all(checks.values()),
        checks=checks,origin_position=initial,source_box_geometry=start_geom,observed_grasp_palm_distances_m=pd,carry_displacement_xy_m=legs,
        observed_release_transition_sim_s=transitions,release_position=rp,terminal_position=pos,terminal_held=terminal.get('held'),
        final_displacement_xy_from_shelf_m=dxy,actual_countertop_footprint_and_top_z=receiving,scene_version="operating_tables" if old_tables else "shelf_checkout",final_box_geometry=final_geom,
        controller_settled_seconds=ev.get('settled_seconds'),controller_terminal_speed_mps=ev.get('speed_mps'),
        independently_sampled_steady_sim_s=duration,steady_samples=len(steady),max_sampled_speed_during_final_steady_mps=max(velocities,default=None),
        scope='Whole-box footprint and measured rest over a known collidable table are geometric support evidence. No table force sensor is logged. Palm distances use measured palm reference points. Collision-events must be reported separately.')
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('task');p.add_argument('--out',type=Path);args=p.parse_args()
    path=Path(args.task)
    if not path.is_dir():
        candidates=[d.parent for d in EVID.glob(args.task+'*/result.json')]
        if len(candidates)!=1:p.error('Specify one finished task directory or unambiguous ID')
        path=candidates[0]
    report=audit(path);text=json.dumps(report,indent=2,ensure_ascii=False)+'\n'
    if args.out:args.out.write_text(text)
    print(text,end='');sys.exit(0 if report['passed'] else 1)
