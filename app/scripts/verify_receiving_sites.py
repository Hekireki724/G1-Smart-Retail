"""Check every residential SKU dock against the generated Gazebo collision world and map."""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from codex_g1.adaptive_speed import load_config, rotation_map_is_free
from codex_g1.course_arms import STOCK
from codex_g1.map_builder import _collision_footprints
from codex_g1.map_oracle import SupermarketMapOracle
from codex_g1.residential import receiving_site, residences, require_free_slot, placement_geometry


def verify(root):
    base=root/'runtime/district/scenes'
    catalog=json.loads((base/'catalog.json').read_text())['scenes']
    store=next(scene for scene in catalog if scene['scene_id']=='store_f1')
    origin=next(p['arrival'][:2] for p in store['portals'] if p['portal_id']=='exit_market')
    oracle=SupermarketMapOracle(root,base/'outdoor')
    rows=json.loads((oracle.data_dir/'locations.json').read_text())['locations']
    addresses=residences(rows)
    footprints=_collision_footprints(ET.parse(oracle.manifest['source_sdf']).find('world'))[0]
    cfg=load_config()
    report=dict(origin=origin,map_version=oracle.manifest['map_version'],addresses=[])
    for address in addresses:
        key=address['id']
        model='parcel_'+key.split(':')[1]+'_top'
        support=next(f for f in footprints if f.model==model)
        bins={}
        approaches={}
        for sku,data in STOCK.items():
            center,dock=receiving_site(key,sku)
            forward=(math.cos(dock[2]),math.sin(dock[2]))
            staging=[dock[i]-.88*forward[i] for i in range(2)]
            if dock not in approaches:
                route=oracle.route(origin,staging)
                points=route['waypoints']
                clear=route['reachable'] and all(oracle.grid.line_is_free(a,b) for a,b in zip(points,points[1:]))
                turns=all(rotation_map_is_free(footprints,staging,i*math.pi/12,w,cfg)
                          for i in range(24) for w in (-.17,.17))
                entry=all(rotation_map_is_free(footprints,(dock[0]+dx,dock[1]-.06*forward[1]),
                                                dock[2]+math.radians(dyaw),w,cfg)
                          for dx in (-.04,0.,.04) for dyaw in (-5,0,5) for w in (-.17,.17))
                approaches[dock]=(route,points,clear,turns,entry)
            route,points,clear,turns,entry=approaches[dock]
            # This bounds the box for every upright yaw, checked against SDF contact geometry.
            radius=math.hypot(*data['size'][:2])/2
            margin=min(support.hx-abs(support.x-center[0]),support.hy-abs(support.y-center[1]))-radius
            assert clear and turns and entry and oracle.grid.line_is_free(staging,dock[:2]),(key,sku)
            assert margin>.015 and abs(center[2]-data['size'][2]/2-support.max_z)<.001,(key,sku,margin)
            assert abs(center[0]-dock[0])<.001
            other=next(p for p in ('course_milk','course_juice') if STOCK[p]['drop_dock'] != data['drop_dock'])
            neighbor=receiving_site(key,other)[0]
            held=[dock[0],dock[1]+.34*forward[1],1.03]
            arm=dict(product_id=sku,held=True,product_position=held,
                     palms=[[held[0]+d,held[1],held[2]] for d in (-.075,.075)],
                     inventory={sku:dict(position=held,rpy=[0,0,0]),other:dict(position=neighbor,rpy=[0,0,.78])})
            require_free_slot(arm,key,sku)
            rotated=placement_geometry(key,sku,center,[0.,0.,.78])
            assert rotated['edge_margin_m']>=margin and abs(rotated['bottom_gap_m'])<.001
            bins[sku]=dict(staging=staging,dock=dock,carton_center=center,route_m=route['length_m'],route=points,
                           full_route_clear=clear,all_48_staging_turns_clear=turns,all_18_entry_turns_clear=entry,
                           approach_clear=True,sku_rotation_worst_margin_m=round(margin,5),
                           other_sku_present_clear=True,support_top_z=support.max_z)
        report['addresses'].append(dict(id=key,slots=bins))
    assert len(report['addresses'])==7
    return report


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    data=verify(Path(__file__).resolve().parents[1])
    args.output.write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n')
    print(f"{len(data['addresses'])} addresses, {len(STOCK)} SKUs per address")
