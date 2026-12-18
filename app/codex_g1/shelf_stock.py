"""Two accessible, independently movable facings of each upstream grocery SKU."""
import json
import math
from pathlib import Path

APP = Path(__file__).resolve().parents[1]
ASSORTMENT = APP/'config/shelf_assortment.json'
SHELF_TOP = .7075
UPPER_DECK_Z = 1.11
FRONT_INSET = .022
RACK_Y = dict(rack_A=3.30,rack_B=.45,rack_C=.45,rack_D=-2.65)
LEGACY = {'milk_carton':'course_milk', 'juice_box':'course_juice'}


def load_stock():
    stock = {}
    for spec in json.loads(ASSORTMENT.read_text())['products']:
        item = spec['source_item']
        rack = item.split('_placeholder_')[0]
        sku = spec['kind']
        size = tuple(spec['size'])
        template = LEGACY.get(sku, 'course_'+sku)
        name = spec['name']
        # Low packs need finger clearance below the package midpoint. A narrow
        # in-shelf display riser leaves the surrounding original deck clear.
        riser = .075 if size[2]<.08 else 0.
        positions = spec['x']
        for i,x in enumerate(positions):
            key = template if i == 0 else template+'_2'
            y = round(RACK_Y[rack]-.415+FRONT_INSET+size[1]/2,4)
            center = (x,y,round(SHELF_TOP+riser+size[2]/2,5))
            # Offset from the rack face is independent of the package depth.
            dock = (x,round(RACK_Y[rack]-.805,4),math.pi/2)
            checkout_x = 4.73 if (len(stock)//2+i)%2==0 else 5.73
            if template in LEGACY.values():
                checkout_x = (4.73,5.73)[(int(template=='course_juice')+i)%2]
            # At an arbitrary upright yaw the footprint can project up to its
            # half-diagonal toward the aisle. Give the released box 18 mm of top.
            drop_y = -5.82+max(0.,math.hypot(*size[:2])/2+.018-.08)
            stock[key] = dict(id=key, sku=item if not i else item+'_2', kind=sku,
                name=name if not i else name+'（2号货位）', rack=rack,
                zone=spec['zone'], shelf='一楼'+spec['zone']+'架 '+rack[-1]+' · 第一层',
                template=template, original=spec['original'], size=size, mass=spec['mass'],
                pick_center=center, pick_dock=dock, drop_dock=(checkout_x,-6.27,math.pi/2),
                drop_center=(checkout_x,round(drop_y,5),round(.92+size[2]/2,5)),
                grip_extra=max(0.,(size[0]-.09)/2), riser_height=riser, facing=i+1)
    return stock


STOCK = load_stock()
