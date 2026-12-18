"""Keep the artwork out of the approach lanes, graspable boxes and release bays."""
from pathlib import Path
import numpy as np
from .check_upper import _check_obj
from .check_exterior import _read
from .grocery_art import RACKS, STANDS


def check(root,folder):
    from codex_g1.shelf_stock import STOCK, UPPER_DECK_Z
    folder=Path(folder)
    link=root.find(".//link[@name='fixtures']")
    # Existing shelf trim extends to Y +/- .4425 and the old front signs to .458.
    # Limit the replacement to the previous fascia envelope.
    bays=[(code,x-.5*w-.041,x+.5*w+.041,y-.443,y+.443,0,UPPER_DECK_Z+.67) for code,x,y,w,*_ in RACKS]
    bays += [(code,x-1.776,x+1.776,y-.601,y+.601,0,2.64) for code,x,y,*_ in STANDS]
    bays += [('POS',3.618,6.802,-5.912,-5.051,0,1.49),
             ('lift_back',7.498,10.502,-8.976,-8.78,0,3.001),
             ('lift_side',10.389,10.511,-9.001,-6.599,0,3.001)]
    for side in (-1,1):
        bays.append(('side',12*side-.16,12*side+.16,-10,10,0,3))
    for x,y,w in [(-7,-10,10),(7,-10,10),(0,10,24)]:
        bays.append(('wall',x-w/2,x+w/2,y-.16,y+.16,0,3))
    triangles=[]
    counts={}
    for visual in link.findall('visual'):
        name=visual.get('name')
        if not name.startswith('market_'):
            continue
        path=folder/(name+'.obj')
        if visual.findtext('geometry/mesh/uri')!=str(path) or visual.find('pose') is not None:
            raise ValueError(name+' has unexpected transformation or file')
        allowed=bays
        if name=='market_porcelain':
            allowed=[('floor',-12,12,-10,10,0,.004)]
        if visual.findtext('visibility_flags')=='8':
            allowed=[('ceiling',-12,12,-10.03,10.03,3.04,3.39)]
        _,counts[name]=_check_obj(path,allowed)
        triangles.append(_read(path))
    coords=np.concatenate(triangles,axis=0)
    low,high=coords.min(axis=1),coords.max(axis=1)
    def clear(name,xyz,size):
        centre=np.array(xyz)
        reach=np.array(size)*.5-1.e-5
        hits=((low<centre+reach)&(high>centre-reach)).all(axis=1)
        if np.any(hits):
            raise ValueError(f'New artwork overlaps {name} near {low[hits][0]}')
    drops=set()
    for sku,item in STOCK.items():
        clear(sku,item['pick_center'],item['size'])
        clear(sku+' release',item['drop_center'],item['size'])
        for dock in ('pick_dock','drop_dock'):
            x,y,_=item[dock]
            clear(sku+' approach',(x,y,1.04),(.6,.6,2.03))
        drops.add(item['drop_dock'])
    clear('entrance',(0,-9.,1.05),(3.8,2,2.04))
    return dict(triangles=len(coords),faces_by_region=counts,stock_volumes=len(STOCK),
                drop_checks=len(STOCK),drop_docks=len(drops),intrusions=0,stance_width_m=.6)

