"""Shared direction-aware speed envelopes; distances are from the body boundary."""
from pathlib import Path
import json,math
import os
import numpy as np

# Keep a similar number of feedback checks per simulated second when
# Gazebo runs about three times faster. These sleeps use the wall clock.
FAST_SIM = os.environ.get('G1_FAST_SIM') == '1'
ROUTE_POLL_SECONDS = .007 if FAST_SIM else .02
STATION_POLL_SECONDS = .012 if FAST_SIM else .04

def feedback_interval(controller, seconds):
    """Keep enough feedback cycles per simulated second during a live speed switch."""
    if getattr(getattr(controller, 'simulation_speed', None), 'target', 1) == 3:
        # The fast launch profile already uses shortened route and station waits.
        if FAST_SIM and seconds in (ROUTE_POLL_SECONDS, STATION_POLL_SECONDS):
            return seconds
        return seconds / 3.
    return seconds


CONFIG_PATH=Path(__file__).resolve().parents[1]/'config/adaptive_speed.json'
def load_config():
    return json.loads(CONFIG_PATH.read_text())

def stopping_speed(distance,cfg):
    """Inverse of v*reaction + v²/(2*deceleration), in simulation units."""
    a=cfg.get('braking_deceleration',cfg['deceleration']);t=cfg['reaction_time']
    return max(0.,math.sqrt((a*t)**2+2*a*max(0.,distance))-a*t)

def stopping_distance(speed,cfg):
    return abs(speed)*cfg['reaction_time']+speed*speed/(2*cfg.get('braking_deceleration',cfg['deceleration']))

def scan_points(ranges,angle_min,increment,range_min,range_max,origin_x):
    values=np.asarray(ranges,dtype=float)
    # All-invalid returns are not evidence of open space. +inf is a valid no-hit.
    valid=np.isposinf(values)|((values>=range_min)&(values<=range_max)&np.isfinite(values))
    if not len(values) or valid.mean()<.7:return None
    hit=np.isfinite(values)&(values>=range_min)&(values<range_max*.999)
    angles=angle_min+np.arange(len(values))*increment
    return np.column_stack((origin_x+values[hit]*np.cos(angles[hit]),
                            values[hit]*np.sin(angles[hit])))

def rotation_angles(angular,cfg,measured=0.):
    # Cover commanded rotation plus measured angular stopping travel, in both
    # directions when the new command opposes the current angular momentum.
    rate=max(abs(angular),abs(measured))
    span=rate*cfg['reaction_time']+rate*rate/(2*cfg['angular_acceleration'])+.04
    span=min(2*math.pi,max(.08,span))
    values=[np.linspace(0.,math.copysign(span,angular),int(math.ceil(span/.02))+1)]
    if angular*measured<0:
        values.append(-values[0])
    return np.concatenate(values)

def rotation_map_is_free(footprints,position,yaw,angular,cfg,measured=0.):
    """Oriented rectangle sweep against original map geometry (SAT), not a disc."""
    margin=cfg['margin'];hx=(cfg['front_extent']+cfg['rear_extent'])/2+margin
    hy=cfg['half_width']+margin;offset=(cfg['front_extent']-cfg['rear_extent'])/2
    radius=math.hypot(hx,hy)+abs(offset)
    nearby=[f for f in footprints if math.hypot(f.x-position[0],f.y-position[1])<=f.radius+radius+.01]
    for delta in rotation_angles(angular,cfg,measured):
        angle=yaw+delta;c=math.cos(angle);s=math.sin(angle)
        ux,uy=(c,s),(-s,c);cx=position[0]+offset*c;cy=position[1]+offset*s
        for f in nearby:
            dx=f.x-cx;dy=f.y-cy
            if f.kind=='box':
                fc=math.cos(f.yaw);fs=math.sin(f.yaw);vx,vy=(fc,fs),(-fs,fc)
                separated=False
                for ax,ay in (ux,uy,vx,vy):
                    ra=hx*abs(ax*ux[0]+ay*ux[1])+hy*abs(ax*uy[0]+ay*uy[1])
                    rb=f.hx*abs(ax*vx[0]+ay*vx[1])+f.hy*abs(ax*vy[0]+ay*vy[1])
                    if abs(dx*ax+dy*ay)>ra+rb:
                        separated=True;break
                if not separated:return False
            else:
                lx=dx*c+dy*s;ly=-dx*s+dy*c
                if math.hypot(max(0.,abs(lx)-hx),max(0.,abs(ly)-hy))<=f.radius:return False
    return True

def corridor_limit(points,linear,angular,cfg,measured_speed=0.,measured_angular=0.):
    """Sweep a rectangular footprint along the commanded arc, not a frontal cone."""
    if points is None:return dict(limit=0.,hard_stop=True,reason='invalid_scan',free_path=0.)
    points=np.asarray(points,dtype=float).reshape(-1,2)
    vmax=cfg['max_linear'];margin=cfg['margin']
    if linear<-.001:return dict(limit=0.,hard_stop=True,reason='reverse_unobserved',free_path=0.)
    if not len(points):return dict(limit=vmax,hard_stop=False,reason='clear',free_path=cfg['horizon'])
    px,py=points[:,0],points[:,1]
    now_gap=np.maximum(np.maximum(px-cfg['front_extent'],-px-cfg['rear_extent']),
                       np.abs(py)-cfg['half_width'])
    if np.min(now_gap)<=margin:
        return dict(limit=0.,hard_stop=True,reason='body_clearance',free_path=0.)
    # Pure rotation sweeps the body corners.
    if abs(linear)<.005:
        angles=rotation_angles(angular,cfg,measured_angular) if abs(angular)>.001 else np.array([0.])
        local_x=px[None,:]*np.cos(angles[:,None])+py[None,:]*np.sin(angles[:,None])
        local_y=-px[None,:]*np.sin(angles[:,None])+py[None,:]*np.cos(angles[:,None])
        close=np.any((local_x<=cfg['front_extent']+margin)&(local_x>=-cfg['rear_extent']-margin)
                     &(np.abs(local_y)<=cfg['half_width']+margin))
        return dict(limit=0. if close else vmax,hard_stop=bool(close),
                    reason='rotation_clearance' if close else 'clear',free_path=cfg['horizon'])
    distances=np.arange(0.,cfg['horizon']+cfg['step']/2,cfg['step'])
    curvature=angular/max(abs(linear),.08)
    angles=distances*curvature
    if abs(curvature)<1e-6:cx=distances;cy=np.zeros_like(distances)
    else:cx=np.sin(angles)/curvature;cy=(1-np.cos(angles))/curvature
    dx=px[None,:]-cx[:,None];dy=py[None,:]-cy[:,None]
    local_x=dx*np.cos(angles[:,None])+dy*np.sin(angles[:,None])
    local_y=-dx*np.sin(angles[:,None])+dy*np.cos(angles[:,None])
    intersects=(local_x<=cfg['front_extent']+margin)&(local_x>=-cfg['rear_extent']-margin)&(np.abs(local_y)<=cfg['half_width']+margin)
    hits=np.flatnonzero(np.any(intersects,axis=1))
    free=max(0.,float(distances[hits[0]])-cfg['step']) if len(hits) else cfg['horizon']
    cap=min(vmax,stopping_speed(free,cfg))
    # A nearby parallel shelf yields a moderate cap, never a nearest-range crawl.
    ahead=(px>0)&(px<cfg['horizon'])&(np.abs(py)>cfg['half_width']+margin)
    if np.any(ahead):
        gap=float(np.min(np.abs(py[ahead])))-cfg['half_width']-margin
        side=cfg['narrow_speed']+(vmax-cfg['narrow_speed'])*min(1.,max(0.,gap)/.35)
        cap=min(cap,side)
    hard=free<max(.04,measured_speed**2/(2*cfg['deceleration'])+abs(measured_speed)*.05) # braking envelope already violated
    return dict(limit=0. if hard else cap,hard_stop=hard,
                reason='braking_clearance' if hard else ('corridor' if cap<vmax-1e-6 else 'clear'),
                free_path=free,braking_distance=stopping_distance(measured_speed,cfg))

def path_limit(route,position,segment,clearance_at,cfg):
    """Look ahead to narrow sections and bends, with braking anticipation."""
    cap=cfg['max_linear'];distance=0.;a=np.asarray(position[:2],float)
    for i in range(segment+1,len(route)):
        b=np.asarray(route[i],float);length=float(np.linalg.norm(b-a))
        for s in np.arange(0.,length+1e-6,cfg['step']):
            d=distance+float(s)
            if d>cfg['horizon']:return cap
            q=a+(b-a)*min(1.,s/max(length,1e-9))
            extra=max(0.,float(clearance_at(q)))
            local=cfg['narrow_speed']+(cfg['max_linear']-cfg['narrow_speed'])*min(1.,extra/.35)
            allowance=max(0.,d-cfg['max_linear']*cfg['reaction_time'])
            cap=min(cap,math.sqrt(local*local+2*cfg['deceleration']*allowance))
        distance+=length
        if i+1<len(route):
            nxt=np.asarray(route[i+1],float)-b;prev=b-a
            turn=abs(math.atan2(prev[0]*nxt[1]-prev[1]*nxt[0],float(prev@nxt)))
            if turn>.26:
                local=max(.12,.25*(1-min(turn,math.pi/2)/math.pi))
                cap=min(cap,math.sqrt(local*local+2*cfg['deceleration']*max(0.,distance-.25)))
        a=b
        if distance>cfg['horizon']:break
    return cap

class CommandSlew:
    """Simulation-clock ramp. Emergency stop intentionally bypasses the ramp."""
    def __init__(self,cfg):
        self.cfg=cfg;self.value=np.zeros(3)
    def update(self,target,dt,emergency=False):
        target=np.asarray(target,dtype=float)
        if emergency or not np.isfinite(target).all():
            self.value[:]=0.;return self.value.copy()
        target=np.clip(target,[-self.cfg['max_linear'],-self.cfg['max_lateral'],-self.cfg['max_angular']],
                       [self.cfg['max_linear'],self.cfg['max_lateral'],self.cfg['max_angular']])
        dt=min(.05,max(0.,float(dt)))
        for i in range(3):
            decelerating=abs(target[i])<abs(self.value[i]) or target[i]*self.value[i]<0
            rate=(self.cfg['deceleration'] if decelerating else self.cfg['acceleration']) if i<2 else self.cfg['angular_acceleration']
            self.value[i]+=float(np.clip(target[i]-self.value[i],-rate*dt,rate*dt))
        return self.value.copy()
