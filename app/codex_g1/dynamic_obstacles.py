"""Local obstacle tracks from timestamped lidars and temporary occupancy for route repair."""
from collections import deque
from dataclasses import dataclass
import math

import numpy as np


class OdomHistory:
    def __init__(self):
        self.samples = deque(maxlen=160)

    def add(self, t, x, y, yaw):
        if self.samples and t < self.samples[-1][0]:
            self.samples.clear()
        self.samples.append((t, x, y, yaw))

    def at(self, t):
        """Interpolate at measurement time, reject unpaired scans after a pause or portal."""
        if not self.samples or t < self.samples[0][0] - .08 or t > self.samples[-1][0] + .08:
            return None
        hi = self.samples[-1]
        for lo in reversed(self.samples):
            if lo[0] <= t:
                if hi[0] == lo[0]:
                    return lo[1:]
                if hi[0] - lo[0] > .22:
                    return None
                f = (t-lo[0]) / (hi[0]-lo[0])
                return (lo[1]+f*(hi[1]-lo[1]), lo[2]+f*(hi[2]-lo[2]),
                        lo[3]+f*math.remainder(hi[3]-lo[3], 2*math.pi))
            hi = lo
        return hi[1:]


def clusters(points, pose, grid):
    """Group compact, contiguous beam returns outside the static inflated map."""
    if points is None or len(points) < 2:
        return []
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    points = np.asarray(points)
    wx = x + c*points[:, 0] - s*points[:, 1]
    wy = y + s*points[:, 0] + c*points[:, 1]
    ix = np.rint((wx-grid.min_x)/grid.resolution).astype(int)
    iy = np.rint((wy-grid.min_y)/grid.resolution).astype(int)
    inside = ((ix>=0) & (iy>=0) & (ix<grid.width) & (iy<grid.height))
    dist = np.hypot(points[:, 0], points[:, 1])
    keep = inside & (dist >= .40) & (dist <= 4.5)
    keep[inside] &= grid.free[iy[inside], ix[inside]]
    hits = np.flatnonzero(keep)
    if len(hits) < 2:
        return []
    cloud = np.column_stack((wx[hits], wy[hits]))
    cuts = np.flatnonzero((np.diff(hits)>1) | (np.linalg.norm(np.diff(cloud, axis=0), axis=1)>.20)) + 1
    found = []
    for group in np.split(cloud, cuts):
        if len(group) < 2:
            continue
        width = np.linalg.norm(np.ptp(group,axis=0))
        # Keep the full observed extent of a cart or a long unmapped barrier.
        # Each circular segment can be inflated by the same planner as a person.
        for segment in np.array_split(group,max(1,math.ceil(width/.95))):
            radius = max(.12,.5*np.linalg.norm(np.ptp(segment,axis=0))+.035)
            center = segment.mean(axis=0)
            radial = center-[x,y]
            center += .65*radius*radial/max(.01,np.linalg.norm(radial))
            found.append((center, radius))
    return found


@dataclass
class Track:
    position: np.ndarray
    radius: float
    velocity: np.ndarray
    stamp: float
    observations: int = 1


class LaserTracks:
    def __init__(self, side):
        self.side = side
        self.tracks = {}
        self.next_id = 0
        self.stamp = -math.inf

    def update(self, t, detections):
        if t < self.stamp:
            self.tracks.clear()
        if t == self.stamp:
            return
        self.stamp = t
        self.tracks = {i: tr for i,tr in self.tracks.items() if t-tr.stamp <= .60}
        pairs = []
        for i, tr in self.tracks.items():
            dt = t-tr.stamp
            predicted = tr.position + dt*tr.velocity
            for j, (center, _) in enumerate(detections):
                gap = float(np.linalg.norm(center-predicted))
                if gap < .17 + 1.5*dt:
                    pairs.append((gap,i,j))
        matched = set()
        taken = set()
        for _, i, j in sorted(pairs):
            if i in taken or j in matched:
                continue
            tr = self.tracks[i]
            pos, radius = detections[j]
            velocity = (pos-tr.position)/max(.025,t-tr.stamp)
            velocity *= min(1., 1.8/max(.01,np.linalg.norm(velocity)))
            weight = .65 if tr.observations < 3 else .38
            self.tracks[i] = Track(pos,radius,(1-weight)*tr.velocity+weight*velocity,t,tr.observations+1)
            matched.add(j)
            taken.add(i)
        for j, (pos, radius) in enumerate(detections):
            if j not in matched:
                self.next_id += 1
                self.tracks[self.next_id] = Track(pos,radius,np.zeros(2),t)

    def active(self, now):
        rows = []
        for key, tr in self.tracks.items():
            age = now-tr.stamp
            if tr.observations >= 2 and -.12 <= age <= .60:
                rows.append(dict(id=f'lidar_{self.side}_{key}',source='lidar',
                                 position=(tr.position+max(0.,age)*tr.velocity).tolist(),
                                 velocity=tr.velocity.tolist(), radius=float(tr.radius), sim_time=now))
        return rows


def fuse_tracks(laser, reported, now):
    rows = []
    for item in reported:
        age = now-item.get('sim_time',now)
        if -.15 <= age <= .65:
            row = dict(item)
            row['source'] = 'npc_feedback'
            row['position'] = [p+v*max(0.,age) for p,v in zip(item['position'],item['velocity'])]
            rows.append(row)
    for track in laser:
        if not any(math.dist(track['position'],row['position']) < max(.38,row.get('radius',.28)+.15)
                   for row in rows):
            rows.append(track)
    return rows


def dynamic_cells(grid, obstacles, body_radius):
    """Local occupancy includes the G1 turning footprint and near-future obstacle sweep."""
    extra = set()
    for row in obstacles:
        x, y = row['position']
        vx, vy = row['velocity']
        radius = body_radius + row.get('radius',.28) + grid.resolution*.71
        n = math.ceil(radius/grid.resolution)
        steps = max(1, math.ceil(math.hypot(vx,vy)*.85/grid.resolution))
        for k in range(steps+1):
            t = .85*k/steps
            cx,cy = x+t*vx, y+t*vy
            ix,iy = grid.grid_index(cx,cy)
            for j in range(max(0,iy-n),min(grid.height,iy+n+1)):
                for i in range(max(0,ix-n),min(grid.width,ix+n+1)):
                    if math.dist(grid.world(i,j),(cx,cy)) <= radius:
                        extra.add((i,j))
    return extra


def checked_path(grid, xy, goal, extra):
    """A* ends at a cell center. Retain the measured start and exact requested endpoint."""
    path = grid.astar(tuple(xy),tuple(goal),extra)
    if not path:
        return None
    middle = grid.simplify_path(path,extra_blocked=extra)
    route = [list(xy), *[list(p) for p in middle[1:]]]
    if len(route)==1 or math.dist(route[-1],goal)>1e-6:
        route.append(list(goal))
    else:
        route[-1] = list(goal)
    if all(grid.line_is_free(a,b,extra_blocked=extra) for a,b in zip(route,route[1:])):
        return route
    return None


def detour(grid, xy, tail, obstacles, cfg, *, edge_reserve=0.):
    """Try a nearby downstream rejoin first. Keep the exact original destination."""
    body = math.hypot(max(cfg['front_extent'],cfg['rear_extent']),cfg['half_width'])+cfg['margin']
    local = [r for r in obstacles if math.dist(xy,r['position']) < 4.6]
    extra = dynamic_cells(grid,local,body)
    if not extra or grid.grid_index(*xy) in extra:
        return None
    # Route data can contain a single long straight segment. Split it for a local rejoin.
    samples = [tuple(xy)]
    for point in tail:
        last = samples[-1]
        steps = max(1, math.ceil(math.dist(last,point)/.65))
        for j in range(1,steps+1):
            samples.append(tuple(a+(b-a)*j/steps for a,b in zip(last,point)))
    blocked = [i for i,(a,b) in enumerate(zip(samples,samples[1:]))
               if not grid.line_is_free(a,b,extra_blocked=extra)]
    if not blocked:
        return None
    if edge_reserve > 0.:
        # Extra clearance only for the temporary route. In particular, avoid
        # asking a loaded biped to pivot on the last open cell of a sidewalk.
        # If the gap is too tight we keep yielding, with live scans and the
        # existing progress timer. Never widen the map or snap a pose.
        j,i = np.nonzero(grid.free & (grid.obstacle_distance < edge_reserve))
        extra.update(zip(i.tolist(),j.tolist()))
        if grid.grid_index(*xy) in extra:
            return None
    index = min(blocked[-1]+2,len(samples)-1)
    for rejoin in range(index, len(samples)):
        repaired = checked_path(grid,xy,samples[rejoin],extra)
        if repaired and grid.path_length(repaired) <= math.dist(xy,samples[rejoin])+4.:
            return repaired + [list(p) for p in samples[rejoin+1:]]
        if math.dist(samples[index],samples[rejoin]) > 2.:
            break
    return None


class ObstacleWait:
    """Briefly yield to crossings before trying a detour, with bounded replan cost."""
    def __init__(self):
        self.blocked_since = None
        self.next_attempt = -math.inf

    def should_replan(self, stamp, constrained):
        if not constrained:
            self.blocked_since = None
            return False
        if self.blocked_since is None:
            self.blocked_since = stamp
        if stamp-self.blocked_since < 1.0 or stamp < self.next_attempt:
            return False
        self.next_attempt = stamp+2.
        return True
