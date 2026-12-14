"""Observed, straight reverse motion limited to the two first-floor operating tables."""
import math
import numpy as np
from .adaptive_speed import corridor_limit
from .course_arms import SHOP_DOCKS, DROP_DOCKS

MAX_SPEED = .16
EXIT_DISTANCE = .52
REAR_SCAN_OFFSET = .24
FLOOR = 'store_f1'
STATIONS = tuple(dock[:2] for dock in SHOP_DOCKS)


def entry_half_width(dock, remaining, near_width=.17):
    """Lateral space at the delivery dock, tapering to its original near-table limit."""
    if tuple(dock) not in DROP_DOCKS:
        return near_width
    return near_width + min(.115, max(0., (remaining-.38)*.25))


def angle_delta(a, b):
    return math.atan2(math.sin(a-b), math.cos(a-b))


def station_at(scene, xy, yaw):
    if scene != FLOOR or not np.isfinite([*xy[:2], yaw]).all():
        return None
    if abs(angle_delta(yaw, math.pi/2)) > math.radians(20):
        return None
    nearest = min(STATIONS,key=lambda point: math.dist(xy[:2],point))
    return nearest if math.dist(xy[:2],nearest) <= .37 else None


def scan_valid(scan, sim_now, wall_now, cfg):
    return (scan is not None and scan[0] is not None and
            -.12 <= sim_now-scan[1] <= cfg['scan_max_sim_age'] and
            0 <= wall_now-scan[2] <= cfg['scan_max_wall_age'])


def reverse_guard(scene, station, start, start_yaw, xy, yaw, speed, measured_speed,
                  front, rear, sim_now, wall_now, cfg, grid, pedestrians):
    def stopped(reason):
        return dict(hard_stop=True, limit=0., reason=reason, **travel)
    travel = {}
    if (station is None or station_at(scene, start, start_yaw) != tuple(station)
            or not np.isfinite([*xy[:2], yaw, speed, measured_speed]).all()
            or not 0 < speed <= MAX_SPEED):
        return stopped('station_reverse_scope')
    forward = np.array([math.cos(start_yaw), math.sin(start_yaw)])
    offset = np.asarray(xy[:2])-np.asarray(start[:2])
    progress = -float(offset @ forward)
    lateral = float(offset @ [-forward[1], forward[0]])
    travel = dict(travel_m=progress, lateral_m=lateral)
    if (not -.09 <= progress <= .69 or abs(lateral) > .17 or xy[1] < station[1]-.89
            or abs(angle_delta(yaw, start_yaw)) > math.radians(16)
            or abs(angle_delta(yaw, math.pi/2)) > math.radians(26)):
        return stopped('station_reverse_pose')
    if not scan_valid(front, sim_now, wall_now, cfg):
        return stopped('station_front_scan_invalid')
    if not scan_valid(rear, sim_now, wall_now, cfg):
        return stopped('station_rear_scan_invalid')
    xy = np.asarray(xy[:2], dtype=float)
    direction = -np.array([math.cos(yaw), math.sin(yaw)])
    # Check the inflated grid through the full remaining departure, including braking margin.
    length = max(.18, EXIT_DISTANCE+.12-progress)
    end = xy + length*direction
    if grid is None or not grid.line_is_free(xy, end):
        return stopped('station_reverse_map')
    for npc in pedestrians:
        center = np.asarray(npc['position'][:2], dtype=float)
        velocity = np.asarray(npc['velocity'][:2], dtype=float)
        if not np.isfinite([*center, *velocity]).all():
            return stopped('station_reverse_pedestrian')
        for future in (0., .4, .8, 1.2):
            delta = center + future*velocity - xy
            along = np.clip(delta @ direction, 0., length)
            if np.linalg.norm(delta-along*direction) < .83:
                return stopped('station_reverse_pedestrian')
    # Rear scan's local +X is backward. Rotate the original front scan into that same frame.
    points = np.concatenate((rear[0], -front[0]))
    body = {**cfg, 'front_extent': cfg['rear_extent'], 'rear_extent': cfg['front_extent']}
    guard = corridor_limit(points, max(speed, abs(measured_speed)), 0., body, abs(measured_speed))
    return {**guard, 'limit': min(speed, guard['limit']), **travel}
