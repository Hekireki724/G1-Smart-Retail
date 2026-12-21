"""Carry a physically held shelf product to its checkout receiving position."""
import json
import math
import os
import time
import numpy as np
from std_msgs.msg import Bool

from .adaptive_speed import feedback_interval, STATION_POLL_SECONDS, corridor_limit, stopping_speed
from .course_arms import STOCK, require_carry_feedback
from .district import pedestrian_limit
from .dynamic_obstacles import ObstacleWait, detour
from .geometry import normalize_angle
from .station_reverse import FLOOR, entry_half_width, scan_valid

LOAD_SPEED = .25
LOCKED_AISLE_SPEED = .80
ARTICULATED_AISLE_SPEED = .70
LOAD_ANGULAR = .27
MAX_TRANSIT_SIM_SECONDS = 110.
MAX_TRANSIT_WALL_SECONDS = 840.


def facing_checkout(dock, xy, yaw):
    """The straight approach can remove this offset while closing the last metre."""
    return (.80 <= dock[1]-xy[1] <= 1.34 and abs(dock[0]-xy[0]) <= .22
            and abs(normalize_angle(dock[2]-yaw)) <= .12)


def transit_seconds(route, start_yaw, end_yaw, articulated):
    """Bound the whole transfer separately from the local progress watchdogs."""
    segments = [(a, b) for a, b in zip(route, route[1:]) if math.dist(a, b) > 1e-6]
    distance = sum(math.dist(a, b) for a, b in segments)
    seconds = 45. + 2.*distance/LOAD_SPEED
    if articulated:
        # A loaded pivot is bracketed by measured stops. Budget the time
        # for each bend, including the final turn to face the checkout.
        headings = [start_yaw] + [math.atan2(b[1]-a[1], b[0]-a[0]) for a, b in segments] + [end_yaw]
        for a, b in zip(headings, headings[1:]):
            yaw = abs(normalize_angle(b-a))
            if yaw > .075:
                seconds += 2.*yaw/LOAD_ANGULAR + .65 + .50
    return max(MAX_TRANSIT_SIM_SECONDS, seconds)


def aisle_heading_cap(error):
    """Ease back into a loaded stride after aligning to the next aisle."""
    # At 0.16 rad the old joint-policy follower jumped from 0.16 m/s to
    # 0.25 m/s, then accelerated again while yaw was still near saturation.
    # Hold the slow step through the bend. Blend into cruise without a
    # speed discontinuity at either end of the steering interval.
    a = min(1., max(0., (.125-abs(error))/.09))
    return .16 + (ARTICULATED_AISLE_SPEED-.16)*a*a*(3.-2.*a)


def staging_heading(xy, target):
    """Steer along the checkout lane while still braking at its actual centre."""
    dx, dy = target[0]-xy[0], target[1]-xy[1]
    # The staging point is followed by a standing turn. Do not chase a
    # few centimetres of depth error at an ever-increasing steering angle.
    # Extend only the heading reference. Distance, obstacle, position and
    # stopping tests still use the original target.
    if abs(dy) < .14 and .04 < abs(dx) < .78:
        dx = math.copysign(.78, dx)
    return math.atan2(dy, dx)


def observe(c, arms, contacts, state=None):
    state = c.control_pose() if state is None else state
    if (c.oracle.manifest.get('scene_id') != FLOOR or c.navigation_cancel.is_set()
            or c.contact_active or c.collision_events != contacts or c.locomotion_fault):
        raise RuntimeError("持货运输已取消、碰撞或步态异常")
    xyzw = state['orientation_xyzw']
    up = 1.-2.*(xyzw[0]**2+xyzw[1]**2)
    if not (up >= .90 and state['position'][2] >= .65):
        raise RuntimeError("持货时机身姿态失稳")
    stamp = state['sim_stamp']
    sim = stamp['sec']+stamp['nanosec']/1e9
    require_carry_feedback(arms.state(), sim)
    front, rear = c._station_scan_pair()
    now = time.monotonic()
    if (now-c.odom_time > c.speed_config['scan_max_wall_age'] or
            not all(scan_valid(s,sim,now,c.speed_config) for s in (front,rear))):
        def ages(scan):
            return "缺失" if scan is None else f"仿真 {sim-scan[1]:.3f} s，接收 {now-scan[2]:.3f} s"
        raise RuntimeError(f"运输前后激光或里程计数据无效（前 {ages(front)}，后 {ages(rear)}，里程计 {now-c.odom_time:.3f} s）")
    return state, sim, np.concatenate((front[0],-rear[0])), up


def measured_foot_support(logs, sim):
    """Read the two measured world-frame feet on the same clock as odometry."""
    body = json.loads((logs/'state.json').read_text())
    feet = body['feet_position']
    if (not math.isfinite(body['t']) or abs(body['t']-sim) > .4 or len(feet) != 2
            or not all(len(foot) == 3 and all(map(math.isfinite,foot)) for foot in feet)
            or body['fault'] or body['obstacle_contacts']):
        raise RuntimeError("持货期间未取得有效的双足与底盘反馈")
    center = [sum(foot[k] for foot in feet)/2 for k in (0,1)]
    return center, all(.014 < foot[2] < .055 for foot in feet)


def clear_loaded_segment(c, xy, yaw, points, goal):
    if not c.oracle.grid.line_is_free(xy, goal):
        return False
    # Express the measured front and rear points along this candidate segment.
    angle = math.atan2(goal[1]-xy[1], goal[0]-xy[0])-yaw
    co, si = math.cos(angle), math.sin(angle)
    beam = corridor_limit(points @ np.array([[co,-si],[si,co]]), LOAD_SPEED, 0., c.speed_config)
    return not beam['hard_stop'] and beam['free_path'] >= math.dist(xy,goal)+.04


def visible_straight_target(c, xy, yaw, points, route, index):
    """Look past a nearby planner sample on the same lidar-visible straight."""
    if index >= len(route)-1:
        return index
    here = np.asarray(xy)
    current = np.asarray(route[index])
    ahead = np.asarray(route[index+1])
    direct = ahead-here
    length = np.linalg.norm(direct)
    if not .18 < length <= 2.22:
        return index
    along = (current-here)@direct/length
    # Preserve right-angle bends; the original vertex must be on the chord
    # and in front of the robot before a farther target can replace it.
    if not -.035 <= along <= length or np.linalg.norm(current-here-direct*(along/length)) > .080:
        return index
    return index+1 if clear_loaded_segment(c,xy,yaw,points,ahead) else index


def plan(c, state, points, goal):
    xy = state['position'][:2]
    if clear_loaded_segment(c, xy, state['yaw'], points, goal):
        return 'direct', [list(xy),list(goal)]
    extra = c._local_extra_blocked(state)
    path = c.oracle.grid.astar(xy,goal,extra)
    if not path:
        raise RuntimeError("货架与收银台间没有净空足够的持货路径")
    middle = c.oracle.grid.simplify_path(path,extra_blocked=extra)
    route = [list(xy), *[list(v) for v in middle[1:]]]
    if math.dist(route[-1],goal) > .015:
        route.append(list(goal))
    if len(route)<2 or any(not c.oracle.grid.line_is_free(a,b,extra_blocked=extra)
                           for a,b in zip(route,route[1:])):
        raise RuntimeError("持货 A* 路径未通过地图净空复核")
    return 'astar', route


def transfer(c, source, destination, arms):
    if not any(tuple(source)==item['pick_dock'] and tuple(destination)==item['drop_dock'] for item in STOCK.values()):
        raise ValueError("持货短途仅用于一楼货架到收银台")
    contacts = c.collision_events
    initial, _, _, _ = observe(c,arms,contacts)
    if math.dist(initial['position'][:2],source[:2]) >= .36:
        raise RuntimeError("未处于货架持货出发位")
    goal = [destination[0],destination[1]-.85]
    if initial.get('execution_backend') == 'joint_policy':
        # Leave a longer straight for a loaded walking approach. Keep the
        # original handoff if the staging segment is occupied on the map.
        inlet = [destination[0],destination[1]-1.025]
        if c.oracle.grid.line_is_free(inlet,goal):
            goal = inlet
    phase = 'depart'
    actual = [initial['position'][:2]]
    max_command = 0.
    def checked_state(state=None):
        sample = observe(c,arms,contacts,state)
        c.transfer_scope_pub.publish(Bool(data=True))
        return sample

    try:
        departure = c.leave_station(list(source[:2]),[source[0]+.85,source[1]-.43],
                                    monitor=checked_state)
        state, sim, points, _ = checked_state()
        mode, route = plan(c,state,points,goal)
        if initial.get('execution_backend') == 'joint_policy' and mode=='astar':
            # Replace only a verified, short, shallow final bend with a straight
            # line to the same target. Re-test local occupancy and laser data en route.
            extra = c._local_extra_blocked(state)
            for j,q in enumerate(route[:-1]):
                dx,dy = abs(q[0]-goal[0]),abs(q[1]-goal[1])
                if (.75 <= dx <= 1.92 and dy < .26*dx
                        and c.oracle.grid.line_is_free(q,goal,extra_blocked=extra)):
                    route = route[:j+1] + [list(goal)]
                    break
        actual.append(state['position'][:2])
        backend = initial.get('execution_backend')
        articulated = backend == 'joint_policy'
        locked = backend == 'locked_planar'
        cruise_speed = {'locked_planar':LOCKED_AISLE_SPEED,
                        'joint_policy':ARTICULATED_AISLE_SPEED}.get(backend,LOAD_SPEED)
        c._progress('carry_transfer_start', departure=departure, route=route, mode=mode,
                    max_speed_mps=cruise_speed)
        phase = 'brake_departure'
        index = 1
        transit_start = sim
        transit_budget = transit_seconds(route, state['yaw'], destination[2], articulated)
        # All detours share one reserve. Repeated replanning cannot reset
        # either deadline or extend the mission indefinitely.
        budget_ceiling = transit_budget + (MAX_TRANSIT_SIM_SECONDS if articulated else 0.)
        # The presentation renderer can run at 0.15 real-time factor. Keep
        # both time limits finite on a longer fixture-to-checkout A* route.
        deadline = time.monotonic()+max(MAX_TRANSIT_WALL_SECONDS, budget_ceiling/.15+30.)
        brake_start = sim
        quiet_since = None
        last_sample = sim
        last_trace = -1.
        best_distance = math.inf
        last_progress = sim
        previous_heading = state['yaw']
        turn_best = math.inf
        turn_progress = sim
        aisle_turn_start = None
        aisle_turn_retried = False
        alignment_retried = False
        retry_phase = 'aim_aisle'
        centering_passes = 0
        center_direction = 1.
        center_y = None
        landing_start = None
        landing_origin = None
        obstacle_wait = ObstacleWait()
        safety_wait = None
        while time.monotonic()<deadline:
            state, sim, points, up = checked_state()
            if sim-transit_start > transit_budget:
                raise RuntimeError("持货运输超过仿真时间上限")
            xy, yaw = state['position'][:2], state['yaw']
            people = c.pedestrians()
            if any(math.dist(xy,p['position'][:2]) < .8 for p in people):
                # Preserve grip and measured support while a person crosses the staging lane.
                c.publish_velocity(0.,0.)
                c.pedestrian_status = dict(action='yield',limit=0.,reason='loaded_pedestrian_clearance')
                if safety_wait is None:
                    safety_wait = sim
                if sim-safety_wait > 16.:
                    raise RuntimeError("行人持续占用持货安全距离")
                last_progress = turn_progress = sim
                time.sleep(feedback_interval(c, STATION_POLL_SECONDS))
                continue
            if safety_wait is not None:
                # Re-enter loaded transit through a measured rest before pivoting.
                if phase in ('track','aim_aisle'):
                    phase,brake_start,quiet_since = 'brake_waypoint',sim,None
                safety_wait = None
            speed = math.hypot(*state['linear_velocity'][:2])
            omega = state['angular_velocity'][2]
            if sim-last_sample >= .20:
                actual.append(list(xy))
                last_sample = sim
            if (articulated or locked) and phase in ('aim_aisle','track'):
                next_index = visible_straight_target(c,xy,yaw,points,route,index)
                if next_index != index:
                    index = next_index
                    best_distance = math.inf
            target = route[index]
            distance = math.dist(xy,target)
            remaining = destination[1]-xy[1]
            lateral = abs(xy[0]-destination[0])
            lane = lateral <= .045 and .67 <= remaining <= 1.25
            if (phase == 'track' and index == len(route)-1 and .67 <= remaining <= 1.25
                    and state.get('execution_backend') == 'joint_policy'):
                # A loaded free base keeps stepping after receiving zero. Read
                # the actual odometry in the aisle direction to brake before
                # crossing the centerline, leaving room for the final pivot.
                vx,vy = state['linear_velocity'][:2]
                toward = math.copysign(1.,destination[0]-xy[0])*(math.cos(yaw)*vx-math.sin(yaw)*vy)
                # The pelvis can pause during double support and then coast
                # through another half step. Preserve that allowance even
                # when the instantaneous forward velocity is close to zero.
                stop_distance = min(.17,.095+.32*max(toward,0.)+max(toward,0.)**2/(2*.75))
                if os.environ.get("G1_PHYSICS_PACER") == "1":
                    # Leave extra lateral room for sway during the loaded pivot.
                    stop_distance = min(.09,stop_distance)
                lane = lane or lateral <= stop_distance
            near_lane = articulated and index == len(route)-1 and distance < 1.35
            foot_lead = None
            feet_down = False
            if (near_lane and phase in ('track','landing_step','brake')) or (articulated and phase=='brake_departure'):
                feet, feet_down = measured_foot_support(arms.logs,sim)
                heading = (math.cos(yaw),math.sin(yaw))
                foot_lead = sum((xy[k]-feet[k])*heading[k] for k in (0,1))
            if phase == 'track' and lane and near_lane:
                # Slow down before the staging pivot. If the body is still
                # moving past its supporting feet, finish the forward step in
                # a newly checked corridor before engaging the standing anchor.
                projected_lead = foot_lead + .19*max(0.,state['linear_velocity'][0])
                if projected_lead > .067 or speed > .17:
                    phase = 'landing_step'
                    landing_start, landing_origin = sim, xy
            if phase == 'landing_step':
                ahead = [xy[k]+.30*heading[k] for k in (0,1)]
                finishing = (foot_lead <= .050 and speed <= .17 and feet_down)
                if (finishing or sim-landing_start > 1.15 or math.dist(xy,landing_origin) >= .135
                        or up < .974 or not clear_loaded_segment(c,xy,yaw,points,ahead)):
                    phase, lane = 'track', True
            if phase == 'track' and index == len(route)-1 and lane:
                c.stop()
                phase = 'brake'
                brake_start = sim
                c._progress('carry_lane_braking', position=xy, sim_time=sim, yaw=yaw)
            if phase == 'track' and index < len(route)-1:
                # A path vertex is a sample of the aisle centerline. Chasing it
                # after the pelvis has passed it can reverse a loaded step's yaw.
                preview = False
                if (articulated or locked) and distance < .43:
                    ahead = route[index+1]
                    heading = math.atan2(ahead[1]-xy[1], ahead[0]-xy[0])
                    preview = (abs(normalize_angle(heading-yaw)) <= .68
                               and clear_loaded_segment(c, xy, yaw, points, ahead))
                if distance < .11 or preview:
                    index += 1
                    best_distance = math.inf
                    continue
            linear = angular = 0.
            if phase in ('aim_center','brake_center_heading','center_staging','brake_center',
                         'align','brake_table_heading','done'):
                width = entry_half_width(destination, remaining)
                clear = c.oracle.grid.line_is_free(xy,(destination[0],xy[1]))
                if lateral > width or not .46 <= remaining <= 1.40 or not clear:
                    c._progress('carry_staging_outside', phase=phase, sim_time=sim, position=xy,
                                yaw=yaw, speed=speed, lateral=lateral, width=width,
                                remaining=remaining, centerline_free=clear)
                    raise RuntimeError("持货底盘离开收银台进站通道")
            if phase == 'track':
                facing = math.atan2(target[1]-xy[1],target[0]-xy[0])
                if near_lane and .67 <= remaining <= 1.25:
                    facing = staging_heading(xy, target)
                error = normalize_angle(facing-yaw)
                # The physical fixture only steps once facing within 0.32 rad.
                if abs(error) <= .32:
                    linear = min(LOAD_SPEED,max(.075,.59*distance))
                    if abs(error) > .16:
                        linear = min(linear,.16)
                if (articulated or locked) and 0. < linear and abs(error) <= .16:
                    # Preserve normal tracking through small yaw corrections.
                    # Reserve the reaction and braking distance to the visible
                    # path vertex before requesting the higher locked-base speed.
                    brake_margin = .28 if articulated else .13
                    if articulated:
                        heading_cap = aisle_heading_cap(error)
                    else:
                        turn_weight = min(1.,max(0.,abs(error)-.055)/.105)
                        heading_cap = cruise_speed - (cruise_speed-LOAD_SPEED)*turn_weight
                    distance_cap = max(LOAD_SPEED, stopping_speed(max(0.,distance-brake_margin),c.speed_config))
                    linear = min(cruise_speed,heading_cap,distance_cap)
                    if index == len(route)-1:
                        linear = min(linear, .10 + .18*max(0.,distance-.10))
                    if articulated and up < .977:
                        linear = min(linear,LOAD_SPEED)
                steering = .19 if linear else LOAD_ANGULAR
                gain = 1.4 if linear else 1.5
                angular = max(-steering,min(steering,gain*error)) if abs(error)>.03 else 0.
                if articulated and (abs(error) > .32 or (up < .973 and speed > .24)):
                    # Complete the current step before pivoting or issuing a
                    # different forward command. In particular a leaning pelvis
                    # cannot use a new waypoint as a release from the brake.
                    c.stop()
                    phase, brake_start, quiet_since = 'brake_waypoint', sim, None
                    aisle_turn_start = None
                    aisle_turn_retried = False
                    linear = angular = 0.
                    c._progress('carry_waypoint_braking', position=xy, sim_time=sim,
                                target=target, yaw_error=error, speed=speed, up=up)
                if (articulated and .65 < remaining < 1.34 and lateral <= 1.95
                        and distance < 2.22 and linear > 0.):
                    # Taper speed across the last planner samples, not just the
                    # last one. Use measured lateral distance and the smaller
                    # of the usual forward cap and this approach cap.
                    linear = min(linear, .103 + min(.14,.096*max(0.,lateral-.15)))
                if near_lane and linear > 0.:
                    # The old .25 m/s straight leg reached the line at .29 m/s
                    # despite already decreasing its command close to the goal.
                    linear = min(linear, .090 + min(.09,.10*max(0.,distance-.12)))
                if distance < best_distance-.018 or abs(normalize_angle(yaw-previous_heading)) > .075:
                    best_distance = min(distance,best_distance)
                    previous_heading = yaw
                    last_progress = sim
                if sim-last_progress > 10.:
                    raise RuntimeError("持货运输步态没有实测进展")
            elif phase == 'landing_step':
                linear = .10
            elif phase in ('brake_departure','brake_aisle_heading','brake','brake_center',
                           'brake_center_heading','brake_table_heading','brake_pivot_retry','brake_waypoint'):
                # Match the physical loaded-gait fixture's successive rest windows.
                span,threshold,next_phase = {
                    'brake_departure':(.65,.075,'aim_aisle'),
                    'brake_waypoint':(.65,.075,'aim_aisle'),
                    'brake_aisle_heading':(.50,.085,'track'),
                    'brake':(.85,.08,'align'),
                    'brake_center':(.85,.08,'align'),
                    'brake_center_heading':(.60,.08,'center_staging'),
                    'brake_table_heading':(.60,.09,'done'),
                    'brake_pivot_retry':(.85,.08,retry_phase),
                }[phase]
                if sim-brake_start > 8.:
                    raise RuntimeError("持货阶段制动未稳定 " + phase)
                quiet_rotation = phase not in ('brake_pivot_retry','brake_waypoint') or abs(omega) <= .14
                if phase == 'brake_departure' and articulated:
                    span = .95
                    quiet_rotation = feet_down and abs(foot_lead) <= .060 and abs(omega) <= .14 and up >= .985
                if phase == 'brake' and foot_lead is not None:
                    quiet_rotation = abs(omega) <= .14 and feet_down and abs(foot_lead) <= .065 and up >= .98
                if phase == 'brake_waypoint':
                    quiet_rotation = quiet_rotation and up >= .979
                if speed <= threshold and quiet_rotation:
                    if quiet_since is None:
                        quiet_since = sim
                else:
                    quiet_since = None
                minimum_rest = phase != 'brake_pivot_retry' or sim-brake_start >= 1.4
                if quiet_since is not None and sim-quiet_since >= span and minimum_rest:
                    # A loaded G1 can recoil after first crossing the staging
                    # centerline. Give the 90-degree pivot lateral clearance
                    # from the measured, settled position.
                    # After a pivot rest the feet may already face the belt.
                    # Turning back across the aisle here can leave the funnel.
                    # Keep the normal table brake and all final stance checks.
                    if (articulated and next_phase == 'align'
                            and facing_checkout(destination, xy, yaw)):
                        next_phase = 'brake_table_heading'
                    elif next_phase == 'align' and lateral > .13:
                        if centering_passes >= 2:
                            raise RuntimeError("持货回中制动后未获得收银台转向余量")
                        center_direction = 1. if destination[0] > xy[0] else -1.
                        center_y = xy[1]
                        centering_passes += 1
                        target_yaw=0. if center_direction>0. else math.pi
                        next_phase=('aim_center' if state.get('execution_backend')=='joint_policy'
                                    and abs(normalize_angle(target_yaw-yaw))>.33
                                    else 'center_staging')
                        c._progress('carry_staging_recenter', sim_time=sim, position=xy,
                                    yaw=yaw, lateral=lateral, attempt=centering_passes)
                    phase = next_phase
                    quiet_since = None
                    last_progress = sim
                    c._progress('carry_rest_confirmed', position=xy,sim_time=sim,yaw=yaw,next_phase=phase)
            elif phase == 'aim_aisle':
                if aisle_turn_start is None:
                    aisle_turn_start = yaw
                error = normalize_angle(math.atan2(target[1]-xy[1],target[0]-xy[0])-yaw)
                if abs(error) <= .075:
                    phase = 'brake_aisle_heading'
                    brake_start = sim
                    c.stop()
                else:
                    angular = max(-LOAD_ANGULAR,min(LOAD_ANGULAR,1.5*error))
            elif phase == 'aim_center':
                # Crossing the staging centerline can leave the target behind.
                # Face the correction corridor under the same live guards
                # as the other pivots before requesting forward steps.
                facing=0. if center_direction>0. else math.pi
                error=normalize_angle(facing-yaw)
                # A step can carry the pelvis across the centerline briefly
                # while both feet remain on its original side. Finish the
                # measured turn before braking and reassessing the next step.
                if abs(error)<=.13:
                    c.stop()
                    phase='brake_center_heading'
                    brake_start=sim
                    quiet_since=None
                else:
                    angular=max(-.23,min(.23,.95*error))
            elif phase == 'center_staging':
                # Cross the aisle along the current east/west heading without
                # chasing the bearing of an arbitrarily close waypoint.
                signed_gap = center_direction*(destination[0]-xy[0])
                facing = math.atan2(max(-.045,min(.045,center_y-xy[1])),
                                    center_direction*max(.35,lateral))
                error = normalize_angle(facing-yaw)
                if signed_gap <= .03:
                    c.stop()
                    phase = 'brake_center'
                    brake_start = sim
                    quiet_since = None
                elif abs(error) > .44:
                    raise RuntimeError("持货回中缺少正向走廊航向")
                elif sim-last_progress > 8.:
                    raise RuntimeError("持货回中未在限时内走到收银台中心线")
                else:
                    linear = min(.105,max(.065,.53*lateral))
                    angular = max(-.15,min(.15,1.25*error))
            elif phase == 'align':
                error = normalize_angle(destination[2]-yaw)
                if abs(error) <= .058:
                    c.stop()
                    phase = 'brake_table_heading'
                    brake_start = sim
                    quiet_since = None
                else:
                    angular = max(-LOAD_ANGULAR,min(LOAD_ANGULAR,1.5*error))
            if articulated and abs(angular)>.01 and ((phase=='aim_aisle' and aisle_turn_retried) or
                                                    (phase=='align' and alignment_retried)):
                # The measured rest/retry guard has fired. Overcome the
                # loaded double-support dead zone within LOAD_ANGULAR.
                angular = math.copysign(max(abs(angular),.185),angular)
            if phase in ('aim_aisle','aim_center','align') and abs(angular) > .01:
                if abs(error) < turn_best-.02:
                    turn_best = abs(error)
                    turn_progress = sim
                # Loaded double support can pin both soles after a partial
                # pivot. A measured zero-command rest lets the gait switch
                # out of its turning state before one more attempt.
                sideways_progress = (aisle_turn_start is not None and
                                     abs(normalize_angle(yaw-aisle_turn_start)) >= .12)
                planted_pivot = articulated and abs(omega)<.09 and speed<.05 and up>.985
                retry_aisle = phase == 'aim_aisle' and not aisle_turn_retried and (sideways_progress or planted_pivot)
                # The same loaded double support can pin the soles on the
                # second pivot toward the blue table. Stop and remeasure once.
                retry_alignment = (phase == 'align' and not alignment_retried
                                   and state.get('execution_backend') == 'joint_policy' and abs(omega) < .14)
                if ((retry_aisle or retry_alignment) and sim-turn_progress >= 2.5
                        and up >= .97 and speed <= .10):
                    c.stop()
                    retry_phase = phase
                    aisle_turn_retried |= retry_aisle
                    alignment_retried |= retry_alignment
                    phase = 'brake_pivot_retry'
                    linear = angular = 0.
                    brake_start = sim
                    quiet_since = None
                    c._progress('carry_pivot_rest', position=xy, sim_time=sim, yaw=yaw,
                                remaining_yaw=error, measured_speed=speed, up=up)
                elif sim-turn_progress > 6.:
                    c._progress('carry_pivot_stalled', position=xy, sim_time=sim, yaw=yaw,
                                phase=phase, remaining_yaw=error, measured_speed=speed,
                                progress_age_s=sim-turn_progress,
                                retry_used=alignment_retried if phase=='align' else aisle_turn_retried)
                    raise RuntimeError("夹持转向没有实测角度进展")
            else:
                turn_best = math.inf
                turn_progress = sim
            if phase == 'done':
                error = normalize_angle(destination[2]-yaw)
                if abs(error)>.16:
                    raise RuntimeError("持货转正制动后出现朝向偏差")
                actual.append(list(xy))
                return dict(mode='loaded_'+mode,actual_path=actual,planned_route=route,final=state,
                            collision_events=c.collision_events-contacts,station_departure=departure,
                            max_forward_command=max_command,aisle_pivot_retried=aisle_turn_retried,
                            alignment_pivot_retried=alignment_retried,
                            staging_centering_passes=centering_passes,staging_position=xy,
                            staging_yaw_error_deg=round(math.degrees(error),3))
            if not c.motion_arc_is_free(*xy,yaw,linear,angular):
                raise RuntimeError("持货步态路径被静态地图阻挡")
            guard = corridor_limit(points,linear,angular,c.speed_config,speed,omega)
            person = pedestrian_limit(state,linear,angular,people,c.speed_config)
            if guard['hard_stop'] and not person['pedestrian']:
                c._progress('carry_lidar_stop', phase=phase, position=xy, target=target, yaw=yaw,
                            sim_time=sim, speed=speed, up=up, linear=linear, angular=angular, guard=guard)
                raise RuntimeError("持货激光保护停止 " + guard['reason'])
            if guard['hard_stop']:
                linear = angular = 0.
            constrained = (phase=='track' and bool(person['pedestrian']) and
                           (guard['hard_stop'] or person['limit'] < .85*linear))
            if obstacle_wait.should_replan(sim,constrained):
                c.publish_velocity(0.,0.)
                repaired = detour(c.oracle.grid,xy,route[index:],people,c.speed_config)
                if repaired:
                    if articulated:
                        remaining_time = transit_seconds(repaired, yaw, destination[2], articulated)
                        transit_budget = min(budget_ceiling, max(transit_budget, sim-transit_start+remaining_time))
                    mode,route,index = 'dynamic_astar',repaired,1
                    phase,brake_start,quiet_since = 'brake_waypoint',sim,None
                    turn_best = best_distance = math.inf
                    last_progress = turn_progress = sim
                    aisle_turn_start = None
                    aisle_turn_retried = False
                    c._progress('carry_dynamic_detour',route=route,position=xy,sim_time=sim)
                    continue
            linear = min(linear,guard['limit'],person['limit'])
            if person['limit'] <= 0.:
                angular = 0.
            c.pedestrian_status = person
            c.publish_velocity(linear,angular)
            max_command = max(max_command,linear)
            if sim-last_trace >= .5:
                c._progress('carry_transfer_progress',phase=phase,position=xy,yaw=yaw,sim_time=sim,
                            target=target,linear=linear,angular=angular,up=up,guard=guard['reason'],
                            foot_lead_m=foot_lead, feet_down=feet_down if foot_lead is not None else None,
                            measured_speed_mps=speed,free_path_m=guard.get('free_path'),lidar_limit_mps=guard['limit'])
                last_trace = sim
            time.sleep(feedback_interval(c, STATION_POLL_SECONDS))
        raise RuntimeError("持货运输超过墙钟时间上限")
    except Exception as exc:
        c.stop()
        c._progress('carry_transfer_stopped',phase=phase,reason=str(exc),actual_path=actual)
        if initial.get('execution_backend') == 'joint_policy':
            # Keep the measured loaded stance controller active while zero is
            # taking effect. This loop can only request a stop, never a step.
            until = time.monotonic()+8.
            quiet = None
            while time.monotonic()<until:
                try:
                    state, stamp, _, up = checked_state()
                except RuntimeError:
                    break
                c.stop()
                if up >= .98 and math.hypot(*state['linear_velocity'][:2]) < .08:
                    quiet = stamp if quiet is None else quiet
                    if stamp-quiet >= .50:
                        break
                else:
                    quiet = None
                time.sleep(feedback_interval(c, STATION_POLL_SECONDS))
        raise
    finally:
        c.stop()
        c.transfer_scope_pub.publish(Bool(data=False))
