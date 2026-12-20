"""Addresses, physical receiving shelves and the checked delivery leg of a shopping order."""
import math
import time
import numpy as np
from .course_arms import STOCK, require_carry_feedback
from .arm_kinematics import rpy_matrix

SHELF_SIZE = (.58, .32, .05)
SHELF_TOP = .86
# Two receiving bays; multiple products may share a bay over successive orders.
# Keep large packages inside the top for every upright yaw.
SLOT_X = {key: math.copysign(.17 if math.hypot(*item['size'][:2]) <= .126 else .15,
                             item['drop_center'][0]-5.23) for key,item in STOCK.items()}
HOUSE_IDS = {f"house_{side}_{i}" for i in range(4) for side in (-1,1) if (side,i)!=(1,3)}


def residences(locations):
    """Use the seven registered house entrances, excluding the supermarket."""
    return [{"id": "outdoor:" + p["location_id"], "name": p["name"], "floor": "室外"}
            for p in locations if p["location_id"] in HOUSE_IDS]


def shelf_site(address):
    # Each facade has its door at x+2. The shelf stands beside the door.
    local = address.removeprefix("outdoor:")
    side_key, index_key = local.removeprefix("house_").split("_")
    side, index = int(side_key), int(index_key)
    if (side not in (-1, 1) or index not in range(4) or (side, index) == (1, 3)
            or address != f"outdoor:house_{side}_{index}"):
        raise ValueError("无效的住宅地址")
    return -18 + 12 * index + 1.25, side


def receiving_site(address, product_id="course_milk"):
    x, side = shelf_site(address)
    depth_offset = .055 if abs(SLOT_X[product_id]) < .17 else 0.
    center = (x + SLOT_X[product_id], side * (7.54+depth_offset), SHELF_TOP + STOCK[product_id]["size"][2]/2)
    dock = (center[0], side * 7.10, side * math.pi/2)
    return center, dock


def add_receiving_shelves(scene):
    for house in residences(scene.places):
        x, side = shelf_site(house["id"])
        key = "parcel_" + house["id"].split(":")[1]
        scene.box(key + "_top", [x, side * 7.62, SHELF_TOP-SHELF_SIZE[2]/2], SHELF_SIZE, ".52 .38 .23 1")
        scene.box(key + "_cabinet", [x, side * 7.66, .405], [.46, .22, .81], ".23 .33 .30 1")
        scene.place(key, house["name"] + "门旁收货架", (x,side*7.10), kind="manipulation")


def box_extent(product_id, rpy):
    if not isinstance(rpy,(list,tuple)) or len(rpy)!=3 or not all(math.isfinite(v) for v in rpy):
        raise RuntimeError("缺少商品实时姿态")
    half = [v/2 for v in STOCK[product_id]["size"]]
    return abs(rpy_matrix(*rpy)) @ half


def placement_geometry(address, product_id, position, rpy):
    x,side = shelf_site(address)
    if not isinstance(position,(list,tuple)) or len(position)!=3 or not all(math.isfinite(v) for v in position):
        raise RuntimeError("缺少商品实时位置")
    hx,hy,hz = box_extent(product_id,rpy)
    return dict(edge_margin_m=min(SHELF_SIZE[0]/2-abs(position[0]-x)-hx,
                                  SHELF_SIZE[1]/2-abs(position[1]-side*7.62)-hy),
                bottom_gap_m=position[2]-hz-SHELF_TOP)


def require_free_slot(arm,address,product_id):
    center,dock=receiving_site(address,product_id)
    inventory=arm.get("inventory") or {}
    if product_id not in inventory or arm.get("product_id")!=product_id or not arm.get("held"):
        raise RuntimeError("未取得当前配送商品和货架周围商品的实时反馈")
    palms=arm.get("palms") or []
    start=arm.get("product_position")
    if (len(palms)!=2 or not start or
            any(len(p)!=3 or not all(math.isfinite(v) for v in p) for p in [*palms,start])):
        raise RuntimeError("双掌与商品实测位置不完整，无法核验放货净空")
    palms=sorted(palms,key=lambda p:p[0])
    neighbors={}
    # Check the carried box and both palm paths through reaching, opening and withdrawing.
    # Include the measured starting hand centers and the fully opened 12.6 cm half span.
    for other,box in inventory.items():
        if other==product_id:continue
        ox,oy,oz=box["position"]
        hx,hy,hz=box_extent(other,box["rpy"])
        if abs(oz-center[2])>hz+.17:continue
        if math.dist((ox,oy),center[:2])<.65:
            neighbors[other]=box
        def clearance(px,py):
            return math.hypot(max(0.,abs(px-ox)-hx),max(0.,abs(py-oy)-hy))
        for step in range(17):
            f=step/16
            px,py=[(1-f)*start[k]+f*center[k] for k in (0,1)]
            if clearance(px,py)<math.hypot(*STOCK[product_id]["size"][:2])/2+.012:
                raise RuntimeError("住宅收货位或商品放置路径已被占用")
            for sign,palm in zip((-1,1),palms):
                ex=center[0]+sign*(.126+STOCK[product_id]["grip_extra"])
                ey=center[1]+.022*math.sin(dock[2])
                if clearance((1-f)*palm[0]+f*ex,(1-f)*palm[1]+f*ey)<.055:
                    raise RuntimeError("住宅收货架旁已有商品，双掌操作净空不足")
    return neighbors


def doorstep_reach(arm, pose, center, feet, both_down):
    # The shelf needs to lie ahead between the measured palms, within one short forward reach.
    if not both_down or not arm.get("held"):
        return False
    palms = arm.get("palms")
    if not isinstance(palms, (list,tuple)) or len(palms) != 2 or any(
            not isinstance(p,(list,tuple)) or len(p) != 3 or not all(map(math.isfinite,p)) for p in palms):
        return False
    left, right = palms
    span = [left[i]-right[i] for i in (0,1)]
    width = math.hypot(*span)
    id_=arm.get('product_id','course_milk')
    extra=STOCK[id_]['grip_extra']
    if not .11+2*extra < width < .19+2*extra:
        return False
    offset = [center[i]-.5*(left[i]+right[i]) for i in (0,1)]
    lateral = abs(sum(a*b for a,b in zip(offset,span))/width)
    heading = (math.cos(pose["yaw"]), math.sin(pose["yaw"]))
    forward = sum(a*b for a,b in zip(offset,heading))
    support_depth = sum((center[i]-feet[i])*heading[i] for i in (0,1))
    return lateral+.012 <= width*.5 and .07 <= forward <= (.205 if abs(SLOT_X[id_]) < .17 else .15) and .40 <= support_depth <= .54


def sidewalk_corner(waypoints, goal, forward, grid):
    """Avoid reversing the last short diagonal at a sidewalk-to-door turn."""
    # The last off-grid lead may sit behind the walking line. Heading
    # toward it can demand a 135 degree reversal mid-stride. Intersect the
    # incoming straight with the docking line only if both legs stay free.
    if len(waypoints) < 3:
        return waypoints
    prev, last, lead = waypoints[-3:]
    def depth(p):
        return sum((goal[i]-p[i])*forward[i] for i in range(2))
    ahead = depth(last)
    if (not 1.0 <= ahead < depth(lead) or abs(depth(prev)-ahead) > .015
            or math.dist(last,lead) > .60):
        return waypoints
    corner = [goal[i]-ahead*forward[i] for i in range(2)]
    side = [corner[i]-last[i] for i in range(2)]
    if sum(side[i]*(last[i]-prev[i]) for i in range(2)) < 0.:
        return waypoints
    if (grid.clearance_at(corner) < .20 or not grid.line_is_free(last,corner)
            or not grid.line_is_free(corner,goal)):
        return waypoints
    if math.dist(corner,last) < 1.e-6:
        return waypoints[:-1]
    return [*waypoints[:-1],corner]


def loaded_street_speed(position, dock, cruise):
    """Limit joint-policy walking before a loaded bend or a crosswalk yield."""
    # The 2.30 m marked crossing runs along x=0. Include both sidewalk
    # turns. Small avoidance doglegs can reverse yaw before the next step.
    # Taper into both turns so a stop cannot follow a burst of cruise speed.
    to_crossing = max(0., abs(position[0])-1.15)
    crossing_cap = .215 + .21*to_crossing
    remaining = math.dist(position[:2], dock[:2])
    arrival_cap = .23 + .26*max(0., remaining-5.2)
    return min(cruise, crossing_cap, arrival_cap)


class SidewalkDeparture:
    """Turn the held load onto the sidewalk before requesting forward steps."""
    def __init__(self):
        self.aligned_at = None

    def turning(self, xy, heading_error):
        # A short first segment points across the pavement on exit. A noisy
        # heading can re-enter the generic 40 degree gate mid-step. Release
        # once per departure, then use the ordinary route and detour guards.
        if self.aligned_at is None:
            if abs(heading_error) > math.radians(7):
                return True
            self.aligned_at = tuple(xy[:2])
        return False

    def forward_limit(self, xy, linear):
        if self.aligned_at is None:
            return 0.
        distance = math.dist(self.aligned_at, xy[:2])
        return min(linear, .18 + .42*distance)


def loaded_bend_speed(linear, heading_error):
    """Taper before a loaded sidewalk pivot, including short detour bends."""
    # The generic follower may switch from turning in place to cruise at
    # 40 degrees even while the next leg points across the current stride.
    # Keep large heading corrections slow, restore full speed on straights.
    error = abs(math.degrees(heading_error))
    if error <= 6.:
        return linear
    ratio = min(1., (error-6.)/20.)
    return min(linear, .15 + max(0., linear-.15)*(1.-ratio)**2)


# The straight approach, final planted step and normal arrival must agree.
# Otherwise a lateral error between 45 and 60 mm can leave both feet planted
# while a very small forward command keeps requesting a turn at the shelf.
DOCK_LATERAL_TOLERANCE = .06


def doorstep_step(along, cross, angle, velocity, both_down, sim, since):
    """Make a small final step if both feet stay planted just short of the dock."""
    # A 2 cm/s request can rock the pelvis across the arrival threshold
    # without moving either foot. Only a quiet, aligned stance qualifies.
    if not (both_down and .037 <= along < .12 and abs(cross) < DOCK_LATERAL_TOLERANCE
            and abs(angle) < .10 and velocity < .055):
        return False, None
    if since is None:
        return False, sim
    return sim-since >= .90, since


def deliver(mission, carried):
    from std_msgs.msg import Bool
    from .station_transfer import measured_foot_support
    from .station_reverse import scan_valid
    from .adaptive_speed import corridor_limit, feedback_interval
    from .district import pedestrian_limit
    from .controller import route_observer
    c = mission.env.controller
    district = mission.env.district
    backend = c.pose()["execution_backend"]
    articulated = backend == "joint_policy"
    cruise = c.max_linear
    address = mission.task["destination"]
    product_id = mission.task["product"]
    checkout = STOCK[product_id]["drop_dock"]
    center, dock = receiving_site(address,product_id)
    door = next(p for p in district.scenes["store_f1"]["portals"] if p["portal_id"] == "exit_market")
    # Checkout scans the physically held SKU at the register. Acceptance requires
    # a new timestamp while the two hands and carton remain at the register.
    start = carried["sim_time"]
    end = time.monotonic() + 12
    def check_item(arm,pose):
        require_carry_feedback(arm,pose["sim_stamp"]["sec"]+pose["sim_stamp"]["nanosec"]/1e9)
        if arm.get("product_id")!=product_id:
            raise RuntimeError("双臂当前持有的商品与配送订单不符")
    if carried.get("product_id")!=product_id:
        raise RuntimeError("收银台实测商品与配送订单不符")
    while time.monotonic() < end:
        mission.check_cancel()
        pose = c.control_pose()
        arm = mission.arm_state()
        check_item(arm,pose)
        if math.dist(pose["position"][:2], checkout[:2]) > .16 or math.dist(arm["product_position"], carried["product_position"]) > .10:
            raise RuntimeError("模拟扫码时商品离开收银位置")
        if arm["sim_time"] >= start + .5:
            break
        time.sleep(.09)
    else:
        raise RuntimeError("未收到连续收银位置反馈")
    mission.sample("checkout_scanned", sku=mission.task["product"], simulated=True, scanned_at=arm["product_position"])

    def carry(pose):
        mission.check_cancel()
        check_item(mission.arm_state(),pose)
        if articulated and district.active == "outdoor":
            c.max_linear = loaded_street_speed(pose["position"], dock, cruise)
        if articulated and (district.active == "store_f1" or mission.task["stage"] == "doorstep_docking"):
            c.transfer_scope_pub.publish(Bool(data=True))
        if c.contact_active or c.collision_events != mission.task["collision_start"]:
            raise RuntimeError("持物路线发生障碍接触")

    def walk(goal, stage, yaw=None):
        mission.record(stage=stage, detail=district.resolve(address)["name"] if stage == "street_delivery" else door["name"])
        pose = c.control_pose()
        route = mission.env.oracle.route(pose["position"][:2], goal)
        dock_lane = dock if articulated and stage == "street_delivery" else None
        exit_radius = None
        grid = mission.env.oracle.grid
        if articulated and stage == "to_exit":
            # Use the real door interaction radius, and remove a needless turn after clearing the register.
            exit_radius = min(.20, door["radius"])
            origin = pose["position"][:2]
            if grid.line_is_free(origin, goal):
                c._turn_to(math.atan2(goal[1]-origin[1], goal[0]-origin[0]), tolerance_deg=5.)
                origin = c.control_pose()["position"][:2]
                if grid.line_is_free(origin, goal):
                    route = {"reachable":True, "waypoints":[origin,goal]}
        if dock_lane is not None:
            # Complete the street turn before the final straight approach to the shelf.
            lead = [goal[i]-1.45*forward[i] for i in range(2)]
            approach = mission.env.oracle.route(pose["position"][:2], lead)
            if approach["reachable"] and grid.line_is_free(lead, goal):
                sidewalk = sidewalk_corner(approach["waypoints"], goal, forward, grid)
                route = {**approach, "waypoints":[*sidewalk,goal]}
        if not route["reachable"]:
            raise RuntimeError("地图没有可通行的持货路径")
        mission.record(active_route=route["waypoints"])
        result = c.follow_route(route["waypoints"], goal_yaw=yaw, approach_dock=dock_lane, goal_radius_m=exit_radius)
        mission.sample(stage + "_arrived", execution=result)
        mission.record(active_route=[])

    def with_load(action):
        nonlocal cruise
        old_speed, old_turn = c.max_linear, c.max_angular
        token = route_observer.set(carry)
        try:
            # Use the scene's normal speed on clear routes, with a reserve for the held carton.
            if backend in ("joint_policy", "locked_planar"):
                cruise = old_speed * (.75 if articulated else .90)
                c.max_angular = min(.27, old_turn)
            else:
                cruise, c.max_angular = min(.23,old_speed), min(.23,old_turn)
            c.max_linear = cruise
            return action()
        finally:
            c.stop()
            c.max_linear, c.max_angular = old_speed, old_turn
            route_observer.reset(token)
            if articulated:
                c.transfer_scope_pub.publish(Bool(data=False))
                c.approach_scope_pub.publish(Bool(data=False))

    def leave_store():
        mission.record(stage="leaving_checkout", detail="持货退出收银区")
        initial = c.control_pose()
        c._reverse_from_station(checkout[:2], initial, monitor=carry)
        walk(door["position"], "to_exit")
    with_load(leave_store)
    mission.sample("at_exit")
    mission.record(stage="crossing_exit", detail="核验双手及同一件商品的门内外位置")
    receipt = district.transition_to(door, cargo=True)
    mission.sample("outside_with_order", portal=receipt.get("cargo_transfer"))
    forward = (math.cos(dock[2]), math.sin(dock[2]))
    staging = [dock[i] - .88 * forward[i] for i in range(2)]

    def last_mile():
        walk(staging, "street_delivery", yaw=dock[2])
        mission.record(stage="doorstep_docking", detail="低速进入门旁收货位")
        deadline = time.monotonic() + 110
        quiet = None
        planted_since = None
        while time.monotonic() < deadline:
            pose = c.control_pose()
            xy, yaw = pose["position"][:2], pose["yaw"]
            sim = pose["sim_stamp"]["sec"] + pose["sim_stamp"]["nanosec"] / 1e9
            dx, dy = dock[0]-xy[0], dock[1]-xy[1]
            along = dx*forward[0] + dy*forward[1]
            cross = dy*forward[0] - dx*forward[1]
            angle = math.remainder(dock[2]-yaw, 2*math.pi)
            if abs(cross) > .16 or along < -.06:
                raise RuntimeError("住宅收货位进站偏差过大")
            scans = c._station_scan_pair()
            if not all(scan_valid(s, sim, time.monotonic(), c.speed_config) for s in scans):
                raise RuntimeError("住宅靠台缺少新鲜双雷达数据")
            if not mission.env.oracle.grid.line_is_free(xy, dock[:2]):
                raise RuntimeError("住宅收货架前方通道受阻")
            ready = along < .037 and abs(cross) < DOCK_LATERAL_TOLERANCE and abs(angle) < .115
            if (not ready and articulated and -.035 <= along <= .052
                    and abs(cross) < .095 and abs(angle) < .19):
                feet, both_down = measured_foot_support(mission.arm().logs,sim)
                ready = doorstep_reach(mission.arm_state(),pose,center,feet,both_down)
            if ready:
                planted_since = None
                c.stop()
                if math.hypot(*pose["linear_velocity"][:2]) < .045:
                    quiet = sim if quiet is None else quiet
                    if sim - quiet >= 1.2:
                        return
                else:
                    quiet = None
            else:
                quiet = None
                turn = max(-.18, min(.18, angle + math.atan2(cross, max(.30, along))))
                if articulated and along < .30 and abs(cross) < DOCK_LATERAL_TOLERANCE:
                    turn = max(-.18, min(.18, 1.65 * angle))
                speed = min(.12, max(0., along * .48))
                if articulated:
                    supported = False
                    if .037 <= along < .12:
                        _, supported = measured_foot_support(mission.arm().logs, sim)
                    step, planted_since = doorstep_step(
                        along, cross, angle, math.hypot(*pose["linear_velocity"][:2]),
                        supported, sim, planted_since)
                    if step:
                        speed = .105
                points = np.concatenate((scans[0][0],-scans[1][0]))
                guard = corridor_limit(points, speed, turn, c.speed_config)
                person = pedestrian_limit(pose, speed, turn, c.pedestrians(), c.speed_config)
                if guard["hard_stop"]:
                    raise RuntimeError("住宅靠台触发激光制动：" + guard["reason"])
                if articulated:
                    c.approach_scope_pub.publish(Bool(data=True))
                c.publish_velocity(min(speed, guard["limit"], person["limit"]), turn if person["limit"] else 0.)
            time.sleep(feedback_interval(c, .05))
        raise RuntimeError("未在住宅收货位稳定停靠")
    with_load(last_mile)
    at_site=mission.sample("at_residence")
    check_item(at_site["arm"],at_site["pose"])
    neighbors=require_free_slot(at_site["arm"],address,product_id)
    def placement_cancelled():
        if c.navigation_cancel.is_set():
            return True
        if c.contact_active or c.collision_events != mission.task["collision_start"]:
            raise RuntimeError("住宅放货时发生障碍接触")
        if neighbors:
            current=mission.arm_state()
            if not current.get("available"):
                raise RuntimeError("住宅收货架商品反馈已过期")
            for ident,previous in neighbors.items():
                observed=current.get("inventory",{}).get(ident)
                if (not observed or math.dist(previous["position"],observed["position"])>.012
                        or any(abs(math.remainder(a-b,2*math.pi))>.06
                               for a,b in zip(previous["rpy"],observed["rpy"]))):
                    raise RuntimeError("邻位商品发生位移或姿态变化，已停止放货")
        return False
    mission.record(stage="doorstep_placing", detail="双臂释放商品并等待落稳")
    release = mission.arm().perform("place", placement=address, product_id=product_id, cancel=placement_cancelled)
    end = mission.sample("doorstep_released", release=release)["arm"]
    proof = release.get("evidence", {})
    if (not end.get("available") or end["held"] or end.get("product_id")!=product_id or not end.get("product_position")
            or math.dist(end["product_position"][:2], center[:2]) > .13
            or abs(end["product_position"][2]-center[2]) > .016
            or proof.get("speed_mps", 1) >= .045 or proof.get("settled_seconds", 0) < .4):
        raise RuntimeError("住宅收货架上的商品未获落稳确认")
    geometry=placement_geometry(address,product_id,end["product_position"],end.get("product_rpy"))
    if geometry["edge_margin_m"]<0. or abs(geometry["bottom_gap_m"])>.006:
        raise RuntimeError("商品完整投影或盒底高度未落在住宅收货架台面")
    mission.record(detail="商品已在住宅门旁收货架落稳", active_route=[], doorstep_support=geometry,
                   monitored_neighbor_skus=list(neighbors))
