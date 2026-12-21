"""Course missions share the navigation adapter's exclusive actuator lock."""
from __future__ import annotations

import copy
import json
import math
import os
import threading
import time
import uuid
from urllib.request import ProxyHandler, build_opener

from .course_arms import STOCK, SHOP_DOCKS, DROP_DOCKS, PRODUCT_ID, require_carry_feedback
from .residential import deliver, residences
from .shopping_inventory import ShelfInventory
from .station_transfer import measured_foot_support

PRODUCT = {"id": "course_milk", "name": "盒装牛奶", "shelf": "一楼饮品乳品架 A · 第一层", "floor": "1F", "scene_id": "store_f1"}
DELIVERY = {"id": "course_delivery", "name": "一楼收银台", "floor": "1F", "scene_id": "store_f1"}
ACTIONS = {"rest":"收臂", "reach":"双掌前伸", "carry":"搬运姿态", "pick":"就地取货", "place":"就地放置",
           "symmetric_raise":"双臂抬起", "wrist_scan":"转腕观察", "restock":"商品归位（重置演示）", "manual":"单关节目标"}


class CourseMissions:
    def __init__(self, env):
        self.env = env
        self.lock = threading.RLock()
        self.task = {"status": "idle"}
        self.folder = env.root / "runtime/course/missions"
        self.folder.mkdir(parents=True, exist_ok=True)
        self.arm_client = None
        self.inventory = ShelfInventory(STOCK, self.folder.parent / "inventory.json", os.getenv("G1_STACK_GENERATION"))
        self.requests = {}
        self.local_http = build_opener(ProxyHandler({}))
        for path in self.folder.glob("*/result.json"):
            prior = json.loads(path.read_text())
            if prior.get("status") == "running":
                prior.update(status="interrupted", error="仿真服务已重启，任务中断", finished_at=time.time())
                tmp = path.with_suffix(".tmp")
                tmp.write_text(json.dumps(prior, ensure_ascii=False, indent=2) + "\n")
                tmp.replace(path)
            if prior.get("request_id"):
                self.requests[prior["request_id"]] = path.parent.name

    def arm(self):
        from .course_arms import ArmClient
        with self.lock:
            if self.arm_client is None:
                self.arm_client = ArmClient()
                if os.environ.get('G1_PHYSICS_PACER') == '1':
                    self.arm_client.payload = self.env.district.simulation.payload
            return self.arm_client

    def arm_state(self):
        try:
            return self.arm().state()
        except (ImportError, OSError, RuntimeError, ValueError) as exc:
            return {"available": False, "error": str(exc)}

    def state(self):
        with self.lock:
            task = copy.deepcopy(self.task)
        task["measurements"] = [{k:m[k] for k in ("stage","scene","wall_time")} for m in task.get("measurements",[])]
        task["legs"] = [{k:leg[k] for k in ("stage","status","distance_to_goal_m","route") if k in leg}
                        for leg in task.get("legs",[])]
        arm = self.arm_state()
        scene = self.env.district.active
        selected = arm.get("product_id", PRODUCT["id"])
        return {"busy": self.env.ui_motion_lock.locked(), "products": self.inventory.catalog(scene, arm),
                "product_scene": self.inventory.locations.get(selected, (None,None))[0],
                "destinations": [DELIVERY], "residences": self.addresses(),
                "arm_actions": [{"id": k, "name": v} for k, v in ACTIONS.items()],
                "task": task, "arm": arm, "scene_id": self.env.district.active}

    def addresses(self):
        catalog = self.env.district.catalogs["outdoor"]
        return residences(catalog.items)

    def deliver_to_residence(self, carried):
        deliver(self, carried)

    def before_scene_unload(self, district):
        carried = self.task.get("product") if getattr(district, "cargo_transfer", False) else None
        self.inventory.unload(district, self.arm_state(), carried)

    def after_scene_load(self, district, scene):
        carried = self.task.get("product") if getattr(district, "cargo_transfer", False) else None
        self.inventory.load(district, scene, carried)

    def record(self, **changes):
        with self.lock:
            self.task.update(changes)
            path = self.folder / self.task["id"] / "result.json"
            tmp = path.with_suffix(".tmp")
            tmp.write_text(json.dumps(self.task, ensure_ascii=False, indent=2) + "\n")
            tmp.replace(path)

    def sample(self, stage, **details):
        self.check_cancel()
        pose = self.env.controller.control_pose()
        arm = self.arm_state()
        row = {"stage": stage, "scene": self.env.district.active, "pose": pose,
               "arm": arm, "wall_time": time.time(), **details}
        self.record(stage=stage, measurements=[*self.task["measurements"], row])
        if self.task["mode"] in ("fetch", "delivery"):
            folder = self.folder / self.task["id"]
            try:
                (folder / (stage + "-camera.jpg")).write_bytes(self.env.controller.image_jpeg())
                port = int(os.environ["G1_B_OBSERVER_PORT"])
                with self.local_http.open(f"http://127.0.0.1:{port}/frame", timeout=2) as response:
                    (folder / (stage + "-observer.jpg")).write_bytes(response.read())
            except Exception as exc:
                self.record(camera_error=str(exc))
        return row

    def check_cancel(self):
        if self.env.controller.navigation_cancel.is_set():
            raise RuntimeError("任务已停止")

    def start(self, body, manual=False):
        if not isinstance(body, dict):
            raise ValueError("请求应为 JSON 对象")
        mode = "arm" if manual else body.get("mode", "fetch")
        key = body.get("request_id")
        if key is not None and (not isinstance(key, str) or not 1 <= len(key) <= 128):
            raise ValueError("无效的请求编号")
        action = body.get("action")
        dest = body.get("destination")
        product = body.get("product")
        if mode == "navigate":
            if not isinstance(dest, str) or not 0 < len(dest.strip()) <= 200:
                raise ValueError("请选择导航地点")
            target = self.env.district.resolve(dest)
            if target.get("status") == "needs_clarification":
                raise ValueError("地点不唯一或不存在，请选择具体楼层和地点")
        elif mode in ("fetch", "delivery"):
            aliases = {row["name"]: key for key,row in STOCK.items()}
            aliases.update({row["kind"]: key for key,row in STOCK.items() if row["facing"]==1})
            aliases.update({row["sku"]: key for key,row in STOCK.items()})
            aliases.update({"牛奶":"course_milk","果汁":"course_juice"})
            product = aliases.get(product, product) if isinstance(product,str) else None
            if product not in STOCK:
                raise ValueError("请选择有可抓取实体的商品")
            if mode == "delivery":
                if not isinstance(dest,str) or dest not in {r["id"] for r in self.addresses()}:
                    raise ValueError("请选择配送住宅")
            else:
                if dest and dest not in (DELIVERY["id"], DELIVERY["name"], "交付台"):
                    raise ValueError("请选择一楼收银台")
                dest = DELIVERY["id"]
            target = None
        elif mode == "arm" and manual and action in ACTIONS:
            if action == "restock":
                product = product or "course_milk"
                if not isinstance(product,str) or product not in STOCK:
                    raise ValueError("请选择要归位的商品")
            if action == "pick" and product is not None and (not isinstance(product,str) or product not in STOCK):
                raise ValueError("请选择要抓取的商品")
            target = None
        else:
            raise ValueError("未知任务或双臂指令")
        joints = None
        if action == "manual":
            joints = body.get("joints")
            actual = self.arm_state().get("joints", {})
            if (not isinstance(joints, dict) or not 1 <= len(joints) <= 14 or
                any(k not in actual or isinstance(v, bool) or not isinstance(v, (float,int))
                    or not math.isfinite(v) for k,v in joints.items())):
                raise ValueError("请选择实际关节并输入有限的目标弧度")
        with self.lock:
            if key and key in self.requests:
                folder = self.folder / self.requests[key]
                prior = json.loads((folder / "result.json").read_text())
                if (prior["mode"],prior.get("action"),prior.get("product"),prior.get("destination"),prior.get("joints")) != (mode,action,product,dest,joints):
                    raise RuntimeError("请求编号已用于其他指令")
                return prior
            if not self.env.ui_motion_lock.acquire(False):
                raise RuntimeError("机器人已有控制任务")
            try:
                self.env.controller.navigation_cancel.clear()
                ident = uuid.uuid4().hex
                (self.folder / ident).mkdir()
                self.task = {"id": ident, "request_id": key, "mode": mode, "product": product,
                             "destination": dest, "action": action, "joints": joints, "status": "running",
                             "stage": "starting", "started_at": time.time(), "measurements": [],
                             "legs": [], "collision_start": self.env.controller.collision_events}
                if mode == "navigate":
                    self.task["navigation_target"] = {k:target[k] for k in ("scene_id","local_id","name","position")}
                self.record()
                if key:
                    self.requests[key] = ident
                initial = copy.deepcopy(self.task)
                threading.Thread(target=self.run, args=(target,), daemon=True).start()
                return initial
            except Exception as exc:
                try:
                    if self.task.get("status") == "running":
                        self.record(status="failed", error=str(exc), finished_at=time.time())
                finally:
                    self.env.ui_motion_lock.release()
                raise

    def cancel(self, task_id=None):
        with self.lock:
            if task_id is not None and (self.task.get("id") != task_id or self.task.get("status") != "running"):
                raise RuntimeError("取消请求对应的任务已结束或已更换")
            with self.env.controller.command_lock:
                self.env.controller.navigation_cancel.set()
            self.env.controller.stop()
        return {"status": "stopping" if self.env.ui_motion_lock.locked() else "stopped"}

    def walk(self, target, legs):
        try:
            self.env.district.walk_to(target, False, self.record, legs)
        finally:
            self.record(legs=legs)

    def selected_stock(self):
        return STOCK[self.task.get('product') or PRODUCT_ID]

    def station_route(self, start, goal, docking=False, route=None):
        oracle = self.env.oracle
        if docking:
            if (self.env.district.active != PRODUCT["scene_id"] or
                    tuple(goal) not in [dock[:2] for dock in SHOP_DOCKS]):
                raise ValueError("仅支持一楼货架和收银台靠站")
            # B's route ends outside the table. The final stretch has its own controller.
            goal = [goal[0], goal[1]-.85]
            route = None
        route = oracle.route(start, goal) if route is None else route
        if not route["reachable"] or self.env.district.active != PRODUCT["scene_id"]:
            return route
        # A robot facing the operating table can leave safely through its side aisle.
        # The regular clearance-cost planner sometimes prefers a half-turn on the spot.
        station = min(SHOP_DOCKS, key=lambda s:math.dist(start,s[:2]))
        depart = math.dist(start,station[:2]) < .36 and (docking or math.dist(start,goal) > .90)
        if not depart:
            return route
        heading_x = math.cos(self.env.controller.pose()["yaw"])
        direction = math.copysign(1, heading_x if abs(heading_x) > .5 else goal[0]-station[0])
        origin = [station[0]+direction*.85,station[1]-.43]
        middle = oracle.route(origin,goal)
        if middle["reachable"]:
            points = [list(start),origin]
            points.extend(middle["waypoints"][1:])
            if all(oracle.grid.line_is_free(a,b) for a,b in zip(points,points[1:])):
                route.update(waypoints=points, length_m=round(oracle.grid.path_length(points),4))
                route['station_exit'] = list(station[:2])
                return route
        raise RuntimeError("操作台侧方通道净空不足，无法离台")

    def dock(self, dock, stage, *, recovery_exit=None):
        from .course_arms import DeliveryAlignmentRetry
        stock = self.selected_stock()
        pick_dock, drop_dock = stock['pick_dock'], stock['drop_dock']
        if self.env.district.active != PRODUCT["scene_id"] or tuple(dock) not in SHOP_DOCKS:
            raise ValueError("仅支持一楼货架和收银台靠站")
        self.record(stage=stage, detail="检查操作台前的实际位置")
        c = self.env.controller
        c.wait_ready(timeout=30, need_image=False, need_scan=True)
        pose = c.control_pose()
        xy = list(dock[:2])
        start = pose["position"][:2]
        staging = [xy[0], xy[1]-.85]
        yaw_error = abs(math.degrees(math.remainder(pose["yaw"]-dock[2], 2*math.pi)))
        aligned = (.77 <= round(xy[1]-start[1],6) <= 1.34 and
                   round(abs(start[0]-xy[0]),6) <= .12 and round(yaw_error,6) <= 15.)
        leg = {"stage":stage,"goal":xy,"staging_goal":staging,"start":pose,"route":[start]}
        phase = "transit"
        try:
            if recovery_exit is not None:
                if (stage != 'walking_to_pickup' or tuple(dock) != pick_dock
                        or recovery_exit.get('mode') != 'station_reverse'
                        or recovery_exit.get('travel_m',0.) < .52):
                    raise RuntimeError("未确认空手从货架实际退出")
                leg["execution"] = recovery_exit
            elif aligned:
                leg["execution"] = {"skipped":"aligned_in_front"}
            elif math.dist(start, staging) <= min(c.arrival_radius_m,.055):
                leg["execution"] = {"skipped":"already_at_staging"}
            else:
                route = self.station_route(start, xy, docking=True)
                if not route["reachable"]:
                    raise RuntimeError("地图上没有可行的操作台预点路径")
                leg["route"] = route["waypoints"]
                carrying_from_pick = (self.task.get("mode") in ("fetch","delivery") and stage == "carrying"
                                      and tuple(dock) == drop_dock and math.dist(start,pick_dock[:2]) < .36)
                if carrying_from_pick:
                    self.record(detail="双臂持货离开货架，前往收银台",active_route=leg["route"])
                    leg["execution"] = c.carry_to_staging(pick_dock,drop_dock)
                else:
                    self.record(detail="导航到台前预点",active_route=leg["route"])
                    leg["execution"] = c.follow_route(leg["route"], goal_yaw=dock[2],
                                                      station_exit=route.get("station_exit"), approach_dock=dock)
            phase = "approach"
            entry = c.control_pose()
            leg["approach_start"] = entry
            leg["transit_route"] = leg["route"]
            leg["route"] = [*leg["transit_route"],xy]
            self.record(detail="沿操作台中心线靠台",active_route=[entry["position"][:2],xy])
            if stage == "carrying" and self.task.get("mode") in ("fetch","delivery") and tuple(dock) == drop_dock:
                require_carry_feedback(self.arm_state())
                try:
                    leg["approach"] = c.approach_station(dock, carrying=True, monitor=self.check_carry_feedback,
                        support_feedback=self.check_checkout_support)
                except DeliveryAlignmentRetry as exc:
                    # Keep the item held throughout a single rear-observed
                    # departure. External contacts and blocked scans never retry.
                    from .station_reverse import station_at
                    self.wait_for_arm_stance(dock, for_departure=True)
                    initial = c.control_pose()
                    self.check_carry_feedback(initial)
                    if station_at(self.env.district.active,initial['position'][:2],initial['yaw']) != dock[:2]:
                        raise RuntimeError("当前位姿不满足收银台持货后退重靠条件") from exc
                    self.record(stage=stage,detail="持货稳停偏离收银台中心，后退重新对准",
                                delivery_retry={"attempt":1,"reason":str(exc),"start":initial})
                    leg["loaded_redock_exit"] = c._reverse_from_station(dock[:2],initial,monitor=self.check_carry_feedback)
                    leg["approach"] = c.approach_station(dock, carrying=True, monitor=self.check_carry_feedback,
                        support_feedback=self.check_checkout_support)
            elif recovery_exit is not None:
                leg["approach"] = c.approach_station(dock,monitor=self.check_empty_pickup)
            else:
                leg["approach"] = c.approach_station(dock)
            phase = "settling"
            stopped = leg["approach"]["final"]
            if not leg["approach"]["settled_sim_seconds"] >= .75:
                raise RuntimeError("机器人未在操作位持续稳定停车")
            distance = math.dist(stopped["position"][:2], xy)
            error = math.degrees(math.remainder(stopped["yaw"]-dock[2], 2*math.pi))
            leg.update(final=stopped, distance_to_goal_m=distance, yaw_error_deg=error)
            if not distance <= .15:
                raise RuntimeError(f"操作位偏差 {distance:.3f} m")
            if not abs(error) <= 8.:
                raise RuntimeError(f"操作位朝向偏差 {error:.1f} 度")
            leg["status"] = "success"
        except Exception as exc:
            leg.update(status="failed",failed_phase=phase,error=str(exc))
            raise
        finally:
            c.stop()
            self.record(legs=[*self.task["legs"],leg], active_route=[])
        return leg

    def check_carry_feedback(self, pose):
        stamp = pose["sim_stamp"]
        require_carry_feedback(self.arm_state(), stamp["sec"] + stamp["nanosec"]/1e9)

    def check_checkout_support(self, pose):
        if pose.get('execution_backend') != 'joint_policy':
            return None
        stamp = pose['sim_stamp']['sec'] + pose['sim_stamp']['nanosec']/1e9
        center, both_down = measured_foot_support(self.arm().logs,stamp)
        return {'depth':self.selected_stock()['drop_center'][1]-center[1],
                'lead':pose['position'][1]-center[1], 'both_down':both_down}

    def check_empty_pickup(self, pose):
        pick_center = self.selected_stock()['pick_center']
        c = self.env.controller
        self.check_cancel()
        arm = self.arm_state()
        stamp = pose['sim_stamp']['sec'] + pose['sim_stamp']['nanosec']/1e9
        if (self.env.district.active != PRODUCT['scene_id'] or c.locomotion_fault or c.contact_active
                or c.collision_events != self.task['collision_start'] or not arm.get('available')
                or arm.get('held') is not False or arm.get('phase') != 'idle'
                or arm.get('status') not in ('idle','failed','done')
                or not isinstance(arm.get('sim_time'),(int,float)) or not abs(stamp-arm['sim_time']) <= .6
                or not arm.get('product_position') or not math.dist(arm['product_position'], pick_center) <= .04):
            raise RuntimeError("重靠前未确认空手、商品在原位及无碰撞的有效反馈")

    def redock_empty_pickup(self, rejection):
        pick_dock = self.selected_stock()['pick_dock']
        from .station_reverse import station_at
        c = self.env.controller
        c.stop()
        self.check_empty_pickup(c.control_pose())
        self.wait_for_arm_stance(pick_dock)
        initial = c.control_pose()
        self.check_empty_pickup(initial)
        if station_at(self.env.district.active,initial['position'][:2],initial['yaw']) != pick_dock[:2]:
            raise RuntimeError("当前位姿不满足取货台后退重靠条件")
        self.record(stage="walking_to_pickup",detail="保持空手，后退并沿货架中心线重新靠台",
                    pickup_retry={"attempt":1,"reason":str(rejection),"start":initial})
        # This recovery must take the rear-observed straight exit. The normal
        # leave_station side-aisle fallback is intentionally a different maneuver.
        departure = c._reverse_from_station(pick_dock[:2],initial,monitor=self.check_empty_pickup)
        return self.dock(pick_dock,"walking_to_pickup",recovery_exit=departure)

    def pick_at_dock(self):
        pick_dock = self.selected_stock()['pick_dock']
        stance = self.wait_for_arm_stance(pick_dock)
        self.sample("at_pickup", stance=stance)
        self.record(stage="picking", detail="核实相机定位、双掌夹持和商品离架")
        return self.arm_action("pick")

    def wait_for_arm_stance(self, dock, *, for_departure=False):
        """Require two quiet seconds on both feet before manipulating or backing out."""
        drop_center = self.selected_stock()['drop_center']
        delivery = tuple(dock) in DROP_DOCKS
        station_radius = (.085 if delivery else .12)
        if for_departure:
            station_radius = .14
        controller = self.env.controller
        controller.stop()
        self.record(stage="settling_at_delivery" if delivery else "settling_at_pickup",
                    detail="等待双足支撑和机身姿态稳定")
        state_path = self.env.root / "runtime/locomotion/logs/state.json"
        first = None
        deadline = time.monotonic() + 45.
        while time.monotonic() < deadline:
            self.check_cancel()
            pose = controller.control_pose()
            state = json.loads(state_path.read_text())
            if state["fault"] or state["obstacle_contacts"]:
                raise RuntimeError("操作台前出现步态故障或障碍接触")
            xy = state["p"][:2]
            stamp = pose["sim_stamp"]["sec"] + pose["sim_stamp"]["nanosec"]/1e9
            support_y = None
            if delivery:
                feet = state["feet_position"]
                support_y = .5*(feet[0][1]+feet[1][1])
                require_carry_feedback(self.arm_state(), stamp)
            quiet = (abs(stamp-state["t"]) < .4 and state["support_contacts"] >= 2
                     and all(.014 < z < .055 for z in state["feet_z"]) and state["up"] > .96
                     and math.dist(xy, dock[:2]) < station_radius
                     and (not delivery or for_departure or (.33 <= drop_center[1]-support_y <= .54 and xy[1]-support_y < .060))
                     and abs(math.remainder(state["yaw"]-dock[2], 2*math.pi)) < math.radians(8)
                     and math.hypot(*state["velocity_world"][:2]) < .045
                     and abs(state["angular_velocity_body"][2]) < .12)
            if not quiet:
                first = None
            elif first is None or math.dist(first[1], xy) > .025:
                first = (state["t"], xy)
            elif state["t"]-first[0] >= 2.:
                return {"sim_seconds":state["t"]-first[0], "position":state["p"],
                        "feet_z":state["feet_z"], "support_y":support_y, "up":state["up"],
                        "velocity":state["velocity_world"]}
            time.sleep(.12)
        raise RuntimeError("操作前未确认连续两秒稳定的双足站姿")

    def wait_for_carry_stance(self):
        # Reaching to lift temporarily shifts the pelvis. Plan from the measured
        # return to a stable, rotatable stance while the policy holds position.
        pick_dock = self.selected_stock()['pick_dock']
        c = self.env.controller
        c.stop()
        self.record(stage="stabilizing", detail="已抓取，正在收臂并恢复站姿")
        since = None
        deadline = time.monotonic() + 55
        while time.monotonic() < deadline:
            pose = c.control_pose()
            self.check_carry_feedback(pose)
            xy = pose["position"][:2]
            stamp = pose["sim_stamp"]["sec"] + pose["sim_stamp"]["nanosec"] / 1e9
            if (self.env.locations.reachable(xy)
                    and math.dist(xy, pick_dock[:2]) < .26
                    and math.hypot(*pose["linear_velocity"][:2]) < .10):
                since = stamp if since is None else since
                if stamp - since >= .45:
                    return
            else:
                since = None
            time.sleep(.15)
        raise RuntimeError("夹持后未恢复到可规划的稳定站姿")

    def arm_action(self, action, joints=None):
        self.check_cancel()
        args = {"joints": joints} if joints else {}
        def interrupted():
            if (self.task.get("mode") in ("fetch","delivery") and
                    self.env.controller.collision_events != self.task["collision_start"]):
                raise RuntimeError("双臂操作期间检测到了外部障碍接触，已停止任务")
            return self.env.controller.navigation_cancel.is_set()
        product = self.task.get("product")
        if self.task.get("mode") == "arm" and action == "pick" and product is not None:
            selected = self.arm().perform("select_product", product_id=product, cancel=interrupted)
            if not selected.get("ok") or selected.get("product_id") != product:
                raise RuntimeError("双臂选择的实体与请求商品不一致")
        result = self.arm().perform(action, cancel=interrupted, **args)
        if not result.get("ok"):
            raise RuntimeError(str(result))
        return result

    def restock(self):
        from .course_arms import product_sdf
        from gz.msgs10.pose_pb2 import Pose
        district = self.env.district
        key = self.task["product"]
        center = STOCK[key]["pick_center"]
        arm = self.arm_state()
        if district.active != "store_f1" or not arm.get("available"):
            raise RuntimeError("请回一楼并等待双臂就绪后补货")
        if arm.get("held"):
            raise RuntimeError("请先放下持有的商品")
        controller = self.env.controller
        controller.stop()
        deadline = time.monotonic()+15
        while math.hypot(*controller.control_pose()["linear_velocity"][:2]) > .06:
            if time.monotonic()>deadline:
                raise RuntimeError("机器人仍在移动，无法补货")
            time.sleep(.12)
        if key in district.entities():
            pose = Pose(name=key)
            pose.position.x,pose.position.y,pose.position.z = center
            pose.position.z += .003
            pose.orientation.w = 1.
            district.call("set_pose",pose)
        elif self.inventory.locations[key][0] != district.active:
            # Its previous floor was unloaded. Explicit restock replenishes
            # this SKU and clears its saved position on that floor.
            district.create(product_sdf(key))
        else:
            raise RuntimeError("本层商品实体缺失，无法确认库存")
        self.inventory.update_locations({key:(district.active,None)})
        deadline=time.monotonic()+12
        while time.monotonic()<deadline:
            self.check_cancel()
            observed=self.arm_state()
            position=observed.get("inventory",{}).get(key,{}).get("position")
            if (observed.get("available") and observed["sim_time"]>arm["sim_time"]+.5 and position
                    and math.dist(position,center)<.025):
                return {"ok":True,"product":key,"product_position":position}
            time.sleep(.12)
        raise RuntimeError("未确认指定商品已经回到原货位")

    def fetch(self):
        from .course_arms import PickupAlignmentRetry
        sku = self.selected_stock()
        pick_dock, drop_dock = sku['pick_dock'], sku['drop_dock']
        pick_center, drop_center = sku['pick_center'], sku['drop_center']
        if self.env.district.active != PRODUCT["scene_id"]:
            # Follow the real portals up to the first-floor elevator or entrance.
            from .district import scene_route
            path = scene_route(self.env.district.scenes, self.env.district.active, PRODUCT["scene_id"])
            for _, portal in path:
                self.check_cancel()
                self.record(stage="walking_to_portal", detail=portal["name"])
                leg = self.env.navigate_to_location(portal["portal_id"])
                self.record(legs=[*self.task["legs"], leg])
                if leg["status"] != "success":
                    raise RuntimeError("未到达换层点")
                self.env.district.transition_to(portal)
        stock = self.env.oracle.by_id[sku['sku']]
        if (stock["sdf_entity"] != sku["id"] or stock["shelf_or_region"] != sku["rack"]
                or math.dist(stock["navigation_goal"]["position"][:2], pick_dock[:2]) > .001):
            raise RuntimeError("商品库存的实体或货位与当前地图不一致")
        current = self.arm_state()
        if current.get('product_id', PRODUCT_ID) != sku['id']:
            self.arm().perform('select_product', product_id=sku['id'], cancel=self.env.controller.navigation_cancel.is_set)
        before = self.sample("locating", sku=stock["product_id"], shelf=stock["shelf_or_region"],
                             shelf_level=stock["shelf_level"], slot=stock["position"],
                             entity=stock["sdf_entity"])["arm"]
        if not before.get("available") or before.get("product_position") is None:
            raise RuntimeError("货架上没有可取商品，请在一楼执行商品归位补货")
        if before.get("product_id",PRODUCT_ID) != sku['id']:
            raise RuntimeError("双臂选择的实体与订单商品不一致")
        self.require_free_checkout(before, sku)
        if before.get("held"):
            raise RuntimeError("双臂已有商品")
        if math.dist(before["product_position"], stock["position"]) > .04:
            raise RuntimeError("商品当前不在选定的货架位置。重复演示前请点击商品归位")
        try:
            self.dock(pick_dock, "walking_to_pickup")
            pick = self.pick_at_dock()
        except PickupAlignmentRetry as exc:
            self.redock_empty_pickup(exc)
            pick = self.pick_at_dock()
        held = self.sample("grasped", pick=pick)["arm"]
        if not held.get("held"):
            raise RuntimeError("未检测到双臂持货")
        self.wait_for_carry_stance()
        self.dock(drop_dock, "carrying")
        stance = self.wait_for_arm_stance(drop_dock)
        carried = self.sample("at_delivery", stance=stance)["arm"]
        if not carried.get("held") or not carried.get("product_position"):
            raise RuntimeError("搬运中失去商品")
        displacement = math.dist(before["product_position"][:2], carried["product_position"][:2])
        if displacement < math.dist(pick_center[:2], drop_center[:2]) - .5:
            raise RuntimeError("Gazebo 商品没有随机器人到达收银台")
        if self.task.get("mode") == "delivery":
            self.deliver_to_residence(carried)
            return
        self.require_free_checkout(carried, sku)
        self.record(stage="placing",detail="双臂对准收银台结账区域")
        placed = self.arm_action("place")
        end = self.sample("placed", release=placed, carried_distance_m=displacement)["arm"]
        settled = placed.get("evidence", {})
        measured = end.get("product_position")
        if (end.get("held") or not end.get("available") or not measured
                or math.dist(measured[:2], drop_center[:2]) > .14
                or abs(measured[2]-drop_center[2]) > .02
                or settled.get("settled_seconds", 0) < .4
                or settled.get("speed_mps", 1) >= .045):
            raise RuntimeError("未核实放置后的商品状态")

    @staticmethod
    def require_free_checkout(arm, sku):
        for ident, measured in arm.get('inventory',{}).items():
            if ident != sku['id'] and math.dist(measured['position'],sku['drop_center']) < .22:
                name = STOCK.get(ident, {}).get("name", ident)
                raise RuntimeError(f"收银台上已有「{name}」。请在一楼的「手动双臂」中选择「商品归位」，"
                                   f"将「{name}」放回货架后再下单。")

    def run(self, target):
        try:
            if self.task["mode"] == "navigate":
                self.walk(target, [])
                self.sample("arrived")
            elif self.task["mode"] in ("fetch", "delivery"):
                self.fetch()
            else:
                self.env.controller.control_pose()
                self.record(stage=self.task["action"])
                result = self.restock() if self.task["action"] == "restock" else self.arm_action(self.task["action"], self.task["joints"])
                self.record(arm_result=result)
                self.sample("completed")
            self.check_cancel()
            self.record(status="success", detail="已完成")
        except Exception as exc:
            cancelled = self.env.controller.navigation_cancel.is_set()
            diagnostics={}
            if self.task.get('stage') in ('pick','picking'):
                arm=self.arm_state()
                diagnostics['pickup_feedback']={key:arm.get(key) for key in
                    ('available','product_id','sim_time','phase','reason','held','product_position','evidence')}
            self.record(status="cancelled" if cancelled else "failed", error=str(exc),**diagnostics)
        finally:
            try:
                self.env.controller.stop()
                self.record(finished_at=time.time(), active_route=[], scene_id=self.env.district.active,
                            collision_events=self.env.controller.collision_events-self.task["collision_start"])
            finally:
                self.env.ui_motion_lock.release()
