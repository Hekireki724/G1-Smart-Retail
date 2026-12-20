"""Codex G1 HTTP execution adapter backed by the custom Gazebo G1 stack."""
from __future__ import annotations

import argparse
import base64
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import threading
import time
import traceback
from typing import Any
from urllib.parse import parse_qs, urlparse


ENV = None


def _json_response(handler: BaseHTTPRequestHandler, payload: Any, status: int = 200) -> None:
    data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
    handler.send_response(status)
    handler.send_header("content-type", "application/json; charset=utf-8")
    handler.send_header("content-length", str(len(data)))
    handler.end_headers()
    handler.wfile.write(data)


class AdapterService:
    def __init__(self, root: Path, episode_file: Path, controller=None,
                 default_port: int = 9280):
        from .map_oracle import SupermarketMapOracle
        from .locations import LocationCatalog

        self.root = root
        self.oracle = SupermarketMapOracle(root)
        self.locations = LocationCatalog(self.oracle)
        self.controller = controller
        self.episodes = json.loads(episode_file.read_text(encoding="utf-8"))["episodes"]
        self.episode_file = episode_file
        self.pending_index = 0
        self.index = -1
        self.active = None
        self.steps = 0
        self.stopped = False
        self.terminated = False
        self.path: list[list[float]] = []
        self.started_at = None
        self.lock = threading.RLock()
        self.port = default_port

    def health(self) -> dict:
        return {
            "name": "r2rce",
            "dataset": "r2r",
            "split": "supermarket_gazebo",
            "languages": [],
            "roles": [],
            "episode_count": len(self.episodes),
            "gt_covered": len(self.episodes),
            "episode_sources": [str(self.episode_file)],
            "gt_sources": [],
            "dataset_fingerprint": self.oracle.manifest["map_version"],
            "max_steps": 500,
            "blind": False,
            "caliber": "fixed supermarket, geometric success radius, no hidden-goal metrics",
            "map_version": self.oracle.manifest["map_version"],
            "robot": ("unitree_g1_locked_joint_planar_proxy" if __import__("os").environ.get("G1_MOTION_MODE") == "locked"
                      else "unitree_g1_29dof_joint_policy" if __import__("os").environ.get("G1_EXECUTION_BACKEND") == "joint_policy"
                      else "unitree_g1_locked_joint_planar_proxy"),
        }

    def manifest(self) -> dict:
        return {
            "name": "r2rce",
            "functions": [
                "r2rce__reset",
                "r2rce__observe_egocentric",
                "r2rce__step_discrete",
                "r2rce__agent_state",
                "r2rce__evaluate",
                "r2rce__trajectory",
            ],
            "env_panel": {"fields": ["episode_index", "split"],
                          "actions": ["play", "reset"]},
            "oracle_endpoints": [
                "/oracle/map", "/oracle/products", "/oracle/product",
                "/oracle/goal", "/oracle/route", "/oracle/navigate",
                "/oracle/robot_state", "/oracle/obstacles",
                "/oracle/memory", "/oracle/task",
                "/oracle/locations", "/oracle/location", "/oracle/location/save",
                "/oracle/navigate_location",
            ],
        }

    def stage(self, index: int) -> dict:
        index = int(index)
        if not 0 <= index < len(self.episodes):
            raise ValueError("episode index out of range")
        self.pending_index = index
        return {"staged": {"episode_index": index}}

    def _episode_goal(self, episode: dict) -> tuple[dict, dict, dict]:
        target = episode.get("target_product_id")
        if target:
            payload = self.oracle.navigation_goal(target)
            return payload["product"], payload["navigation_goal"], payload
        point = episode.get("goal_position")
        if not point:
            raise ValueError("episode needs target_product_id or goal_position")
        nearest = self.oracle.grid.nearest_free(float(point[0]), float(point[1]), 2.0)
        if nearest is None:
            raise ValueError("episode goal is not reachable")
        product = {
            "product_id": episode["episode_id"], "name_zh": episode["episode_id"],
            "aliases": [], "position": [float(point[0]), float(point[1]), 0.8],
        }
        goal = {"reachable": True, "position": [nearest[0], nearest[1], 0.0],
                "yaw": None,
                "distance_to_product_m": math.dist(nearest, [point[0], point[1]])}
        return product, goal, {"product": product, "navigation_goal": goal}

    def play(self) -> dict:
        if not self.episodes:
            raise ValueError("no episodes")
        index = self.pending_index if self.pending_index is not None else max(self.index, 0)
        episode = self.episodes[index]
        product, goal, oracle_goal = self._episode_goal(episode)
        if not goal.get("reachable"):
            raise ValueError("episode goal is not reachable")
        if self.controller:
            self.controller.wait_ready(
                timeout=30.0, need_image=self.controller.vision_enabled)
            self.controller.stop_called = False
        with self.lock:
            self.index = index
            self.steps = 0
            self.stopped = False
            self.terminated = False
            self.started_at = time.monotonic()
            self.active = {
                **episode,
                "product": product,
                "goal": goal,
                "oracle_goal": oracle_goal,
            }
            if self.controller:
                state = self.controller.pose()
                self.path = [[float(state["position"][0]), float(state["position"][1])]]
            else:
                self.path = []
        return self.meta()

    def meta(self) -> dict:
        if self.active is None:
            raise ValueError("no active episode")
        goal = self.active["goal"]["position"]
        target_ref = (
            self.active["product"]["product_id"]
            if self.active["product"]["product_id"] in self.oracle.by_id
            else self.active["goal"]["position"]
        )
        route = self.oracle.route("start", target_ref)
        return {
            "episode_id": self.active["episode_id"],
            "scene_id": self.oracle.manifest["scene_name"],
            "instruction": self.active["instruction"]["instruction_text"],
            "language": self.active["instruction"].get("language"),
            "instruction_id": self.active["instruction"].get("instruction_id"),
            "annotation_role": None,
            "dataset": "r2r",
            "geodesic_distance": route.get("length_m"),
            "goal_position": goal,
            "success_radius_m": float(self.active.get("success_radius_m", 1.0)),
            "map_version": self.oracle.manifest["map_version"],
            "step_count": self.steps,
            "done": self.terminated,
        }

    def reset(self) -> dict:
        with self.lock:
            if self.active is None:
                self.play()
            self.steps = 0
            self.stopped = False
            self.terminated = False
            self.started_at = time.monotonic()
            if self.controller:
                state = self.controller.pose()
                self.path = [[float(state["position"][0]), float(state["position"][1])]]
            return self.meta()

    def observe(self) -> dict:
        if getattr(self,'district',None):
            return {'rgb':base64.b64encode(self.controller.image_jpeg()).decode('ascii'),
                    'rgb_format':'jpeg','pose':self.controller.pose(),'scene':self.district.active,
                    'state_source':'gazebo_ground_truth_with_real_rgb_sensor'}
        if self.active is None:
            self.reset()
        if not self.controller:
            raise RuntimeError("ROS controller is not available in oracle-only mode")
        image = self.controller.image_jpeg()
        state = self.controller.pose()
        return {
            "rgb": base64.b64encode(image).decode("ascii"),
            "rgb_format": "jpeg",
            "pose": state,
            "instruction_text": self.active["instruction"]["instruction_text"],
            "step_index": self.steps,
            "blind": False,
            "state_source": "gazebo_ground_truth_with_real_rgb_sensor",
        }

    def step(self, action: int) -> dict:
        if self.active is None:
            self.reset()
        if self.terminated:
            return {"terminated": True, "truncated": False, "step_count": self.steps,
                    "info": {"note": "episode already done"}, "metrics": self.evaluate()["metrics"]}
        if not self.controller:
            raise RuntimeError("ROS controller is not available in oracle-only mode")
        result = self.controller.primitive(action)
        self.steps += 1
        state = self.controller.pose()
        self.path.append([float(state["position"][0]), float(state["position"][1])])
        if int(action) == 0:
            self.stopped = True
            self.terminated = True
        truncated = self.steps >= 500
        if truncated:
            self.terminated = True
        metrics = self.evaluate()["metrics"] if self.terminated else None
        info = {
            "action": int(action),
            "action_name": {0: "STOP", 1: "MOVE_FORWARD",
                            2: "TURN_LEFT", 3: "TURN_RIGHT"}.get(int(action), "UNKNOWN"),
            "step_count": self.steps,
            "episode_id": self.active["episode_id"],
            "primitive_result": result,
        }
        if metrics is not None:
            info["metrics"] = metrics
        return {
            "terminated": bool(self.stopped),
            "truncated": bool(truncated),
            "step_count": self.steps,
            "info": info,
            "metrics": metrics,
        }

    def evaluate(self) -> dict:
        if self.active is None:
            raise ValueError("no active episode")
        if not self.controller:
            return {"metrics": {"success": None, "reason": "oracle-only"},
                    "goal": self.active["goal"]}
        state = self.controller.pose()
        goal = self.active["goal"]["position"]
        distance = math.dist(
            [state["position"][0], state["position"][1]],
            [goal[0], goal[1]],
        )
        radius = float(self.active.get("success_radius_m", 1.0))
        path_length = sum(math.dist(a, b) for a, b in zip(self.path, self.path[1:]))
        target_ref = (
            self.active["product"]["product_id"]
            if self.active["product"]["product_id"] in self.oracle.by_id
            else self.active["goal"]["position"]
        )
        reference = self.oracle.route("start", target_ref).get("length_m")
        success = bool(self.stopped and distance <= radius)
        return {
            "metrics": {
                "success": success,
                "distance_to_goal": round(distance, 4),
                "success_radius_m": radius,
                "path_length": round(path_length, 4),
                "spl": round((reference / max(path_length, reference or path_length, 1e-6))
                             if success else 0.0, 4),
                "steps_taken": self.steps,
                "stopped": self.stopped,
            },
            "goal": self.active["goal"],
            "robot_state": state,
        }

    def trajectory(self) -> dict:
        if self.active is None:
            raise ValueError("no active episode")
        return {
            "episode_id": self.active["episode_id"],
            "path": self.path,
            "goal": self.active["goal"]["position"],
            "map_version": self.oracle.manifest["map_version"],
        }

    def execute_actions(self, actions) -> dict:
        allowed = {'MOVE_FORWARD', 'TURN_LEFT', 'TURN_RIGHT'}
        if (not isinstance(actions, list) or not 1 <= len(actions) <= 12
                or any(a not in allowed for a in actions) or actions.count('MOVE_FORWARD') > 4):
            raise ValueError('batch requires 1-12 actions and at most four forward steps')
        completed = 0
        groups = []
        try:
            while completed < len(actions):
                if self.controller.navigation_cancel.is_set():
                    raise RuntimeError('navigation cancelled by user')
                action = actions[completed]
                count = 1
                while (completed + count < len(actions) and actions[completed + count] == action
                       and count < (4 if action == 'MOVE_FORWARD' else 6)):
                    count += 1
                state = self.controller.control_pose(need_scan=action == 'MOVE_FORWARD')
                if action == 'MOVE_FORWARD':
                    yaw = state['yaw'];x, y = state['position'][:2]
                    result = self.controller._move_segment(
                        (x + .25*count*math.cos(yaw), y + .25*count*math.sin(yaw)))
                else:
                    angle = math.radians(15*count*(1 if action == 'TURN_LEFT' else -1))
                    result = self.controller._turn_to(state['yaw'] + angle)
                groups.append({'action':action,'count':count,'result':result})
                completed += count
            return {'status':'completed','completed_actions':completed,'groups':groups,
                    'robot_state':self.controller.pose()}
        except Exception as exc:
            return {'status':'cancelled' if self.controller.navigation_cancel.is_set() else 'failed',
                    'completed_actions':completed,'groups':groups,'error':str(exc)}
        finally:
            self.controller.stop()

    def navigate_to_location(self, location_id: str) -> dict:
        if not self.controller:
            raise RuntimeError('ROS controller is not available')
        location = self.locations.get(location_id)
        if not location['reachable']:
            raise ValueError('location has no reachable map coordinate')
        self.controller.wait_ready(timeout=30.0, need_image=False, need_scan=True)
        start = self.controller.pose()['position'][:2]
        target = location['position']
        course = getattr(self, 'course', None)
        route = course.station_route(start,target) if course else self.oracle.route(start, target)
        if not route['reachable']:
            raise RuntimeError('no reachable route from current position')
        started = time.monotonic()
        try:
            if math.dist(start, target) <= self.controller.arrival_radius_m:
                execution = {'already_at_goal': True}
            else:
                waypoints = route['waypoints']
                if len(waypoints) < 2:
                    waypoints = [start, target]
                execution = self.controller.follow_route(waypoints, station_exit=route["station_exit"]) if route.get("station_exit") else self.controller.follow_route(waypoints)
        finally:
            self.controller.stop()
        deadline=time.monotonic()+15
        while time.monotonic()<deadline:
            settled=self.controller.control_pose()
            if math.hypot(*settled['linear_velocity'][:2])<.025:break
            time.sleep(.1)
        final = self.controller.pose()
        distance = math.dist(final['position'][:2], target)
        result = {'status': 'success' if distance <= 0.15 else 'failed_distance',
                  'method': '地图算法导航', 'location': location, 'route': route,
                  'execution': execution, 'robot_state': final,
                  'distance_to_goal_m': round(distance, 4), 'success_radius_m': 0.15,
                  'navigation_seconds': round(time.monotonic() - started, 3),
                  'map_version': self.oracle.manifest['map_version']}
        self.oracle.append_memory({'time_unix': time.time(), 'location_id': location_id,
                                  'goal': target, 'status': result['status'],
                                  'distance_to_goal_m': result['distance_to_goal_m']})
        return result

    def navigate_to_product(self, product: str, stop: bool = True,
                            face_product: bool = False) -> dict:
        if not self.controller:
            raise RuntimeError("ROS controller is not available in oracle-only mode")
        item = self.oracle.get_product(product)
        goal = item["navigation_goal"]
        if not goal.get("reachable"):
            raise ValueError("product has no reachable dock")
        self.controller.wait_ready(
            timeout=30.0, need_image=self.controller.vision_enabled)
        state = self.controller.pose()
        start_xy = [float(state["position"][0]), float(state["position"][1])]
        route = (
            self.oracle.route("start", item["product_id"])
            if math.dist(start_xy, [0.0, 0.0]) <= 0.15
            else self.oracle.route(start_xy, item["product_id"])
        )
        course = getattr(self, "course", None)
        if course:
            route = course.station_route(start_xy, goal["position"][:2], route=route)
        if not route.get("reachable"):
            raise RuntimeError("no reachable route from current position")
        started = time.monotonic()
        execution = self.controller.follow_route(
            route["waypoints"],
            goal_yaw=goal.get("yaw") if face_product else None,
            **({"station_exit": route["station_exit"]} if route.get("station_exit") else {}),
        )
        if stop:
            self.controller.primitive(0)
        final = self.controller.pose()
        distance = math.dist(
            [final["position"][0], final["position"][1]],
            [goal["position"][0], goal["position"][1]],
        )
        result = {
            "status": "success" if distance <= 1.0 else "failed_distance",
            "product": item,
            "goal": goal,
            "route": route,
            "execution": execution,
            "robot_state": final,
            "distance_to_goal_m": round(distance, 4),
            "success_radius_m": 1.0,
            "face_product": bool(face_product),
            "navigation_seconds": round(time.monotonic() - started, 3),
            "planner_calls": 0,
            "tool_calls": 1,
            "map_version": self.oracle.manifest["map_version"],
        }
        self.oracle.append_memory({
            "time_unix": time.time(),
            "product_id": item["product_id"],
            "product_name_zh": item.get("name_zh"),
            "goal": goal,
            "status": result["status"],
            "distance_to_goal_m": result["distance_to_goal_m"],
            "navigation_seconds": result["navigation_seconds"],
            "map_version": result["map_version"],
        })
        task = self.oracle.get_task_state()
        if task.get("current_target") == item["product_id"]:
            remaining = [value for value in task.get("remaining_targets", [])
                         if value != item["product_id"]]
            self.oracle.update_task(
                remaining_targets=remaining,
                current_target=remaining[0] if remaining else None,
                stage="navigation_complete" if not remaining else "next_navigation_pending",
                navigation_success=(result["status"] == "success"),
                task_complete=(not remaining and result["status"] == "success"),
            )
        return result


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    @staticmethod
    def _motion(fn):
        if not ENV.ui_motion_lock.acquire(blocking=False):
            raise RuntimeError('another motion is active; stop it first')
        try:
            return fn()
        finally:
            ENV.ui_motion_lock.release()

    def log_message(self, fmt, *args):
        return

    def _body(self) -> dict:
        length = int(self.headers.get("content-length") or 0)
        if not length:
            return {}
        return json.loads(self.rfile.read(length) or b"{}")

    def do_GET(self) -> None:
        parsed = urlparse(self.path)
        try:
            if parsed.path == '/course/state':
                _json_response(self, dict(ENV.course.state(), motion=ENV.ui_motion_lock.state(),
                                          simulation=ENV.district.simulation.state()))
            elif parsed.path == '/district/state':
                _json_response(self,ENV.district.state())
            elif parsed.path == '/district/locations':
                query=parse_qs(parsed.query)
                _json_response(self,ENV.district.search(query.get('q',[''])[0]))
            elif parsed.path == "/health":
                _json_response(self, ENV.health())
            elif parsed.path == "/manifest":
                _json_response(self, ENV.manifest())
            elif parsed.path == "/oracle/map":
                data={**ENV.oracle.map_info(), 'named_locations': ENV.locations.named()}
                if getattr(ENV,'district',None):
                    data.update(scene_id=ENV.district.active,scene_name=ENV.district.scenes[ENV.district.active]['scene_name'],npcs=ENV.district.pedestrians())
                _json_response(self,data)
            elif parsed.path == "/oracle/map.png":
                data = (ENV.oracle.data_dir / "occupancy.png").read_bytes()
                self.send_response(200)
                self.send_header("content-type", "image/png")
                self.send_header("content-length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            elif parsed.path == "/oracle/locations":
                query = parse_qs(parsed.query)
                _json_response(self, ENV.locations.search(query.get('q', [''])[0], int(query.get('limit', ['20'])[0])))
            elif parsed.path == "/oracle/products":
                query = parse_qs(parsed.query)
                _json_response(self, {"products": ENV.oracle.search_products(
                    query.get("q", [""])[0], int(query.get("limit", ["10"])[0]))})
            elif parsed.path == "/oracle/robot_state":
                state = ENV.controller.pose() if ENV.controller else {'available':False}
                if ENV.controller:state['navigation_context'] = ENV.oracle.navigation_context(state)
                if getattr(ENV,'district',None):state.update(scene_id=ENV.district.active,scene_epoch=ENV.district.epoch)
                _json_response(self, state)
            elif parsed.path == "/oracle/performance":
                _json_response(self, (ENV.controller.performance_state()
                                      if ENV.controller else {"available": False}))
            elif parsed.path == "/oracle/obstacles":
                _json_response(self, (ENV.controller.obstacle_state() if ENV.controller else
                                      {"available": False}))
            elif parsed.path == "/oracle/memory":
                query = parse_qs(parsed.query)
                _json_response(self, ENV.oracle.read_memory(int(query.get("limit", ["50"])[0])))
            elif parsed.path == "/oracle/task":
                _json_response(self, ENV.oracle.get_task_state())
            else:
                _json_response(self, {"error": "not found"}, 404)
        except Exception as exc:
            traceback.print_exc()
            _json_response(self, {"error": f"{type(exc).__name__}: {exc}"}, 500)

    def do_POST(self) -> None:
        parsed = urlparse(self.path)
        try:
            try:
                body = self._body()
            except ValueError:
                return _json_response(self, {"error": "请求需要有效的 JSON"}, 400)
            if parsed.path in ('/oracle/cancel','/course/cancel','/district/npcs','/course/speed') and ENV.ui_motion_lock.state()['busy']:
                return _json_response(self, {"error": "机器人正在切换模式或复位"}, 409)
            if parsed.path == '/course/speed':
                if not isinstance(body, dict) or set(body) != {'factor'}:
                    return _json_response(self, {"error": "请仅指定仿真倍速 factor"}, 400)
                try:
                    result = ENV.district.simulation.change(body['factor'])
                except ValueError as exc:
                    return _json_response(self, {"error": str(exc)}, 400)
                except BlockingIOError as exc:
                    return _json_response(self, {"error": str(exc)}, 409)
                except (RuntimeError, OSError, EOFError) as exc:
                    return _json_response(self, {"error": str(exc) or "Gazebo 未确认倍速设置"}, 503)
                _json_response(self, {"simulation": result})
            elif parsed.path in ('/course/mode', '/course/recover'):
                is_mode = parsed.path == '/course/mode'
                action = body.get('mode' if is_mode else 'action')
                allowed = ('articulated','locked') if is_mode else ('spawn','posture','unstick')
                if action not in allowed:
                    return _json_response(self, {"error": "未知运动模式或复位操作"}, 400)
                try:
                    receipt = ENV.ui_motion_lock.start(action)
                except RuntimeError as exc:
                    return _json_response(self, {"error": str(exc)}, 409)
                _json_response(self, receipt, 202)
            elif parsed.path in ('/course/task', '/course/arm'):
                try:
                    result = ENV.course.start(body, manual=parsed.path == '/course/arm')
                except ValueError as exc:
                    return _json_response(self, {"error": str(exc)}, 400)
                except RuntimeError as exc:
                    return _json_response(self, {"error": str(exc)}, 409)
                _json_response(self, result, 202)
            elif parsed.path == '/course/cancel':
                try:
                    _json_response(self, ENV.course.cancel(body.get("task_id")))
                except RuntimeError as exc:
                    _json_response(self, {"error":str(exc)}, 409)
            elif parsed.path == '/district/navigate':
                _json_response(self,ENV.district.start(body.get('destination',''),bool(body.get('interact',False)),body.get('request_id')))
            elif parsed.path == '/district/mission':
                _json_response(self,ENV.district.poll(body.get('mission_id',body.get('id'))))
            elif parsed.path == '/district/npcs':
                _json_response(self,ENV.district.set_npcs(body.get('enabled',True)))
            elif parsed.path == '/district/interact':
                portal=next((p for p in ENV.district.scenes[ENV.district.active]['portals'] if p['portal_id']==body.get('portal_id')),None)
                if not portal:raise ValueError('Unknown interaction')
                def interact():
                    ENV.controller.navigation_cancel.clear()
                    return ENV.district.transition_to(portal)
                _json_response(self,self._motion(interact))
            elif parsed.path.startswith("/env-panel/field/"):
                name = parsed.path.rsplit("/", 1)[-1]
                if name == "episode_index":
                    _json_response(self, ENV.stage(int(body.get("value"))))
                elif name == "split":
                    _json_response(self, {"split": "supermarket_gazebo"})
                else:
                    _json_response(self, {"error": "unknown field"}, 404)
            elif parsed.path.startswith("/env-panel/action/"):
                name = parsed.path.rsplit("/", 1)[-1]
                if name in ("play", "reset"):
                    _json_response(self, self._motion(ENV.play if name == "play" else ENV.reset))
                else:
                    _json_response(self, {"error": "unknown action"}, 404)
            elif parsed.path.startswith("/call/"):
                fn = parsed.path[len("/call/"):]
                inputs = body.get("inputs") or {}
                outputs = (self._motion(lambda: self._call(fn, inputs))
                           if fn in ("r2rce__reset", "r2rce__step_discrete")
                           else self._call(fn, inputs))
                _json_response(self, {"outputs": outputs})
            elif parsed.path == "/oracle/search":
                _json_response(self, {"products": ENV.oracle.search_products(
                    body.get("query", ""), int(body.get("limit", 10)))})
            elif parsed.path == "/oracle/location":
                if getattr(ENV,'district',None) and ':' in body['location_id']:
                    result=ENV.district.resolve(body['location_id'])
                else:result=ENV.locations.get(body['location_id'])
                _json_response(self,result)
            elif parsed.path == "/oracle/location/save":
                _json_response(self, ENV.locations.save(body['location_id'], body['name'], body['x'], body['y'], body.get('aliases')))
            elif parsed.path == "/oracle/navigate_location":
                _json_response(self, self._motion(lambda: ENV.navigate_to_location(body['location_id'])))
            elif parsed.path == "/oracle/product":
                _json_response(self, ENV.oracle.get_product(body.get("product_id", "")))
            elif parsed.path == "/oracle/goal":
                _json_response(self, ENV.oracle.navigation_goal(body.get("product_id", "")))
            elif parsed.path == "/oracle/route":
                _json_response(self, ENV.oracle.route(
                    body.get("start", "start"), body.get("goal")))
            elif parsed.path == "/oracle/cancel":
                with ENV.controller.command_lock:
                    ENV.controller.navigation_cancel.set()
                ENV.controller.stop()
                if not ENV.ui_motion_lock.acquire(timeout=10):
                    raise RuntimeError('stop requested, waiting for active motion to exit')
                try:
                    ENV.controller.stop()
                finally:
                    ENV.ui_motion_lock.release()
                _json_response(self, {"status": "stopped"})
            elif parsed.path == "/oracle/prepare":
                def prepare():
                    with ENV.controller.command_lock:
                        ENV.controller.navigation_cancel.clear()
                    return {"status": "ready"}
                _json_response(self, self._motion(prepare))
            elif parsed.path == "/oracle/navigate":
                _json_response(self, self._motion(lambda: ENV.navigate_to_product(
                    body.get("product_id", ""),
                    stop=bool(body.get("stop", True)),
                    face_product=bool(body.get("face_product", False)),
                )))
            elif parsed.path == "/oracle/task":
                _json_response(self, ENV.oracle.set_task(
                    body.get("mode", "manual"), body.get("products"), body.get("seed")))
            elif parsed.path == "/oracle/primitive":
                _json_response(self, self._motion(lambda: ENV.step(int(body.get("action")))))
            elif parsed.path == "/oracle/actions":
                _json_response(self, self._motion(lambda: ENV.execute_actions(body.get('actions'))))
            else:
                _json_response(self, {"error": "not found"}, 404)
        except Exception as exc:
            traceback.print_exc()
            _json_response(self, {"error": f"{type(exc).__name__}: {exc}"}, 500)

    @staticmethod
    def _call(fn: str, inputs: dict) -> dict:
        if fn == "r2rce__reset":
            return ENV.reset()
        if fn == "r2rce__observe_egocentric":
            return ENV.observe()
        if fn == "r2rce__step_discrete":
            return ENV.step(inputs.get("action"))
        if fn == "r2rce__agent_state":
            return ENV.controller.pose() if ENV.controller else {"available": False}
        if fn == "r2rce__evaluate":
            return ENV.evaluate()["metrics"]
        if fn == "r2rce__trajectory":
            return ENV.trajectory()
        raise KeyError("unknown function: " + fn)


def main() -> int:
    global ENV
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int,
                        default=int(__import__("os").environ.get("G1_B_API_PORT", "9280")))
    parser.add_argument("--episodes", type=Path,
                        default=Path(__file__).resolve().parent.parent / "episodes" /
                        "supermarket_smoke.json")
    parser.add_argument("--oracle-only", action="store_true")
    args = parser.parse_args()
    root = Path(__file__).resolve().parent.parent
    controller = None
    executor = None
    spin_thread = None
    if not args.oracle_only:
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from .controller import G1Controller

        rclpy.init()
        oracle = __import__(
            "codex_g1.map_oracle", fromlist=["SupermarketMapOracle"]
        ).SupermarketMapOracle(root)
        controller = G1Controller(oracle)
        # Callbacks only copy sensor messages; all share one mutually exclusive group.
        # A single executor avoids worker/GIL contention starving HTTP navigation.
        executor = SingleThreadedExecutor()
        executor.add_node(controller)
        spin_thread = threading.Thread(target=executor.spin, daemon=True)
        spin_thread.start()
        ENV = AdapterService(root, args.episodes, controller, args.port)
    else:
        ENV = AdapterService(root, args.episodes, None, args.port)
    ENV.port = args.port
    from .motion_operations import MotionOperations
    ENV.ui_motion_lock = MotionOperations(ENV)
    district_config=root/'config/district.json'
    if not args.oracle_only and district_config.exists() and json.loads(district_config.read_text()).get('enabled'):
        from .district import District
        ENV.district=District(ENV)
        from .course_tasks import CourseMissions
        ENV.course = CourseMissions(ENV)
        ENV.district.connect()
    httpd = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    httpd.daemon_threads = True
    print(json.dumps({
        "event": "adapter_ready", "port": args.port,
        "oracle_only": bool(args.oracle_only),
        "map_version": ENV.oracle.manifest["map_version"],
    }), flush=True)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()
        if controller is not None:
            try:
                controller.emergency_stop(True)
                controller.stop()
            except Exception:
                pass
        if executor is not None:
            executor.shutdown(timeout_sec=3.0)
        if not args.oracle_only:
            import rclpy
            if rclpy.ok():
                rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
