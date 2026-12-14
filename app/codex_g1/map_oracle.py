"""Planner-facing deterministic supermarket map and product oracle."""
from __future__ import annotations

import base64
from collections import deque
import json
import math
import os
from pathlib import Path
import random
import threading
import time
from typing import Any

import numpy as np

from .geometry import GridMap, PLANNER_VERSION, CLEARANCE_WEIGHT, CLEARANCE_DECAY_M


def _norm(value: Any) -> str:
    return " ".join(str(value).strip().lower().replace("_", " ").split())


class SupermarketMapOracle:
    def __init__(self, integration_root: Path, data_dir: Path | None = None):
        self.root = integration_root
        self.data_dir = data_dir or integration_root / "data"
        self.manifest = json.loads((self.data_dir / "manifest.json").read_text(encoding="utf-8"))
        payload = json.loads((self.data_dir / "products.json").read_text(encoding="utf-8"))
        self.products = payload["products"]
        routes = json.loads((self.data_dir / "routes.json").read_text(encoding="utf-8"))
        if routes.get("map_version") != self.manifest.get("map_version"):
            raise RuntimeError("route cache belongs to a different map version")
        self.routes = routes["routes"] if routes.get('planner_version') == PLANNER_VERSION else {}
        self.by_id = {item["product_id"]: item for item in self.products}
        with np.load(self.data_dir / "occupancy.npz") as raw:
            bounds = self.manifest["bounds_m"]
            self.grid = GridMap(
                bounds["min_x"], bounds["max_x"], bounds["min_y"], bounds["max_y"],
                float(self.manifest["resolution_m"]), float(self.manifest["robot"]["required_clearance_m"]),
                raw["blocked"], raw["free"], raw["reachable"], raw["xs"], raw["ys"],
            )
        if self.manifest.get('scene_id') == 'outdoor':
            # Same 7 m roadway and 2.3 m crossing as district_builder.outdoor.
            grid = self.grid
            margin = grid.clearance_m + grid.resolution / 2
            road = np.abs(grid.ys[:, None]) < 3.5 + margin
            forbidden = road & (np.abs(grid.xs[None, :]) > 1.15 - margin)
            # Public footpaths plus the short frontage approaches to delivery shelves.
            # Keep a local obstacle from sending the robot around a house through a yard.
            frontage = np.zeros_like(grid.xs, dtype=bool)
            for house_x in (-18.,-6.,6.,18.):
                frontage |= np.abs(grid.xs-house_x-1.25) <= 1.25
            beyond_walk = np.abs(grid.ys[:,None]) > 6.5
            forbidden |= beyond_walk & (~frontage[None,:] | (np.abs(grid.ys[:,None]) > 7.35))
            grid.blocked |= forbidden
            grid.free &= ~forbidden
            grid.reachable &= ~forbidden
        self.memory_path = integration_root / "runtime" / "navigation_memory.jsonl"
        self.task_path = integration_root / "runtime" / "task_state.json"
        self._lock = threading.RLock()

    def map_info(self) -> dict:
        return {
            **self.manifest,
            'planner': {'version': PLANNER_VERSION, 'objective': 'distance + strong obstacle proximity penalty',
                        'clearance_weight': CLEARANCE_WEIGHT, 'decay_m': CLEARANCE_DECAY_M},
            "map_image_path": str(self.data_dir / "occupancy.png"),
            "coordinate_system": {
                "frame": "gazebo_world_ground_truth",
                "x_forward_at_spawn": True,
                "y_left_at_spawn": True,
                "origin": "G1 navigation model spawn",
                "units": "metres",
            },
            "legend": {
                "white": "reachable free space after robot clearance inflation",
                "black": "inflated obstacle or outside navigable bounds",
                "red_green_dot": "green=spawn, red=counter dock",
            },
        }

    def map_image_data_url(self) -> str:
        image = (self.data_dir / "occupancy.png").read_bytes()
        return "data:image/png;base64," + base64.b64encode(image).decode("ascii")

    def search_products(self, query: str, limit: int = 10) -> list[dict]:
        needle = _norm(query)
        ranked = []
        for item in self.products:
            if item["role_classification"] == "sign":
                continue
            keys = [_norm(item["product_id"]), _norm(item["name_zh"]),
                    _norm(item["name_en_key"]), _norm(item["sdf_entity"])]
            keys.extend(_norm(alias) for alias in item.get("aliases", []))
            exact = any(needle == key for key in keys if key)
            starts = any(key.startswith(needle) for key in keys if key and needle)
            contains = any(needle in key for key in keys if key and needle)
            if not (exact or starts or contains):
                continue
            priority = 0 if item["role_classification"] == "target" else 1
            score = (0 if exact else 1 if starts else 2, priority, len(item["name_zh"]), item["product_id"])
            ranked.append((score, self._public_product(item)))
        ranked.sort(key=lambda pair: pair[0])
        return [item for _, item in ranked[:max(1, min(int(limit), 50))]]

    def get_product(self, product: str) -> dict:
        if product in self.by_id:
            return self._public_product(self.by_id[product])
        matches = self.search_products(product, limit=1)
        if not matches:
            raise KeyError("unknown product: {}".format(product))
        return matches[0]

    def _public_product(self, item: dict) -> dict:
        return json.loads(json.dumps(item, ensure_ascii=False))

    def navigation_goal(self, product: str) -> dict:
        item = self.get_product(product)
        goal = item.get("navigation_goal") or {}
        return {
            "product": item,
            "navigation_goal": goal,
            "note": (
                "The docking point is a low-speed navigation endpoint with full robot "
                "clearance. It is not a grasping pose or arm reachability proof."
            ),
        }

    def _resolve_point(self, name_or_point: Any) -> tuple[float, float]:
        if isinstance(name_or_point, (list, tuple)) and len(name_or_point) >= 2:
            return float(name_or_point[0]), float(name_or_point[1])
        name = str(name_or_point)
        if name == "start":
            return 0.0, 0.0
        if name == "counter":
            point = self.manifest["counter"]["position"]
            return float(point[0]), float(point[1])
        if name in self.manifest.get("racks", {}):
            point = self.manifest["racks"][name]
            return float(point[0]), float(point[1])
        item = self.get_product(name)
        goal = item["navigation_goal"]
        if not goal.get("reachable"):
            raise ValueError("product has no reachable docking point: " + item["product_id"])
        return float(goal["position"][0]), float(goal["position"][1])

    def route(self, start: Any = "start", goal: Any = None) -> dict:
        if goal is None:
            raise ValueError("goal is required")
        if isinstance(start, str) and isinstance(goal, str):
            cached = self.routes.get(f"{start}->{goal}")
            if cached:
                return {**cached, "from_cache": True, "map_version": self.manifest["map_version"]}
        start_point = self._resolve_point(start)
        goal_point = self._resolve_point(goal)
        path = self.grid.astar(start_point, goal_point)
        if path is None:
            return {
                "reachable": False, "start_position": list(start_point),
                "goal_position": list(goal_point), "waypoints": [],
                "map_version": self.manifest["map_version"], "from_cache": False,
            }
        simple = self.grid.simplify_path(path)
        # Grid-cell centres are planning samples, not the requested docking pose.
        # At shelf edges a 7 cm snap can make the controller chase a worse pose
        # after it has already reached the real destination.
        if self.grid.line_is_free(simple[-1], goal_point):
            if len(simple) > 1 and self.grid.line_is_free(simple[-2], goal_point):
                simple[-1] = goal_point
            elif math.dist(simple[-1], goal_point) > 1e-6:
                simple.append(goal_point)
        return {
            "reachable": True,
            "start": start,
            "goal": goal,
            "start_position": list(start_point),
            "goal_position": list(goal_point),
            "waypoints": [[round(x, 4), round(y, 4)] for x, y in simple],
            "length_m": round(self.grid.path_length(simple), 4),
            "map_version": self.manifest["map_version"],
            "from_cache": False,
            "planner_version": PLANNER_VERSION,
            "clearance_weight": CLEARANCE_WEIGHT,
        }

    def navigation_context(self, state: dict) -> dict:
        point = state['position'][:2]
        ix, iy = self.grid.grid_index(*point)
        valid = self.grid.inside(ix, iy) and bool(self.grid.reachable[iy, ix])
        nearest = self.grid.nearest_free(*point, max_radius_m=1.0)
        return {'start_cell_reachable': bool(valid),
                'extra_clearance_m': round(self.grid.clearance_at(point), 3),
                'nearest_free_coordinate': list(nearest) if nearest else None,
                'yaw_degrees': round(math.degrees(state['yaw']), 2),
                'heading_xy': [round(math.cos(state['yaw']), 4), round(math.sin(state['yaw']), 4)],
                'note': '地图上方为+y，右侧为+x；候选自由格须结合相机确认通路。'}

    def local_obstacles(self, state: dict, scan: dict | None) -> dict:
        if not scan:
            return {"available": False, "reason": "no fresh /nav/scan"}
        ranges = scan.get("ranges") or []
        angle_min = float(scan.get("angle_min") or 0.0)
        angle_increment = float(scan.get("angle_increment") or 0.0)
        range_min = float(scan.get("range_min") or 0.0)
        range_max = float(scan.get("range_max") or 0.0)
        x, y = float(state["position"][0]), float(state["position"][1])
        yaw = float(state["yaw"])
        ox, oy = scan.get("origin_in_base_xy", [0.0, 0.0])
        sensor_x = x + ox*math.cos(yaw) - oy*math.sin(yaw)
        sensor_y = y + ox*math.sin(yaw) + oy*math.cos(yaw)
        points = []
        min_distance = None
        min_bearing = None
        frontal_distance = None
        for i, distance in enumerate(ranges):
            try:
                distance = float(distance)
            except (TypeError, ValueError):
                continue
            if not math.isfinite(distance) or distance < range_min:
                continue
            bearing = angle_min + i * angle_increment
            body_distance = math.hypot(ox + distance*math.cos(bearing), oy + distance*math.sin(bearing))
            if min_distance is None or body_distance < min_distance:
                min_distance = body_distance
                min_bearing = bearing
            if abs(bearing) <= math.radians(38):
                if frontal_distance is None or body_distance < frontal_distance:
                    frontal_distance = body_distance
            if abs(bearing) <= math.radians(45) and distance <= 1.2:
                world_angle = yaw + bearing
                points.append({
                    "distance_m": round(distance, 3),
                    "bearing_rad": round(bearing, 4),
                    "world_xy": [
                        round(sensor_x + distance * math.cos(world_angle), 3),
                        round(sensor_y + distance * math.sin(world_angle), 3),
                    ],
                })
        points.sort(key=lambda item: item["distance_m"])
        blocked_ahead = frontal_distance is not None and frontal_distance < 0.43
        return {
            "available": True,
            "frame_id": scan.get("frame_id"),
            "nearest_distance_m": round(min_distance, 3) if min_distance is not None else None,
            "nearest_bearing_rad": round(min_bearing, 4) if min_bearing is not None else None,
            "frontal_clearance_m": round(frontal_distance, 3) if frontal_distance is not None else None,
            "blocked_ahead": blocked_ahead,
            "ahead_obstacles": points[:20],
            "recommendation": "replan locally" if blocked_ahead else "route clear in 1.2 m frontal cone",
            "disclaimer": "No obstacle velocity or trajectory is inferred from a single scan.",
        }

    def read_memory(self, limit: int = 50) -> dict:
        tail = deque(maxlen=max(1, min(int(limit), 500)))
        count = 0
        if self.memory_path.is_file():
            with self.memory_path.open(encoding="utf-8") as history:
                for line in history:
                    try:
                        tail.append(json.loads(line))
                        count += 1
                    except ValueError:
                        continue
        return {"count": count, "records": list(tail)}

    def append_memory(self, record: dict) -> None:
        with self._lock:
            self.memory_path.parent.mkdir(parents=True, exist_ok=True)
            with self.memory_path.open("a", encoding="utf-8") as stream:
                stream.write(json.dumps(record, ensure_ascii=False) + "\n")

    def get_task_state(self) -> dict:
        if not self.task_path.is_file():
            return {
                "task_type": None,
                "targets": [],
                "remaining_targets": [],
                "stage": "idle",
                "navigation_success": None,
                "task_complete": False,
                "grasp_interface": {"available": False, "future_action": "grasp_at_dock"},
            }
        return json.loads(self.task_path.read_text(encoding="utf-8"))

    def set_task(self, mode: str = "manual", products: list[str] | None = None,
                 seed: int | None = None) -> dict:
        mode = str(mode)
        if mode not in ("one", "two", "manual"):
            raise ValueError("task mode must be one/two/manual")
        dynamic = [p for p in self.products if p["role_classification"] == "target"]
        if mode in ("one", "two"):
            rng = random.Random(seed)
            count = 1 if mode == "one" else 2
            chosen = rng.sample(dynamic, count)
        else:
            if not products:
                raise ValueError("manual mode requires products")
            chosen = [self.get_product(value) for value in products]
        state = {
            "task_type": mode,
            "targets": [self._public_product(item) for item in chosen],
            "remaining_targets": [item["product_id"] for item in chosen],
            "current_target": chosen[0]["product_id"] if chosen else None,
            "stage": "navigation_pending",
            "navigation_success": None,
            "task_complete": False,
            "created_at_unix": time.time(),
            "grasp_interface": {"available": False, "future_action": "grasp_at_dock"},
        }
        self.task_path.parent.mkdir(parents=True, exist_ok=True)
        self.task_path.write_text(json.dumps(state, ensure_ascii=False, indent=2), encoding="utf-8")
        return state

    def update_task(self, **updates: Any) -> dict:
        state = self.get_task_state()
        state.update(updates)
        self.task_path.parent.mkdir(parents=True, exist_ok=True)
        self.task_path.write_text(json.dumps(state, ensure_ascii=False, indent=2), encoding="utf-8")
        return state
