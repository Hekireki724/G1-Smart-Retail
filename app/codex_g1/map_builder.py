"""Build the supermarket map, product database, docking points and route cache."""
from __future__ import annotations

import csv
import hashlib
import json
import math
from pathlib import Path
import re
import shutil
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image, ImageDraw

from .geometry import Footprint, GridMap, Pose2, parse_floats, PLANNER_VERSION


ROBOT_RADIUS_M = 0.25
SAFETY_MARGIN_M = 0.03
CLEARANCE_M = ROBOT_RADIUS_M + SAFETY_MARGIN_M
NAV_LOW_Z = 0.10
NAV_HIGH_Z = 1.50


def _pose(element: ET.Element | None, *, world: bool = False) -> Pose2:
    if element is None or element.find("pose") is None:
        return Pose2()
    x, y, _z, _roll, _pitch, yaw = parse_floats(element.findtext("pose"), 6)
    return Pose2(x, y, yaw)


def _z_of(element: ET.Element | None, default: float = 0.0) -> float:
    if element is None:
        return default
    return parse_floats(element.findtext("pose"), 6)[2]


def _collision_footprints(world: ET.Element) -> tuple[list[Footprint], dict]:
    footprints: list[Footprint] = []
    stats = {"models": 0, "collisions": 0, "skipped_floor": 0, "skipped_height": 0}
    floor_bounds = None
    for model in world.findall("model"):
        stats["models"] += 1
        model_name = model.get("name", "")
        model_pose = _pose(model)
        role = ("dynamic_target" if model_name.startswith("good_")
                else "static_obstacle")
        for link in model.findall("link"):
            base_pose = model_pose.compose(_pose(link))
            base_z = _z_of(model) + _z_of(link)
            for collision in link.findall("collision"):
                stats["collisions"] += 1
                pose = base_pose.compose(_pose(collision))
                zg = base_z + _z_of(collision)
                geometry = collision.find("geometry")
                if geometry is None or not len(geometry):
                    continue
                shape = geometry[0]
                kind = shape.tag
                if kind == "box":
                    sx, sy, sz = parse_floats(shape.findtext("size"), 3)
                    hx, hy = sx / 2.0, sy / 2.0
                    min_z, max_z = zg - sz / 2.0, zg + sz / 2.0
                    radius = math.hypot(hx, hy)
                elif kind == "cylinder":
                    radius = float(shape.findtext("radius") or 0.0)
                    length = float(shape.findtext("length") or 0.0)
                    hx = hy = radius
                    min_z, max_z = zg - length / 2.0, zg + length / 2.0
                elif kind == "cone":
                    radius = float(shape.findtext("radius") or 0.0)
                    length = float(shape.findtext("length") or 0.0)
                    hx = hy = radius
                    min_z, max_z = zg - length / 2.0, zg + length / 2.0
                else:
                    continue
                if model_name == "floor":
                    stats["skipped_floor"] += 1
                    floor_bounds = (-hx, hx, -hy, hy)
                    continue
                if max_z < NAV_LOW_Z or min_z > NAV_HIGH_Z:
                    stats["skipped_height"] += 1
                    continue
                footprints.append(Footprint(
                    kind=kind, x=pose.x, y=pose.y, yaw=pose.yaw,
                    hx=hx, hy=hy, radius=radius, min_z=min_z, max_z=max_z,
                    model=model_name, collision=collision.get("name", ""), role=role,
                ))
    return footprints, {"stats": stats, "floor_bounds": floor_bounds}


def _shelf_name(entity: str) -> str:
    match = re.match(r"(?:good_)?(rack_[A-Z])", entity)
    return match.group(1) if match else entity


def _product_id(row: dict, index: int) -> str:
    candidate = (row.get("item_id") or "").strip()
    return candidate or "row_{:04d}_{}".format(index, row.get("product_key") or "product")


def _load_products(csv_path: Path, sdf_models: set[str]) -> list[dict]:
    with csv_path.open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    products = []
    for index, row in enumerate(rows):
        dims = [float(x) for x in (row.get("bounding_size_m") or "0 0 0").split()]
        if len(dims) != 3:
            dims = [0.0, 0.0, 0.0]
        product_key = (row.get("product_key") or "").strip()
        item_zh = (row.get("item_zh") or "").strip()
        entity = (row.get("entity_name") or "").strip()
        chinese_base = re.sub(r"(盒|袋|瓶|罐|杯|包|片)$", "", item_zh)
        aliases = [item_zh, product_key, product_key.replace("_", " "),
                   row.get("item_id") or "", entity, chinese_base]
        aliases = list(dict.fromkeys(x for x in aliases if x))
        role = row.get("role") or ""
        products.append({
            "product_id": _product_id(row, index),
            "sdf_entity": entity,
            "sdf_entity_present": entity in sdf_models,
            "name_zh": item_zh,
            "name_en_key": product_key,
            "aliases": aliases,
            "category": (row.get("zone_zh") or "").strip(),
            "role": role,
            "role_classification": (
                "target" if role == "dynamic_target"
                else "obstacle" if role == "static_obstacle"
                else "display" if role == "static_display"
                else "sign" if role == "section_sign"
                else "unknown"),
            "position": [float(row.get("x_m") or 0.0),
                         float(row.get("y_m") or 0.0),
                         float(row.get("z_m") or 0.0)],
            "size_xyz_m": dims,
            "mass_kg": float(row["mass_kg"]) if (row.get("mass_kg") or "").strip() else None,
            "zone_zh": (row.get("zone_zh") or "").strip(),
            "shelf_or_region": _shelf_name(entity),
        })
    return products


def _dock_for_product(grid: GridMap, product: dict) -> dict:
    x, y, _z = product["position"]
    sx, sy, _sz = product["size_xyz_m"]
    minimum = math.hypot(max(sx, 0.05), max(sy, 0.05)) / 2.0 + CLEARANCE_M + 0.05
    candidates = []
    for radius in (minimum, minimum + 0.10, minimum + 0.20, 0.75, 0.90, 1.10, 1.35, 1.65):
        for degrees in range(0, 360, 10):
            angle = math.radians(degrees)
            nearest = grid.nearest_free(
                x + radius * math.cos(angle),
                y + radius * math.sin(angle),
                max_radius_m=0.08,
            )
            if nearest is not None:
                candidates.append((radius, degrees, nearest[0], nearest[1]))
        if candidates:
            break
    if not candidates:
        return {"reachable": False, "reason": "no reachable clearance point",
                "position": None, "yaw": None, "distance_to_product_m": None}
    radius, degrees, px, py = min(candidates, key=lambda item: (item[0], item[1]))
    return {
        "reachable": True,
        "position": [round(px, 4), round(py, 4), 0.0],
        "yaw": round(math.atan2(y - py, x - px), 6),
        "facing_deg": degrees,
        "distance_to_product_m": round(math.hypot(x - px, y - py), 4),
        "robot_radius_m": ROBOT_RADIUS_M,
        "safety_margin_m": SAFETY_MARGIN_M,
        "required_clearance_m": CLEARANCE_M,
        "source_rule": "nearest connected grid cell on a product-centred clearance ring",
    }


def _route_json(grid: GridMap, start_name: str, start: tuple[float, float],
                goal_name: str, goal: tuple[float, float]) -> dict:
    path = grid.astar(start, goal)
    if path is None:
        return {"start": start_name, "goal": goal_name,
                "start_position": list(start), "goal_position": list(goal),
                "reachable": False, "waypoints": [], "length_m": None}
    simple = grid.simplify_path(path)
    return {
        "start": start_name, "goal": goal_name,
        "start_position": [round(v, 4) for v in start],
        "goal_position": [round(v, 4) for v in goal],
        "reachable": True,
        "waypoints": [[round(x, 4), round(y, 4)] for x, y in simple],
        "grid_path_points": len(path),
        "length_m": round(grid.path_length(simple), 4),
    }


def build(scene_sdf: Path, inventory_csv: Path, output_dir: Path,
          scene_name: str = "supermarket_items_obstacles") -> dict:
    output_dir.mkdir(parents=True, exist_ok=True)
    tree = ET.parse(scene_sdf)
    world = tree.getroot().find("world")
    if world is None:
        raise ValueError("SDF has no world")
    footprints, info = _collision_footprints(world)
    min_x, max_x, min_y, max_y = info["floor_bounds"] or (-7.0, 7.0, -6.0, 6.0)
    resolution = 0.05
    grid = GridMap.create(min_x, max_x, min_y, max_y, resolution, CLEARANCE_M, footprints)
    start_index = grid.grid_index(0.0, 0.0)
    if not grid.reachable[start_index[1], start_index[0]]:
        raise RuntimeError("robot spawn (0,0) is not in the reachable map component")

    models = {m.get("name", "") for m in world.findall("model")}
    products = _load_products(inventory_csv, models)
    dynamic = [p for p in products if p["role"] == "dynamic_target"]
    for product in products:
        product["navigation_goal"] = (
            _dock_for_product(grid, product)
            if product["role_classification"] in ("target", "display")
            else {"reachable": False, "reason": "not a product navigation target",
                  "position": None, "yaw": None}
        )

    counter_model = next((m for m in world.findall("model")
                          if m.get("name") == "human_interaction_counter"), None)
    counter_pose = _pose(counter_model)
    counter_point = grid.nearest_free(counter_pose.x, counter_pose.y, max_radius_m=4.0)
    if counter_point is None:
        raise RuntimeError("cannot find an accessible counter docking point")
    rack_points = {}
    for rack in ("rack_A", "rack_B", "rack_C", "rack_D"):
        model = next((m for m in world.findall("model") if m.get("name") == rack), None)
        if model is None:
            continue
        center = _pose(model)
        point = grid.nearest_free(center.x, center.y, max_radius_m=3.0)
        if point is not None:
            rack_points[rack] = point

    map_version = hashlib.sha256(
        scene_sdf.read_bytes() + inventory_csv.read_bytes()
        + json.dumps({"resolution": resolution, "clearance": CLEARANCE_M,
                      "low": NAV_LOW_Z, "high": NAV_HIGH_Z}, sort_keys=True).encode()
    ).hexdigest()[:16]

    route_cache: dict[str, dict] = {}
    start = (0.0, 0.0)
    for rack, point in rack_points.items():
        route_cache[f"counter->{rack}"] = _route_json(grid, "counter", counter_point, rack, point)
        route_cache[f"{rack}->counter"] = _route_json(grid, rack, point, "counter", counter_point)
    rack_names = sorted(rack_points)
    for i, a in enumerate(rack_names):
        for b in rack_names[i + 1:]:
            route_cache[f"{a}->{b}"] = _route_json(grid, a, rack_points[a], b, rack_points[b])
            route_cache[f"{b}->{a}"] = _route_json(grid, b, rack_points[b], a, rack_points[a])
    for product in dynamic:
        goal = product["navigation_goal"]
        if not goal["reachable"]:
            continue
        position = (goal["position"][0], goal["position"][1])
        route_cache[f"start->{product['product_id']}"] = _route_json(
            grid, "start", start, product["product_id"], position)
        route_cache[f"counter->{product['product_id']}"] = _route_json(
            grid, "counter", counter_point, product["product_id"], position)

    manifest = {
        "schema_version": 1,
        "scene_name": scene_name,
        "map_version": map_version,
        "source_sdf": str(scene_sdf),
        "source_inventory": str(inventory_csv),
        "world_name": world.get("name"),
        "bounds_m": {"min_x": min_x, "max_x": max_x, "min_y": min_y, "max_y": max_y},
        "resolution_m": resolution,
        "robot": {
            "radius_m": ROBOT_RADIUS_M,
            "safety_margin_m": SAFETY_MARGIN_M,
            "required_clearance_m": CLEARANCE_M,
            "height_band_m": [NAV_LOW_Z, NAV_HIGH_Z],
        },
        "counts": {
            "obstacle_footprints": len(footprints),
            "products": len(products),
            "dynamic_targets": len(dynamic),
            "reachable_cells": int(grid.reachable.sum()),
            "free_cells": int(grid.free.sum()),
            "routes": len(route_cache),
        },
        "geometry_stats": info["stats"],
        "counter": {"position": [round(counter_point[0], 4), round(counter_point[1], 4)]},
        "racks": {name: [round(x, 4), round(y, 4)] for name, (x, y) in rack_points.items()},
    }
    (output_dir / "manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    (output_dir / "products.json").write_text(
        json.dumps({"map_version": map_version, "products": products},
                   ensure_ascii=False, indent=2), encoding="utf-8")
    (output_dir / "routes.json").write_text(
        json.dumps({"map_version": map_version, "planner_version": PLANNER_VERSION, "routes": route_cache},
                   ensure_ascii=False, indent=2), encoding="utf-8")
    np.savez_compressed(
        output_dir / "occupancy.npz",
        blocked=grid.blocked, free=grid.free, reachable=grid.reachable,
        xs=grid.xs, ys=grid.ys,
    )

    image = np.zeros((grid.height, grid.width, 3), dtype=np.uint8)
    image[grid.free] = (235, 235, 235)
    image[grid.blocked] = (30, 30, 30)
    image[~grid.reachable & grid.free] = (180, 120, 120)
    start_px = grid.grid_index(0.0, 0.0)
    counter_px = grid.grid_index(*counter_point)
    pil = Image.fromarray(np.flipud(image), mode="RGB")
    draw = ImageDraw.Draw(pil)
    for ix, iy, color in ((*start_px, (0, 200, 0)), (*counter_px, (255, 0, 0))):
        py = grid.height - 1 - iy
        draw.ellipse((ix - 4, py - 4, ix + 4, py + 4), fill=color)
    pil.save(output_dir / "occupancy.png")

    runtime_world = output_dir.parent / "runtime" / "worlds" / "g1_supermarket.sdf"
    runtime_world.parent.mkdir(parents=True, exist_ok=True)
    scene_tag = world.find("scene")
    if scene_tag is not None:
        shadows = scene_tag.find("shadows")
        if shadows is not None:
            shadows.text = "false"
    if not any(p.get("name") == "gz::sim::systems::Contact" for p in world.findall("plugin")):
        ET.SubElement(world, "plugin", filename="gz-sim-contact-system",
                      name="gz::sim::systems::Contact")
    tree.write(runtime_world, encoding="utf-8", xml_declaration=True)
    shutil.copytree(scene_sdf.parent / "materials",
                    runtime_world.parent / "materials",
                    dirs_exist_ok=True)
    source_model = Path(__file__).resolve().parents[2] / "navigation" / "g1_navigation_planar.sdf"
    runtime_model = output_dir.parent / "runtime" / "models" / "g1_navigation_planar.sdf"
    runtime_model.parent.mkdir(parents=True, exist_ok=True)
    model_tree = ET.parse(source_model)
    for sensor in model_tree.iter("sensor"):
        if sensor.get("type") == "rgbd_camera":
            rate = sensor.find("update_rate")
            if rate is not None:
                rate.text = "5"
            for key, value in (("width", "320"), ("height", "240")):
                element = sensor.find(f"camera/image/{key}")
                if element is not None:
                    element.text = value
    model_tree.write(runtime_model, encoding="utf-8", xml_declaration=True)
    full_model = output_dir.parent / "runtime" / "models" / "g1_navigation_planar_full.sdf"
    shutil.copy2(source_model, full_model)
    profiles = {"full": full_model, "lite": runtime_model}
    rgb_tree = ET.parse(source_model)
    for sensor in rgb_tree.iter("sensor"):
        if sensor.get("type") == "rgbd_camera":
            sensor.set("type", "camera")
            rate = sensor.find("update_rate")
            if rate is not None:
                rate.text = "5"
            for key, value in (("width", "320"), ("height", "240")):
                element = sensor.find(f"camera/image/{key}")
                if element is not None:
                    element.text = value
    rgb_model = output_dir.parent / "runtime" / "models" / "g1_navigation_planar_rgb.sdf"
    rgb_tree.write(rgb_model, encoding="utf-8", xml_declaration=True)
    profiles["rgb"] = rgb_model
    nav_tree = ET.parse(source_model)
    for link in nav_tree.iter("link"):
        for sensor in list(link.findall("sensor")):
            if sensor.get("type") == "rgbd_camera":
                link.remove(sensor)
    nav_model = output_dir.parent / "runtime" / "models" / "g1_navigation_planar_nav_only.sdf"
    nav_tree.write(nav_model, encoding="utf-8", xml_declaration=True)
    profiles["nav_only"] = nav_model
    manifest["runtime_world"] = str(runtime_world)
    manifest["runtime_g1_model"] = str(runtime_model)
    manifest["sensor_profiles"] = {name: str(path) for name, path in profiles.items()}
    (output_dir / "manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    return manifest
