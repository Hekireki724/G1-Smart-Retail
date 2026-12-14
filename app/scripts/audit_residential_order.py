"""Independently check a completed web delivery against recorded physical samples."""
import argparse
import gzip
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from codex_g1.course_arms import STOCK
from codex_g1.residential import placement_geometry


def audit(folder):
    order = json.loads((folder / "result.json").read_text())
    stages = {sample["stage"]: sample for sample in order["measurements"]}
    required = [
        "locating", "grasped", "at_delivery", "checkout_scanned", "at_exit",
        "outside_with_order", "street_delivery_arrived", "at_residence", "doorstep_released",
    ]
    if order["status"] != "success" or any(stage not in stages for stage in required):
        return dict(id=order["id"], passed=False, last_stage=order.get("stage"), error=order.get("error"))

    product = order["product"]
    at_shelf = stages["locating"]
    picked = stages["grasped"]
    at_checkout = stages["at_delivery"]
    scan = stages["checkout_scanned"]
    outside = stages["outside_with_order"]
    dropped = stages["doorstep_released"]
    released_item = dropped["arm"]
    first = at_shelf["arm"]["product_position"]
    checkout_position = at_checkout["arm"]["product_position"]
    final_position = released_item["product_position"]
    displacement = math.dist(outside["arm"]["product_position"][:2], final_position[:2])
    geometry = placement_geometry(order["destination"], product, final_position, released_item["product_rpy"])
    release = dropped["release"]["evidence"]
    palms = picked["pick"]["evidence"]["palm_distances_m"]
    phases = [outside["portal"][phase] for phase in ("hold", "move", "release")]

    with gzip.open(folder / "telemetry.jsonl.gz", "rt") as stream:
        frames = [json.loads(line) for line in stream]
    carried = [frame for frame in frames
               if picked["wall_time"] <= frame["wall_time"] <= stages["at_residence"]["wall_time"]]
    travel = {}
    for scene in ("store_f1", "outdoor"):
        # The door changes coordinate systems. Never count that jump as walked distance.
        positions = [frame["arm"]["product_position"][:2] for frame in carried
                     if frame["scene"] == scene and frame["stage"] != "crossing_exit"
                     and frame["arm"].get("product_position")]
        travel[scene] = round(sum(math.dist(a, b) for a, b in zip(positions, positions[1:])), 3)

    checks = {
        "completed": order["mode"] == "delivery" and order["stage"] == "doorstep_released",
        "chronological": all(stages[a]["wall_time"] <= stages[b]["wall_time"] for a, b in zip(required, required[1:])),
        "on_named_shelf": at_shelf["scene"] == "store_f1" and at_shelf["entity"] == product
                          and not at_shelf["arm"]["held"] and math.dist(first, STOCK[product]["pick_center"]) < .04,
        "both_palms": len(palms) == 2 and max(palms) < .106 and picked["arm"]["held"],
        "at_checkout": at_checkout["scene"] == "store_f1" and at_checkout["arm"]["held"]
                       and math.dist(first[:2], checkout_position[:2]) > .5
                       and math.dist(at_checkout["pose"]["position"][:2], STOCK[product]["drop_dock"][:2]) < .16,
        "checkout_scanned": scan["simulated"] is True and scan["sku"] == product,
        "same_robot_and_carton": all(phase["ok"] for phase in phases)
                                 and all(phases[0][key] and len({phase[key] for phase in phases}) == 1
                                         for key in ("robot_entity", "cargo_link_entity")),
        "continuously_held": bool(carried) and all(frame["arm"].get("held") and frame["arm"].get("product_id") == product
                                                  and not frame["arm"].get("posture_fault") and not frame["body"].get("fault")
                                                  for frame in carried),
        "street_transit": travel["outdoor"] > 1. and displacement > 1.,
        "released_at_address": dropped["scene"] == "outdoor" and released_item["product_id"] == product
                               and not released_item["held"] and geometry["edge_margin_m"] >= 0.
                               and abs(geometry["bottom_gap_m"]) < .006,
        "settled": release["settled_seconds"] >= .4 and release["speed_mps"] < .045,
    }
    checks = {name: bool(passed) for name, passed in checks.items()}
    return dict(
        id=order["id"], product=product, address=order["destination"], mode=frames[-1]["body"]["motion_mode"],
        passed=bool(all(checks.values())), checks=checks, recorded_held_samples=len(carried),
        held_travel_m=travel, outdoor_net_displacement_m=displacement, portal=outside["portal"],
        checkout_simulated=scan["simulated"], shelf_position=first, checkout_position=checkout_position,
        final_position=final_position, support=geometry, settled_seconds=release["settled_seconds"],
        final_speed_mps=release["speed_mps"], collision_events=order["collision_events"],
        wall_seconds=round(order["finished_at"] - order["started_at"], 2),
    )


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder", type=Path)
    cli.add_argument("--out", type=Path, required=True)
    args = cli.parse_args()
    result = audit(args.folder)
    args.out.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n")
    print(json.dumps(result.get("checks", result), ensure_ascii=False))
    sys.exit(int(not result["passed"]))
