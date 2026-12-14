"""Compare a prepared Gazebo art snapshot with a physical/navigation baseline."""

import argparse
from collections import Counter
import hashlib
from functools import lru_cache
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
from scene_art_assets.neighborhood import crockery_proxy, proxy_layers, street_proxy

SCENES = ("store_f1", "store_f2", "outdoor")
FILES = (
    "geometry.sdf",
    "locations.json",
    "manifest.json",
    "occupancy.npz",
    "occupancy.png",
    "products.json",
    "routes.json",
)
NAMES = {
    floor: {"course_finish_"+floor, "course_finish_signs"} |
           {f"course_finish_{dept}_{i}" for dept in depts for i in range(5)}
    for floor, depts in (("store_f1", ("seafood", "deli")), ("store_f2", ("cafe", "homeware")))
}
NAMES["outdoor"] = ({"course_finish_facade", "course_finish_road", "course_finish_sidewalk", "course_finish_lawn"} |
    {f"course_finish_tree_{i}_{part}" for i in range(6) for part in ("wood", "leaves")} |
    {f"course_finish_bench_{x}_{p}" for x in (-22,22) for p in ('frame','maple')} |
    {f"course_finish_residence_{side}_{i}" for side in (-1, 1) for i in range(4) if (side,i)!=(1,3)})
NAMES["store_f2"].update({"course_finish_cafe_table_top", "course_finish_cafe_table_base"} |
    {f"course_finish_{dept}_stock_{i}" for dept in ("cafe", "homeware") for i in range(5)})


def clear_art(root, scene):
    link = root.find(".//link[@name='fixtures']")
    for visual in list(link.findall("visual")):
        if visual.get("name", "").startswith("course_finish_"):
            link.remove(visual)
    if scene == "outdoor":
        proxy_layers(link, street_proxy, False)
    elif scene == "store_f2":
        proxy_layers(link, crockery_proxy, False)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def canonical(element):
    return ET.canonicalize(
        xml_data=ET.tostring(element, encoding="unicode"), strip_text=True
    )


@lru_cache(maxsize=64)
def mesh_triangles(path):
    counts = Counter()
    for line in path.read_text().splitlines():
        fields = line.split()
        if not fields or fields[0].startswith("#"):
            continue
        kind = fields[0]
        counts[kind] += 1
        if kind in ("v", "vt", "vn"):
            assert len(fields) == (3 if kind == "vt" else 4) and all(
                math.isfinite(float(x)) for x in fields[1:]
            ), path
        if kind == "f":
            assert len(fields) == 4, path
            for corner in fields[1:]:
                indices = corner.split("/")
                assert len(indices) == 3 and all(
                    0 < int(i) <= counts[k] for i, k in zip(indices, ("v", "vt", "vn"))
                ), path
    assert counts["f"] and counts["vn"] and counts["vt"], path
    return counts["f"]


def verify(base, candidate):
    assert digest(base / "catalog.json") == digest(candidate / "catalog.json")
    results = {"catalog_sha256": digest(base / "catalog.json"), "scenes": {}}
    for scene in SCENES:
        old_path = base / scene
        new_path = candidate / scene
        for f in FILES:
            assert digest(old_path / f) == digest(new_path / f), (scene, f)
        for f in (old_path / "textures").iterdir():
            if f.name in {"hall_finish.obj", "hall_materials.png", "sign_emission.png"}:
                continue
            assert digest(f) == digest(new_path / "textures" / f.name), f
        original = ET.parse(old_path / "environment.sdf").getroot()
        after = ET.parse(new_path / "environment.sdf").getroot()
        link = after.find(".//link[@name='fixtures']")
        additions = [
            v
            for v in link.findall("visual")
            if v.get("name").startswith("course_finish_")
        ]
        assert {v.get("name") for v in additions} == NAMES[scene], scene
        additions_info = []
        for v in additions:
            assert (
                int(v.findtext("visibility_flags")) == 4 and v.find("collision") is None
            )
            assert v.findtext("cast_shadows") == "false"
            obj = Path(v.findtext("geometry/mesh/uri"))
            tex = Path(v.findtext("material/pbr/metal/albedo_map"))
            assert (
                obj.is_absolute()
                and tex.is_absolute()
                and obj.parent.parts[-2:] == (scene, "textures")
                and obj.parent == tex.parent
            )
            assert (new_path / "textures" / tex.name).is_file()
            additions_info.append(
                {
                    "name": v.get("name"),
                    "mesh": obj.name,
                    "triangles": mesh_triangles(new_path / "textures" / obj.name),
                    "rgb_mask": 4,
                }
            )
        if scene == "outdoor":
            proxies = [v for v in link.findall('visual') if street_proxy(v.get('name'))]
            assert len(proxies) == 135 and all(v.findtext('visibility_flags') == '1' for v in proxies)
        if scene == "store_f2":
            proxies = [v for v in link.findall('visual') if crockery_proxy(v.get('name'))]
            assert len(proxies) == 15 and all(v.findtext('visibility_flags') == '1' for v in proxies)
        clear_art(original, scene)
        clear_art(after, scene)
        assert canonical(original) == canonical(
            after
        ), f"{scene}: an original scene element changed"
        manifest = json.loads((old_path / "manifest.json").read_text())
        info = {
            "original_visuals": len(original.findall(".//visual")),
            "original_collisions": len(original.findall(".//collision")),
            "baseline_xml_except_additions_identical": True,
            "original_non_finish_textures_identical": True,
            "named_locations": len(
                json.loads((old_path / "locations.json").read_text())["locations"]
            ),
            "npcs": len(manifest["npcs"]),
            "portals": len(manifest["portals"]),
            "additions": additions_info,
            "unchanged_file_sha256": {f: digest(new_path / f) for f in FILES},
        }
        results["scenes"][scene] = info
    a = ET.parse(base / "district.sdf").getroot()
    b = ET.parse(candidate / "district.sdf").getroot()
    assert canonical(b.find(".//model[@name='scene_environment']")) == canonical(
        ET.parse(candidate / "store_f1/environment.sdf").find("model")
    )
    for world in (a, b):
        clear_art(world.find(".//model[@name='scene_environment']"), "store_f1")
    label = ".//model[@name='course_milk']/link/visual[@name='printed_front_label']/material/pbr/metal/albedo_map"
    if b.find(label) is not None:
        installed = Path(b.findtext(label))
        assert installed.name == 'milk_front.png' and installed.is_file(), installed
        a.find(label).text = b.findtext(label)
    assert canonical(a) == canonical(
        b
    ), "startup world changed beyond the display layer"
    results["startup_world_except_art_identical"] = True
    return results


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("candidate", type=Path)
    args = parser.parse_args()
    print(json.dumps(verify(args.baseline, args.candidate), indent=2))
