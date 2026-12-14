"""Maintain independent physical stock locations when exchanging Gazebo scene geometry."""
import math
import json
import xml.etree.ElementTree as ET


class ShelfInventory:
    def __init__(self, stock, path=None, generation=None):
        self.stock = stock
        self.path = path
        self.generation = generation
        self.locations = {key: ("store_f1", None) for key in stock}

        if generation and path is not None and path.is_file():
            saved = json.loads(path.read_text())
            if saved.get("generation") == generation:
                for key, state in saved["locations"].items():
                    if key in stock:
                        self.locations[key] = tuple(state)

    def update_locations(self, locations):
        updated = {**self.locations, **locations}
        if self.generation and self.path is not None:
            tmp = self.path.with_suffix(".tmp")
            tmp.write_text(json.dumps(dict(generation=self.generation,locations=updated)))
            tmp.replace(self.path)
        self.locations = updated

    def catalog(self, scene, arm):
        rows = []
        inventory = arm.get("inventory", {})
        for key, item in self.stock.items():
            floor, saved_pose = self.locations[key]
            on_shelf = None
            if floor != "store_f1":
                on_shelf = False
            elif scene == floor and arm.get("available"):
                position = inventory.get(key, {}).get("position")
                on_shelf = bool(position and math.dist(position, item["pick_center"]) < .06
                                and not (arm.get("product_id") == key and arm.get("held")))
            elif saved_pose is not None:
                on_shelf = math.dist(saved_pose[:3], item["pick_center"]) < .06
            rows.append(dict(id=key,name=item["name"],sku=item["sku"],scene_id="store_f1",floor="1F",
                             shelf=item["shelf"],kind=item["kind"],facing=item["facing"],in_stock=on_shelf))
        return rows

    def unload(self, district, arm, carried=None):
        present = district.entities().intersection(self.stock) - {carried}
        if not present:
            return
        snapshots = {}
        for key in present:
            item = arm.get("inventory", {}).get(key, {})
            pose = [*(item.get("position") or []), *(item.get("rpy") or [])]
            if (not arm.get("available") or len(pose) != 6 or not all(map(math.isfinite, pose))
                    or (arm.get("held") and arm.get("product_id") == key)):
                raise RuntimeError("换景前无法确认已释放商品的位置：" + key)
            snapshots[key] = (district.active, pose)
        # Validate every snapshot before removing anything. Save each pose before
        # removal so rollback can reconstruct a partially unloaded floor.
        self.update_locations(snapshots)
        district.remove_models(present)

    def load(self, district, scene, carried=None):
        from .course_arms import product_sdf
        present = district.entities()
        models = []
        for key, (floor, pose) in self.locations.items():
            if key == carried or scene != floor or key in present:
                continue
            xml = ET.fromstring(product_sdf(key))
            if pose is not None:
                xml.find("model/pose").text = " ".join(map(str, pose))
            models.append(ET.tostring(xml, encoding="unicode"))
        district.create_models(models)
