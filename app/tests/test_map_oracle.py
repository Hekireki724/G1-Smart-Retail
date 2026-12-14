from __future__ import annotations

import json
from pathlib import Path
import sys
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from codex_g1.map_oracle import SupermarketMapOracle  # noqa: E402


class SupermarketMapOracleTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.oracle = SupermarketMapOracle(ROOT)
        folder = cls.enterClassContext(tempfile.TemporaryDirectory())
        cls.oracle.task_path = Path(folder) / "task_state.json"

    def test_forward_lidar_offset_in_world_frame(self):
        import math
        scan={'ranges':[1.0],'angle_min':0.0,'angle_increment':0.0,
              'range_min':0.05,'range_max':5.0,'origin_in_base_xy':[0.3,0.0]}
        result=self.oracle.local_obstacles({'position':[2,3,0.8],'yaw':math.pi/2},scan)
        self.assertEqual(result['ahead_obstacles'][0]['world_xy'],[2.0,4.3])
        self.assertEqual(result['frontal_clearance_m'],1.3)

    def test_counts_and_version(self):
        counts = self.oracle.manifest["counts"]
        self.assertEqual(counts["products"], 561)
        self.assertEqual(counts["dynamic_targets"], 26)
        self.assertEqual(counts["routes"], 72)
        self.assertGreater(counts["reachable_cells"], 20000)

    def test_all_dynamic_targets_have_sdf_entity_and_dock(self):
        targets = [
            item for item in self.oracle.products
            if item["role_classification"] == "target"
        ]
        self.assertEqual(len(targets), 26)
        for item in targets:
            self.assertTrue(item["sdf_entity_present"], item["product_id"])
            goal = item["navigation_goal"]
            self.assertTrue(goal["reachable"], item["product_id"])
            ix, iy = self.oracle.grid.grid_index(*goal["position"][:2])
            self.assertTrue(self.oracle.grid.free[iy, ix])
            self.assertTrue(self.oracle.grid.reachable[iy, ix])
            self.assertGreaterEqual(
                goal["distance_to_product_m"],
                self.oracle.manifest["robot"]["required_clearance_m"],
            )
        all_products = [
            item for item in self.oracle.products
            if item["role_classification"] in ("target", "display")
        ]
        self.assertEqual(len(all_products), 549)
        self.assertTrue(all(item["navigation_goal"]["reachable"]
                            for item in all_products))

    def test_routes_are_reachable_and_versioned(self):
        self.assertEqual(len(self.oracle.routes), 72)
        for name, route in self.oracle.routes.items():
            self.assertTrue(route["reachable"], name)
            self.assertGreaterEqual(len(route["waypoints"]), 2, name)
            self.assertGreaterEqual(route["length_m"], 0.0, name)
        self.assertTrue(self.oracle.manifest["map_version"])

    def test_chinese_product_alias_and_goal(self):
        hits = self.oracle.search_products("牛奶", limit=5)
        self.assertTrue(hits)
        self.assertEqual(hits[0]["role_classification"], "target")
        goal = self.oracle.navigation_goal("rack_A_placeholder_L2_r_2")
        self.assertTrue(goal["navigation_goal"]["reachable"])
        self.assertEqual(
            goal["navigation_goal"]["position"],
            [0.15, 4.0, 0.0],  # Current deployed map snapshot; no dock change.
        )

    def test_cached_route_and_equivalent_astar(self):
        cached = self.oracle.route("start", "rack_A_placeholder_L2_r_2")
        dynamic = self.oracle.route([0.0, 0.0], "rack_A_placeholder_L2_r_2")
        self.assertTrue(cached["from_cache"])
        self.assertFalse(dynamic["from_cache"])
        self.assertEqual(cached["waypoints"], dynamic["waypoints"])
        self.assertAlmostEqual(cached["length_m"], dynamic["length_m"], places=4)

    def test_local_obstacle_replanning(self):
        start, goal = (0.0, 0.0), (-0.35, 2.45)
        route = self.oracle.grid.astar(start, goal)
        self.assertIsNotNone(route)
        cx, cy = self.oracle.grid.grid_index(*route[len(route) // 2])
        temporary_block = {
            (ix, iy)
            for ix in range(cx - 2, cx + 3)
            for iy in range(cy - 2, cy + 3)
        }
        replanned = self.oracle.grid.astar(start, goal, temporary_block)
        self.assertIsNotNone(replanned)
        self.assertNotEqual(route, replanned)

    def test_product_modes(self):
        one = self.oracle.set_task("one", seed=7)
        two = self.oracle.set_task("two", seed=7)
        manual = self.oracle.set_task(
            "manual", products=["rack_A_placeholder_L2_r_2"])
        self.assertEqual(len(one["targets"]), 1)
        self.assertEqual(len(two["targets"]), 2)
        self.assertEqual(manual["targets"][0]["product_id"],
                         "rack_A_placeholder_L2_r_2")


if __name__ == "__main__":
    unittest.main()
