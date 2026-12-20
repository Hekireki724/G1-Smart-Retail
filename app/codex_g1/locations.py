"""Named map coordinates, including zone docks and product docks."""
import json
import math
import re
import threading


def norm(value):
    compact = re.sub(r'[\s·_\-]+', '', str(value).lower())
    return re.sub(r'[一二三四](?=号(?:住宅|房屋))',
                  lambda m: str('一二三四'.index(m[0]) + 1), compact)


class LocationCatalog:
    def __init__(self, oracle):
        self.oracle = oracle
        self.path = oracle.data_dir / 'locations.json'
        self.lock = threading.RLock()
        payload = json.loads(self.path.read_text(encoding='utf-8'))
        if payload['map_version'] != oracle.manifest['map_version']:
            raise ValueError('named locations belong to a different map')
        self.items = payload['locations']

    def reachable(self, position):
        if not isinstance(position, (list, tuple)) or len(position) != 2:
            return False
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in position):
            return False
        grid = self.oracle.grid
        x, y = position
        if not (grid.min_x <= x <= grid.max_x and grid.min_y <= y <= grid.max_y):
            return False
        ix, iy = grid.grid_index(x, y)
        return bool(grid.inside(ix, iy) and grid.free[iy, ix] and grid.reachable[iy, ix])

    def public(self, item):
        return {**item, 'reachable': self.reachable(item.get('position')),
                'frame': 'gazebo_world_ground_truth', 'units': 'metres',
                'coordinate_role': '可通行区域的停靠坐标，不是货架或商品实体中心',
                'map_version': self.oracle.manifest['map_version']}

    def named(self):
        with self.lock:
            return [self.public(item) for item in self.items]

    def product(self, product_id):
        if product_id not in self.oracle.by_id:
            raise ValueError('unknown product location ID')
        p = self.oracle.get_product(product_id)
        goal = p.get('navigation_goal') or {}
        item = self.public({'location_id': 'product:' + product_id,
                            'name': p['name_zh'] + '停靠点', 'kind': 'product',
                            'position': (goal.get('position') or [])[:2],
                            'product_id': product_id, 'aliases': p.get('aliases', [])})
        item['reachable'] = item['reachable'] and bool(goal.get('reachable'))
        return item

    def get(self, location_id):
        with self.lock:
            for item in self.items:
                if item['location_id'] == location_id:
                    return self.public(item)
        if location_id.startswith('product:'):
            return self.product(location_id[len('product:'):])
        raise ValueError('unknown location_id; use search_locations first')

    def search(self, query='', limit=20):
        needle = norm(query)
        ranked = []
        for item in self.named():
            keys = [norm(v) for v in [item['location_id'], item['name'], *item.get('aliases', [])]]
            if not needle or any(needle in k for k in keys):
                ranked.append((0 if needle in keys else 1, item))
        ranked.sort(key=lambda pair: pair[0])
        matches = [item for _, item in ranked]
        if needle:
            matches.extend(self.product(p['product_id']) for p in self.oracle.search_products(query, limit=limit))
        return {'locations': matches[:max(1, min(int(limit), 50))],
                'map_version': self.oracle.manifest['map_version']}

    def save(self, location_id, name, x, y, aliases=None):
        if not isinstance(location_id, str) or not re.fullmatch(r'[a-z][a-z0-9_]{0,63}', location_id):
            raise ValueError('location_id must be a lowercase ASCII identifier')
        if not isinstance(name, str) or not name.strip() or len(name) > 80:
            raise ValueError('name must contain 1-80 characters')
        if not self.reachable([x, y]):
            raise ValueError('坐标不在可达通道内；不能位于货架、障碍、安全间距内或地图外')
        if aliases is None:
            aliases = []
        if not isinstance(aliases, list) or len(aliases) > 20 or any(not isinstance(a, str) or len(a) > 80 for a in aliases):
            raise ValueError('aliases must be a list of at most 20 short strings')
        item = {'location_id': location_id, 'name': name.strip(), 'kind': 'waypoint',
                'position': [float(x), float(y)], 'aliases': aliases}
        with self.lock:
            items = [old for old in self.items if old['location_id'] != location_id] + [item]
            payload = {'map_version': self.oracle.manifest['map_version'], 'locations': items}
            temp = self.path.with_suffix('.tmp')
            temp.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding='utf-8')
            temp.replace(self.path)
            self.items = items
        return self.public(item)
