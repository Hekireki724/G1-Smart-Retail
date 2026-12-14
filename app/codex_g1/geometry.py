"""Deterministic 2-D geometry and grid planning for the supermarket oracle."""
from __future__ import annotations

from dataclasses import dataclass
from functools import cached_property
import heapq
import math
from typing import Iterable

import numpy as np

PLANNER_VERSION = 'bounded_clearance_crosswalk_v2'
CLEARANCE_WEIGHT = 40.0
CLEARANCE_DECAY_M = 0.40


def parse_floats(value: str | None, count: int, default: float = 0.0) -> tuple[float, ...]:
    if not value:
        return (default,) * count
    parts = [float(x) for x in value.replace(",", " ").split()]
    if len(parts) < count:
        parts.extend([default] * (count - len(parts)))
    return tuple(parts[:count])


@dataclass(frozen=True)
class Pose2:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0

    def compose(self, local: "Pose2") -> "Pose2":
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return Pose2(
            self.x + c * local.x - s * local.y,
            self.y + s * local.x + c * local.y,
            normalize_angle(self.yaw + local.yaw),
        )


def normalize_angle(value: float) -> float:
    return (float(value) + math.pi) % (2.0 * math.pi) - math.pi


@dataclass(frozen=True)
class Footprint:
    kind: str
    x: float
    y: float
    yaw: float
    hx: float
    hy: float
    radius: float
    min_z: float
    max_z: float
    model: str
    collision: str
    role: str

    def inflated_mask(self, xs: np.ndarray, ys: np.ndarray, clearance: float) -> np.ndarray:
        if self.kind == "box":
            dx = xs - self.x
            dy = ys - self.y
            c, s = math.cos(self.yaw), math.sin(self.yaw)
            lx = c * dx + s * dy
            ly = -s * dx + c * dy
            qx = np.abs(lx) - self.hx
            qy = np.abs(ly) - self.hy
            outside = np.hypot(np.maximum(qx, 0.0), np.maximum(qy, 0.0))
            inside = np.minimum(np.maximum(qx, qy), 0.0)
            return outside + inside <= clearance
        if self.kind in ("cylinder", "cone"):
            return np.hypot(xs - self.x, ys - self.y) <= self.radius + clearance
        return np.zeros_like(xs, dtype=bool)


@dataclass
class GridMap:
    min_x: float
    max_x: float
    min_y: float
    max_y: float
    resolution: float
    clearance_m: float
    blocked: np.ndarray
    free: np.ndarray
    reachable: np.ndarray
    xs: np.ndarray
    ys: np.ndarray

    @cached_property
    def obstacle_distance(self) -> np.ndarray:
        """Extra clearance beyond the inflated robot footprint, in metres."""
        import cv2
        padded = np.pad(self.free.astype(np.uint8), 1)
        distance = cv2.distanceTransform(padded, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)[1:-1, 1:-1]
        return np.maximum(0.0, distance * self.resolution - self.resolution / 2)

    @cached_property
    def traversal_cost(self) -> np.ndarray:
        decay = np.exp(-self.obstacle_distance / CLEARANCE_DECAY_M)
        return 1.0 + CLEARANCE_WEIGHT * np.maximum(0., decay - math.exp(-1.2 / CLEARANCE_DECAY_M))

    def clearance_at(self, point) -> float:
        ix, iy = self.grid_index(*point[:2])
        return float(self.obstacle_distance[iy, ix]) if self.inside(ix, iy) else 0.0

    @property
    def width(self) -> int:
        return int(self.free.shape[1])

    @property
    def height(self) -> int:
        return int(self.free.shape[0])

    @classmethod
    def create(cls, min_x: float, max_x: float, min_y: float, max_y: float,
               resolution: float, clearance_m: float,
               footprints: Iterable[Footprint]) -> "GridMap":
        width = int(round((max_x - min_x) / resolution)) + 1
        height = int(round((max_y - min_y) / resolution)) + 1
        xs1 = min_x + np.arange(width, dtype=np.float64) * resolution
        ys1 = min_y + np.arange(height, dtype=np.float64) * resolution
        xs, ys = np.meshgrid(xs1, ys1)
        blocked = np.zeros((height, width), dtype=bool)
        for fp in footprints:
            blocked |= fp.inflated_mask(xs, ys, clearance_m)
        free = ~blocked
        reachable = reachable_from(free, xs1, ys1, 0.0, 0.0)
        return cls(min_x, max_x, min_y, max_y, resolution, clearance_m,
                   blocked, free, reachable, xs1, ys1)

    def grid_index(self, x: float, y: float) -> tuple[int, int]:
        return (
            int(round((x - self.min_x) / self.resolution)),
            int(round((y - self.min_y) / self.resolution)),
        )

    def world(self, ix: int, iy: int) -> tuple[float, float]:
        return (
            float(self.min_x + ix * self.resolution),
            float(self.min_y + iy * self.resolution),
        )

    def inside(self, ix: int, iy: int) -> bool:
        return 0 <= ix < self.width and 0 <= iy < self.height

    def nearest_free(self, x: float, y: float, max_radius_m: float = 5.0,
                     *, require_reachable: bool = True) -> tuple[float, float] | None:
        mask = self.reachable if require_reachable else self.free
        candidates = np.argwhere(mask)
        if not candidates.size:
            return None
        wx = self.min_x + candidates[:, 1] * self.resolution
        wy = self.min_y + candidates[:, 0] * self.resolution
        dist = np.hypot(wx - x, wy - y)
        idx = int(np.argmin(dist))
        if float(dist[idx]) > max_radius_m:
            return None
        return float(wx[idx]), float(wy[idx])

    def astar(self, start: tuple[float, float], goal: tuple[float, float],
              extra_blocked: set[tuple[int, int]] | None = None) -> list[tuple[float, float]] | None:
        sx, sy = self.grid_index(*start)
        gx, gy = self.grid_index(*goal)
        if not self.inside(sx, sy) or not self.inside(gx, gy):
            return None
        extra = extra_blocked or set()
        if not self.free[sy, sx] or not self.reachable[sy, sx]:
            return None
        if not self.free[gy, gx]:
            nearest_goal = self.nearest_free(*goal, max_radius_m=2.0)
            if nearest_goal is None:
                return None
            gx, gy = self.grid_index(*nearest_goal)
        if (gx, gy) in extra or (sx, sy) in extra:
            return None

        frontier: list[tuple[float, int, int]] = [(0.0, sx, sy)]
        came: dict[tuple[int, int], tuple[int, int] | None] = {(sx, sy): None}
        cost = {(sx, sy): 0.0}
        closed = set()
        terrain = self.traversal_cost
        moves = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                 (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)),
                 (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2)))
        while frontier:
            _, ix, iy = heapq.heappop(frontier)
            if (ix, iy) in closed:
                continue
            closed.add((ix, iy))
            if (ix, iy) == (gx, gy):
                break
            base = cost[(ix, iy)]
            for dx, dy, step in moves:
                nx, ny = ix + dx, iy + dy
                if not self.inside(nx, ny) or not self.free[ny, nx] or (nx, ny) in extra:
                    continue
                if dx and dy and (not self.free[iy, nx] or not self.free[ny, ix]
                                  or (nx, iy) in extra or (ix, ny) in extra):
                    continue
                new_cost = base + step * float(terrain[iy, ix] + terrain[ny, nx]) / 2
                key = (nx, ny)
                if new_cost >= cost.get(key, math.inf):
                    continue
                cost[key] = new_cost
                came[key] = (ix, iy)
                heapq.heappush(frontier, (new_cost + math.hypot(gx - nx, gy - ny), nx, ny))
        if (gx, gy) not in came:
            return None
        pixels = []
        cur: tuple[int, int] | None = (gx, gy)
        while cur is not None:
            pixels.append(cur)
            cur = came[cur]
        pixels.reverse()
        return [self.world(ix, iy) for ix, iy in pixels]

    def line_is_free(self, a: tuple[float, float], b: tuple[float, float],
                     *, extra_blocked: set[tuple[int, int]] | None = None) -> bool:
        extra = extra_blocked or set()
        steps = max(1, int(math.ceil(math.dist(a, b) / (self.resolution * 0.4))))
        for i in range(steps + 1):
            t = i / steps
            ix, iy = self.grid_index(
                a[0] + (b[0] - a[0]) * t,
                a[1] + (b[1] - a[1]) * t,
            )
            if not self.inside(ix, iy) or not self.free[iy, ix] or (ix, iy) in extra:
                return False
        return True

    def line_cost(self, a, b, extra_blocked=None) -> float:
        extra = extra_blocked or set()
        distance = math.dist(a, b)
        steps = max(1, int(math.ceil(distance / (self.resolution * 0.4))))
        values = []
        for i in range(steps + 1):
            t = i / steps
            ix, iy = self.grid_index(a[0] + (b[0]-a[0])*t, a[1] + (b[1]-a[1])*t)
            if not self.inside(ix, iy) or not self.free[iy, ix] or (ix, iy) in extra:
                return math.inf
            values.append(float(self.traversal_cost[iy, ix]))
        return distance / steps * (sum(values) - (values[0] + values[-1]) / 2)

    def simplify_path(self, path: list[tuple[float, float]],
                      extra_blocked=None) -> list[tuple[float, float]]:
        if len(path) <= 2:
            return path
        prefix = [0.0]
        for a, b in zip(path, path[1:]):
            prefix.append(prefix[-1] + self.line_cost(a, b, extra_blocked))
        out = [path[0]]
        anchor = 0
        while anchor < len(path) - 1:
            best = anchor + 1
            for j in range(anchor + 2, len(path)):
                if math.dist(path[anchor], path[j]) > 1.0:
                    break
                # A visible shortcut must preserve clearance cost, not only avoid collision.
                shortcut = self.line_cost(path[anchor], path[j], extra_blocked)
                if shortcut <= (prefix[j] - prefix[anchor]) * 1.005:
                    best = j
            out.append(path[best])
            anchor = best
        return out

    def path_length(self, path: list[tuple[float, float]]) -> float:
        return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


def reachable_from(free: np.ndarray, xs: np.ndarray, ys: np.ndarray,
                   x: float, y: float) -> np.ndarray:
    ix = int(round((x - xs[0]) / (xs[1] - xs[0]))) if len(xs) > 1 else 0
    iy = int(round((y - ys[0]) / (ys[1] - ys[0]))) if len(ys) > 1 else 0
    h, w = free.shape
    if not (0 <= ix < w and 0 <= iy < h and free[iy, ix]):
        candidates = np.argwhere(free)
        if not candidates.size:
            return np.zeros_like(free)
        wx = xs[candidates[:, 1]]
        wy = ys[candidates[:, 0]]
        idx = int(np.argmin((wx - x) ** 2 + (wy - y) ** 2))
        iy, ix = map(int, candidates[idx])
    out = np.zeros_like(free, dtype=bool)
    stack = [(ix, iy)]
    out[iy, ix] = True
    while stack:
        cx, cy = stack.pop()
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nx, ny = cx + dx, cy + dy
            if 0 <= nx < w and 0 <= ny < h and free[ny, nx] and not out[ny, nx]:
                out[ny, nx] = True
                stack.append((nx, ny))
    return out
