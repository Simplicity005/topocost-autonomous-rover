"""
Incremental D* Lite Path Planner (Koenig & Likhachev, 2002) adapted for
asymmetric TopoCost mechanical-energy edge weights and real-time unmapped
obstacle avoidance.

Backward search from goal -> rover maintains g(s) and rhs(s) across steps;
when the onboard DepthCamera detects unmapped obstacles, only affected cells
are repaired instead of recomputing the entire 100x100 grid from scratch.
"""

import heapq
import math
import time
import numpy as np
from scipy.ndimage import binary_dilation, uniform_filter1d

from src.config import (
    GRID_SIZE,
    RESOLUTION_M,
    ROVER_MASS_KG,
    GRAVITY,
    FRICTION_COEFF,
    MAX_SLOPE_RAD,
    world_to_grid,
    grid_to_world,
)
from src.costmap import compute_slope_grid, calculate_step_energy

# 8-connected neighbors: (d_row, d_col, distance_multiplier)
NEIGHBORS = [
    (-1,  0, 1.0), (1,  0, 1.0), (0, -1, 1.0), (0,  1, 1.0),
    (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142),
]

BORDER_MARGIN_CELLS = 5
INF = float("inf")


def inflate_obstacles(obstacle_mask: np.ndarray, radius_cells: int = 4) -> np.ndarray:
    """Inflates binary obstacle cells by rover clearance radius (default 4 cells = 0.40m)."""
    if not np.any(obstacle_mask):
        return obstacle_mask.astype(bool)
    yy, xx = np.ogrid[-radius_cells : radius_cells + 1, -radius_cells : radius_cells + 1]
    struct = (xx * xx + yy * yy) <= (radius_cells * radius_cells)
    return binary_dilation(obstacle_mask.astype(bool), structure=struct)


def smooth_waypoints(waypoints: list[tuple[float, float]], window: int = 3) -> list[tuple[float, float]]:
    if len(waypoints) <= window:
        return waypoints
    pts = np.array(waypoints)
    smoothed = uniform_filter1d(pts, size=window, axis=0, mode="nearest")
    smoothed[0] = pts[0]
    smoothed[-1] = pts[-1]
    return [(float(x), float(y)) for x, y in smoothed]


class TopoCostDStarLite:
    """
    Incremental D* Lite planner supporting both 'topocost' (Joules) and
    'baseline' (Euclidean distance) edge costs with live obstacle updates.
    """

    def __init__(
        self,
        start_world: tuple[float, float],
        goal_world: tuple[float, float],
        elevation_map: np.ndarray,
        mode: str = "topocost",
        obstacle_mask: np.ndarray | None = None,
    ):
        self.mode = mode
        self.elevation_map = elevation_map.astype(np.float32).copy()
        self.slope_grid = compute_slope_grid(self.elevation_map)
        self.obstacle_mask = (
            obstacle_mask.astype(bool).copy()
            if obstacle_mask is not None
            else np.zeros((GRID_SIZE, GRID_SIZE), dtype=bool)
        )

        self.s_start = world_to_grid(*start_world)
        self.s_goal = world_to_grid(*goal_world)
        self.s_last = self.s_start
        self.k_m = 0.0

        # Strictly admissible & consistent heuristic factor (accounts for cos(MAX_SLOPE_RAD) on downhills)
        self._h_scale = (
            1.0
            if mode == "baseline"
            else FRICTION_COEFF * ROVER_MASS_KG * GRAVITY * math.cos(MAX_SLOPE_RAD)
        )

        self.g = np.full((GRID_SIZE, GRID_SIZE), INF, dtype=np.float64)
        self.rhs = np.full((GRID_SIZE, GRID_SIZE), INF, dtype=np.float64)
        self.rhs[self.s_goal] = 0.0

        # Lazy-deletion priority queue: entries are (k1, k2, counter, (r, c))
        self._heap: list[tuple[float, float, int, tuple[int, int]]] = []
        self._in_open: dict[tuple[int, int], tuple[float, float]] = {}
        self._counter = 0

        self.last_replan_ms = 0.0
        self.last_expanded = 0

        self._push(self.s_goal, self._calculate_key(self.s_goal))
        self.compute_shortest_path()

    def _h(self, a: tuple[int, int], b: tuple[int, int]) -> float:
        return math.hypot(a[0] - b[0], a[1] - b[1]) * RESOLUTION_M * self._h_scale

    def _calculate_key(self, u: tuple[int, int]) -> tuple[float, float]:
        min_val = min(self.g[u], self.rhs[u])
        return (min_val + self._h(self.s_start, u) + self.k_m, min_val)

    def _push(self, u: tuple[int, int], key: tuple[float, float]):
        self._counter += 1
        self._in_open[u] = key
        heapq.heappush(self._heap, (key[0], key[1], self._counter, u))

    def _remove(self, u: tuple[int, int]):
        self._in_open.pop(u, None)

    def _top_key(self) -> tuple[float, float]:
        while self._heap:
            k1, k2, _, u = self._heap[0]
            cur = self._in_open.get(u)
            if cur is not None and cur[0] == k1 and cur[1] == k2:
                return (k1, k2)
            heapq.heappop(self._heap)
        return (INF, INF)

    def _pop(self) -> tuple[tuple[int, int], tuple[float, float]]:
        while self._heap:
            k1, k2, _, u = heapq.heappop(self._heap)
            cur = self._in_open.get(u)
            if cur is not None and cur[0] == k1 and cur[1] == k2:
                del self._in_open[u]
                return u, (k1, k2)
        raise RuntimeError("Priority queue unexpectedly empty")

    def _is_blocked(self, r: int, c: int) -> bool:
        if self.obstacle_mask[r, c]:
            return True
        return False

    def _edge_allowed(self, r: int, c: int, nr: int, nc: int) -> bool:
        if not (0 <= nr < GRID_SIZE and 0 <= nc < GRID_SIZE):
            return False
        if self._is_blocked(nr, nc) or self._is_blocked(r, c):
            return False
        in_safe_interior = (
            BORDER_MARGIN_CELLS <= nr < GRID_SIZE - BORDER_MARGIN_CELLS
            and BORDER_MARGIN_CELLS <= nc < GRID_SIZE - BORDER_MARGIN_CELLS
        )
        if not in_safe_interior and (nr, nc) != self.s_goal:
            curr_dist_edge = min(r, c, GRID_SIZE - 1 - r, GRID_SIZE - 1 - c)
            next_dist_edge = min(nr, nc, GRID_SIZE - 1 - nr, GRID_SIZE - 1 - nc)
            if next_dist_edge <= curr_dist_edge:
                return False
        return True

    def _edge_cost(self, u: tuple[int, int], v: tuple[int, int], dist_mult: float) -> float:
        """Directed cost c(u -> v) moving from u to adjacent cell v."""
        ur, uc = u
        vr, vc = v
        if not self._edge_allowed(ur, uc, vr, vc):
            return INF
        return calculate_step_energy(
            float(self.elevation_map[ur, uc]),
            float(self.elevation_map[vr, vc]),
            float(self.slope_grid[vr, vc]),
            dist_mult * RESOLUTION_M,
            mode=self.mode,
        )

    def _update_vertex(self, u: tuple[int, int]):
        if u != self.s_goal:
            ur, uc = u
            if self._is_blocked(ur, uc):
                self.rhs[u] = INF
            else:
                best = INF
                for dr, dc, dist_mult in NEIGHBORS:
                    nr, nc = ur + dr, uc + dc
                    if 0 <= nr < GRID_SIZE and 0 <= nc < GRID_SIZE:
                        g_succ = self.g[nr, nc]
                        if g_succ < INF:
                            c = self._edge_cost(u, (nr, nc), dist_mult)
                            if c < INF:
                                val = c + g_succ
                                if val < best:
                                    best = val
                self.rhs[u] = best

        self._remove(u)
        if self.g[u] != self.rhs[u]:
            self._push(u, self._calculate_key(u))

    def compute_shortest_path(self):
        t0 = time.perf_counter()
        expanded = 0

        while True:
            k_old = self._top_key()
            k_start = self._calculate_key(self.s_start)
            if not (k_old < k_start or self.rhs[self.s_start] != self.g[self.s_start]):
                break

            u, _ = self._pop()
            expanded += 1
            k_new = self._calculate_key(u)

            if k_old < k_new:
                self._push(u, k_new)
            elif self.g[u] > self.rhs[u]:
                self.g[u] = self.rhs[u]
                ur, uc = u
                for dr, dc, _ in NEIGHBORS:
                    pr, pc = ur + dr, uc + dc
                    if 0 <= pr < GRID_SIZE and 0 <= pc < GRID_SIZE:
                        self._update_vertex((pr, pc))
            else:
                self.g[u] = INF
                self._update_vertex(u)
                ur, uc = u
                for dr, dc, _ in NEIGHBORS:
                    pr, pc = ur + dr, uc + dc
                    if 0 <= pr < GRID_SIZE and 0 <= pc < GRID_SIZE:
                        self._update_vertex((pr, pc))

        self.last_replan_ms = (time.perf_counter() - t0) * 1000.0
        self.last_expanded = expanded

    def move_start(self, new_start_world: tuple[float, float]):
        """Advances s_start as the rover drives forward (updates k_m without discarding the search tree)."""
        new_start = world_to_grid(*new_start_world)
        if new_start != self.s_start:
            self.k_m += self._h(self.s_last, new_start)
            self.s_last = new_start
            self.s_start = new_start

    def update_obstacles(self, new_obstacle_mask: np.ndarray, rover_world: tuple[float, float]) -> int:
        """
        Incrementally repairs only cells affected by newly blocked/cleared obstacle cells.
        Returns number of changed obstacle cells.
        """
        self.move_start(rover_world)
        new_mask = new_obstacle_mask.astype(bool)

        # Never mark the rover's own current cell or goal cell as blocked
        sr, sc = self.s_start
        gr, gc = self.s_goal
        new_mask[sr, sc] = False
        new_mask[gr, gc] = False

        changed = np.argwhere(new_mask != self.obstacle_mask)
        if len(changed) == 0:
            return 0

        self.obstacle_mask = new_mask.copy()

        # Collect changed cells and their immediate 8-neighbors whose outgoing edges changed
        to_update: set[tuple[int, int]] = set()
        for r, c in changed:
            r_i, c_i = int(r), int(c)
            to_update.add((r_i, c_i))
            for dr, dc, _ in NEIGHBORS:
                nr, nc = r_i + dr, c_i + dc
                if 0 <= nr < GRID_SIZE and 0 <= nc < GRID_SIZE:
                    to_update.add((nr, nc))

        for cell in to_update:
            self._update_vertex(cell)

        self.compute_shortest_path()
        return len(changed)

    def update_elevation(self, new_elevation_map: np.ndarray, rover_world: tuple[float, float], delta_thresh: float = 0.03) -> int:
        """
        Incrementally repairs cells whose elevation/slope changed significantly (for local camera-only mode).
        """
        self.move_start(rover_world)
        new_elev = new_elevation_map.astype(np.float32)
        new_slope = compute_slope_grid(new_elev)

        changed_mask = (np.abs(new_elev - self.elevation_map) > delta_thresh) | (
            np.abs(new_slope - self.slope_grid) > 0.03
        )
        changed = np.argwhere(changed_mask)
        if len(changed) == 0:
            return 0

        self.elevation_map = new_elev.copy()
        self.slope_grid = new_slope

        to_update: set[tuple[int, int]] = set()
        for r, c in changed:
            r_i, c_i = int(r), int(c)
            to_update.add((r_i, c_i))
            for dr, dc, _ in NEIGHBORS:
                nr, nc = r_i + dr, c_i + dc
                if 0 <= nr < GRID_SIZE and 0 <= nc < GRID_SIZE:
                    to_update.add((nr, nc))

        for cell in to_update:
            self._update_vertex(cell)

        self.compute_shortest_path()
        return len(changed)

    def get_path(self, rover_world: tuple[float, float] | None = None) -> tuple[list[tuple[float, float]], float]:
        """Extracts smoothed world-coordinate waypoints from rover position to goal."""
        if rover_world is not None:
            self.move_start(rover_world)
            if self.g[self.s_start] == INF or self.g[self.s_start] != self.rhs[self.s_start]:
                self.compute_shortest_path()

        if self.g[self.s_start] >= INF:
            return [], INF

        curr = self.s_start
        grid_path = [curr]
        visited = {curr}
        max_len = GRID_SIZE * 4

        while curr != self.s_goal and len(grid_path) < max_len:
            cr, cc = curr
            best_next = None
            best_val = INF
            for dr, dc, dist_mult in NEIGHBORS:
                nr, nc = cr + dr, cc + dc
                if 0 <= nr < GRID_SIZE and 0 <= nc < GRID_SIZE and (nr, nc) not in visited:
                    g_n = self.g[nr, nc]
                    if g_n < INF:
                        c = self._edge_cost(curr, (nr, nc), dist_mult)
                        if c < INF and (c + g_n) < best_val:
                            best_val = c + g_n
                            best_next = (nr, nc)
            if best_next is None:
                break
            curr = best_next
            visited.add(curr)
            grid_path.append(curr)

        if curr != self.s_goal:
            return [], INF

        world_waypoints = [grid_to_world(r, c) for r, c in grid_path]
        return smooth_waypoints(world_waypoints), float(self.g[self.s_start])
