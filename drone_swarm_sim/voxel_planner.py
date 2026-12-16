"""Deterministic 3D voxel A* over an :class:`UrbanScene`.

Coordinates are integer voxel indices ``(x, y, z)``. Each voxel represents a
cube of ``voxel_size_m`` metres, with its center at ``(i + 0.5) * size``.
This planner is an algorithmic prototype. It does not model vehicle dynamics.
"""
from __future__ import annotations

from collections import OrderedDict
from heapq import heappop, heappush
from itertools import count
import math
from typing import Iterable

from .urban import UrbanScene

Voxel = tuple[int, int, int]


class Voxel3DPlanner:
    """A* planner with conservative building occupancy and transient obstacles."""

    def __init__(self, scene: UrbanScene, *, voxel_size_m: float = 1.0,
                 max_altitude_m: float = 20.0, clearance_m: float = 0.0):
        for value, label in ((voxel_size_m, "voxel_size_m"),
                             (max_altitude_m, "max_altitude_m"),
                             (clearance_m, "clearance_m")):
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f"{label} must be a finite number")
        if voxel_size_m <= 0 or max_altitude_m <= 0 or clearance_m < 0:
            raise ValueError("voxel size and altitude must be positive, clearance nonnegative")
        # Static scene geometry is immutable for the lifetime of this planner.
        self._occupancy_cache = OrderedDict()
        self._occupancy_cache_limit = 50000
        self.scene = scene
        self.voxel_size_m = float(voxel_size_m)
        self.max_altitude_m = float(max_altitude_m)
        self.clearance_m = float(clearance_m)
        self.nx = math.ceil(scene.width / self.voxel_size_m)
        self.ny = math.ceil(scene.height / self.voxel_size_m)
        self.nz = math.ceil(self.max_altitude_m / self.voxel_size_m)

    def in_bounds(self, voxel: Voxel) -> bool:
        if not isinstance(voxel, tuple) or len(voxel) != 3:
            return False
        x, y, z = voxel
        if any(type(v) is not int for v in voxel):
            return False
        s = self.voxel_size_m
        return (0 <= x < self.nx and 0 <= y < self.ny and 0 <= z < self.nz
                and (x + 0.5) * s <= self.scene.width
                and (y + 0.5) * s <= self.scene.height
                and (z + 0.5) * s <= self.max_altitude_m)

    def is_occupied(self, voxel: Voxel, blocked: Iterable[Voxel] = ()) -> bool:
        """Return whether a voxel is out of bounds, dynamically blocked, or in a building."""
        if not self.in_bounds(voxel):
            return True
        if voxel in blocked:
            return True
        if voxel in self._occupancy_cache:
            self._occupancy_cache.move_to_end(voxel)
            return self._occupancy_cache[voxel]
        occupied = self._static_occupied(voxel)
        self._occupancy_cache[voxel] = occupied
        if len(self._occupancy_cache) > self._occupancy_cache_limit:
            self._occupancy_cache.popitem(last=False)
        return occupied

    def _static_occupied(self, voxel: Voxel) -> bool:
        s, c = self.voxel_size_m, self.clearance_m
        x0, y0, z0 = tuple((voxel[i] + 0.5) * s for i in range(3))
        # Treat cells as cubes and expand buildings by clearance. Touching counts
        # as occupied so the returned centerline has conservative box clearance.
        for building in self.scene.buildings:
            if z0 - s / 2 <= building["height"] + c:
                if (x0 + s / 2 + c >= building["x"]
                        and x0 - s / 2 - c <= building["x"] + building["width"]
                        and y0 + s / 2 + c >= building["y"]
                        and y0 - s / 2 - c <= building["y"] + building["depth"]):
                    return True
        return False

    @staticmethod
    def _heuristic(a: Voxel, b: Voxel) -> int:
        return abs(a[0] - b[0]) + abs(a[1] - b[1]) + abs(a[2] - b[2])

    def _neighbors(self, cell: Voxel):
        x, y, z = cell
        # Stable ordering makes equal-cost solutions reproducible.
        for nxt in ((x - 1, y, z), (x, y - 1, z), (x, y, z - 1),
                    (x, y, z + 1), (x, y + 1, z), (x + 1, y, z)):
            yield nxt

    @staticmethod
    def _blocked_cells(blocked: Iterable[Voxel]) -> frozenset[Voxel]:
        try:
            cells = set()
            for cell in blocked:
                if (not isinstance(cell, tuple) or len(cell) != 3
                        or any(type(v) is not int for v in cell)):
                    raise ValueError("blocked cells must be 3-integer tuples")
                cells.add(cell)
            return frozenset(cells)
        except TypeError as exc:
            raise ValueError("blocked must be an iterable of 3-integer tuples") from exc

    def plan(self, start: Voxel, goal: Voxel, *, blocked: Iterable[Voxel] = (),
             max_expansions: int = 50000, stats: dict | None = None) -> list[Voxel] | None:
        """Return a shortest 6-connected voxel route, including both endpoints.

        ``blocked`` represents transient obstacles for this planning call. Pass a
        newly observed set on each replan to model obstacle appearance/removal.
        Returns ``None`` if either endpoint is blocked, no route exists, or the
        expansion budget is exhausted. The per-call budget cannot exceed 50,000.
        Optional ``stats`` receives expansions, generated entries, and
        budget_exhausted. Expansions include the goal when it is popped.
        """
        if type(max_expansions) is not int or not 1 <= max_expansions <= 50000:
            raise ValueError("max_expansions must be an integer between 1 and 50000")
        if stats is not None and not isinstance(stats, dict):
            raise ValueError("stats must be a dictionary or None")
        counters = stats if stats is not None else {}
        counters.update(expansions=0, generated=0, budget_exhausted=False)
        if (not isinstance(start, tuple) or len(start) != 3
                or not isinstance(goal, tuple) or len(goal) != 3):
            raise ValueError("start and goal must be 3-integer tuples")
        if any(type(v) is not int for v in (*start, *goal)):
            raise ValueError("voxel coordinates must be integers")
        blocked_cells = self._blocked_cells(blocked)
        if self.is_occupied(start, blocked_cells) or self.is_occupied(goal, blocked_cells):
            return None
        if start == goal:
            return [start]
        serial = count()
        frontier = [(self._heuristic(start, goal), 0, next(serial), start)]
        costs = {start: 0}
        parent: dict[Voxel, Voxel] = {}
        while frontier:
            _, negative_cost, _, current = heappop(frontier)
            cost = -negative_cost
            if cost != costs.get(current):
                continue
            if counters["expansions"] >= max_expansions:
                counters["budget_exhausted"] = True
                return None
            counters["expansions"] += 1
            if current == goal:
                route = [goal]
                while route[-1] != start:
                    route.append(parent[route[-1]])
                route.reverse()
                return route
            for nxt in self._neighbors(current):
                if self.is_occupied(nxt, blocked_cells):
                    continue
                new_cost = cost + 1
                if new_cost < costs.get(nxt, math.inf):
                    costs[nxt] = new_cost
                    parent[nxt] = current
                    counters["generated"] += 1
                    heappush(frontier, (new_cost + self._heuristic(nxt, goal), -new_cost,
                                        next(serial), nxt))
        return None

    def to_world(self, voxel: Voxel) -> tuple[float, float, float]:
        """Convert an index to world ``(x, y, altitude)`` voxel-center metres."""
        if not self.in_bounds(voxel):
            raise ValueError("voxel outside planner bounds")
        s = self.voxel_size_m
        return ((voxel[0] + 0.5) * s, (voxel[1] + 0.5) * s, (voxel[2] + 0.5) * s)

    def route_to_world(self, route: Iterable[Voxel]) -> list[tuple[float, float, float]]:
        return [self.to_world(voxel) for voxel in route]

    def smooth_route(self, route: Iterable[Voxel], *, radius_m: float | None = None,
                     sample_spacing_m: float | None = None,
                     blocked: Iterable[Voxel] = ()) -> list[tuple[float, float, float]] | None:
        """Return a sampled geometric preview of a single voxel path.

        Waits are removed because this preview carries no timing information.
        It provides no fleet collision guarantee or swept-volume certification.
        Session motion validation is the continuous safety authority.
        Sample spacing is floored at 0.001 voxel widths to bound sample density.
        """
        radius = self.voxel_size_m * 0.2 if radius_m is None else radius_m
        spacing = self.voxel_size_m * 0.15 if sample_spacing_m is None else sample_spacing_m
        for value in (radius, spacing):
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not math.isfinite(value) or value <= 0):
                raise ValueError("smoothing radius and sample spacing must be positive finite numbers")
        r = min(float(radius), self.voxel_size_m * 0.45)
        # A lower bound prevents arbitrarily tiny spacing from exhausting memory.
        spacing = max(float(spacing), self.voxel_size_m * 0.001)
        blocked_cells = self._blocked_cells(blocked)
        cells = list(route)
        for cell in cells:
            if not self.in_bounds(cell):
                raise ValueError("route cells must be in-bounds 3-integer tuples")
        if any(self._heuristic(a, b) > 1 for a, b in zip(cells, cells[1:])):
            raise ValueError("route segments must be adjacent or waits")
        if any(self.is_occupied(cell, blocked_cells) for cell in cells):
            return None
        cells = [cell for i, cell in enumerate(cells) if i == 0 or cell != cells[i - 1]]
        points = [self.to_world(cell) for cell in cells]
        if len(points) < 3:
            return points
        result = [points[0]]
        for i in range(1, len(points) - 1):
            before, corner, after = points[i - 1], points[i], points[i + 1]
            vin = tuple(before[k] - corner[k] for k in range(3))
            vout = tuple(after[k] - corner[k] for k in range(3))
            lin = math.sqrt(sum(v * v for v in vin))
            lout = math.sqrt(sum(v * v for v in vout))
            # Collinear points do not need rounding.
            cross = (vin[1] * vout[2] - vin[2] * vout[1],
                     vin[2] * vout[0] - vin[0] * vout[2],
                     vin[0] * vout[1] - vin[1] * vout[0])
            if any(cross):
                trim = min(r, lin * 0.45, lout * 0.45)
                entry = tuple(corner[k] + vin[k] / lin * trim for k in range(3))
                exit = tuple(corner[k] + vout[k] / lout * trim for k in range(3))
                result.append(entry)
                n = max(2, math.ceil((2 * trim) / spacing))
                for j in range(1, n):
                    t = j / n
                    q = tuple((1 - t) ** 2 * entry[k] + 2 * (1 - t) * t * corner[k]
                              + t * t * exit[k] for k in range(3))
                    result.append(q)
                result.append(exit)
            else:
                result.append(corner)
        result.append(points[-1])
        # Sample every output segment, mapping coordinates back to voxel cells.
        # Sub-cell sampling avoids certifying a corner-crossing based on endpoints only.
        def occupied_point(p):
            cell = tuple(int(math.floor(v / self.voxel_size_m)) for v in p)
            return self.is_occupied(cell, blocked_cells)
        checked = [result[0]]
        for a, b in zip(result, result[1:]):
            length = math.sqrt(sum((b[k] - a[k]) ** 2 for k in range(3)))
            n = max(1, math.ceil(length / spacing))
            for j in range(1, n + 1):
                t = j / n
                p = tuple(a[k] + (b[k] - a[k]) * t for k in range(3))
                if occupied_point(p):
                    return None
                checked.append(p)
        if occupied_point(checked[0]):
            return None
        return checked
