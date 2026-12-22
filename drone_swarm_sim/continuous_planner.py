"""Deterministic continuous-space path planning and sequential fleet scheduling.

The planner works in continuous world metres.  Its collision query layer is
:class:`drone_swarm_sim.collision.ContinuousSceneMap`; no voxel grid or
voxel-sized sampling is required for routing.  Buildings are the same
conservative axis-aligned bounding boxes used elsewhere in the project, not
the original meshes or footprint polygons, so free space is over-estimated as
occupied near building edges.

The static roadmap is a probabilistic/visibility graph:

* free-space nodes come from a deterministic scrambled Halton sequence
  (bases 2, 3 and 5, with a Cranley-Patterson rotation derived from ``seed``);
* scene pads are added as candidate nodes when they are free;
* each node is connected to its nearest visible neighbours (Euclidean order,
  node index tie-break) using a uniform spatial hash and exact segment/AABB
  tests, so the roadmap does not enumerate all node pairs as candidate edges.

``plan`` adds temporary start/goal connections, runs A* with Euclidean edge
costs and an expansion budget, and applies deterministic line-of-sight
shortcutting.  ``plan_fleet`` is a simple sequential timing planner: it plans
each request's spatial path once, then searches start delays (and, if needed,
slower speeds) that keep a time-indexed route separated from earlier successful
routes and stationary failed starts.  It is not a globally optimal continuous
multi-agent path planner and it does not spatially detour around other agents.

Dynamic obstacles are world-coordinate AABBs held by the continuous scene map.
``set_dynamic_obstacles`` replaces the active set and deterministically rebuilds
the roadmap (sampled nodes, pad nodes and visibility edges) from the original
scene/sample seed, so removing an obstacle restores the same nodes and edges
that existed before it was added.  Planning is only aware of the *currently*
active set: there is no time-indexed dynamic roadmap or look-ahead to future
obstacle activation in this module.  The session engine replans every tick
against the active set.
"""
from __future__ import annotations

import heapq
import math
import random
from itertools import count
from typing import Sequence

from .collision import ContinuousSceneMap
from .motion import minimum_segment_separation


_TOLERANCE_M = 1e-9
_MIN_NODE_SEPARATION_M = 1e-6
_HALTON_BASES = (2, 3, 5)
# Delays are always tried first at full speed; slower scales are only used
# when no full-speed delay fits safely within the horizon.
_SPEED_SCALES = (1.0, 0.5, 0.25)


def _finite_number(value, label: str) -> float:
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(float(value))):
        raise ValueError(f"{label} must be a finite number")
    return float(value)


def _point3(value, label: str) -> tuple[float, float, float]:
    if isinstance(value, (str, bytes)):
        raise ValueError(f"{label} must be a three-dimensional coordinate sequence")
    try:
        coordinates = list(value)
    except TypeError:
        raise ValueError(
            f"{label} must be a three-dimensional coordinate sequence") from None
    if len(coordinates) != 3:
        raise ValueError(f"{label} must contain exactly three coordinates")
    if any(isinstance(v, bool) or not isinstance(v, (int, float))
           or not math.isfinite(float(v)) for v in coordinates):
        raise ValueError(f"{label} must contain finite three-dimensional coordinates")
    return (float(coordinates[0]), float(coordinates[1]), float(coordinates[2]))


def _distance(a: Sequence[float], b: Sequence[float]) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _radical_inverse(index: int, base: int) -> float:
    result = 0.0
    factor = 1.0 / base
    while index > 0:
        index, digit = divmod(index, base)
        result += digit * factor
        factor /= base
    return result


class ContinuousPathPlanner:
    """Deterministic continuous-space path planner over an urban scene."""

    def __init__(self, scene, *, max_altitude_m, clearance_m: float = 0.0,
                 sample_count: int = 384, neighbor_count: int = 12, seed: int = 0,
                 max_expansions: int = 20000, obstacles=()):
        self._scene = scene
        self._map = ContinuousSceneMap(
            scene, max_altitude_m, clearance_m=clearance_m, obstacles=obstacles)
        if type(sample_count) is not int or sample_count < 0:
            raise ValueError("sample_count must be a nonnegative integer")
        if type(neighbor_count) is not int or neighbor_count < 1:
            raise ValueError("neighbor_count must be a positive integer")
        if type(seed) is not int:
            raise ValueError("seed must be an integer")
        if type(max_expansions) is not int or max_expansions < 0:
            raise ValueError("max_expansions must be a nonnegative integer")
        self._sample_count = sample_count
        self._neighbor_count = neighbor_count
        self._seed = seed
        self._max_expansions = max_expansions
        self._obstacle_revision = 0

        nodes, pad_node_count = self._collect_nodes(scene, sample_count, seed)
        self._nodes = tuple(nodes)
        self._pad_node_count = pad_node_count
        self._adjacency = self._build_adjacency(nodes, neighbor_count)

    # -- read-only roadmap views -------------------------------------------
    @property
    def scene_map(self) -> ContinuousSceneMap:
        return self._map

    @property
    def nodes(self) -> tuple[tuple[float, float, float], ...]:
        return self._nodes

    @property
    def node_count(self) -> int:
        return len(self._nodes)

    @property
    def edge_count(self) -> int:
        return sum(len(neighbors) for neighbors in self._adjacency) // 2

    @property
    def pad_node_count(self) -> int:
        return self._pad_node_count

    @property
    def dynamic_obstacles(self):
        """Active world-coordinate AABB obstacles (normalized records)."""
        return self._map.dynamic_obstacles

    @property
    def obstacle_revision(self) -> int:
        """Number of accepted active-obstacle set changes so far."""
        return self._obstacle_revision

    def set_dynamic_obstacles(self, obstacles=()):
        """Replace the active world AABBs and rebuild the roadmap when changed.

        ``obstacles`` uses the same ``{"id", "min", "max"}`` mappings accepted
        by :meth:`ContinuousSceneMap.set_dynamic_obstacles` and is validated
        atomically.  Returns ``True`` when the active set changed (the static
        roadmap was rebuilt and ``obstacle_revision`` incremented), ``False``
        for an equal set (no roadmap work).  Removing an obstacle reconstructs
        the original nodes/edges for the unchanged scene and sampling seed.
        """
        before = self._map.dynamic_obstacles
        self._map.set_dynamic_obstacles(obstacles)
        after = self._map.dynamic_obstacles
        if after == before:
            return False
        nodes, pad_node_count = self._collect_nodes(
            self._scene, self._sample_count, self._seed)
        self._nodes = tuple(nodes)
        self._pad_node_count = pad_node_count
        self._adjacency = self._build_adjacency(nodes, self._neighbor_count)
        self._obstacle_revision += 1
        return True

    # -- construction ------------------------------------------------------
    def _collect_nodes(self, scene, sample_count: int, seed: int):
        nodes: list[tuple[float, float, float]] = []
        pads = getattr(scene, "pads", ())
        for pad in pads:
            try:
                point = _point3((pad["x"], pad["y"], pad["altitude"]), "pad")
            except (KeyError, TypeError):
                raise ValueError(
                    "scene pads must provide x, y and altitude") from None
            if not self._map.is_point_free(point):
                continue
            if any(_distance(point, existing) < _MIN_NODE_SEPARATION_M
                   for existing in nodes):
                continue
            nodes.append(point)
        pad_node_count = len(nodes)

        if sample_count:
            # A fixed seed derives a Cranley-Patterson shift, so the sample set
            # is deterministic for a given (scene, seed) pair.
            rng = random.Random(seed)
            offsets = (rng.random(), rng.random(), rng.random())
            extents = (self._map.width, self._map.height,
                       self._map.max_altitude_m)
            for index in range(1, sample_count + 1):
                point = tuple(
                    ((_radical_inverse(index, base) + offsets[axis]) % 1.0)
                    * extents[axis]
                    for axis, base in enumerate(_HALTON_BASES))
                point = (float(point[0]), float(point[1]), float(point[2]))
                if not self._map.is_point_free(point):
                    continue
                if any(_distance(point, existing) < _MIN_NODE_SEPARATION_M
                       for existing in nodes):
                    continue
                nodes.append(point)
        return nodes, pad_node_count

    @staticmethod
    def _cell_index(point, cell_size: float, dims) -> tuple[int, int, int]:
        indices = []
        for axis in range(3):
            value = int(math.floor(point[axis] / cell_size))
            if value < 0:
                value = 0
            elif value >= dims[axis]:
                value = dims[axis] - 1
            indices.append(value)
        return (indices[0], indices[1], indices[2])

    def _build_adjacency(self, nodes, neighbor_count: int):
        n = len(nodes)
        adjacency = [set() for _ in range(n)]
        if n <= 1:
            return tuple(tuple() for _ in range(n))
        max_extent = max(self._map.width, self._map.height,
                         self._map.max_altitude_m)
        grid_dim = max(1, min(32, int(round(n ** (1.0 / 3.0)))))
        cell_size = max_extent / grid_dim
        dims = (max(1, math.ceil(self._map.width / cell_size)),
                max(1, math.ceil(self._map.height / cell_size)),
                max(1, math.ceil(self._map.max_altitude_m / cell_size)))
        grid: dict[tuple[int, int, int], list[int]] = {}
        for index, point in enumerate(nodes):
            key = self._cell_index(point, cell_size, dims)
            grid.setdefault(key, []).append(index)
        for i in range(n):
            for j in self._nearest_visible_nodes(
                    i, nodes, grid, cell_size, dims, neighbor_count):
                adjacency[i].add(j)
                adjacency[j].add(i)
        return tuple(tuple(sorted(neighbors)) for neighbors in adjacency)

    def _nearest_visible_nodes(self, node_index, nodes, grid, cell_size,
                               dims, limit: int) -> list[int]:
        origin = nodes[node_index]
        cell = self._cell_index(origin, cell_size, dims)
        max_ring = max(cell[0], dims[0] - 1 - cell[0],
                       cell[1], dims[1] - 1 - cell[1],
                       cell[2], dims[2] - 1 - cell[2])
        accepted: list[tuple[float, int]] = []
        ring = 0
        while ring <= max_ring:
            ring_nodes: list[int] = []
            for dx in range(-ring, ring + 1):
                for dy in range(-ring, ring + 1):
                    for dz in range(-ring, ring + 1):
                        if max(abs(dx), abs(dy), abs(dz)) != ring:
                            continue
                        key = (cell[0] + dx, cell[1] + dy, cell[2] + dz)
                        bucket = grid.get(key)
                        if bucket:
                            ring_nodes.extend(bucket)
            ring_nodes.sort(key=lambda j: (_distance(origin, nodes[j]), j))
            for j in ring_nodes:
                if j == node_index:
                    continue
                if self._map.is_segment_free(origin, nodes[j]):
                    accepted.append((_distance(origin, nodes[j]), j))
            if len(accepted) >= limit:
                accepted.sort(key=lambda item: (item[0], item[1]))
                kth_distance = accepted[limit - 1][0]
                # Any node in an unprocessed cell has Chebyshev ring >= ring+1
                # and therefore Euclidean distance >= ring * cell_size.
                if ring * cell_size > kth_distance + 1e-12:
                    break
            ring += 1
        accepted.sort(key=lambda item: (item[0], item[1]))
        return [j for _, j in accepted[:limit]]

    # -- single-agent planning --------------------------------------------
    def _shortcut(self, points):
        if len(points) <= 2:
            return list(points)
        result = [points[0]]
        index = 0
        while index < len(points) - 1:
            farthest = len(points) - 1
            while farthest > index + 1 and not self._map.is_segment_free(
                    points[index], points[farthest]):
                farthest -= 1
            result.append(points[farthest])
            index = farthest
        return result

    def plan(self, start, goal, *, max_expansions: int | None = None):
        """Plan a collision-free polyline from ``start`` to ``goal``.

        Both endpoints must be finite, free and inside the scene bounds;
        otherwise ``ValueError`` is raised.  Returns a list of world points
        (including the exact endpoints), or ``None`` when no roadmap route is
        found within the expansion budget.
        """
        start = _point3(start, "start")
        goal = _point3(goal, "goal")
        if max_expansions is None:
            budget = self._max_expansions
        else:
            if type(max_expansions) is not int or max_expansions < 0:
                raise ValueError(
                    "max_expansions must be a nonnegative integer")
            budget = max_expansions
        if not self._map.is_point_free(start):
            raise ValueError("start must be free and inside scene bounds")
        if not self._map.is_point_free(goal):
            raise ValueError("goal must be free and inside scene bounds")
        if self._map.is_segment_free(start, goal):
            return [start, goal]

        n = len(self._nodes)
        positions = list(self._nodes) + [start, goal]
        start_index, goal_index = n, n + 1
        adjacency = [list(neighbors) for neighbors in self._adjacency] + [[], []]
        connection_limit = max(self._neighbor_count * 4, 32)
        for endpoint_index, endpoint in ((start_index, start),
                                         (goal_index, goal)):
            candidates = sorted(
                range(n),
                key=lambda j: (_distance(endpoint, self._nodes[j]), j))
            connected = 0
            for j in candidates:
                if connected >= connection_limit:
                    break
                if not self._map.is_segment_free(endpoint, self._nodes[j]):
                    continue
                adjacency[endpoint_index].append(j)
                adjacency[j].append(endpoint_index)
                connected += 1

        serial = count()
        frontier = [(_distance(start, goal), 0.0, next(serial), start_index)]
        best_g = {start_index: 0.0}
        came_from: dict[int, int] = {}
        closed: set[int] = set()
        expansions = 0
        while frontier:
            _, cost, _, node = heapq.heappop(frontier)
            if node in closed:
                continue
            if node == goal_index:
                path = []
                while node is not None:
                    path.append(positions[node])
                    node = came_from.get(node)
                path.reverse()
                return self._shortcut(path)
            if expansions >= budget:
                return None
            closed.add(node)
            expansions += 1
            for neighbor in adjacency[node]:
                if neighbor in closed:
                    continue
                tentative = cost + _distance(
                    positions[node], positions[neighbor])
                if tentative < best_g.get(neighbor, math.inf) - 1e-12:
                    best_g[neighbor] = tentative
                    came_from[neighbor] = node
                    heapq.heappush(
                        frontier,
                        (tentative + _distance(positions[neighbor], goal),
                         tentative, next(serial), neighbor))
        return None

    # -- sequential fleet scheduling --------------------------------------
    def _movement_schedule(self, path, step_m: float, horizon: int):
        positions = [path[0]]
        for a, b in zip(path, path[1:]):
            length = _distance(a, b)
            if length <= 0.0:
                continue
            steps = max(1, math.ceil(length / step_m))
            for index in range(1, steps):
                fraction = index / steps
                positions.append(tuple(
                    a[axis] + (b[axis] - a[axis]) * fraction
                    for axis in range(3)))
            positions.append(b)
        if len(positions) - 1 > horizon:
            return None
        # Each tick is a straight segment between consecutive positions.  They
        # lie on shortcut edges of the free spatial path, but validate them
        # explicitly so no unvalidated movement is ever returned.
        for a, b in zip(positions, positions[1:]):
            if a != b and not self._map.is_segment_free(a, b):
                return None
        return positions

    @staticmethod
    def _assemble_route(schedule, delay: int, start, goal, horizon: int):
        duration = len(schedule) - 1
        route = [start] * delay + list(schedule)
        route.extend([goal] * (horizon - delay - duration))
        return route

    @staticmethod
    def _conflicts_with_stationary(route, separation: float,
                                   stationary_starts) -> bool:
        for stationary in stationary_starts:
            for tick, position in enumerate(route):
                if position == stationary or _distance(
                        position, stationary) < separation - _TOLERANCE_M:
                    return True
                if tick and minimum_segment_separation(
                        route[tick - 1], position,
                        stationary, stationary) < separation - _TOLERANCE_M:
                    return True
        return False

    @staticmethod
    def _route_is_safe(route, separation: float, earlier_routes,
                       stationary_starts) -> bool:
        for other in earlier_routes:
            if other is None:
                continue
            for tick, position in enumerate(route):
                if position == other[tick] or _distance(
                        position, other[tick]) < separation - _TOLERANCE_M:
                    return False
                if tick and minimum_segment_separation(
                        route[tick - 1], position,
                        other[tick - 1], other[tick]
                ) < separation - _TOLERANCE_M:
                    return False
        return not ContinuousPathPlanner._conflicts_with_stationary(
            route, separation, stationary_starts)

    def plan_fleet(self, requests, *, horizon: int, max_step_m: float,
                   minimum_separation_m: float, stats: dict | None = None):
        """Return one ``horizon+1`` route or ``None`` per request.

        Requests are ``(start, goal)`` world points in priority order.  Starts
        must be free, distinct and at least ``minimum_separation_m`` apart;
        otherwise ``ValueError`` is raised.  A non-free or unreachable goal is a
        failed request rather than an error.  A failed request stays at its
        start for the whole horizon and its start is reserved for later
        planning.  At the end any earlier success that conflicts with a failed
        stationary start is conservatively dropped, propagating until stable,
        so every returned route (and every failed stationary agent) is pairwise
        safe.

        This is a simple sequential timing planner, not a globally optimal
        continuous multi-agent path planner.  It searches start delays at full
        speed and then slower speeds along each request's fixed spatial path.
        """
        if type(horizon) is not int or horizon < 1:
            raise ValueError("horizon must be a positive integer")
        step_limit = _finite_number(max_step_m, "max_step_m")
        if step_limit <= 0:
            raise ValueError("max_step_m must be positive")
        separation = _finite_number(
            minimum_separation_m, "minimum_separation_m")
        if separation < 0:
            raise ValueError("minimum_separation_m must be nonnegative")
        if stats is not None and not isinstance(stats, dict):
            raise ValueError("stats must be a dict or None")
        try:
            raw_requests = list(requests)
        except TypeError:
            raise ValueError(
                "requests must be an iterable of endpoint pairs") from None
        parsed = []
        starts: list[tuple[float, float, float]] = []
        for request in raw_requests:
            try:
                start, goal = request
            except (TypeError, ValueError):
                raise ValueError(
                    "requests must be pairs of world points") from None
            start = _point3(start, "request start")
            goal = _point3(goal, "request goal")
            if not self._map.is_point_free(start):
                raise ValueError(
                    "starting points must be free and inside scene bounds")
            if start in starts:
                raise ValueError("starting points must be distinct")
            if any(_distance(start, other) < separation - 1e-10
                   for other in starts):
                raise ValueError("starting points violate minimum separation")
            starts.append(start)
            parsed.append((start, goal))

        counters = stats if stats is not None else {}
        for key in ("planned", "failed", "retried_delays", "path_failures",
                    "dropped_routes"):
            counters.setdefault(key, 0)
        if not parsed:
            return []

        result: list[list[tuple[float, float, float]] | None] = [
            None] * len(parsed)
        stationary_starts: list[tuple[float, float, float]] = []
        for index, (start, goal) in enumerate(parsed):
            if not self._map.is_point_free(goal):
                counters["path_failures"] += 1
                stationary_starts.append(start)
                continue
            path = self.plan(start, goal)
            if path is None:
                counters["path_failures"] += 1
                stationary_starts.append(start)
                continue
            route = self._find_route(
                path, horizon, step_limit, separation, result,
                stationary_starts, counters)
            if route is None:
                stationary_starts.append(start)
                continue
            result[index] = route

        # Failed requests stay on their starts forever.  Any earlier success
        # that conflicts with such a start must stop there as well, and that
        # new stationary agent can invalidate other routes; propagate until
        # stable.
        while True:
            dropped = [
                index for index, route in enumerate(result)
                if route is not None and self._conflicts_with_stationary(
                    route, separation, stationary_starts)]
            if not dropped:
                break
            for index in dropped:
                result[index] = None
                stationary_starts.append(parsed[index][0])
            counters["dropped_routes"] += len(dropped)

        planned = sum(route is not None for route in result)
        counters["planned"] += planned
        counters["failed"] += len(result) - planned
        return result

    def _find_route(self, path, horizon: int, max_step_m: float,
                    separation: float, earlier_routes, stationary_starts,
                    counters):
        for scale in _SPEED_SCALES:
            schedule = self._movement_schedule(
                path, max_step_m * scale, horizon)
            if schedule is None:
                continue
            duration = len(schedule) - 1
            start, goal = schedule[0], schedule[-1]
            for delay in range(horizon - duration + 1):
                if delay:
                    counters["retried_delays"] += 1
                route = self._assemble_route(
                    schedule, delay, start, goal, horizon)
                if self._route_is_safe(
                        route, separation, earlier_routes, stationary_starts):
                    return route
        return None
