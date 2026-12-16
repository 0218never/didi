"""Prioritized space-time A* planning for voxel fleets.

This is an alternative to :func:`drone_swarm_sim.voxel_fleet.plan_fleet_3d`.
Requests are planned sequentially in input-priority order against the
reservations of earlier successful routes. A failed request stays at its start
for the whole horizon, and its start is reserved for every tick while later
requests are planned. Because a later failure can conflict with a route that
was already planned, those earlier routes are conservatively dropped at the
end (with propagation) until the returned routes are pairwise safe and safe
relative to every stationary failed agent.

Prioritized planning is incomplete: a later request may fail even though a
joint solution exists, and a failure can force earlier routes to be dropped.
It is intended as a comparable alternative to the default replanning planner,
not as a completeness claim or a new default.
"""
from __future__ import annotations

import heapq
from itertools import count
from math import isfinite
from typing import Callable, Iterable, Mapping

from .motion import minimum_segment_separation
from .voxel_planner import Voxel, Voxel3DPlanner


def _parse_cell(cell, label: str) -> Voxel:
    if not isinstance(cell, tuple) or len(cell) != 3 or any(type(v) is not int for v in cell):
        raise ValueError(f"{label} must be 3-integer tuples")
    return cell


def plan_fleet_prioritized(
    planner: Voxel3DPlanner,
    requests: Iterable[tuple[Voxel, Voxel]],
    *,
    horizon: int = 200,
    blocked: Iterable[Voxel] = (),
    blocked_by_tick: Mapping[int, Iterable[Voxel]] | None = None,
    max_expansions: int = 50000,
    minimum_separation_m: float = 0.,
    stats: dict[str, int] | None = None,
    heuristic: Callable[[Voxel, Voxel], int] | None = None,
):
    """Return horizon+1 positions per success and None per stationary failure.

    Requests have input-order priority and are planned once, sequentially,
    without replanning earlier successes. Earlier successful routes reserve
    their vertices, reverse edges and continuous movements. Failed requests
    remain stationary at their starts for all ticks, and their starts are
    reserved while later requests are planned. At the end any earlier
    successful route that conflicts (vertex or continuous separation) with a
    failed stationary start is dropped, propagating until stable; dropped
    routes also become stationary failures at their starts.

    ``blocked`` is blocked at every tick; ``blocked_by_tick`` optionally adds
    cells blocked only at specific relative ticks ``0..horizon``. The same
    validation and goal-hold rules as ``plan_fleet_3d`` apply. The total
    expansion budget is shared deterministically across requests so a difficult
    earlier request cannot starve all later ones. A failed search never
    exceeds its share or the overall budget.

    ``stats`` receives the existing fleet-planner counters where applicable
    (``search_expansions``, ``astar_searches``, ``astar_failures``,
    ``precheck_rejections``, ``budget_exhaustions``,
    ``budget_skipped_searches``, ``search_share_exhaustions``,
    ``budget_retained_routes``, ``budget_dropped_routes`` and the always-zero
    ``replan_rounds``) plus ``prioritized_failures`` for requests that failed
    during sequential planning. ``budget_dropped_routes`` counts routes
    conservatively dropped by stationary-conflict propagation.
    """
    if type(horizon) is not int or horizon < 1:
        raise ValueError("horizon must be a positive integer")
    if type(max_expansions) is not int or max_expansions < 0:
        raise ValueError("max_expansions must be a nonnegative integer")
    if (isinstance(minimum_separation_m, bool)
            or not isinstance(minimum_separation_m, (int, float))
            or not isfinite(minimum_separation_m) or minimum_separation_m < 0):
        raise ValueError("minimum_separation_m must be finite and nonnegative")
    separation = minimum_separation_m / planner.voxel_size_m
    try:
        requests = list(requests)
    except TypeError:
        raise ValueError("requests must be an iterable of endpoint pairs") from None
    parsed_requests: list[tuple[Voxel, Voxel]] = []
    for request in requests:
        try:
            start, goal = request
        except (TypeError, ValueError):
            raise ValueError("requests must be pairs of 3-integer voxels") from None
        parsed_requests.append((_parse_cell(start, "endpoints"), _parse_cell(goal, "endpoints")))
    requests = parsed_requests
    try:
        static = set(blocked)
    except TypeError:
        raise ValueError("blocked must be an iterable of 3-integer tuples") from None
    for cell in static:
        _parse_cell(cell, "blocked voxels")
    dynamic: list[frozenset[Voxel]] = [frozenset() for _ in range(horizon + 1)]
    if blocked_by_tick is not None:
        if not isinstance(blocked_by_tick, Mapping):
            raise ValueError("blocked_by_tick must be a mapping from ticks to voxel cells")
        for tick, cells in blocked_by_tick.items():
            if type(tick) is not int or not 0 <= tick <= horizon:
                raise ValueError("blocked_by_tick keys must be integers in 0..horizon")
            parsed = set()
            try:
                iterator = iter(cells)
            except TypeError:
                raise ValueError("blocked_by_tick values must be iterables of 3-integer tuples") from None
            for cell in iterator:
                parsed.add(_parse_cell(cell, "blocked_by_tick voxels"))
            dynamic[tick] = frozenset(parsed)
    # Occupancy is only static after the last tick where the per-tick blocked
    # set changes; dominance pruning must not assume an earlier lull.
    last_change = 0
    for tick in range(1, horizon + 1):
        if dynamic[tick] != dynamic[tick - 1]:
            last_change = tick
    starts = set()
    for start, goal in requests:
        if planner.is_occupied(start, static) or start in dynamic[0]:
            raise ValueError("starting voxels must be free and in bounds")
        if start in starts:
            raise ValueError("starting voxels must be distinct")
        if any(minimum_segment_separation(start, start, p, p) < separation - 1e-10
               for p in starts):
            raise ValueError("starting voxels violate minimum separation")
        starts.add(start)

    counters = stats if stats is not None else {}
    for key in ("search_expansions", "astar_searches", "astar_failures",
                "precheck_rejections", "budget_exhaustions", "replan_rounds",
                "budget_skipped_searches", "budget_retained_routes",
                "budget_dropped_routes", "search_share_exhaustions",
                "prioritized_failures"):
        counters.setdefault(key, 0)
    remaining = max_expansions
    exhausted = False
    stationary_starts: set[Voxel] = set()
    failed: set[int] = set()
    result: list[list[Voxel] | None] = [None] * len(requests)
    # Every request occupies its start at tick 0; this mirrors the default
    # planner and keeps goal-arrival checks aware of other starting agents.
    vertices: dict[tuple[int, Voxel], int] = {
        (0, start): i for i, (start, _) in enumerate(requests)
    }
    edges: dict[tuple[int, Voxel, Voxel], int] = {}
    movements: dict[int, list[tuple[int, Voxel, Voxel]]] = {}

    def distance(a: Voxel, b: Voxel) -> int:
        return heuristic(a, b) if heuristic is not None else sum(abs(a[k] - b[k]) for k in range(3))

    def occupied(cell: Voxel, tick: int) -> bool:
        return (planner.is_occupied(cell, static) or cell in dynamic[tick]
                or cell in stationary_starts)

    def safe(owner: int, before: Voxel, after: Voxel, tick: int) -> bool:
        # Unit axis moves without vertex/edge conflicts are at least sqrt(.5) apart.
        if separation <= 2 ** -.5:
            return True
        return all(other == owner or minimum_segment_separation(before, after, a, b)
                   >= separation - 1e-10
                   for other, a, b in movements.get(tick, ()))

    def search(owner: int, start: Voxel, goal: Voxel, static_from: int, share: int):
        nonlocal remaining, exhausted
        earliest = 1 + max((t for (t, cell), other in vertices.items()
                            if cell == goal and other != owner), default=-1)
        # A goal must stay free from arrival through the horizon, so arrival has
        # to follow the last tick at which the goal is dynamically blocked.
        for tick in range(horizon, -1, -1):
            if goal in dynamic[tick]:
                earliest = max(earliest, tick + 1)
                break
        if (planner.is_occupied(goal, static) or goal in stationary_starts
                or distance(start, goal) > horizon or earliest > horizon):
            counters["precheck_rejections"] += 1
            return None
        if exhausted:
            counters["budget_skipped_searches"] += 1
            return None
        counters["astar_searches"] += 1
        serial = count()
        frontier = [(distance(start, goal), 0, next(serial), start)]
        parent = {(start, 0): None}
        settled = {}
        expanded = 0
        while frontier:
            _, negative_t, _, pos = heapq.heappop(frontier)
            t = -negative_t
            state = (pos, t)
            if (pos == goal and t >= earliest
                    and all(safe(owner, goal, goal, future)
                            for future in range(t + 1, horizon + 1))):
                route = [goal] * (horizon + 1)
                while state is not None:
                    route[state[1]] = state[0]
                    state = parent[state]
                return route
            if t >= horizon:
                continue
            if t >= max(static_from, last_change):
                if settled.get(pos, horizon + 1) <= t:
                    continue
                settled[pos] = t
            if remaining == 0:
                counters["budget_exhaustions"] += 1
                exhausted = True
                break
            if expanded >= share:
                counters["search_share_exhaustions"] += 1
                break
            remaining -= 1
            expanded += 1
            counters["search_expansions"] += 1
            x, y, z = pos
            for nxt in ((x - 1, y, z), (x + 1, y, z), (x, y - 1, z),
                        (x, y + 1, z), (x, y, z - 1), (x, y, z + 1), pos):
                nt = t + 1
                key = (nxt, nt)
                estimate = nt + distance(nxt, goal)
                if (estimate > horizon or key in parent
                        or occupied(nxt, nt)
                        or vertices.get((nt, nxt), owner) != owner
                        or edges.get((nt, nxt, pos), owner) != owner
                        or not safe(owner, pos, nxt, nt)):
                    continue
                parent[key] = (pos, t)
                heapq.heappush(frontier, (estimate, -nt, next(serial), nxt))
        counters["astar_failures"] += 1
        return None

    static_from = 0
    for i, (start, goal) in enumerate(requests):
        share = max(min(256, remaining), remaining // max(1, len(requests) - i))
        route = search(i, start, goal, static_from, share)
        if route is None:
            failed.add(i)
            stationary_starts.add(start)
            counters["prioritized_failures"] += 1
            for tick in range(1, horizon + 1):
                movements.setdefault(tick, []).append((i, start, start))
            continue
        result[i] = route
        static_from = max(static_from, max(
            (t for t in range(1, len(route)) if route[t] != route[t - 1]), default=0))
        for tick, position in enumerate(route):
            vertices[tick, position] = i
            if tick:
                # Store the actual directed movement; the search checks its reverse.
                edges[tick, route[tick - 1], position] = i
                movements.setdefault(tick, []).append((i, route[tick - 1], position))

    # A failed request stays on its start forever. Any earlier success that
    # crosses or comes too close to such a start must stop there as well, and
    # that new stationary agent can in turn invalidate other routes.
    while True:
        dropped = set()
        for i, route in enumerate(result):
            if route is None:
                continue
            for j in failed:
                stationary = requests[j][0]
                if any(position == stationary or (
                        tick and minimum_segment_separation(
                            route[tick - 1], position, stationary, stationary)
                        < separation - 1e-10)
                       for tick, position in enumerate(route)):
                    dropped.add(i)
                    break
        if not dropped:
            break
        for i in dropped:
            result[i] = None
            failed.add(i)
            stationary_starts.add(requests[i][0])
        counters["budget_dropped_routes"] += len(dropped)
    counters["budget_retained_routes"] += sum(route is not None for route in result)
    return result
