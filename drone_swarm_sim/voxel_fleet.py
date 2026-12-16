"""Bounded, deterministic space-time planning for voxel fleets."""
from __future__ import annotations

import heapq
from math import isfinite
from .motion import minimum_segment_separation
from itertools import count
from typing import Callable, Iterable, Mapping

from .voxel_planner import Voxel3DPlanner, Voxel


def plan_fleet_3d(planner: Voxel3DPlanner, requests: Iterable[tuple[Voxel, Voxel]],
                  *, horizon: int = 200, blocked: Iterable[Voxel] = (),
                  blocked_by_tick: Mapping[int, Iterable[Voxel]] | None = None,
                  max_expansions: int = 50000, minimum_separation_m: float = 0., stats: dict[str, int] | None = None,
                  heuristic: Callable[[Voxel, Voxel], int] | None = None):
    """Return horizon+1 positions per success and None per stationary failure.

    Requests have input-order priority. Failed drones remain at their starts,
    and earlier routes are replanned against those stationary reservations.
    The expansion budget covers the entire call, including retries. Budget
    exhaustion can conservatively reject otherwise feasible requests.
    Collision checks include synchronous continuous movement and padded goals.
    ``blocked`` is blocked at every tick; ``blocked_by_tick`` optionally adds
    cells blocked only at specific relative ticks ``0..horizon``. An optional
    admissible heuristic may use cached obstacle-aware distances.
    The default is Manhattan distance. Exhaustion retains compatible successes.
    Each search receives a share of the remaining budget, with up to 256
    expansions guaranteed when available. This bounds starvation by a difficult
    earlier request. Share exhaustion may conservatively reject feasible routes.
    """
    if type(horizon) is not int or horizon < 1:
        raise ValueError("horizon must be a positive integer")
    if type(max_expansions) is not int or max_expansions < 0:
        raise ValueError("max_expansions must be a nonnegative integer")
    if isinstance(minimum_separation_m, bool) or not isinstance(minimum_separation_m, (int, float)) or not isfinite(minimum_separation_m) or minimum_separation_m < 0:
        raise ValueError("minimum_separation_m must be finite and nonnegative")
    separation = minimum_separation_m / planner.voxel_size_m
    requests = list(requests)
    static = set(blocked)
    for cell in static:
        if not isinstance(cell, tuple) or len(cell) != 3 or any(type(v) is not int for v in cell):
            raise ValueError("blocked voxels must be 3-integer tuples")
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
                if not isinstance(cell, tuple) or len(cell) != 3 or any(type(v) is not int for v in cell):
                    raise ValueError("blocked_by_tick voxels must be 3-integer tuples")
                parsed.add(cell)
            dynamic[tick] = frozenset(parsed)
    # Occupancy only becomes static after the last tick at which the per-tick
    # blocked set changes; dominance pruning must not assume an earlier lull.
    last_change = 0
    for tick in range(1, horizon + 1):
        if dynamic[tick] != dynamic[tick - 1]:
            last_change = tick
    starts = set()
    for start, goal in requests:
        for cell in (start, goal):
            if not isinstance(cell, tuple) or len(cell) != 3 or any(type(v) is not int for v in cell):
                raise ValueError("endpoints must be 3-integer tuples")
        if planner.is_occupied(start, static) or start in dynamic[0]:
            raise ValueError("starting voxels must be free and in bounds")
        if start in starts:
            raise ValueError("starting voxels must be distinct")
        if any(minimum_segment_separation(start,start,p,p) < separation-1e-10 for p in starts):
            raise ValueError("starting voxels violate minimum separation")
        starts.add(start)
    counters = stats if stats is not None else {}
    for key in ("search_expansions", "astar_searches", "astar_failures",
                "precheck_rejections", "budget_exhaustions", "replan_rounds",
                "budget_skipped_searches", "budget_retained_routes", "budget_dropped_routes",
                "search_share_exhaustions"):
        counters.setdefault(key, 0)
    remaining = max_expansions
    failed = set()
    exhausted = False
    share_exhausted = False

    def distance(a, b):
        return heuristic(a, b) if heuristic is not None else sum(abs(a[k] - b[k]) for k in range(3))

    def occupied(cell, tick):
        return planner.is_occupied(cell, static) or cell in dynamic[tick]

    def safe(owner, before, after, tick, movements):
        # Unit axis moves without vertex/edge conflicts are at least sqrt(.5) apart.
        if separation <= 2**-.5:
            return True
        return all(other == owner or minimum_segment_separation(before,after,a,b) >= separation-1e-10
                   for other,a,b in movements.get(tick, ()))

    def search(owner, start, goal, vertices, edges, movements, static_from, share):
        nonlocal remaining, exhausted, share_exhausted
        earliest = 1 + max((t for (t, cell), other in vertices.items()
                            if cell == goal and other != owner), default=-1)
        # A goal must stay free from arrival through the horizon, so arrival has
        # to follow the last tick at which the goal is dynamically blocked.
        for tick in range(horizon, -1, -1):
            if goal in dynamic[tick]:
                earliest = max(earliest, tick + 1)
                break
        if (planner.is_occupied(goal, static) or distance(start, goal) > horizon
                or earliest > horizon):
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
            if pos == goal and t >= earliest and all(safe(owner,goal,goal,future,movements) for future in range(t+1,horizon+1)):
                route = [goal] * (horizon + 1)
                while state is not None:
                    route[state[1]] = state[0]
                    state = parent[state]
                return route
            if t >= horizon:
                continue
            if t >= max(static_from, last_change):
                if settled.get(pos, horizon+1) <= t:
                    continue
                settled[pos] = t
            if remaining == 0:
                counters["budget_exhaustions"] += 1
                exhausted = True
                break
            if expanded >= share:
                counters["search_share_exhaustions"] += 1
                share_exhausted = True
                break
            remaining -= 1
            expanded += 1
            counters["search_expansions"] += 1
            x, y, z = pos
            for nxt in ((x-1,y,z), (x+1,y,z), (x,y-1,z), (x,y+1,z),
                        (x,y,z-1), (x,y,z+1), pos):
                nt = t + 1
                key = (nxt, nt)
                estimate = nt + distance(nxt, goal)
                if (estimate > horizon or key in parent
                        or occupied(nxt, nt)
                        or vertices.get((nt, nxt), owner) != owner
                        or edges.get((nt, nxt, pos), owner) != owner
                        or not safe(owner,pos,nxt,nt,movements)):
                    continue
                parent[key] = (pos, t)
                heapq.heappush(frontier, (estimate, -nt, next(serial), nxt))
        counters["astar_failures"] += 1
        return None

    while True:
        counters["replan_rounds"] += 1
        vertices = {(0, start): i for i, (start, _) in enumerate(requests)}
        edges = {}
        movements = {}
        for i in failed:
            for t in range(1, horizon + 1):
                vertices[t, requests[i][0]] = i
                movements.setdefault(t, []).append((i,requests[i][0],requests[i][0]))
        result = [None] * len(requests)
        newly_failed = set()
        static_from = 0
        for i, (start, goal) in enumerate(requests):
            if i in failed:
                continue
            share = max(min(256, remaining), remaining // max(1, len(requests) - i))
            route = search(i, start, goal, vertices, edges, movements, static_from, share)
            if route is None:
                newly_failed.add(i)
                continue
            result[i] = route
            static_from = max(static_from, max((t for t in range(1, len(route)) if route[t] != route[t-1]), default=0))
            for t, pos in enumerate(route):
                vertices[t, pos] = i
                if t:
                    # Store the actual directed movement, check its reverse.
                    edges[t, route[t-1], pos] = i
                    movements.setdefault(t, []).append((i,route[t-1],pos))
        if not newly_failed:
            return result
        failed.update(newly_failed)
        if exhausted or share_exhausted:
            # Every failure stays at its start for the entire horizon. Dropping
            # one route can obstruct another, so propagate until no change.
            while True:
                dropped = set()
                for i, route in enumerate(result):
                    if route is None:
                        continue
                    for j in failed:
                        stationary = requests[j][0]
                        if any(pos == stationary or (t and minimum_segment_separation(
                                route[t-1], pos, stationary, stationary) < separation-1e-10)
                               for t, pos in enumerate(route)):
                            dropped.add(i)
                            break
                if not dropped:
                    break
                for i in dropped:
                    result[i] = None
                failed.update(dropped)
                counters["budget_dropped_routes"] += len(dropped)
            counters["budget_retained_routes"] += sum(r is not None for r in result)
            return result

