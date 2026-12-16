"""Prioritized space-time A* with vertex and edge-swap reservations."""

from __future__ import annotations

import heapq
from itertools import count

from .grid import Grid
from .models import Drone, Position, Task

VertexReservation = dict[tuple[int, Position], int]
EdgeReservation = dict[tuple[int, Position, Position], int]


def _distance(a: Position, b: Position) -> int:
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def _stats(stats: dict[str, int] | None) -> dict[str, int]:
    if stats is None:
        stats = {}
    for key in ("astar_searches", "astar_failures", "precheck_rejections",
                "routes_reused", "search_expansions"):
        stats.setdefault(key, 0)
    return stats


def plan_path(
    grid: Grid, start: Position, goal: Position, horizon: int,
    vertices: VertexReservation, edges: EdgeReservation, drone_id: int,
    *, stats: dict[str, int] | None = None,
    static_from: int | None = None,
) -> list[Position] | None:
    """Hold the goal after arrival. Set static_from only for a known stationary tail."""
    stats = _stats(stats)
    distance = _distance(start, goal)
    if (distance > horizon or not grid.is_free(start) or not grid.is_free(goal)
            or vertices.get((0, start), drone_id) != drone_id
            or vertices.get((horizon, goal), drone_id) != drone_id):
        stats["precheck_rejections"] += 1
        return None
    earliest = distance
    for t in range(horizon - 1, distance - 1, -1):
        if vertices.get((t, goal), drone_id) != drone_id:
            earliest = t + 1
            break
    if start == goal and earliest == 0:
        return [start] * (horizon + 1)
    if start != goal:
        # Every valid arrival needs an open predecessor one tick earlier
        # and a final step that does not swap cells with another drone.
        entrances = grid.neighbors(goal)
        if not any(
            vertices.get((t - 1, pos), drone_id) == drone_id
            and edges.get((t, goal, pos), drone_id) == drone_id
            for t in range(earliest, horizon + 1)
            for pos in entrances
        ):
            stats["precheck_rejections"] += 1
            return None

    stats["astar_searches"] += 1
    serial = count()
    frontier = [(distance, 0, next(serial), start)]
    parent: dict[tuple[Position, int], tuple[Position, int] | None] = {(start, 0): None}
    expanded = 0
    settled: set[Position] = set()
    while frontier:
        _, t, _, position = heapq.heappop(frontier)
        state = (position, t)
        if position == goal and t >= earliest:
            stats["search_expansions"] += expanded
            route = [goal] * (horizon + 1)
            while state is not None:
                route[state[1]] = state[0]
                state = parent[state]
            return route
        if t >= horizon:
            continue
        # With fixed occupancy, the first (earliest) expansion can follow
        # any subsequent visit's suffix and arrive at least as soon.
        if static_from is not None and t >= static_from:
            if position in settled:
                continue
            settled.add(position)
        expanded += 1
        nt = t + 1
        for nxt in grid.neighbors(position, allow_wait=True):
            if nxt == goal and nt < earliest:
                continue
            if vertices.get((nt, nxt), drone_id) != drone_id:
                continue
            if edges.get((nt, nxt, position), drone_id) != drone_id:
                continue
            next_state = (nxt, nt)
            if next_state in parent:
                continue
            estimate = nt + _distance(nxt, goal)
            if estimate > horizon:
                continue
            parent[next_state] = state
            heapq.heappush(frontier, (estimate, nt, next(serial), nxt))
    stats["search_expansions"] += expanded
    stats["astar_failures"] += 1
    return None


def _reuse_route(
    path: list[Position], drone: Drone, goal: Position, grid: Grid, horizon: int,
    vertices: VertexReservation, edges: EdgeReservation,
) -> list[Position] | None:
    if not path or path[0] != drone.position or path[-1] != goal or len(path) > horizon + 1:
        return None
    route = path + [goal] * (horizon + 1 - len(path))
    owner = drone.drone_id
    previous = route[0]
    for t in range(1, horizon + 1):
        pos = route[t]
        if vertices.get((t, pos), owner) != owner:
            return None
        if pos != previous:
            if previous == goal or _distance(previous, pos) != 1 or not grid.is_free(pos):
                return None
            if edges.get((t, pos, previous), owner) != owner:
                return None
        previous = pos
    return route


def _reserve(route: list[Position], owner: int, vertices: VertexReservation,
             edges: EdgeReservation) -> None:
    for t in range(1, len(route)):
        previous, pos = route[t - 1], route[t]
        if vertices.setdefault((t, pos), owner) != owner:
            raise ValueError("Conflicting vertex reservation")
        if previous != pos:
            if edges.get((t, pos, previous), owner) != owner:
                raise ValueError("Conflicting edge reservation")
            edges[t, previous, pos] = owner


def plan_fleet(
    drones: list[Drone], tasks: dict[int, Task], grid: Grid, now: int, horizon: int,
    *, stats: dict[str, int] | None = None, reuse: bool = True, yield_idle: bool = True,
) -> tuple[set[int], dict[int, list[Position]]]:
    """Plan active routes and include one-step moves for yielding idle drones."""
    stats = _stats(stats)
    active = [d for d in drones if d.task_id is not None]
    active.sort(key=lambda d: (-d.waiting_steps, tasks[d.task_id].arrival_time, d.drone_id))
    goals = {d.drone_id: tasks[d.task_id].destination if d.picked_up else tasks[d.task_id].origin
             for d in active}
    # Keep the priority slots of each goal, but let the nearest contender
    # finish before another drone inherits its waiting-time priority.
    contenders: dict[Position, list[Drone]] = {}
    for drone in active:
        contenders.setdefault(goals[drone.drone_id], []).append(drone)
    for goal, group in contenders.items():
        if len(group) > 1:
            def priority(d: Drone) -> tuple[int, int, int]:
                distance = grid.distance(d.position, goal)
                return (distance if distance is not None else grid.width * grid.height,
                        tasks[d.task_id].arrival_time, d.drone_id)
            group.sort(key=priority)
    order = {goal: iter(group) for goal, group in contenders.items()}
    active = [next(order[goals[d.drone_id]]) for d in active]
    occupied = {d.position for d in drones}
    if len(occupied) != len(drones):
        raise ValueError("Drone starting positions must be distinct")
    unavailable = occupied.union(goals.values())
    idle_moves = {}
    if yield_idle and horizon > 0:
        idle_cells = {d.position for d in drones if d.task_id is None}
        # If idle reservations seal off every entrance, clear one of them.
        # Leave other idle drones alone and reserve the opened cell for traffic.
        for goal in contenders:
            entrances = grid.neighbors(goal)
            if entrances and idle_cells.issuperset(entrances):
                if any(route[0] in entrances for route in idle_moves.values()):
                    continue
                for drone in drones:
                    if drone.position not in entrances or drone.drone_id in idle_moves:
                        continue
                    free = next((p for p in grid.neighbors(drone.position) if p not in unavailable), None)
                    if free is not None:
                        idle_moves[drone.drone_id] = [drone.position] + [free] * horizon
                        unavailable.add(free)
                        break
        for drone in drones:
            if drone.task_id is None and drone.position in contenders and drone.drone_id not in idle_moves:
                for pos in grid.neighbors(drone.position):
                    if pos not in unavailable:
                        idle_moves[drone.drone_id] = [drone.position] + [pos] * horizon
                        unavailable.add(pos)
                        break

    failed: set[int] = set()
    prior = {d.drone_id: d.path for d in active}
    while True:
        vertices = {(0, d.position): d.drone_id for d in drones}
        edges: EdgeReservation = {}
        plans = idle_moves.copy()
        for d in drones:
            i = d.drone_id
            if i in failed:
                plans[i] = [d.position] * (horizon + 1)
            if i in plans:
                _reserve(plans[i], i, vertices, edges)
            elif d.task_id is None:
                _reserve([d.position] * (horizon + 1), i, vertices, edges)

        newly_failed = set()
        for drone in active:
            i = drone.drone_id
            if i in failed:
                continue
            route = None
            if reuse:
                route = _reuse_route(prior.get(i, []), drone, goals[i], grid, horizon, vertices, edges)
            if route is not None:
                stats["routes_reused"] += 1
            else:
                # Every reserved route holds through the horizon and every
                # change of cell has an edge reservation.
                last_move = max((t for t, _, _ in edges), default=0)
                route = plan_path(grid, drone.position, goals[i], horizon, vertices, edges, i,
                                  stats=stats, static_from=last_move)
            if route is None:
                newly_failed.add(i)
                continue
            plans[i] = route
            _reserve(route, i, vertices, edges)
        if not newly_failed:
            return failed, plans
        # Each retry pins at least one more drone. Recheck successful routes
        # against these additional stationary reservations before retaining them.
        failed.update(newly_failed)
        prior = plans
