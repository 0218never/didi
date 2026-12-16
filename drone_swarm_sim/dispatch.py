"""Centralized minimum-cost matching for idle drones and queued tasks."""

from __future__ import annotations

from .grid import Grid
from .models import Drone, Task, task_deadline


def _hungarian(cost: list[list[int]]) -> list[tuple[int, int]]:
    """Minimum-cost rectangular assignment, returning (row, column) pairs."""
    if not cost or not cost[0]:
        return []
    rows, cols = len(cost), len(cost[0])
    transposed = rows > cols
    matrix = [list(row) for row in cost]
    if transposed:
        matrix = [list(row) for row in zip(*matrix)]
        rows, cols = cols, rows
    u = [0] * (rows + 1)
    v = [0] * (cols + 1)
    p = [0] * (cols + 1)
    way = [0] * (cols + 1)
    for i in range(1, rows + 1):
        p[0] = i
        j0 = 0
        minv = [float("inf")] * (cols + 1)
        used = [False] * (cols + 1)
        while True:
            used[j0] = True
            i0 = p[j0]
            delta, j1 = float("inf"), 0
            for j in range(1, cols + 1):
                if not used[j]:
                    current = matrix[i0 - 1][j - 1] - u[i0] - v[j]
                    if current < minv[j]:
                        minv[j], way[j] = current, j0
                    if minv[j] < delta:
                        delta, j1 = minv[j], j
            for j in range(cols + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while True:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
            if j0 == 0:
                break
    pairs = [(p[j] - 1, j - 1) for j in range(1, cols + 1) if p[j] != 0]
    return [(col, row) for row, col in pairs] if transposed else pairs


def _solve(costs: list[list[int]], solver: str,
           context=None) -> list[tuple[int, int]]:
    """Solve with a named policy; ``context`` is read-only by convention."""
    from .policies import get_assignment_policy
    return get_assignment_policy(solver).solve(costs, context)


def assign_tasks(
    drones: list[Drone], waiting: list[Task], grid: Grid, now: int, solver: str = "python"
) -> list[tuple[int, int]]:
    idle = sorted((d for d in drones if d.task_id is None), key=lambda d: d.drone_id)
    queue = sorted(
        (t for t in waiting if t.status == "waiting" and t.arrival_time <= now),
        key=lambda t: (t.arrival_time, t.task_id),
    )
    if not idle or not queue:
        return []
    # An impossible edge must cost more than any feasible matching can save.
    unreachable = (grid.width * grid.height + 21) * min(len(idle), len(queue))
    discounts = [min(now - task.arrival_time, 20) for task in queue]
    costs = []
    distances = []
    for drone in idle:
        row, distance_row = [], []
        for task, discount in zip(queue, discounts):
            distance = grid.distance(drone.position, task.origin)
            # On an undirected grid both legs are feasible iff both endpoints
            # are reachable from the drone. This reuses one BFS per drone.
            if distance is None or grid.distance(drone.position, task.destination) is None:
                row.append(unreachable)
                distance_row.append(unreachable)
            else:
                row.append(distance - discount)
                distance_row.append(distance)
        costs.append(row)
        distances.append(distance_row)
    # Custom assignment policies may use this read-only context to implement
    # different dispatch criteria; built-in policies ignore it.
    # Only deadline/penalty-aware orders need the delivery leg for risk
    # adjustment; avoiding the extra BFS keeps the legacy distance-cache
    # behavior unchanged for ordinary orders.
    risk_relevant = any(
        task.deadline_ticks is not None or task.late_penalty > 0
        for task in queue
    )
    delivery_distances = (
        [grid.distance(task.origin, task.destination) for task in queue]
        if risk_relevant else [None] * len(queue)
    )
    context = {
        "mode": "2d",
        "grid": grid,
        "now": now,
        "idle_drones": idle,
        "waiting_tasks": queue,
        "unreachable": unreachable,
        "discounts": discounts,
        "distances": distances,
        "rewards": [task.reward for task in queue],
        "priorities": [0] * len(queue),
        "deadline_ticks": [task.deadline_ticks for task in queue],
        "deadlines": [task_deadline(task) for task in queue],
        "remaining_ticks": [None if task.deadline_ticks is None
                            else task_deadline(task) - now for task in queue],
        "late_penalties": [task.late_penalty for task in queue],
        "delivery_distances": delivery_distances,
    }
    assignments = []
    for drone_index, task_index in _solve(costs, solver, context):
        if costs[drone_index][task_index] >= unreachable:
            continue
        drone, task = idle[drone_index], queue[task_index]
        drone.task_id = task.task_id
        drone.picked_up = False
        drone.waiting_steps = 0
        task.drone_id = drone.drone_id
        task.assigned_time = now
        task.pickup_shortest_length = costs[drone_index][task_index] + discounts[task_index]
        assignments.append((drone.drone_id, task.task_id))
    return assignments
