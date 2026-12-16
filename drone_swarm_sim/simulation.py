"""Discrete-time event simulation for online point-to-point drone requests."""

from __future__ import annotations

import json
import random
from collections import OrderedDict
from dataclasses import asdict, replace
from math import ceil
from pathlib import Path
from typing import Any

from .dispatch import assign_tasks
from .grid import Grid, demo_grid
from .models import (Drone, Position, SimulationConfig, Task, apply_timeout_penalty,
                     is_task_late, validate_economics, validate_weight)
from .planner import plan_fleet
from .policies import get_assignment_policy


def _make_drones(count: int, grid: Grid) -> list[Drone]:
    candidates = [(0, y) for y in range(grid.height) if grid.is_free((0, y))]
    if count > len(candidates):
        candidates.extend((x, y) for x in range(1, grid.width) for y in range(grid.height)
                          if grid.is_free((x, y)))
    if count > len(candidates):
        raise ValueError(f"drone_count must be at most {len(candidates)} for this map")
    if count == 1:
        selected = [candidates[len(candidates) // 2]]
    else:
        selected = [candidates[round(i * (len(candidates) - 1) / (count - 1))] for i in range(count)]
    return [Drone(drone_id=i, position=pos, trail=[pos]) for i, pos in enumerate(selected)]


def _process_arrivals(drones: list[Drone], tasks: dict[int, Task], grid: Grid, now: int) -> int:
    completed = 0
    for drone in drones:
        if drone.task_id is None:
            continue
        task = tasks[drone.task_id]
        if not drone.picked_up and drone.position == task.origin:
            drone.picked_up = True
            task.pickup_time = now
            task.delivery_shortest_length = grid.distance(task.origin, task.destination) or 0
            drone.path.clear()
        if drone.picked_up and drone.position == task.destination:
            task.completion_time = now
            drone.task_id = None
            drone.picked_up = False
            drone.waiting_steps = 0
            drone.path.clear()
            apply_timeout_penalty(task, now, "late_completion")
            completed += 1
    return completed


def run_simulation(
    config: SimulationConfig, *, requests: list[Task] | None = None,
    starts: list[Position] | None = None, grid: Grid | None = None,
) -> dict[str, Any]:
    """Replay demand from fresh records when supplied. Only unassigned jobs can expire."""
    if grid is None:
        if config.width < 2 or config.height < 2:
            raise ValueError("grid dimensions must both be at least 2")
        grid = demo_grid(config.width, config.height)
    else:
        config = replace(config, width=grid.width, height=grid.height)
    for name in ("ticks", "drone_count", "planning_horizon", "max_wait"):
        value = getattr(config, name)
        if value is not None and (type(value) is not int or value < 1):
            raise ValueError(f"{name} must be a positive integer")
    if not 0 <= config.arrival_rate <= 1:
        raise ValueError("arrival_rate must be between 0 and 1")
    get_assignment_policy(config.solver)
    limit = config.queue_limit if config.queue_limit is not None else 2 * config.drone_count
    if type(limit) is not int or limit < 0:
        raise ValueError("queue_limit must be a nonnegative integer")
    resume = config.resume_at
    if resume is not None and (not limit or type(resume) is not int or not 0 <= resume < limit):
        raise ValueError("resume_at requires queue_limit and must be in [0, queue_limit)")
    if limit and resume is None:
        resume = limit // 2

    if starts is None:
        drones = _make_drones(config.drone_count, grid)
    else:
        if (len(starts) != config.drone_count or len(set(starts)) != len(starts)
                or any(not grid.is_free(pos) for pos in starts)):
            raise ValueError("Supply a distinct free starting cell for each drone")
        drones = [Drone(i, pos, trail=[pos]) for i, pos in enumerate(starts)]

    schedule: dict[int, list[Task]] = {}
    free = []
    if requests is not None:
        seen = set()
        for request in requests:
            if request.task_id in seen or request.arrival_time < 0:
                raise ValueError("Request IDs must be unique and arrival times nonnegative")
            if not grid.is_free(request.origin) or not grid.is_free(request.destination):
                raise ValueError("Request endpoints must be free cells")
            seen.add(request.task_id)
            deadline_ticks, late_penalty = validate_economics(
                getattr(request, "deadline_ticks", None),
                getattr(request, "late_penalty", 0.0))
            task = Task(request.task_id, request.arrival_time, request.origin, request.destination,
                        reward=request.reward, deadline_ticks=deadline_ticks,
                        late_penalty=late_penalty,
                        weight_kg=validate_weight(getattr(request, "weight_kg", 0.0)))
            schedule.setdefault(task.arrival_time, []).append(task)
    elif config.arrival_rate:
        free = [(x, y) for y in range(grid.height) for x in range(grid.width) if grid.is_free((x, y))]
        if len(free) < 2:
            raise ValueError("Random demand requires two free cells")

    tasks: dict[int, Task] = {}
    waiting: OrderedDict[int, Task] = OrderedDict()
    rng = random.Random(config.seed)
    horizon = config.planning_horizon or max(40, 3 * (grid.width + grid.height) + 4 * len(drones))
    route_failures = blocked_events = idle_yield_moves = 0
    rejected = expired = completed = peak_queue = 0
    paused = False
    previous_failures: set[int] = set()
    stats: dict[str, int] = {}
    assignment_history: list[dict[str, int]] = []
    timeline: list[dict[str, int]] = []

    for now in range(config.ticks):
        if paused and len(waiting) <= resume:
            paused = False
        arrivals = schedule.get(now, [])
        if requests is None and rng.random() < config.arrival_rate:
            arrivals = [Task(len(tasks), now, *rng.sample(free, 2))]
        for task in arrivals:
            tasks[task.task_id] = task
            if paused:
                task.rejected_time = now
                rejected += 1
                continue
            waiting[task.task_id] = task
            if limit and len(waiting) >= limit:
                paused = True
        peak_queue = max(peak_queue, len(waiting))
        if waiting and any(d.task_id is None for d in drones):
            for drone_id, task_id in assign_tasks(drones, list(waiting.values()), grid, now, config.solver):
                del waiting[task_id]
                assignment_history.append({"time": now, "drone_id": drone_id, "task_id": task_id})
            completed += _process_arrivals(drones, tasks, grid, now)

        failed, plans = plan_fleet(drones, tasks, grid, now, horizon, stats=stats,
                                   reuse=config.reuse_routes, yield_idle=config.yield_idle)
        route_failures += len(failed)
        blocked_events += len(failed - previous_failures)
        previous_failures = failed
        for drone in drones:
            if drone.task_id is None:
                if drone.drone_id in plans:
                    drone.position = plans[drone.drone_id][1]
                    idle_yield_moves += 1
                drone.trail.append(drone.position)
                continue
            route = plans[drone.drone_id]
            next_position = route[1] if len(route) > 1 else drone.position
            task = tasks[drone.task_id]
            if next_position == drone.position:
                drone.waiting_steps += 1
            else:
                drone.waiting_steps = 0
                if drone.picked_up:
                    task.delivery_path_length += 1
                else:
                    task.pickup_path_length += 1
            drone.position = next_position
            drone.trail.append(next_position)
            drone.path = route[1:]

        completed += _process_arrivals(drones, tasks, grid, now + 1)
        # Arrival order is also deadline order for a common waiting limit.
        while waiting and config.max_wait is not None:
            oldest = next(iter(waiting.values()))
            if now + 1 - oldest.arrival_time < config.max_wait:
                break
            waiting.popitem(last=False)
            oldest.expired_time = now + 1
            apply_timeout_penalty(oldest, oldest.expired_time, "expired")
            expired += 1
        in_service = len(tasks) - rejected - expired - len(waiting) - completed
        timeline.append({"time": now + 1, "arrived": len(tasks), "completed": completed,
                         "waiting": len(waiting), "rejected": rejected, "expired": expired,
                         "in_service": in_service})

    completed_tasks = [task for task in tasks.values() if task.completion_time is not None]
    responses = [task.pickup_time - task.arrival_time for task in completed_tasks if task.pickup_time is not None]
    all_responses = sorted(task.pickup_time - task.arrival_time for task in tasks.values()
                           if task.pickup_time is not None)
    actual_distance = sum(task.pickup_path_length + task.delivery_path_length for task in completed_tasks)
    shortest_distance = sum(task.pickup_shortest_length + task.delivery_shortest_length for task in completed_tasks)
    path_efficiency = shortest_distance / actual_distance if actual_distance else None
    completed_by_deadline = len(completed_tasks)
    revenue = sum(task.reward for task in completed_tasks)
    penalties = sum(task.penalty_applied for task in tasks.values())
    conflict_count = _count_trajectory_conflicts(drones)
    summary = {
        **stats,
        "queue_limit": limit,
        "resume_at": resume,
        "generated_tasks": len(tasks),
        "admitted_tasks": len(tasks) - rejected,
        "admitted_completion_rate": completed / (len(tasks) - rejected) if len(tasks) > rejected else 0.0,
        "rejected_tasks": rejected,
        "expired_tasks": expired,
        "waiting_tasks": len(waiting),
        "in_service_tasks": in_service,
        "peak_queue": peak_queue,
        "blocked_events": blocked_events,
        "idle_yield_moves": idle_yield_moves,
        "p95_pickup_response_time": all_responses[ceil(.95 * len(all_responses)) - 1] if all_responses else None,
        "completed_tasks": len(completed_tasks),
        "completion_rate": completed_by_deadline / len(tasks) if tasks else 0.0,
        "revenue": revenue,
        "penalties": penalties,
        "net_profit": revenue - penalties,
        "late_completed_tasks": sum(
            is_task_late(task, task.completion_time) for task in completed_tasks),
        "penalized_tasks": sum(task.penalty_applied > 0 for task in tasks.values()),
        "mean_pickup_response_time": sum(responses) / len(responses) if responses else None,
        "mean_pickup_response_time_all_picked_up": _mean(all_responses),
        "path_efficiency": path_efficiency,
        "actual_task_distance": actual_distance,
        "shortest_task_distance": shortest_distance,
        "route_planning_failures": route_failures,
        "trajectory_conflicts": conflict_count,
        "unassigned_or_incomplete_tasks": len(tasks) - len(completed_tasks),
        "ticks": config.ticks,
        "seed": config.seed,
    }
    return {
        "config": asdict(config),
        "summary": summary,
        "grid": {"width": grid.width, "height": grid.height, "obstacles": sorted(grid.obstacles)},
        "tasks": [asdict(task) | {"status": task.status} for task in tasks.values()],
        "drones": [
            {"drone_id": d.drone_id, "trail": d.trail, "final_position": d.position}
            for d in drones
        ],
        "assignments": assignment_history,
        "timeline": timeline,
    }


def _mean(values: list[int]) -> float | None:
    return sum(values) / len(values) if values else None


def _count_trajectory_conflicts(drones: list[Drone]) -> int:
    conflicts = 0
    max_time = max((len(drone.trail) for drone in drones), default=0)
    for t in range(max_time):
        positions: set[Position] = set()
        moves: dict[tuple[Position, Position], int] = {}
        for drone in drones:
            if t >= len(drone.trail):
                continue
            pos = drone.trail[t]
            if pos in positions:
                conflicts += 1
            positions.add(pos)
            if t and drone.trail[t - 1] != pos:
                prev = drone.trail[t - 1]
                conflicts += moves.get((pos, prev), 0)
                moves[prev, pos] = moves.get((prev, pos), 0) + 1
    return conflicts


def save_json(result: dict[str, Any], path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(result, indent=2), encoding="utf-8")
