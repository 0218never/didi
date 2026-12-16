"""Profiling probe: where does planning time go, and what could reuse save?

Patches simulation.plan_fleet with an instrumented copy (same algorithm) and wraps
planner.plan_path to attribute time per planning round. No project files changed.
"""
from __future__ import annotations

import json
import sys
import time
from collections import Counter, defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

import drone_swarm_sim.planner as planner  # noqa: E402
import drone_swarm_sim.simulation as simulation  # noqa: E402
from drone_swarm_sim.models import SimulationConfig  # noqa: E402

orig_plan_path = planner.plan_path

stats = {
    "calls": 0, "failed_calls": 0, "plan_time": 0.0,
    "calls_by_round": Counter(), "time_by_round": defaultdict(float),
    "fail_by_round": Counter(),
}
current_round = 0


def timed_plan_path(grid, start, goal, horizon, vertices, edges, drone_id):
    global current_round
    t0 = time.perf_counter()
    route = orig_plan_path(grid, start, goal, horizon, vertices, edges, drone_id)
    elapsed = time.perf_counter() - t0
    stats["calls"] += 1
    stats["plan_time"] += elapsed
    stats["calls_by_round"][current_round] += 1
    stats["time_by_round"][current_round] += elapsed
    if route is None:
        stats["failed_calls"] += 1
        stats["fail_by_round"][current_round] += 1
    return route


planner.plan_path = timed_plan_path


def instrumented_plan_fleet(drones, tasks, grid, now, horizon):
    global current_round
    active = [d for d in drones if d.task_id is not None]
    active.sort(key=lambda d: (-d.waiting_steps, tasks[d.task_id].arrival_time, d.drone_id))
    failed: set[int] = set()
    rounds = 0
    while True:
        current_round = rounds
        vertices = {}
        edges = {}
        plans = {}
        for drone in drones:
            vertices[(0, drone.position)] = drone.drone_id
            if drone.task_id is None or drone.drone_id in failed:
                for t in range(1, horizon + 1):
                    vertices[(t, drone.position)] = drone.drone_id
        newly_failed = set()
        for drone in active:
            if drone.drone_id in failed:
                plans[drone.drone_id] = [drone.position] * (horizon + 1)
                continue
            task = tasks[drone.task_id]
            goal = task.destination if drone.picked_up else task.origin
            route = planner.plan_path(grid, drone.position, goal, horizon, vertices, edges, drone.drone_id)
            if route is None:
                newly_failed.add(drone.drone_id)
                continue
            plans[drone.drone_id] = route
            for t in range(1, len(route)):
                vertices[(t, route[t])] = drone.drone_id
                edges[(t, route[t - 1], route[t])] = drone.drone_id
        if not newly_failed:
            stats["rounds_hist"][rounds + 1] += 1
            return failed, plans
        failed.update(newly_failed)
        rounds += 1


stats["rounds_hist"] = Counter()
simulation.plan_fleet = instrumented_plan_fleet


def run(name, **cfg):
    global current_round
    for key in ("calls", "failed_calls", "plan_time"):
        stats[key] = 0
    stats["calls_by_round"].clear()
    stats["time_by_round"].clear()
    stats["fail_by_round"].clear()
    stats["rounds_hist"].clear()
    current_round = 0
    config = SimulationConfig(**cfg)
    t0 = time.perf_counter()
    result = simulation.run_simulation(config)
    wall = time.perf_counter() - t0
    active_ticks = sum(1 for a in result["assignments"])
    rec = {
        "name": name, "cfg": cfg, "wall_s": round(wall, 2),
        "fails": result["summary"]["route_planning_failures"],
        "conflicts": result["summary"]["trajectory_conflicts"],
        "arrivals": result["summary"]["generated_tasks"],
        "done": result["summary"]["completed_tasks"],
        "calls": stats["calls"], "failed_calls": stats["failed_calls"],
        "plan_time_s": round(stats["plan_time"], 2),
        "share": round(stats["plan_time"] / wall, 3) if wall else None,
        "ms_per_call": round(1000 * stats["plan_time"] / stats["calls"], 2) if stats["calls"] else None,
        "round_calls": dict(stats["calls_by_round"]),
        "round_time": {k: round(v, 2) for k, v in stats["time_by_round"].items()},
        "round_fails": dict(stats["fail_by_round"]),
        "ticks_by_rounds": dict(stats["rounds_hist"]),
    }
    print(json.dumps(rec), flush=True)
    return rec


if __name__ == "__main__":
    out = []
    out.append(run("profile_30x20_10_120_seed3", width=30, height=20, drone_count=10,
                   ticks=120, arrival_rate=0.3, seed=3))
    out.append(run("profile_30x20_20_300_seed3", width=30, height=20, drone_count=20,
                   ticks=300, arrival_rate=0.3, seed=3))
    Path(__file__).with_name("probe_planning.json").write_text(json.dumps(out, indent=2), encoding="utf-8")
    print("WROTE probe_planning.json")
