"""Per-call cost probe: are FAILED searches the cost driver, or every per-tick replan?

Records every plan_path call's success flag and elapsed, split by success.
"""
from __future__ import annotations

import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

import drone_swarm_sim.planner as planner  # noqa: E402
import drone_swarm_sim.simulation as simulation  # noqa: E402
from drone_swarm_sim.models import SimulationConfig  # noqa: E402

orig = planner.plan_path
records = []  # (success: bool, ms: float)


def timed(grid, start, goal, horizon, vertices, edges, drone_id):
    t0 = time.perf_counter()
    route = orig(grid, start, goal, horizon, vertices, edges, drone_id)
    records.append((route is not None, (time.perf_counter() - t0) * 1000))
    return route


planner.plan_path = timed

config = SimulationConfig(width=30, height=20, drone_count=20, ticks=300, arrival_rate=0.3, seed=3)
t0 = time.perf_counter()
result = simulation.run_simulation(config)
wall = time.perf_counter() - t0

succ = [ms for ok, ms in records if ok]
fail = [ms for ok, ms in records if not ok]
out = {
    "wall_s": round(wall, 2),
    "calls": len(records),
    "n_fail": len(fail), "n_succ": len(succ),
    "sum_succ_ms": round(sum(succ)), "sum_fail_ms": round(sum(fail)),
    "mean_succ_ms": round(sum(succ) / len(succ), 2) if succ else None,
    "mean_fail_ms": round(sum(fail) / len(fail), 2) if fail else None,
    "max_fail_ms": round(max(fail), 2) if fail else None,
    "max_succ_ms": round(max(succ), 2) if succ else None,
    "p50_fail_ms": round(sorted(fail)[len(fail) // 2], 2) if fail else None,
    "p90_fail_ms": round(sorted(fail)[int(len(fail) * 0.9)], 2) if fail else None,
    "fails": result["summary"]["route_planning_failures"],
    "conflicts": result["summary"]["trajectory_conflicts"],
}
print(json.dumps(out, indent=2))
Path(__file__).with_name("probe_percall.json").write_text(json.dumps(out, indent=2), encoding="utf-8")
