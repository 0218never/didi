"""Read-only probe: rerun published benchmark configs and recompute capacity metrics."""
from __future__ import annotations

import json
import statistics
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from drone_swarm_sim.models import SimulationConfig  # noqa: E402
from drone_swarm_sim.simulation import run_simulation  # noqa: E402


def p95(values):
    if not values:
        return None
    values = sorted(values)
    idx = min(len(values) - 1, int(round(0.95 * (len(values) - 1))))
    return values[idx]


def probe(name, **cfg):
    config = SimulationConfig(**cfg)
    t0 = time.perf_counter()
    result = run_simulation(config)
    wall = time.perf_counter() - t0
    tasks = result["tasks"]
    summary = result["summary"]
    waits = [t["pickup_time"] - t["arrival_time"] for t in tasks if t["pickup_time"] is not None]
    done = [t for t in tasks if t["completion_time"] is not None]
    total_moves = sum(len(d["trail"]) - 1 for d in result["drones"])
    record = {
        "name": name,
        "cfg": {"w": cfg.get("width"), "h": cfg.get("height"), "drones": cfg.get("drone_count"),
                "ticks": cfg.get("ticks"), "rate": cfg.get("arrival_rate"), "seed": cfg.get("seed")},
        "wall_s": round(wall, 3),
        "arrivals": summary["generated_tasks"],
        "done": summary["completed_tasks"],
        "completion_rate": round(summary["completion_rate"], 4),
        "mean_wait_all_picked": round(summary["mean_pickup_response_time_all_picked_up"], 2)
        if summary["mean_pickup_response_time_all_picked_up"] is not None else None,
        "p95_wait_all_picked": p95(waits),
        "fails": summary["route_planning_failures"],
        "conflicts": summary["trajectory_conflicts"],
        "actual_task_distance": summary["actual_task_distance"],
        "shortest_task_distance": summary["shortest_task_distance"],
        "total_drone_moves": total_moves,
        "fleet_capacity_moves": cfg.get("drone_count") * cfg.get("ticks"),
        "sum_delivery_shortest_all": sum(t["delivery_shortest_length"] for t in tasks),
        "sum_delivery_shortest_done": sum(t["delivery_shortest_length"] for t in done),
        "sum_pickup_shortest_all": sum(t["pickup_shortest_length"] for t in tasks),
        "sum_actual_pickup": sum(t["pickup_path_length"] for t in done),
        "sum_actual_delivery": sum(t["delivery_path_length"] for t in done),
    }
    print(json.dumps(record), flush=True)
    return record


if __name__ == "__main__":
    records = []
    records.append(probe("default_R1", width=16, height=12, drone_count=5, ticks=240, arrival_rate=0.12, seed=7))
    records.append(probe("R5_collision", width=16, height=12, drone_count=10, ticks=400, arrival_rate=0.3, seed=7))
    records.append(probe("R6_capacity", width=16, height=12, drone_count=5, ticks=400, arrival_rate=0.6, seed=7))
    records.append(probe("P_seed7_120", width=30, height=20, drone_count=10, ticks=120, arrival_rate=0.3, seed=7))
    records.append(probe("P_seed3_120", width=30, height=20, drone_count=10, ticks=120, arrival_rate=0.3, seed=3))
    out = Path(__file__).with_name("probe_runs.json")
    out.write_text(json.dumps(records, indent=2), encoding="utf-8")
    print("WROTE", out)
