"""Reproducible load comparisons. Timings exclude validation and JSON output."""

import argparse
from dataclasses import replace
from importlib.util import find_spec
from pathlib import Path
from time import perf_counter

from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.simulation import run_simulation, save_json


def validate(result: dict) -> None:
    cfg = result["config"]
    obstacles = set(result["grid"]["obstacles"])
    trails = [d["trail"] for d in result["drones"]]
    ticks = cfg["ticks"]
    if len(trails) != cfg["drone_count"] or any(len(t) != ticks + 1 for t in trails):
        raise ValueError("Incomplete fleet trajectory")
    for step in range(ticks + 1):
        occupied, moves = set(), set()
        for trail in trails:
            pos = trail[step]
            x, y = pos
            if not (0 <= x < cfg["width"] and 0 <= y < cfg["height"]) or pos in obstacles:
                raise ValueError(f"Invalid cell at step {step}")
            if pos in occupied:
                raise ValueError(f"Vertex conflict at step {step}")
            occupied.add(pos)
            if step:
                prev = trail[step - 1]
                if abs(x - prev[0]) + abs(y - prev[1]) > 1 or (pos, prev) in moves:
                    raise ValueError(f"Invalid move or edge swap at step {step}")
                moves.add((prev, pos))
    timeline = result["timeline"]
    if len(timeline) != ticks or result["summary"]["trajectory_conflicts"]:
        raise ValueError("Incomplete timeline or reported conflict")
    fields = ("waiting", "in_service", "completed", "expired", "rejected")
    for step, row in enumerate(timeline, 1):
        counts = [row[key] for key in fields]
        if row["time"] != step or min(counts) < 0 or sum(counts) != row["arrived"]:
            raise ValueError(f"Inconsistent task counts at step {step}")
    if len(result["tasks"]) != timeline[-1]["arrived"] or any(
        timeline[-1][key] != result["summary"][key + "_tasks"] for key in fields
    ):
        raise ValueError("Summary disagrees with final timeline")


def benchmark_cases(seeds: int | None) -> dict[str, SimulationConfig]:
    overload = SimulationConfig(drone_count=5, ticks=400, arrival_rate=.6, seed=7, queue_limit=0)
    if seeds is not None:
        profiles = {
            "fleet20": replace(overload, width=30, height=20, drone_count=20, arrival_rate=.3, ticks=300),
            "fleet10": replace(overload, drone_count=10, arrival_rate=.3),
            "fleet5": overload,
        }
        return {
            f"{name}_seed{seed}": replace(profile, seed=seed)
            for name, profile in profiles.items() for seed in range(seeds)
        }
    stress = SimulationConfig(width=24, height=18, drone_count=16, ticks=800, arrival_rate=.4, queue_limit=0)
    cases = {
        "default": SimulationConfig(),
        "stress": stress,
        "no_reuse": replace(stress, reuse_routes=False),
        "greedy": replace(stress, solver="greedy"),
        "overload": overload,
        "capped": replace(overload, queue_limit=32, resume_at=16),
        "large": SimulationConfig(width=40, height=30, drone_count=32, ticks=400, arrival_rate=.6, queue_limit=0),
    }
    if find_spec("scipy"):
        import scipy.optimize  # Exclude one-time module loading from timing.
        cases["scipy"] = replace(stress, solver="scipy")
    return cases


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", type=int, help="Sweep seeds 0 through N-1 for each of three fleet sizes")
    args = parser.parse_args()
    if args.seeds is not None and args.seeds <= 0:
        parser.error("--seeds must be positive")
    cases = benchmark_cases(args.seeds)
    report = {}
    for name, config in cases.items():
        start = perf_counter()
        result = run_simulation(config)
        elapsed = perf_counter() - start
        validate(result)
        summary = result["summary"]
        searches = summary.get("astar_searches", 0)
        failures = summary.get("astar_failures", 0)
        summary = dict(summary, astar_failure_rate=failures / searches if searches else 0.0)
        report[name] = dict(config=result["config"], seconds=round(elapsed, 6), summary=summary)
        print(f"{name:12} {elapsed:8.3f}s  completed {summary['completed_tasks']}/"
              f"{summary['generated_tasks']}  conflicts {summary['trajectory_conflicts']} "
              f"A* failures {failures}/{searches}", flush=True)
    save_json(report, Path("outputs/sweep.json" if args.seeds else "outputs/benchmark.json"))


if __name__ == "__main__":
    main()
