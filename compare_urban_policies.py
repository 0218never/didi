"""Same-input comparison of the 3D assignment solvers.

Supported policies are "python", "greedy", the optional "scipy" and "ortools"
solvers, and the market-based "auction" and "contract_net" policies.

One deterministic order trace is generated per seed and replayed with an
identical scene, fleet, configuration and start positions under each policy.
Only the assignment solver changes. The report includes a SHA-256 digest of the
input trace and checks that every engine recorded identical input order events.

Timings are local wall-clock observations from this machine, not guarantees.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import platform
import random
import time
from collections.abc import Mapping
from importlib.util import find_spec
from pathlib import Path

from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.urban import UrbanScene, demo_urban_scene
from drone_swarm_sim.urban_session import UrbanSimulationEngine

SOLVERS = ("python", "greedy", "scipy", "ortools", "auction", "contract_net")
REPORT_FIELDS = (
    "completed_tasks",
    "generated_tasks",
    "admission_rate",
    "completion_rate",
    "response_time_p95",
    "busy_utilization",
    "path_efficiency",
    "reassigned_tasks",
    "deadhead_distance_m",
    "loaded_distance_m",
    "reposition_distance_m",
    "route_failures",
    "astar_failures",
    "budget_exhaustions",
    "safety_holds",
    "trajectory_conflicts",
    "minimum_separation_m",
)
_NEIGHBORS = ((-1, 0, 0), (0, -1, 0), (0, 0, -1), (0, 0, 1), (0, 1, 0), (1, 0, 0))


def _load_scene(scene):
    if scene is None:
        return demo_urban_scene(20, 14), "demo_urban_scene(20, 14)"
    if isinstance(scene, UrbanScene):
        return scene, "UrbanScene"
    if isinstance(scene, Mapping):
        return UrbanScene.from_dict(scene), "mapping"
    if isinstance(scene, (str, Path)):
        path = Path(scene)
        return UrbanScene.from_dict(json.loads(path.read_text(encoding="utf-8"))), str(path)
    raise TypeError("scene must be None, an UrbanScene, a mapping, or a JSON path")


def _largest_free_component(planner):
    """Return sorted free voxels in the largest statically connected component."""
    free = [(x, y, z) for z in range(planner.nz) for y in range(planner.ny)
            for x in range(planner.nx) if not planner.is_occupied((x, y, z))]
    free_set, seen, best = set(free), set(), []
    for start in free:
        if start in seen:
            continue
        component, stack = [], [start]
        seen.add(start)
        while stack:
            cell = stack.pop()
            component.append(cell)
            x, y, z = cell
            for dx, dy, dz in _NEIGHBORS:
                nxt = (x + dx, y + dy, z + dz)
                if nxt in free_set and nxt not in seen:
                    seen.add(nxt)
                    stack.append(nxt)
        if len(component) > len(best):
            best = component
    return sorted(best)


def _schedule(bursts, ticks, drones, pending_limit):
    default = ((0, 2 * drones), (20, drones), (40, drones))
    raw = default if bursts is None else bursts
    schedule = {}
    for entry in raw:
        if not isinstance(entry, (tuple, list)) or len(entry) != 2:
            raise ValueError("bursts must be (tick, count) pairs")
        tick, count = entry
        if type(tick) is not int or type(count) is not int or tick < 0 or count < 0:
            raise ValueError("bursts must be nonnegative integer (tick, count) pairs")
        if tick >= ticks or count == 0:
            continue
        schedule[tick] = schedule.get(tick, 0) + count
    for tick, count in schedule.items():
        if count > pending_limit:
            raise ValueError(
                f"burst of {count} orders at tick {tick} exceeds pending_limit "
                f"{pending_limit}; use smaller bursts or a larger pending_limit")
    return tuple(sorted(schedule.items()))


def _build_trace(rng, endpoints, schedule):
    """Generate the shared order trace. Every fourth order starts at the hub."""
    trace, serial, hub = [], 0, endpoints[0]
    for tick, count in schedule:
        for _ in range(count):
            origin = hub if serial % 4 == 0 else rng.choice(endpoints)
            destination = rng.choice(endpoints)
            while destination == origin:
                destination = rng.choice(endpoints)
            trace.append({
                "task_id": serial,
                "effective_tick": tick,
                "origin": [int(v) for v in origin],
                "destination": [int(v) for v in destination],
                "priority": int(rng.randrange(3)),
            })
            serial += 1
    return trace


def _normalize_orders(rows):
    """Canonical order-event rows: task id, effective tick, endpoints, priority."""
    normalized = []
    for row in rows:
        normalized.append({
            "task_id": int(row["task_id"]),
            "effective_tick": int(row["effective_tick"]),
            "origin": [int(v) for v in row["origin"]],
            "destination": [int(v) for v in row["destination"]],
            "priority": int(row["priority"]),
        })
    return normalized


def _orders_digest(orders):
    payload = json.dumps(orders, sort_keys=True, separators=(",", ":")).encode("utf-8")
    return hashlib.sha256(payload).hexdigest()


def _percentile(values, fraction):
    if not values:
        return None
    ordered = sorted(values)
    return ordered[math.ceil(fraction * len(ordered)) - 1]


def run_comparison(seed=0, ticks=120, drones=10,
                   policies=("python", "greedy", "scipy"), scene=None,
                   voxel_size_m=2.0, max_altitude_m=16.0, *, planning_horizon=48,
                   max_wait=80, max_expansions=12000, queue_limit=None,
                   pending_limit=None, bursts=None, endpoint_count=24):
    """Run one shared order trace under each solver and return a report dict."""
    if type(ticks) is not int or ticks < 1:
        raise ValueError("ticks must be a positive integer")
    if type(drones) is not int or drones < 1:
        raise ValueError("drones must be a positive integer")
    policies = tuple(policies)
    if not policies:
        raise ValueError("at least one policy is required")
    if len(set(policies)) != len(policies):
        raise ValueError("policies must be unique")
    for policy in policies:
        if policy not in SOLVERS:
            raise ValueError(f"Unknown policy {policy!r}; choose from {SOLVERS}")
    queue_limit = 2 * drones if queue_limit is None else queue_limit
    if type(queue_limit) is not int or queue_limit < 1:
        raise ValueError("queue_limit must be a positive integer")
    pending_limit = max(32, 4 * queue_limit) if pending_limit is None else pending_limit
    if type(pending_limit) is not int or pending_limit < 1:
        raise ValueError("pending_limit must be a positive integer")
    if type(endpoint_count) is not int or endpoint_count < 2:
        raise ValueError("endpoint_count must be an integer of at least 2")

    scene_obj, scene_source = _load_scene(scene)
    schedule = _schedule(bursts, ticks, drones, pending_limit)

    # A template engine supplies deterministic starts and the free-voxel set.
    template_config = SimulationConfig(drone_count=drones, arrival_rate=0, seed=seed,
                                       queue_limit=queue_limit, max_wait=max_wait,
                                       planning_horizon=planning_horizon, solver="python")
    template = UrbanSimulationEngine(
        scene_obj, template_config, voxel_size_m=voxel_size_m,
        max_altitude_m=max_altitude_m, pending_limit=pending_limit,
        max_expansions=max_expansions)
    starts = list(template.starts)
    candidates = _largest_free_component(template.planner)
    if len(candidates) < 2:
        raise ValueError("scene needs at least two connected free voxels for endpoints")

    rng = random.Random(seed)
    endpoints = rng.sample(candidates, min(endpoint_count, len(candidates)))
    trace = _build_trace(rng, endpoints, schedule)
    trace_orders = _normalize_orders(trace)
    trace_sha256 = _orders_digest(trace_orders)

    orders_by_tick = {}
    for row in trace_orders:
        orders_by_tick.setdefault(row["effective_tick"], []).append(row)

    scipy_available = find_spec("scipy") is not None
    ortools_available = find_spec("ortools") is not None
    same_input_trace = True
    policy_reports = {}
    for policy in policies:
        if policy == "scipy" and not scipy_available:
            policy_reports[policy] = {
                "policy": policy,
                "skipped": True,
                "reason": ("SciPy is not installed; the optional scipy policy was "
                           "skipped. Install with "
                           "`python -m pip install -r requirements-scipy.txt`."),
                "input_trace_sha256": trace_sha256,
            }
            continue
        if policy == "ortools" and not ortools_available:
            policy_reports[policy] = {
                "policy": policy,
                "skipped": True,
                "reason": ("OR-Tools is not installed; the optional ortools policy "
                           "was skipped. Install with "
                           "`python -m pip install -r requirements-ortools.txt`."),
                "input_trace_sha256": trace_sha256,
            }
            continue
        config = SimulationConfig(
            drone_count=drones, arrival_rate=0, seed=seed, queue_limit=queue_limit,
            max_wait=max_wait, planning_horizon=planning_horizon, solver=policy)
        engine = UrbanSimulationEngine(
            scene_obj, config, starts=starts, voxel_size_m=voxel_size_m,
            max_altitude_m=max_altitude_m, pending_limit=pending_limit,
            max_expansions=max_expansions)
        if policy == "scipy":
            # Pay one-time module loading outside the timed tick loop.
            try:
                from scipy.optimize import linear_sum_assignment  # noqa: F401
            except ImportError as exc:
                policy_reports[policy] = {
                    "policy": policy,
                    "skipped": True,
                    "reason": str(exc),
                    "input_trace_sha256": trace_sha256,
                }
                continue
        if policy == "ortools":
            # Pay one-time module loading outside the timed tick loop.
            try:
                from drone_swarm_sim.ortools_policy import (  # noqa: F401
                    OrToolsAssignmentPolicy,
                )
            except ImportError as exc:
                policy_reports[policy] = {
                    "policy": policy,
                    "skipped": True,
                    "reason": ("OR-Tools is not installed; the optional ortools "
                               "policy was skipped. Install with "
                               "`python -m pip install -r "
                               "requirements-ortools.txt`."),
                    "input_trace_sha256": trace_sha256,
                }
                continue
        durations = []
        try:
            for tick in range(ticks):
                for row in orders_by_tick.get(tick, ()):
                    engine.add_order(row["origin"], row["destination"],
                                     task_id=row["task_id"], priority=row["priority"])
                started = time.perf_counter()
                engine.step()
                durations.append((time.perf_counter() - started) * 1000.0)
        except RuntimeError as exc:
            if policy == "scipy" and "scipy" in str(exc).lower():
                policy_reports[policy] = {
                    "policy": policy,
                    "skipped": True,
                    "reason": str(exc),
                    "input_trace_sha256": trace_sha256,
                }
                continue
            raise

        # The engine's recorded input order events must match the shared trace.
        input_orders = _normalize_orders(
            row for row in engine.session_log["inputs"] if row.get("type") == "order")
        if input_orders != trace_orders:
            same_input_trace = False
            raise AssertionError(
                f"input trace mismatch for policy {policy!r}: "
                f"{len(input_orders)} recorded order events vs {len(trace_orders)} scheduled")
        result = engine.result()
        record = {"policy": policy}
        record.update({name: result.get(name) for name in REPORT_FIELDS})
        record.update({
            "input_trace_sha256": trace_sha256,
            "input_trace_matches": True,
            "local_tick_ms_p95": _percentile(durations, 0.95),
            "local_tick_ms_max": max(durations) if durations else None,
            "timing_scope": ("local wall-clock per engine.step() on this machine, "
                             "including snapshot serialization; not a performance guarantee"),
        })
        policy_reports[policy] = record

    return {
        "schema_version": 1,
        "metadata": {
            "python": platform.python_version(),
            "platform": platform.platform(),
            "scipy_available": scipy_available,
            "ortools_available": ortools_available,
            "note": ("One deterministic seeded order trace is replayed under every "
                     "policy. Only the assignment solver differs. Timings are local."),
        },
        "config": {
            "seed": seed,
            "ticks": ticks,
            "drones": drones,
            "policies": list(policies),
            "voxel_size_m": voxel_size_m,
            "max_altitude_m": max_altitude_m,
            "queue_limit": queue_limit,
            "pending_limit": pending_limit,
            "max_wait": max_wait,
            "planning_horizon": planning_horizon,
            "max_expansions": max_expansions,
            "burst_schedule": [[tick, count] for tick, count in schedule],
            "endpoint_count": len(endpoints),
            "scene_source": scene_source,
            "scene": scene_obj.to_dict(),
        },
        "input_trace_sha256": trace_sha256,
        "input_trace": {
            "sha256": trace_sha256,
            "order_count": len(trace_orders),
            "digest_scope": "canonical order events: task_id, effective_tick, origin, destination, priority",
        },
        "same_input_trace": same_input_trace,
        "policies": policy_reports,
    }


def _fmt(value, digits=3):
    if value is None:
        return "n/a"
    if isinstance(value, float):
        return f"{value:.{digits}f}"
    return str(value)


def render_markdown(report):
    """Render a compact Markdown table for the report."""
    headers = [
        "Policy", "Completed", "Generated", "Admission", "Completion", "Resp p95",
        "Busy util", "Path eff", "Reassigned", "Deadhead m", "Loaded m",
        "Reposition m", "Route failures", "A* failures", "Budget exhaustions",
        "Safety holds", "Conflicts", "Min sep m", "Tick p95 ms", "Tick max ms", "Note",
    ]
    rows = ["| " + " | ".join(headers) + " |",
            "| " + " | ".join("---" for _ in headers) + " |"]
    for policy, record in report["policies"].items():
        if record.get("skipped"):
            cells = [policy] + ["n/a"] * (len(headers) - 2) + [f"skipped: {record['reason']}"]
        else:
            cells = [
                policy,
                _fmt(record["completed_tasks"]),
                _fmt(record["generated_tasks"]),
                _fmt(record["admission_rate"]),
                _fmt(record["completion_rate"]),
                _fmt(record["response_time_p95"]),
                _fmt(record["busy_utilization"]),
                _fmt(record["path_efficiency"]),
                _fmt(record["reassigned_tasks"]),
                _fmt(record["deadhead_distance_m"], 1),
                _fmt(record["loaded_distance_m"], 1),
                _fmt(record["reposition_distance_m"], 1),
                _fmt(record["route_failures"]),
                _fmt(record["astar_failures"]),
                _fmt(record["budget_exhaustions"]),
                _fmt(record["safety_holds"]),
                _fmt(record["trajectory_conflicts"]),
                _fmt(record["minimum_separation_m"], 2),
                _fmt(record["local_tick_ms_p95"], 2),
                _fmt(record["local_tick_ms_max"], 2),
                "",
            ]
        rows.append("| " + " | ".join(cells) + " |")
    lines = [
        "# Urban policy comparison (same input trace)",
        "",
        f"Input trace SHA-256: `{report['input_trace_sha256']}`",
        "",
        f"Same input trace across policies: {report['same_input_trace']}",
        "",
        *rows,
        "",
        "Timings are local wall-clock observations (per `engine.step()`, including "
        "snapshot serialization) and are not performance guarantees.",
        "",
    ]
    return "\n".join(lines)


def _write_reports(report, output):
    output = Path(output)
    json_path = output if output.suffix.lower() == ".json" else output.with_suffix(".json")
    md_path = output if output.suffix.lower() == ".md" else output.with_suffix(".md")
    json_path.parent.mkdir(parents=True, exist_ok=True)
    md_path.parent.mkdir(parents=True, exist_ok=True)
    json_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    md_path.write_text(render_markdown(report), encoding="utf-8")
    return json_path, md_path


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--ticks", type=int, default=120)
    parser.add_argument("--drones", type=int, default=10)
    parser.add_argument("--policies", default="python,greedy,scipy",
                        help=("comma-separated assignment solvers; choose from "
                              + ",".join(SOLVERS)))
    parser.add_argument("--scene", type=Path, default=None,
                        help="JSON path to an urban scene; default demo_urban_scene(20, 14)")
    parser.add_argument("--voxel-size", type=float, default=2.0)
    parser.add_argument("--max-altitude", type=float, default=16.0)
    parser.add_argument("--planning-horizon", type=int, default=48)
    parser.add_argument("--max-expansions", type=int, default=12000)
    parser.add_argument("--output", type=Path,
                        default=Path("outputs/urban_policy_comparison"))
    args = parser.parse_args(argv)
    policies = tuple(p.strip() for p in args.policies.split(",") if p.strip())
    if not policies:
        parser.error("--policies must name at least one solver")
    report = run_comparison(
        seed=args.seed, ticks=args.ticks, drones=args.drones, policies=policies,
        scene=args.scene, voxel_size_m=args.voxel_size,
        max_altitude_m=args.max_altitude, planning_horizon=args.planning_horizon,
        max_expansions=args.max_expansions)
    json_path, md_path = _write_reports(report, args.output)

    print(f"input trace SHA-256: {report['input_trace_sha256']} "
          f"(orders={report['input_trace']['order_count']}, "
          f"same_input_trace={report['same_input_trace']})")
    for policy, record in report["policies"].items():
        if record.get("skipped"):
            print(f"{policy}: skipped ({record['reason']})")
            continue
        print(f"{policy}: completed={record['completed_tasks']}/"
              f"{record['generated_tasks']} "
              f"admission={_fmt(record['admission_rate'])} "
              f"completion={_fmt(record['completion_rate'])} "
              f"reassigned={record['reassigned_tasks']} "
              f"local_tick_p95_ms={_fmt(record['local_tick_ms_p95'], 2)} "
              f"local_tick_max_ms={_fmt(record['local_tick_ms_max'], 2)}")
    print(f"report: {json_path}")
    print(f"table: {md_path}")
    return report


if __name__ == "__main__":
    main()
