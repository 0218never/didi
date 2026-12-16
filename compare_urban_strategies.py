"""Deterministic comparison of urban assignment policies, fleet planners and features.

The script reuses the real city scenes in ``scenarios/`` and replays one shared,
seeded order trace per experiment group. It compares:

* assignment policies (``python``, ``greedy``, ``auction``, ``contract_net``,
  ``stable_matching`` and the optional ``scipy``/``ortools`` solvers),
* the two registered fleet planners (``space_time_astar`` and
  ``prioritized_astar``),
* feature presets (baseline, basic resource model, ride-hailing pricing and
  deadline/penalty risk).

Only the requested component changes inside a group; the scene, fleet, trace and
all other settings are held fixed. Timings are local wall-clock observations
from this machine and are not performance guarantees. This script is an
analysis/documentation tool: it does not change simulation defaults or
algorithms.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import platform
import random
import time
from importlib.util import find_spec
from pathlib import Path

from compare_urban_policies import _largest_free_component, _load_scene, _percentile
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.policies import (assignment_policy_names,
                                      fleet_planner_names)
from drone_swarm_sim.pricing import pricing_model_names
from drone_swarm_sim.resources import resource_model_names
from drone_swarm_sim.urban import UrbanScene
from drone_swarm_sim.urban_session import UrbanSimulationEngine

SCHEMA_VERSION = 1
DEFAULT_SCENES = ("scenarios/source_city.json", "scenarios/delft.json")
ASSIGNMENT_POLICIES = ("python", "greedy", "auction", "contract_net",
                       "stable_matching", "scipy", "ortools")
FLEET_PLANNERS = ("space_time_astar", "prioritized_astar")
RISK_AWARE_SOLVERS = ("auction", "contract_net", "stable_matching")

#: Sensible default voxel/altitude settings for the shipped real city scenes.
SCENE_DIMENSIONS = {
    "source_city.json": (5.0, 150.0),
    "delft.json": (5.0, 50.0),
}

REPORT_FIELDS = (
    "completed_tasks",
    "generated_tasks",
    "admission_rate",
    "completion_rate",
    "revenue",
    "penalties",
    "net_profit",
    "late_completed_tasks",
    "penalized_tasks",
    "resource_holds",
    "resource_infeasible_pairs",
    "safety_holds",
    "separation_conflicts",
    "trajectory_conflicts",
    "minimum_separation_m",
    "route_failures",
    "astar_failures",
    "budget_exhaustions",
    "reassigned_tasks",
    "response_time_p95",
    "busy_utilization",
    "path_efficiency",
    "deadhead_distance_m",
    "loaded_distance_m",
    "reposition_distance_m",
    "expired_tasks",
    "rejected_tasks",
    "waiting_tasks",
    "in_service_tasks",
    "ticks",
)

TIMING_SCOPE = (
    "local wall-clock per engine.step() on this machine, including snapshot "
    "serialization; not a performance guarantee"
)


def _scene_name(scene_source):
    if isinstance(scene_source, (str, Path)):
        return Path(scene_source).name
    return "inline_scene"


def _resolve_dimensions(scene_source, voxel_size_m, max_altitude_m):
    preset = SCENE_DIMENSIONS.get(_scene_name(scene_source))
    voxel = voxel_size_m if voxel_size_m is not None else (preset[0] if preset else None)
    altitude = (max_altitude_m if max_altitude_m is not None
                else (preset[1] if preset else None))
    if voxel is None or altitude is None:
        raise ValueError(
            "No default voxel/altitude for scene "
            f"{_scene_name(scene_source)!r}; pass --voxel-size and --max-altitude")
    for name, value in (("voxel_size_m", voxel), ("max_altitude_m", altitude)):
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be a finite positive number")
    return float(voxel), float(altitude)


def _default_schedule(orders, ticks):
    """Spread orders across a few early bursts so most can complete."""
    if type(orders) is not int or orders < 1:
        raise ValueError("orders must be a positive integer")
    if type(ticks) is not int or ticks < 1:
        raise ValueError("ticks must be a positive integer")
    positions = sorted({0, max(0, ticks // 16), max(0, ticks // 8),
                        max(0, 3 * ticks // 16)})
    positions = [tick for tick in positions if tick < ticks] or [0]
    base, remainder = divmod(orders, len(positions))
    schedule = []
    for index, tick in enumerate(positions):
        count = base + (1 if index < remainder else 0)
        if count:
            schedule.append((tick, count))
    return tuple(schedule)


def _build_trace(rng, endpoints, schedule, *, voxel_size_m):
    """Generate the shared order trace used by every run in a group.

    Orders carry priority, reward, weight, deadline and late-penalty fields so
    the economic, resource and risk features are exercised. Every fourth order
    starts at the hub, like ``compare_urban_policies.py``.
    """
    trace, serial, hub = [], 0, endpoints[0]
    for tick, count in schedule:
        for _ in range(count):
            origin = hub if serial % 4 == 0 else rng.choice(endpoints)
            destination = rng.choice(endpoints)
            while destination == origin:
                destination = rng.choice(endpoints)
            manhattan = sum(abs(a - b) for a, b in zip(origin, destination))
            priority = int(rng.randrange(3))
            weight_kg = round(rng.uniform(0.5, 6.0), 2)
            distance_m = manhattan * voxel_size_m
            reward = round(5.0 + 0.2 * distance_m + 2.0 * weight_kg
                           + 0.2 * priority, 2)
            if serial % 3 == 0:
                # Tight deadlines make late-penalty risk observable.
                deadline_ticks = max(6, manhattan + rng.randrange(0, 8))
            else:
                deadline_ticks = max(10, int(1.5 * manhattan)
                                     + rng.randrange(8, 25))
            late_penalty = round(max(1.0, reward * rng.uniform(0.25, 0.75)), 2)
            trace.append({
                "task_id": serial,
                "effective_tick": tick,
                "origin": [int(v) for v in origin],
                "destination": [int(v) for v in destination],
                "priority": priority,
                "reward": reward,
                "weight_kg": weight_kg,
                "deadline_ticks": int(deadline_ticks),
                "late_penalty": late_penalty,
            })
            serial += 1
    return trace


def _normalize_orders(rows):
    """Canonical order rows including the economic/risk fields."""
    normalized = []
    for row in rows:
        normalized.append({
            "task_id": int(row["task_id"]),
            "effective_tick": int(row["effective_tick"]),
            "origin": [int(v) for v in row["origin"]],
            "destination": [int(v) for v in row["destination"]],
            "priority": int(row["priority"]),
            "reward": float(row.get("reward", 0.0)),
            "weight_kg": float(row.get("weight_kg", 0.0)),
            "deadline_ticks": (None if row.get("deadline_ticks") is None
                               else int(row["deadline_ticks"])),
            "late_penalty": float(row.get("late_penalty", 0.0)),
        })
    return normalized


def _orders_digest(orders):
    payload = json.dumps(orders, sort_keys=True, separators=(",", ":")).encode("utf-8")
    return hashlib.sha256(payload).hexdigest()


def _trace_matches(recorded, expected, *, reprices_reward):
    """Check that recorded input orders are the shared trace.

    A non-manual pricing model legitimately replaces each order's reward at
    admission. The non-reward fields must always match exactly; the reward must
    also match unless repricing is enabled.
    """
    if len(recorded) != len(expected):
        return False
    for got, want in zip(recorded, expected):
        for key in ("task_id", "effective_tick", "origin", "destination",
                    "priority", "weight_kg", "deadline_ticks", "late_penalty"):
            if got[key] != want[key]:
                return False
        if not reprices_reward:
            if not math.isclose(got["reward"], want["reward"],
                                rel_tol=0.0, abs_tol=1e-9):
                return False
    return True


def _rewards_preserved(recorded, expected):
    if len(recorded) != len(expected):
        return False
    return all(math.isclose(got["reward"], want["reward"],
                            rel_tol=0.0, abs_tol=1e-9)
               for got, want in zip(recorded, expected))


def _trace_summary(orders):
    return {
        "total_supplied_reward": round(sum(row["reward"] for row in orders), 6),
        "total_weight_kg": round(sum(row["weight_kg"] for row in orders), 6),
        "orders_with_deadline": sum(row["deadline_ticks"] is not None for row in orders),
        "orders_with_late_penalty": sum(row["late_penalty"] > 0 for row in orders),
        "min_deadline_ticks": min((row["deadline_ticks"] for row in orders
                                   if row["deadline_ticks"] is not None), default=None),
        "max_deadline_ticks": max((row["deadline_ticks"] for row in orders
                                   if row["deadline_ticks"] is not None), default=None),
        "weights_over_default_capacity_kg": sum(row["weight_kg"] > 5.0 for row in orders),
    }


def _optional_solver_status():
    scipy_available = find_spec("scipy") is not None
    ortools_available = find_spec("ortools") is not None
    status = {
        "scipy": {"available": scipy_available},
        "ortools": {"available": ortools_available},
    }
    if not scipy_available:
        status["scipy"]["skip_reason"] = (
            "SciPy is not installed; install with "
            "`python -m pip install -r requirements-scipy.txt`")
    if not ortools_available:
        status["ortools"]["skip_reason"] = (
            "OR-Tools is not installed; install with "
            "`python -m pip install -r requirements-ortools.txt`")
    return status


def _variant_skip_reason(variant, *, registry):
    """Return a skip reason for optional/missing components, else None."""
    policy = variant["solver"]
    if policy == "scipy":
        if not registry["scipy"]["available"]:
            return registry["scipy"]["skip_reason"]
        try:
            from scipy.optimize import linear_sum_assignment  # noqa: F401
        except ImportError as exc:
            return f"SciPy could not be imported: {exc}"
        if policy not in assignment_policy_names():
            return "SciPy assignment policy is not registered"
    elif policy == "ortools":
        if not registry["ortools"]["available"]:
            return registry["ortools"]["skip_reason"]
        try:
            from drone_swarm_sim.ortools_policy import (  # noqa: F401
                OrToolsAssignmentPolicy,
            )
        except ImportError as exc:
            return f"OR-Tools could not be imported: {exc}"
        if policy not in assignment_policy_names():
            return "OR-Tools assignment policy is not registered"
    elif policy not in assignment_policy_names():
        return (f"Unknown assignment policy {policy!r}; registered: "
                f"{assignment_policy_names()}")
    if variant["fleet_planner"] not in fleet_planner_names():
        return (f"Unknown fleet planner {variant['fleet_planner']!r}; registered: "
                f"{fleet_planner_names()}")
    if variant["resource_model"] not in resource_model_names():
        return (f"Unknown resource model {variant['resource_model']!r}; registered: "
                f"{resource_model_names()}")
    if variant["pricing_model"] not in pricing_model_names():
        return (f"Unknown pricing model {variant['pricing_model']!r}; registered: "
                f"{pricing_model_names()}")
    return None


def _run_variant(scene_obj, trace_orders, orders_by_tick,
                 variant, *, seed, ticks, drones, voxel_size_m, max_altitude_m,
                 planning_horizon, max_expansions, queue_limit, pending_limit,
                 max_wait, starts, verify_replay):
    """Run one engine configuration over the shared trace and return a record."""
    label = variant["label"]
    policy = variant["solver"]
    config = SimulationConfig(
        drone_count=drones, arrival_rate=0, seed=seed, queue_limit=queue_limit,
        max_wait=max_wait, planning_horizon=planning_horizon, solver=policy)
    engine = UrbanSimulationEngine(
        scene_obj, config, starts=starts, voxel_size_m=voxel_size_m,
        max_altitude_m=max_altitude_m, pending_limit=pending_limit,
        max_expansions=max_expansions,
        fleet_planner=variant["fleet_planner"],
        resource_model=variant["resource_model"],
        pricing_model=variant["pricing_model"],
        admission_policy="hysteresis", trajectory="linear", dynamics="none",
        collision_model="voxel")
    reprices_reward = variant["pricing_model"] != "manual"
    durations = []
    for tick in range(ticks):
        for row in orders_by_tick.get(tick, ()):
            engine.add_order(
                row["origin"], row["destination"], task_id=row["task_id"],
                priority=row["priority"], reward=row["reward"],
                deadline_ticks=row["deadline_ticks"],
                late_penalty=row["late_penalty"], weight_kg=row["weight_kg"])
        started = time.perf_counter()
        engine.step()
        durations.append((time.perf_counter() - started) * 1000.0)

    recorded = _normalize_orders(
        row for row in engine.session_log["inputs"] if row.get("type") == "order")
    if not _trace_matches(recorded, trace_orders, reprices_reward=reprices_reward):
        raise AssertionError(
            f"input trace mismatch for run {label!r}: "
            f"{len(recorded)} recorded order events vs {len(trace_orders)} scheduled")
    result = engine.result()
    record = {
        "label": label,
        "parameters": {
            "solver": policy,
            "fleet_planner": variant["fleet_planner"],
            "resource_model": variant["resource_model"],
            "pricing_model": variant["pricing_model"],
            "seed": seed,
            "ticks": ticks,
            "drones": drones,
            "orders": len(trace_orders),
            "voxel_size_m": voxel_size_m,
            "max_altitude_m": max_altitude_m,
            "planning_horizon": planning_horizon,
            "max_expansions": max_expansions,
            "queue_limit": queue_limit,
            "pending_limit": pending_limit,
            "max_wait": max_wait,
        },
        "note": variant.get("note", ""),
        "input_trace_sha256": _orders_digest(trace_orders),
        "recorded_input_trace_sha256": _orders_digest(recorded),
        "input_trace_matches": True,
        "supplied_rewards_preserved": _rewards_preserved(recorded, trace_orders),
        "reward_repriced_by_pricing_model": reprices_reward,
        "recorded_order_count": len(recorded),
        "local_tick_ms_p95": _percentile(durations, 0.95),
        "local_tick_ms_max": max(durations) if durations else None,
        "local_tick_ms_mean": (sum(durations) / len(durations)
                               if durations else None),
        "timing_scope": TIMING_SCOPE,
    }
    record.update({name: result.get(name) for name in REPORT_FIELDS})
    if verify_replay:
        log = engine.session_log
        clone = UrbanSimulationEngine.from_session_log(log)
        clone_result = clone.result()
        same_result = (json.dumps(clone_result, sort_keys=True, default=str)
                       == json.dumps(result, sort_keys=True, default=str))
        same_events = clone.event_log == engine.event_log
        record.update({
            "replay_verified": bool(same_result and same_events),
            "replay_result_matches": same_result,
            "replay_events_match": same_events,
        })
    return record


def _run_group(scene_obj, trace_orders, orders_by_tick,
               group, *, seed, ticks, drones, voxel_size_m, max_altitude_m,
               planning_horizon, max_expansions, queue_limit, pending_limit,
               max_wait, starts, verify_first=False):
    """Run every variant in a group with one shared trace."""
    registry = _optional_solver_status()
    trace_sha256 = _orders_digest(trace_orders)
    runs = {}
    same_trace = True
    verified = False
    for variant in group["variants"]:
        label = variant["label"]
        skip_reason = _variant_skip_reason(variant, registry=registry)
        if skip_reason is not None:
            runs[label] = {
                "label": label,
                "parameters": {
                    "solver": variant["solver"],
                    "fleet_planner": variant["fleet_planner"],
                    "resource_model": variant["resource_model"],
                    "pricing_model": variant["pricing_model"],
                },
                "note": variant.get("note", ""),
                "skipped": True,
                "reason": skip_reason,
                "input_trace_sha256": trace_sha256,
            }
            continue
        record = _run_variant(
            scene_obj, trace_orders, orders_by_tick,
            variant, seed=seed, ticks=ticks, drones=drones,
            voxel_size_m=voxel_size_m, max_altitude_m=max_altitude_m,
            planning_horizon=planning_horizon, max_expansions=max_expansions,
            queue_limit=queue_limit, pending_limit=pending_limit,
            max_wait=max_wait, starts=starts,
            verify_replay=verify_first and not verified)
        if record.get("replay_verified"):
            verified = True
        if record["input_trace_sha256"] != trace_sha256 or not record["input_trace_matches"]:
            same_trace = False
        runs[label] = record
    return {
        "id": group["id"],
        "description": group["description"],
        "changes": group["changes"],
        "seed": seed,
        "config": {
            "seed": seed,
            "ticks": ticks,
            "drones": drones,
            "orders": len(trace_orders),
            "voxel_size_m": voxel_size_m,
            "max_altitude_m": max_altitude_m,
            "planning_horizon": planning_horizon,
            "max_expansions": max_expansions,
            "queue_limit": queue_limit,
            "pending_limit": pending_limit,
            "max_wait": max_wait,
            "distinct_endpoints_in_trace": len(
                {tuple(row["origin"]) for row in trace_orders}
                | {tuple(row["destination"]) for row in trace_orders}),
        },
        "input_trace": {
            "sha256": trace_sha256,
            "order_count": len(trace_orders),
            "digest_scope": ("canonical order events: task_id, effective_tick, origin, "
                             "destination, priority, reward, weight_kg, deadline_ticks, "
                             "late_penalty"),
            "summary": _trace_summary(trace_orders),
            "orders": trace_orders,
        },
        "same_input_trace": same_trace,
        "runs": runs,
    }, verified


def _group_specs(assignment_policies, fleet_planners, include_features):
    default_planner = ("space_time_astar" if "space_time_astar" in fleet_planners
                       else fleet_planners[0])
    default_solver = ("python" if "python" in assignment_policies
                      else assignment_policies[0])
    specs = [{
        "id": "assignment_policies",
        "description": ("Assignment-policy comparison with a fixed space-time "
                        "fleet planner and manual pricing."),
        "changes": ("Only the assignment solver changes. Scene, fleet, shared "
                    "trace and feature settings are identical."),
        "variants": [
            {
                "label": policy,
                "solver": policy,
                "fleet_planner": default_planner,
                "resource_model": "none",
                "pricing_model": "manual",
                "note": "assignment solver: " + policy,
            }
            for policy in assignment_policies
        ],
    }]
    if fleet_planners:
        specs.append({
            "id": "path_planners",
            "description": ("Fleet path-planner comparison with a fixed "
                            f"assignment solver ({default_solver})."),
            "changes": ("Only the fleet planner changes. Scene, fleet, shared "
                        "trace and feature settings are identical."),
            "variants": [
                {
                    "label": planner,
                    "solver": default_solver,
                    "fleet_planner": planner,
                    "resource_model": "none",
                    "pricing_model": "manual",
                    "note": "fleet planner: " + planner,
                }
                for planner in fleet_planners
            ],
        })
    if include_features:
        risk_solver = next((name for name in RISK_AWARE_SOLVERS
                            if name in assignment_policy_names()), None)
        variants = [
            {
                "label": "baseline",
                "solver": default_solver,
                "fleet_planner": default_planner,
                "resource_model": "none",
                "pricing_model": "manual",
                "note": "manual rewards and no resource layer",
            },
            {
                "label": "basic_resource",
                "solver": default_solver,
                "fleet_planner": default_planner,
                "resource_model": "basic",
                "pricing_model": "manual",
                "note": "adds the basic payload/battery resource layer",
            },
            {
                "label": "ride_hailing_pricing",
                "solver": default_solver,
                "fleet_planner": default_planner,
                "resource_model": "none",
                "pricing_model": "ride_hailing",
                "note": "adds ride-hailing pricing; supplied rewards are replaced at admission",
            },
            {
                "label": "deadline_penalty_risk",
                "solver": risk_solver or default_solver,
                "fleet_planner": default_planner,
                "resource_model": "none",
                "pricing_model": "manual",
                "note": ("shared trace already carries deadlines/penalties; because only "
                         "optional market/game policies read deadline risk, the risk "
                         "variant switches to a risk-aware solver"),
            },
        ]
        specs.append({
            "id": "feature_presets",
            "description": ("Feature-preset comparison: baseline, basic resource "
                            "model, ride-hailing pricing and deadline/penalty risk."),
            "changes": ("Planner is fixed. Resource and pricing presets keep the "
                        "assignment solver fixed; deadline risk is only read by the "
                        "optional market/game solvers, so the risk variant switches "
                        "the assignment solver to a risk-aware policy."),
            "variants": variants,
        })
    return specs


def run_strategy_comparison(scenes=None, *, seeds=(0,), ticks=80, drones=4,
                            orders=16, voxel_size_m=None, max_altitude_m=None,
                            planning_horizon=48, max_expansions=12000,
                            queue_limit=None, pending_limit=None, max_wait=80,
                            endpoint_count=16,
                            assignment_policies=ASSIGNMENT_POLICIES,
                            fleet_planners=FLEET_PLANNERS,
                            include_features=True, verify_replay=True):
    """Run the comparison over the given scenes and seeds and return a report."""
    if scenes is None:
        scenes = DEFAULT_SCENES
    if isinstance(scenes, (str, Path, UrbanScene)):
        scenes = [scenes]
    scenes = list(scenes)
    if not scenes:
        raise ValueError("at least one scene is required")
    seeds = tuple(seeds)
    if not seeds:
        raise ValueError("at least one seed is required")
    for seed in seeds:
        if type(seed) is not int or seed < 0:
            raise ValueError("seeds must be nonnegative integers")
    if type(ticks) is not int or ticks < 1:
        raise ValueError("ticks must be a positive integer")
    if type(drones) is not int or drones < 1:
        raise ValueError("drones must be a positive integer")
    if type(orders) is not int or orders < 1:
        raise ValueError("orders must be a positive integer")
    if type(endpoint_count) is not int or endpoint_count < 2:
        raise ValueError("endpoint_count must be an integer of at least 2")
    assignment_policies = tuple(assignment_policies)
    fleet_planners = tuple(fleet_planners)
    if not assignment_policies:
        raise ValueError("at least one assignment policy is required")
    if len(set(assignment_policies)) != len(assignment_policies):
        raise ValueError("assignment policies must be unique")
    if len(set(fleet_planners)) != len(fleet_planners):
        raise ValueError("fleet planners must be unique")
    queue_limit = 2 * drones if queue_limit is None else queue_limit
    if type(queue_limit) is not int or queue_limit < 1:
        raise ValueError("queue_limit must be a positive integer")
    pending_limit = max(32, 4 * queue_limit) if pending_limit is None else pending_limit
    if type(pending_limit) is not int or pending_limit < 1:
        raise ValueError("pending_limit must be a positive integer")
    if max_wait is not None and (type(max_wait) is not int or max_wait < 1):
        raise ValueError("max_wait must be a positive integer or None")
    schedule = _default_schedule(orders, ticks)
    if any(count > pending_limit for _, count in schedule):
        raise ValueError(
            f"order burst exceeds pending_limit {pending_limit}; reduce --orders "
            "or raise pending_limit")
    specs = _group_specs(assignment_policies, fleet_planners, include_features)

    scene_reports = []
    for scene_source in scenes:
        scene_obj, source_label = _load_scene(scene_source)
        voxel, altitude = _resolve_dimensions(scene_source, voxel_size_m,
                                              max_altitude_m)
        template_config = SimulationConfig(
            drone_count=drones, arrival_rate=0, seed=seeds[0],
            queue_limit=queue_limit, max_wait=max_wait,
            planning_horizon=planning_horizon, solver="python")
        template = UrbanSimulationEngine(
            scene_obj, template_config, voxel_size_m=voxel,
            max_altitude_m=altitude, pending_limit=pending_limit,
            max_expansions=max_expansions)
        starts = list(template.starts)
        candidates = _largest_free_component(template.planner)
        if len(candidates) < 2:
            raise ValueError(
                f"scene {source_label!r} needs at least two connected free voxels")
        experiments = []
        for seed in seeds:
            rng = random.Random(seed)
            endpoints = rng.sample(candidates,
                                   min(endpoint_count, len(candidates)))
            trace = _build_trace(rng, endpoints, schedule, voxel_size_m=voxel)
            trace_orders = _normalize_orders(trace)
            orders_by_tick = {}
            for row in trace_orders:
                orders_by_tick.setdefault(row["effective_tick"], []).append(row)
            verify_left = verify_replay
            for spec in specs:
                experiment, verified = _run_group(
                    scene_obj, trace_orders, orders_by_tick,
                    spec, seed=seed, ticks=ticks, drones=drones,
                    voxel_size_m=voxel, max_altitude_m=altitude,
                    planning_horizon=planning_horizon,
                    max_expansions=max_expansions, queue_limit=queue_limit,
                    pending_limit=pending_limit, max_wait=max_wait,
                    starts=starts, verify_first=verify_left)
                if verified:
                    verify_left = False
                experiments.append(experiment)
        scene_reports.append({
            "scene_source": source_label,
            "scene_name": _scene_name(scene_source),
            "scene_sha256": hashlib.sha256(
                json.dumps(scene_obj.to_dict(), sort_keys=True,
                           separators=(",", ":")).encode("utf-8")).hexdigest(),
            "scene": {
                "width_m": scene_obj.width,
                "height_m": scene_obj.height,
                "building_count": len(scene_obj.buildings),
                "pad_count": len(scene_obj.pads),
                "corridor_count": len(scene_obj.corridors),
            },
            "dimensions": {"voxel_size_m": voxel,
                           "max_altitude_m": altitude},
            "experiments": experiments,
        })

    return {
        "schema_version": SCHEMA_VERSION,
        "metadata": {
            "python": platform.python_version(),
            "platform": platform.platform(),
            "optional_solver_status": _optional_solver_status(),
            "note": (
                "One deterministic seeded order trace is generated per scene and "
                "experiment group and replayed under every run in that group. "
                "Only the listed component changes; all other settings are fixed. "
                "Timings are local wall-clock observations."
            ),
            "limitations": [
                "Single deterministic order trace per group and seed; no Monte Carlo replication unless --seeds adds seeds.",
                "Local wall-clock tick timings vary by machine and are not guarantees.",
                "Resource and pricing models are simplified research models.",
                "Deadline/penalty risk is only read by the optional market/game assignment policies.",
                "Session-log replay verification is performed for one run per scene by default, not every run.",
            ],
        },
        "config": {
            "seeds": list(seeds),
            "ticks": ticks,
            "drones": drones,
            "orders": orders,
            "endpoint_count": endpoint_count,
            "planning_horizon": planning_horizon,
            "max_expansions": max_expansions,
            "queue_limit": queue_limit,
            "pending_limit": pending_limit,
            "max_wait": max_wait,
            "burst_schedule": [[tick, count] for tick, count in schedule],
            "assignment_policies": list(assignment_policies),
            "fleet_planners": list(fleet_planners),
            "include_features": include_features,
            "verify_replay": verify_replay,
        },
        "scenes": scene_reports,
    }


def _fmt(value, digits=3):
    if value is None:
        return "n/a"
    if isinstance(value, bool):
        return "yes" if value else "no"
    if isinstance(value, float):
        return f"{value:.{digits}f}"
    return str(value)


def render_markdown(report):
    """Render the comparison as grouped Markdown tables."""
    lines = [
        "# Urban strategy comparison",
        "",
        "One deterministic seeded order trace is replayed per scene and experiment "
        "group. Only the listed component changes inside a group; scene, fleet, "
        "trace and all other settings are held fixed. Timings are local wall-clock "
        "observations (per `engine.step()`, including snapshot serialization) and "
        "are not performance guarantees.",
        "",
    ]
    status = report["metadata"].get("optional_solver_status", {})
    for name, info in status.items():
        if not info.get("available", True):
            lines.append(f"- Optional `{name}` solver skipped: {info.get('skip_reason')}")
    if status:
        lines.append("")
    for scene in report["scenes"]:
        dimensions = scene["dimensions"]
        scene_meta = scene["scene"]
        lines.extend([
            f"## Scene: `{scene['scene_source']}`",
            "",
            f"Scene size {scene_meta['width_m']} m x {scene_meta['height_m']} m, "
            f"{scene_meta['building_count']} buildings; voxel {dimensions['voxel_size_m']} m, "
            f"max altitude {dimensions['max_altitude_m']} m. "
            f"Scene SHA-256: `{scene['scene_sha256']}`.",
            "",
        ])
        for experiment in scene["experiments"]:
            config = experiment["config"]
            trace = experiment["input_trace"]
            lines.extend([
                f"### {experiment['id']} (seed {experiment['seed']})",
                "",
                experiment["description"],
                "",
                experiment["changes"],
                "",
                f"Config: ticks={config['ticks']}, drones={config['drones']}, "
                f"orders={config['orders']}, planning_horizon={config['planning_horizon']}, "
                f"queue_limit={config['queue_limit']}, pending_limit={config['pending_limit']}, "
                f"max_wait={config['max_wait']}.",
                "",
                f"Input trace SHA-256: `{trace['sha256']}`; order count: "
                f"{trace['order_count']}; same input trace across runs: "
                f"{experiment['same_input_trace']}.",
                "",
                "Configuration:",
                "",
                "| Run | Assignment solver | Fleet planner | Resource model | Pricing model | Notes |",
                "| --- | --- | --- | --- | --- | --- |",
            ])
            for record in experiment["runs"].values():
                params = record.get("parameters", {})
                note = record.get("note", "")
                if record.get("skipped"):
                    note = f"skipped: {record.get('reason', '')}"
                lines.append(
                    "| " + " | ".join([
                        record.get("label", ""),
                        str(params.get("solver", "")),
                        str(params.get("fleet_planner", "")),
                        str(params.get("resource_model", "")),
                        str(params.get("pricing_model", "")),
                        note,
                    ]) + " |")
            lines.extend([
                "",
                "Outcome metrics:",
                "",
                "| Run | Completed | Generated | Completion | Revenue | Penalties | Net profit | Late | Penalized | Resource holds | Safety holds | Sep conflicts | Min sep m | Route failures | A* failures | Budget exhaust. | Tick p95 ms | Tick max ms |",
                "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |",
            ])
            for record in experiment["runs"].values():
                if record.get("skipped"):
                    continue
                lines.append("| " + " | ".join([
                    record.get("label", ""),
                    _fmt(record.get("completed_tasks")),
                    _fmt(record.get("generated_tasks")),
                    _fmt(record.get("completion_rate")),
                    _fmt(record.get("revenue"), 2),
                    _fmt(record.get("penalties"), 2),
                    _fmt(record.get("net_profit"), 2),
                    _fmt(record.get("late_completed_tasks")),
                    _fmt(record.get("penalized_tasks")),
                    _fmt(record.get("resource_holds")),
                    _fmt(record.get("safety_holds")),
                    _fmt(record.get("separation_conflicts")),
                    _fmt(record.get("minimum_separation_m"), 2),
                    _fmt(record.get("route_failures")),
                    _fmt(record.get("astar_failures")),
                    _fmt(record.get("budget_exhaustions")),
                    _fmt(record.get("local_tick_ms_p95"), 2),
                    _fmt(record.get("local_tick_ms_max"), 2),
                ]) + " |")
            lines.append("")
            skipped = [record for record in experiment["runs"].values()
                       if record.get("skipped")]
            for record in skipped:
                lines.append(f"- `{record['label']}` skipped: {record.get('reason')}")
            verified = [record for record in experiment["runs"].values()
                        if record.get("replay_verified") is not None]
            if verified:
                lines.append(
                    "- Session-log replay verified for: " + ", ".join(
                        f"`{record['label']}` ({record['replay_verified']})"
                        for record in verified))
            if skipped or verified:
                lines.append("")
    return "\n".join(lines)


def _write_reports(report, output):
    output = Path(output)
    json_path = output if output.suffix.lower() == ".json" else output.with_suffix(".json")
    md_path = output if output.suffix.lower() == ".md" else output.with_suffix(".md")
    json_path.parent.mkdir(parents=True, exist_ok=True)
    md_path.parent.mkdir(parents=True, exist_ok=True)
    json_path.write_text(json.dumps(report, indent=2, ensure_ascii=False),
                         encoding="utf-8")
    md_path.write_text(render_markdown(report), encoding="utf-8")
    return json_path, md_path


def _parse_seeds(value):
    try:
        seeds = tuple(int(part.strip()) for part in value.split(",") if part.strip())
    except ValueError as exc:
        raise ValueError(f"invalid --seeds {value!r}: expected comma-separated integers") from exc
    if not seeds:
        raise ValueError("--seeds must name at least one seed")
    if any(seed < 0 for seed in seeds):
        raise ValueError("--seeds values must be nonnegative")
    return seeds


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenes", default=",".join(DEFAULT_SCENES),
                        help="comma-separated scene JSON paths")
    parser.add_argument("--seeds", default="0",
                        help="comma-separated deterministic seeds, e.g. 0,1")
    parser.add_argument("--ticks", type=int, default=80)
    parser.add_argument("--orders", type=int, default=16)
    parser.add_argument("--drones", type=int, default=4)
    parser.add_argument("--voxel-size", type=float, default=None,
                        help="voxel size in metres; default depends on the scene")
    parser.add_argument("--max-altitude", type=float, default=None,
                        help="maximum altitude in metres; default depends on the scene")
    parser.add_argument("--planning-horizon", type=int, default=48)
    parser.add_argument("--max-expansions", type=int, default=12000)
    parser.add_argument("--queue-limit", type=int, default=None)
    parser.add_argument("--pending-limit", type=int, default=None)
    parser.add_argument("--max-wait", type=int, default=80)
    parser.add_argument("--endpoint-count", type=int, default=16)
    parser.add_argument("--assignment-policies", default=",".join(ASSIGNMENT_POLICIES),
                        help="comma-separated assignment solver names")
    parser.add_argument("--fleet-planners", default=",".join(FLEET_PLANNERS),
                        help="comma-separated fleet planner names")
    parser.add_argument("--no-features", action="store_true",
                        help="skip the feature-preset group")
    parser.add_argument("--no-verify-replay", action="store_true",
                        help="skip session-log replay verification")
    parser.add_argument("--output", type=Path,
                        default=Path("outputs/urban_strategy_comparison"))
    args = parser.parse_args(argv)
    try:
        seeds = _parse_seeds(args.seeds)
        scenes = [part.strip() for part in args.scenes.split(",") if part.strip()]
        if not scenes:
            raise ValueError("--scenes must name at least one scene")
        policies = tuple(part.strip() for part in args.assignment_policies.split(",")
                         if part.strip())
        if not policies:
            raise ValueError("--assignment-policies must name at least one solver")
        planners = tuple(part.strip() for part in args.fleet_planners.split(",")
                         if part.strip())
        report = run_strategy_comparison(
            scenes, seeds=seeds, ticks=args.ticks, orders=args.orders,
            drones=args.drones, voxel_size_m=args.voxel_size,
            max_altitude_m=args.max_altitude,
            planning_horizon=args.planning_horizon,
            max_expansions=args.max_expansions, queue_limit=args.queue_limit,
            pending_limit=args.pending_limit, max_wait=args.max_wait,
            endpoint_count=args.endpoint_count,
            assignment_policies=policies, fleet_planners=planners,
            include_features=not args.no_features,
            verify_replay=not args.no_verify_replay)
    except (ValueError, AssertionError, OSError) as exc:
        parser.error(str(exc))
    json_path, md_path = _write_reports(report, args.output)

    for scene in report["scenes"]:
        for experiment in scene["experiments"]:
            print(f"\n{scene['scene_name']} / {experiment['id']} "
                  f"(seed={experiment['seed']}) "
                  f"trace={experiment['input_trace']['sha256'][:12]}... "
                  f"same_trace={experiment['same_input_trace']}")
            for label, record in experiment["runs"].items():
                if record.get("skipped"):
                    print(f"  {label}: skipped ({record['reason']})")
                    continue
                print(f"  {label}: completed={record.get('completed_tasks')}/"
                      f"{record.get('generated_tasks')} "
                      f"completion={_fmt(record.get('completion_rate'))} "
                      f"net_profit={_fmt(record.get('net_profit'), 2)} "
                      f"late={record.get('late_completed_tasks')} "
                      f"resource_holds={record.get('resource_holds')} "
                      f"tick_p95_ms={_fmt(record.get('local_tick_ms_p95'), 2)}")
    print(f"\nreport: {json_path}")
    print(f"table: {md_path}")
    return report


if __name__ == "__main__":
    main()
