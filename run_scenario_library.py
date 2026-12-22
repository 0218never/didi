"""Headless, deterministic runner for the versioned P0 scenario library.

The manifest (``scenarios/library.json`` by default) is the single source of
truth for experiment scenarios.  Each implemented scenario names a scene, an
engine mode (the current continuous engine or the legacy voxel engine for
compatibility), a fleet/seed/horizon, engine options and a seeded order-trace
recipe.  Optional injections cover dynamic obstacles and manual lifecycle
commands.  Planned families (weather, automatic faults, pad outage, no-fly,
communication loss, multi-operator) are declared in the manifest with a reason
and are reported as skipped instead of being silently treated as covered.

The runner is stdlib-only and does not change any engine default.  It writes a
machine-readable JSON report and a Markdown companion, and (by default) a JSONL
event log per executed scenario.  Wall-clock timings are local observations and
are excluded from the deterministic run digest.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import platform
import random
import re
import statistics
import subprocess
import sys
import time
import traceback
from collections import Counter
from datetime import datetime, timezone
from importlib.util import find_spec
from pathlib import Path
from typing import Any, Callable, Iterable, Mapping, Sequence

from drone_swarm_sim.ledger import (build_decision_ledger, build_ledgers,
                                    build_lifecycle_ledger)
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.urban import UrbanScene

RUNNER_VERSION = "1.0.0"
REPORT_SCHEMA_VERSION = 1
LIBRARY_SCHEMA_VERSION = 1
REPO_ROOT = Path(__file__).resolve().parent
DEFAULT_MANIFEST = REPO_ROOT / "scenarios" / "library.json"
DEFAULT_OUTPUT = REPO_ROOT / "outputs" / "scenario_library_report.json"

_ID_RE = re.compile(r"[a-z0-9][a-z0-9_\-]{1,79}")
_OPTIONAL_SOLVERS = ("scipy", "ortools")
_ENGINES = ("continuous", "voxel")
_SIMULATION_CONFIG_KEYS = frozenset({"planning_horizon", "queue_limit", "resume_at",
                                     "max_wait", "solver", "reuse_routes", "yield_idle"})

_SHARED_RESOURCE_OPTIONS = {
    "resource_model", "resource_payload_capacity_kg", "resource_battery_capacity_wh",
    "resource_energy_per_meter_wh", "resource_payload_energy_factor",
    "resource_battery_reserve_fraction", "resource_idle_recharge_wh_per_tick",
}
_SHARED_PRICING_OPTIONS = {"pricing_model", "pricing_base_fare", "pricing_per_meter",
                           "pricing_weight_fee_per_kg", "pricing_priority_surcharge"}
_MOTION_OPTIONS = {"trajectory", "dynamics", "dynamics_max_speed_m_s",
                   "dynamics_max_acceleration_m_s2"}

CONTINUOUS_ENGINE_OPTIONS = frozenset(_SHARED_RESOURCE_OPTIONS | _SHARED_PRICING_OPTIONS
                                      | _MOTION_OPTIONS | {
    "max_altitude_m", "radius_m", "tick_seconds", "max_speed_m_s",
    "commitment_ticks", "cooldown_ticks", "pending_limit", "max_expansions",
    "planner_sample_count", "planner_seed",
    "settlement_model", "settlement_energy_per_meter",
    "settlement_battery_depreciation_per_meter", "settlement_charging_fee_per_order",
    "settlement_maintenance_fee_per_order", "settlement_pad_fee_per_order",
    "settlement_insurance_fee_per_order", "settlement_labor_fee_per_order",
    "settlement_commission_rate",
    "drone_profiles", "facility_model", "pad_capacity", "emergency_model",
})
VOXEL_ENGINE_OPTIONS = frozenset(_SHARED_RESOURCE_OPTIONS | _SHARED_PRICING_OPTIONS
                                 | _MOTION_OPTIONS | {
    "voxel_size_m", "max_altitude_m", "radius_m", "commitment_ticks",
    "cooldown_ticks", "pending_limit", "max_expansions", "fleet_planner",
    "admission_policy", "collision_model",
})
ENGINE_OPTIONS = {"continuous": CONTINUOUS_ENGINE_OPTIONS, "voxel": VOXEL_ENGINE_OPTIONS}

INJECTION_KEYS = frozenset({"obstacles", "obstacle_schedule", "drone_status"})
ORDER_FIELD_SPECS = ("priority", "reward", "weight_kg", "deadline_ticks", "late_penalty")
_ORDER_SPEC_MODES = {
    "priority": ("fixed", "cycle", "random_int"),
    "reward": ("fixed", "cycle", "random_uniform", "distance_formula"),
    "weight_kg": ("fixed", "cycle", "random_uniform"),
    "deadline_ticks": ("fixed", "cycle", "random_int"),
    "late_penalty": ("fixed", "cycle", "random_uniform", "fraction_of_reward"),
}

EXPECTATION_FIELDS = (
    "completed_tasks_min", "obstacle_events_min", "emergency_events_min",
    "lifecycle_changes_min", "facility_charge_events_min", "settlement_records_min",
    "settlement_completed_min", "resource_infeasible_pairs_min", "penalties_min",
    "penalized_or_expired_min", "expired_tasks_min", "reassigned_tasks_min",
)

FACILITY_EVENT_TYPES = ("pad_reserved", "pad_released", "docked", "departed",
                        "charge_started", "charge_finished")

#: Canonical, engine-independent metric keys.  Keys unavailable for an engine
#: or an opt-in layer are reported as ``null`` so that reports stay comparable.
METRIC_FIELDS = (
    # Orders / admission funnel and service
    "generated_tasks", "admissions", "completed_tasks", "rejected_tasks",
    "cancelled_tasks", "expired_tasks", "waiting_tasks", "in_service_tasks",
    "admission_rate", "completion_rate", "response_time_avg", "response_time_p95",
    "busy_utilization", "path_efficiency", "queue_peak", "reassigned_tasks",
    "idle_yield_moves",
    # Economics and per-order settlement (opt-in)
    "revenue", "penalties", "net_profit", "late_completed_tasks", "penalized_tasks",
    "settled_tasks", "settled_completed_tasks", "settled_distance_m", "energy_cost",
    "charging_cost", "maintenance_cost", "battery_depreciation_cost", "pad_fee_cost",
    "insurance_cost", "labor_cost", "direct_cost", "platform_commission",
    "total_cost", "owner_net", "platform_profit", "overall_profit",
    # Resource / energy and low-battery emergency (opt-in)
    "resource_holds", "resource_infeasible_pairs", "emergency_returns",
    "emergency_landings", "emergency_alternate_landings", "low_battery_holds",
    "emergency_requeues", "emergency_events",
    # Dynamic obstacles, facility and lifecycle audit (opt-in)
    "obstacles_added", "obstacles_removed", "obstacle_events", "obstacle_rejections",
    "facility_events", "charge_started", "charge_finished",
    "lifecycle_status_changes", "lifecycle_ignored_commands", "event_count",
    # Safety
    "safety_holds", "continuous_occupancy_holds", "collisions", "vertex_conflicts",
    "edge_conflicts", "separation_conflicts", "trajectory_conflicts",
    "minimum_separation_m", "dynamics_holds", "trajectory_fallbacks",
    "dynamics_fallbacks", "trajectory_curves", "route_failures",
    # Planning / search counters
    "route_reuses", "planning_calls", "planned", "failed", "astar_searches",
    "astar_failures", "search_expansions", "precheck_rejections", "budget_exhaustions",
    "deadhead_distance_m", "loaded_distance_m", "reposition_distance_m",
)

METRIC_GROUPS = (
    ("Orders", ("generated_tasks", "admissions", "completed_tasks", "rejected_tasks",
                "cancelled_tasks", "expired_tasks", "waiting_tasks", "in_service_tasks",
                "admission_rate", "completion_rate", "response_time_avg",
                "response_time_p95", "busy_utilization", "path_efficiency")),
    ("Economics", ("revenue", "penalties", "net_profit", "late_completed_tasks",
                   "penalized_tasks")),
    ("Settlement (opt-in)", ("settled_tasks", "settled_completed_tasks",
                             "settled_distance_m", "energy_cost", "charging_cost",
                             "maintenance_cost", "battery_depreciation_cost",
                             "pad_fee_cost", "insurance_cost", "labor_cost",
                             "direct_cost", "platform_commission", "total_cost",
                             "owner_net", "platform_profit", "overall_profit")),
    ("Resource and emergency", ("resource_holds", "resource_infeasible_pairs",
                                "emergency_returns", "emergency_landings",
                                "emergency_alternate_landings", "low_battery_holds",
                                "emergency_requeues")),
    ("Obstacles, facility and lifecycle", ("obstacles_added", "obstacles_removed",
                                           "obstacle_events", "obstacle_rejections",
                                           "facility_events", "charge_started",
                                           "charge_finished", "lifecycle_status_changes",
                                           "lifecycle_ignored_commands")),
    ("Safety", ("safety_holds", "continuous_occupancy_holds", "collisions",
                "vertex_conflicts", "edge_conflicts", "separation_conflicts",
                "trajectory_conflicts", "minimum_separation_m", "dynamics_holds",
                "trajectory_fallbacks", "dynamics_fallbacks", "route_failures")),
    ("Planning and search", ("planning_calls", "planned", "failed", "astar_searches",
                             "astar_failures", "search_expansions",
                             "precheck_rejections", "budget_exhaustions",
                             "deadhead_distance_m", "loaded_distance_m",
                             "reposition_distance_m")),
)

TIMING_SCOPE = ("local wall-clock per engine.step() on this machine, including step "
                "bookkeeping but excluding input injection, ledger building and event "
                "serialization; not a performance guarantee")
DIGEST_SCOPE = ("sha256 over the deterministic result, deterministic event log, "
                "generated order trace hash and engine config fingerprint; wall-clock "
                "timings and decision latencies are excluded")

LIMITATIONS = (
    "All results are seeded algorithm simulations, not evidence of real-world flight safety.",
    "Wall-clock timings are local observations and vary between machines and runs.",
    "Order endpoints are sampled from the engine's own free planner nodes / free voxels "
    "and from scene pads when requested; they are never buildings or declared obstacle volumes.",
    "Only manual lifecycle commands and engine-supported AABB/voxel dynamic obstacles are "
    "injected by this runner. No autonomous fault, weather, pad-outage, no-fly, comm-loss "
    "or multi-operator model exists; those families are listed as planned.",
    "Event logs written next to the report are the deterministic event projection; "
    "wall-clock decision latencies remain available in the run's ledger summary only.",
    "Markdown/JSON reports contain absolute-free, repo-relative paths where possible, but "
    "local environment strings (Python/platform) are recorded and differ by machine.",
)


class ScenarioLibraryError(ValueError):
    """Raised for an invalid scenario manifest or invalid CLI selection."""


class ScenarioRunError(RuntimeError):
    """Raised when a validated scenario cannot be configured or executed."""


# ---------------------------------------------------------------------------
# Small deterministic helpers
# ---------------------------------------------------------------------------

def canonical_json(value: Any) -> str:
    """Stable compact JSON used for every hash in the report."""
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=True,
                      allow_nan=False)


def sha256_hex(value: Any) -> str:
    if isinstance(value, str):
        payload = value.encode("utf-8")
    else:
        payload = canonical_json(value).encode("utf-8")
    return hashlib.sha256(payload).hexdigest()


def _derived_seed(*parts: str) -> int:
    digest = hashlib.sha256("|".join(parts).encode("utf-8")).digest()
    return int.from_bytes(digest[:8], "big")


def _is_int(value: Any) -> bool:
    return type(value) is int


def _is_number(value: Any) -> bool:
    return type(value) in (int, float) and math.isfinite(float(value))


def _is_nonneg_number(value: Any) -> bool:
    return _is_number(value) and float(value) >= 0.0


def _json_safe(value: Any) -> Any:
    """Replace non-finite floats by ``None`` so JSON never emits NaN/Infinity."""
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, Mapping):
        return {str(key): _json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(item) for item in value]
    return value


def _display_path(path: Path | str | None) -> str | None:
    if path is None:
        return None
    resolved = Path(path).resolve()
    try:
        return resolved.relative_to(REPO_ROOT).as_posix()
    except ValueError:
        return str(resolved)


def _resolve_asset(value: str, manifest_dir: Path) -> Path:
    path = Path(value)
    if path.is_absolute():
        return path
    return (Path(manifest_dir) / path).resolve()


def _percentile(ordered: Sequence[float], fraction: float) -> float | None:
    if not ordered:
        return None
    return ordered[math.ceil(fraction * len(ordered)) - 1]


def _git_revision() -> str | None:
    try:
        completed = subprocess.run(
            ["git", "rev-parse", "HEAD"], cwd=REPO_ROOT, capture_output=True,
            text=True, timeout=5, check=False)
    except (OSError, subprocess.SubprocessError):
        return None
    revision = completed.stdout.strip()
    return revision or None


def _optional_solver_skip(scenario: Mapping[str, Any]) -> str | None:
    solver = scenario.get("config", {}).get("solver", "python")
    if solver in _OPTIONAL_SOLVERS:
        try:
            available = find_spec(solver) is not None
        except (ImportError, ValueError):
            available = False
        if not available:
            return (f"optional solver '{solver}' is not installed in this Python "
                    "environment; re-run with that optional dependency installed")
    return None


# ---------------------------------------------------------------------------
# Manifest validation
# ---------------------------------------------------------------------------

def _check_finite_point(value: Any, *, engine: str, label: str, errors: list[str],
                        allow_float: bool) -> None:
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        errors.append(f"{label}: must be a list of three coordinates")
        return
    for index, coordinate in enumerate(value):
        if allow_float:
            if not _is_number(coordinate):
                errors.append(f"{label}[{index}]: must be a finite number")
        elif not _is_int(coordinate):
            errors.append(f"{label}[{index}]: must be an integer voxel coordinate")


def _validate_order_spec(scenario: Mapping[str, Any], label: str,
                         errors: list[str]) -> None:
    orders = scenario.get("orders")
    if not isinstance(orders, Mapping):
        errors.append(f"{label}.orders: must be a JSON object")
        return
    allowed = {"count", "schedule", "endpoint_pool_size", "hub_every",
               "prefer_scene_pads", *ORDER_FIELD_SPECS}
    for key in sorted(set(orders) - allowed):
        errors.append(f"{label}.orders.{key}: unsupported order option")
    count = orders.get("count")
    if not _is_int(count) or count < 1:
        errors.append(f"{label}.orders.count: must be a positive integer")
        count = None
    ticks = scenario.get("ticks")
    schedule = orders.get("schedule")
    if not isinstance(schedule, list) or not schedule:
        errors.append(f"{label}.orders.schedule: must be a non-empty list of [tick, count] pairs")
    else:
        total = 0
        for index, entry in enumerate(schedule):
            entry_label = f"{label}.orders.schedule[{index}]"
            if (not isinstance(entry, (list, tuple)) or len(entry) != 2
                    or not _is_int(entry[0]) or not _is_int(entry[1])
                    or entry[0] < 0 or entry[1] < 0):
                errors.append(f"{entry_label}: must be a [tick, count] pair of nonnegative integers")
                continue
            if _is_int(ticks) and entry[0] >= ticks:
                errors.append(f"{entry_label}: tick {entry[0]} is not before ticks={ticks}")
            total += entry[1]
        if count is not None and total != count:
            errors.append(f"{label}.orders.schedule: counts sum to {total}, expected count={count}")
    pool = orders.get("endpoint_pool_size")
    if not _is_int(pool) or pool < 2:
        errors.append(f"{label}.orders.endpoint_pool_size: must be an integer >= 2")
    hub_every = orders.get("hub_every", 0)
    if not _is_int(hub_every) or hub_every < 0:
        errors.append(f"{label}.orders.hub_every: must be a nonnegative integer")
    if "prefer_scene_pads" in orders and not isinstance(orders["prefer_scene_pads"], bool):
        errors.append(f"{label}.orders.prefer_scene_pads: must be a boolean")
    for field in ORDER_FIELD_SPECS:
        _validate_value_spec(orders.get(field), f"{label}.orders.{field}", field, errors)


def _value_error(value: Any, kind: str, *, allow_deadline_none: bool = False) -> str | None:
    if kind == "priority":
        if not _is_int(value) or value < 0:
            return "must be a nonnegative integer"
    elif kind == "deadline_ticks":
        if value is None and allow_deadline_none:
            return None
        if not _is_int(value) or value < 0:
            return "must be a nonnegative integer or null"
    elif kind == "late_penalty":
        if not _is_nonneg_number(value):
            return "must be a finite nonnegative number"
    else:  # reward / weight_kg
        if not _is_nonneg_number(value):
            return "must be a finite nonnegative number"
    return None


def _validate_value_spec(spec: Any, label: str, kind: str, errors: list[str]) -> None:
    if not isinstance(spec, Mapping):
        errors.append(f"{label}: must be an object with a 'mode'")
        return
    mode = spec.get("mode")
    allowed_modes = _ORDER_SPEC_MODES[kind]
    if mode not in allowed_modes:
        errors.append(f"{label}.mode: {mode!r} is not supported for {kind}; "
                      f"allowed modes: {', '.join(allowed_modes)}")
        return
    if mode == "fixed":
        if "value" not in spec:
            errors.append(f"{label}.value: required for mode 'fixed'")
            return
        problem = _value_error(spec["value"], kind, allow_deadline_none=True)
        if problem:
            errors.append(f"{label}.value: {problem}")
    elif mode == "cycle":
        values = spec.get("values")
        if not isinstance(values, list) or not values:
            errors.append(f"{label}.values: must be a non-empty list")
            return
        for index, value in enumerate(values):
            problem = _value_error(value, kind, allow_deadline_none=True)
            if problem:
                errors.append(f"{label}.values[{index}]: {problem}")
    elif mode == "random_int":
        low, high = spec.get("min"), spec.get("max")
        if not _is_int(low) or not _is_int(high) or low < 0 or high < low:
            errors.append(f"{label}: random_int requires integer 0 <= min <= max")
    elif mode == "random_uniform":
        low, high = spec.get("min"), spec.get("max")
        if not _is_number(low) or not _is_number(high) or low < 0 or high < low:
            errors.append(f"{label}: random_uniform requires 0 <= min <= max finite numbers")
        decimals = spec.get("decimals", 2)
        if not _is_int(decimals) or not 0 <= decimals <= 12:
            errors.append(f"{label}.decimals: must be an integer from 0 to 12")
    elif mode == "distance_formula":
        for key in ("base", "per_meter"):
            if not _is_nonneg_number(spec.get(key)):
                errors.append(f"{label}.{key}: required finite nonnegative number")
        for key in ("weight_fee_per_kg", "priority_surcharge"):
            if key in spec and not _is_nonneg_number(spec.get(key)):
                errors.append(f"{label}.{key}: must be a finite nonnegative number")
    elif mode == "fraction_of_reward":
        low, high = spec.get("min_fraction"), spec.get("max_fraction")
        if not _is_number(low) or not _is_number(high) or not 0 <= low <= high <= 1:
            errors.append(f"{label}: fraction_of_reward requires 0 <= min_fraction <= "
                          "max_fraction <= 1")
        decimals = spec.get("decimals", 2)
        if not _is_int(decimals) or not 0 <= decimals <= 12:
            errors.append(f"{label}.decimals: must be an integer from 0 to 12")


def _validate_obstacle_payload(row: Mapping[str, Any], label: str, engine: str,
                               errors: list[str]) -> None:
    for name in ("add", "remove"):
        value = row.get(name, [])
        if not isinstance(value, list):
            errors.append(f"{label}.{name}: must be a list")
            continue
        if engine == "voxel":
            for index, cell in enumerate(value):
                _check_finite_point(cell, engine=engine, label=f"{label}.{name}[{index}]",
                                    errors=errors, allow_float=False)
    if engine == "continuous":
        add = row.get("add", [])
        if isinstance(add, list):
            for index, box in enumerate(add):
                box_label = f"{label}.add[{index}]"
                if not isinstance(box, Mapping):
                    errors.append(f"{box_label}: must be an object with id/min/max")
                    continue
                if not isinstance(box.get("id"), str) or not box["id"].strip():
                    errors.append(f"{box_label}.id: must be a non-empty string")
                lows, highs = box.get("min"), box.get("max")
                for name, value in (("min", lows), ("max", highs)):
                    if (not isinstance(value, list) or len(value) != 3
                            or any(not _is_number(v) for v in value)):
                        errors.append(f"{box_label}.{name}: must be three finite numbers")
                if (isinstance(lows, list) and isinstance(highs, list)
                        and len(lows) == len(highs) == 3
                        and all(_is_number(v) for v in lows + highs)
                        and not all(float(a) < float(b) for a, b in zip(lows, highs))):
                    errors.append(f"{box_label}: every min coordinate must be strictly below max")
        remove = row.get("remove", [])
        if isinstance(remove, list):
            for index, obstacle_id in enumerate(remove):
                if not isinstance(obstacle_id, str) or not obstacle_id.strip():
                    errors.append(f"{label}.remove[{index}]: continuous obstacles are removed by id string")
    if not row.get("add") and not row.get("remove"):
        errors.append(f"{label}: must define 'add' and/or 'remove'")


def _validate_injections(scenario: Mapping[str, Any], label: str, engine: str,
                         errors: list[str]) -> None:
    injections = scenario.get("injections", {})
    if not isinstance(injections, Mapping):
        errors.append(f"{label}.injections: must be a JSON object")
        return
    for key in sorted(set(injections) - INJECTION_KEYS):
        errors.append(f"{label}.injections.{key}: unsupported injection family")
    ticks = scenario.get("ticks")
    fleet_count = scenario.get("fleet", {}).get("count") if isinstance(scenario.get("fleet"), Mapping) else None

    obstacles = injections.get("obstacles", [])
    if not isinstance(obstacles, list):
        errors.append(f"{label}.injections.obstacles: must be a list")
    else:
        for index, row in enumerate(obstacles):
            row_label = f"{label}.injections.obstacles[{index}]"
            if not isinstance(row, Mapping):
                errors.append(f"{row_label}: must be a JSON object")
                continue
            for key in sorted(set(row) - {"at_tick", "add", "remove"}):
                errors.append(f"{row_label}.{key}: unsupported key")
            tick = row.get("at_tick")
            if not _is_int(tick) or tick < 0 or (_is_int(ticks) and tick >= ticks):
                errors.append(f"{row_label}.at_tick: must be an integer in [0, ticks)")
            _validate_obstacle_payload(row, row_label, engine, errors)

    schedules = injections.get("obstacle_schedule", [])
    if not isinstance(schedules, list):
        errors.append(f"{label}.injections.obstacle_schedule: must be a list")
    else:
        for index, row in enumerate(schedules):
            row_label = f"{label}.injections.obstacle_schedule[{index}]"
            if not isinstance(row, Mapping):
                errors.append(f"{row_label}: must be a JSON object")
                continue
            for key in sorted(set(row) - {"queue_tick", "effective_tick", "add", "remove"}):
                errors.append(f"{row_label}.{key}: unsupported key")
            queue_tick = row.get("queue_tick", 0)
            effective_tick = row.get("effective_tick")
            if not _is_int(queue_tick) or queue_tick < 0 or (_is_int(ticks) and queue_tick >= ticks):
                errors.append(f"{row_label}.queue_tick: must be an integer in [0, ticks)")
            if not _is_int(effective_tick) or (_is_int(ticks) and effective_tick >= ticks):
                errors.append(f"{row_label}.effective_tick: must be an integer in [0, ticks)")
            elif _is_int(queue_tick) and effective_tick <= queue_tick:
                errors.append(f"{row_label}.effective_tick: must be strictly after queue_tick")
            _validate_obstacle_payload(row, row_label, engine, errors)

    statuses = injections.get("drone_status", [])
    if not isinstance(statuses, list):
        errors.append(f"{label}.injections.drone_status: must be a list")
    else:
        for index, row in enumerate(statuses):
            row_label = f"{label}.injections.drone_status[{index}]"
            if not isinstance(row, Mapping):
                errors.append(f"{row_label}: must be a JSON object")
                continue
            for key in sorted(set(row) - {"at_tick", "drone_id", "status", "duration_ticks", "reason"}):
                errors.append(f"{row_label}.{key}: unsupported key")
            tick = row.get("at_tick")
            if not _is_int(tick) or tick < 0 or (_is_int(ticks) and tick >= ticks):
                errors.append(f"{row_label}.at_tick: must be an integer in [0, ticks)")
            drone_id = row.get("drone_id")
            if not _is_int(drone_id) or drone_id < 0:
                errors.append(f"{row_label}.drone_id: must be a nonnegative integer")
            elif _is_int(fleet_count) and drone_id >= fleet_count:
                errors.append(f"{row_label}.drone_id: {drone_id} is outside fleet count {fleet_count}")
            status = row.get("status")
            if not isinstance(status, str) or not status.strip():
                errors.append(f"{row_label}.status: must be a non-empty string")
            if "duration_ticks" in row and (not _is_int(row["duration_ticks"])
                                           or row["duration_ticks"] < 1):
                errors.append(f"{row_label}.duration_ticks: must be a positive integer when present")
            if "reason" in row and (not isinstance(row["reason"], str) or len(row["reason"]) > 256):
                errors.append(f"{row_label}.reason: must be a string of at most 256 characters")


def _validate_scenario(scenario: Any, index: int, manifest_dir: Path | None,
                       errors: list[str]) -> None:
    label = f"scenarios[{index}]"
    if not isinstance(scenario, Mapping):
        errors.append(f"{label}: must be a JSON object")
        return
    scenario_id = scenario.get("id")
    if not isinstance(scenario_id, str) or not _ID_RE.fullmatch(scenario_id):
        errors.append(f"{label}.id: must match {_ID_RE.pattern}")
    else:
        label = f"scenarios[{index}] ({scenario_id})"
    for key in ("name", "description", "family"):
        if not isinstance(scenario.get(key), str) or not scenario[key].strip():
            errors.append(f"{label}.{key}: must be a non-empty string")
    status = scenario.get("status")
    if status == "planned":
        reason = scenario.get("reason")
        if not isinstance(reason, str) or not reason.strip():
            errors.append(f"{label}.reason: planned scenarios require a non-empty reason")
        return
    if status != "implemented":
        errors.append(f"{label}.status: must be 'implemented' or 'planned'")
        return

    engine = scenario.get("engine")
    if engine not in _ENGINES:
        errors.append(f"{label}.engine: must be one of {list(_ENGINES)}")
        engine = None
    if "quick" in scenario and not isinstance(scenario["quick"], bool):
        errors.append(f"{label}.quick: must be a boolean")
    for key in ("notes", "tags"):
        value = scenario.get(key)
        if value is not None and (not isinstance(value, list)
                                  or any(not isinstance(item, str) for item in value)):
            errors.append(f"{label}.{key}: must be a list of strings")

    scene = scenario.get("scene")
    if not isinstance(scene, str) or not scene.strip():
        errors.append(f"{label}.scene: must be a non-empty relative or absolute JSON path")
    elif manifest_dir is not None:
        scene_path = _resolve_asset(scene, manifest_dir)
        if not scene_path.is_file():
            errors.append(f"{label}.scene: scene file not found: {_display_path(scene_path)}")
        else:
            try:
                data = json.loads(scene_path.read_text(encoding="utf-8-sig"))
                if not isinstance(data, dict) or not {"width", "height"} <= set(data):
                    raise ValueError("not an UrbanScene JSON object (width/height required)")
                UrbanScene.from_dict(data)
            except (OSError, ValueError, KeyError, TypeError) as exc:
                errors.append(f"{label}.scene: cannot load UrbanScene from "
                              f"{_display_path(scene_path)}: {exc}")

    if not _is_int(scenario.get("seed")) or scenario["seed"] < 0:
        errors.append(f"{label}.seed: must be a nonnegative integer")
    if not _is_int(scenario.get("ticks")) or scenario["ticks"] < 1:
        errors.append(f"{label}.ticks: must be a positive integer")

    fleet = scenario.get("fleet")
    if not isinstance(fleet, Mapping):
        errors.append(f"{label}.fleet: must be a JSON object with 'count'")
    else:
        for key in sorted(set(fleet) - {"count", "starts"}):
            errors.append(f"{label}.fleet.{key}: unsupported fleet option")
        count = fleet.get("count")
        if not _is_int(count) or count < 1:
            errors.append(f"{label}.fleet.count: must be a positive integer")
        starts = fleet.get("starts")
        if starts is not None:
            if not isinstance(starts, list):
                errors.append(f"{label}.fleet.starts: must be null or a list of points")
            else:
                if _is_int(count) and len(starts) != count:
                    errors.append(f"{label}.fleet.starts: must contain exactly {count} points")
                for start_index, start in enumerate(starts):
                    _check_finite_point(start, engine=engine or "continuous",
                                        label=f"{label}.fleet.starts[{start_index}]",
                                        errors=errors, allow_float=engine == "continuous")

    config = scenario.get("config", {})
    if not isinstance(config, Mapping):
        errors.append(f"{label}.config: must be a JSON object")
        config = {}
    for key in sorted(set(config) - _SIMULATION_CONFIG_KEYS):
        errors.append(f"{label}.config.{key}: unsupported SimulationConfig option")
    for key in ("planning_horizon", "queue_limit", "max_wait"):
        if key in config and config[key] is not None and (
                not _is_int(config[key]) or config[key] < 1):
            errors.append(f"{label}.config.{key}: must be null or a positive integer")
    if "resume_at" in config and config["resume_at"] is not None and (
            not _is_int(config["resume_at"]) or config["resume_at"] < 0):
        errors.append(f"{label}.config.resume_at: must be null or a nonnegative integer")
    if "solver" in config and (not isinstance(config["solver"], str)
                               or not config["solver"].strip()):
        errors.append(f"{label}.config.solver: must be a non-empty string")
    for key in ("reuse_routes", "yield_idle"):
        if key in config and not isinstance(config[key], bool):
            errors.append(f"{label}.config.{key}: must be a boolean")

    options = scenario.get("engine_options")
    if not isinstance(options, Mapping):
        errors.append(f"{label}.engine_options: must be a JSON object")
        options = {}
    if engine is not None:
        allowed = ENGINE_OPTIONS[engine]
        other = "voxel" if engine == "continuous" else "continuous"
        for key in sorted(set(options) - allowed):
            hint = ""
            if key in ENGINE_OPTIONS[other]:
                hint = f" (this runner would accept it for engine '{other}')"
            elif key in _SIMULATION_CONFIG_KEYS:
                hint = " (put it in .config, not .engine_options)"
            errors.append(f"{label}.engine_options.{key}: unsupported option for "
                          f"engine '{engine}'{hint}")
        if engine == "continuous":
            if options.get("emergency_model", "none") == "basic":
                if options.get("resource_model", "none") == "none":
                    errors.append(f"{label}.engine_options.emergency_model: 'basic' requires "
                                  "resource_model other than 'none'")
                if options.get("facility_model", "none") != "basic":
                    errors.append(f"{label}.engine_options.emergency_model: 'basic' requires "
                                  "facility_model 'basic'")

    _validate_order_spec(scenario, label, errors)
    _validate_injections(scenario, label, engine or "continuous", errors)

    expect = scenario.get("expect", {})
    if not isinstance(expect, Mapping):
        errors.append(f"{label}.expect: must be a JSON object")
    else:
        for key, value in expect.items():
            if key not in EXPECTATION_FIELDS:
                errors.append(f"{label}.expect.{key}: unsupported expectation")
            elif key == "penalties_min":
                if not _is_nonneg_number(value):
                    errors.append(f"{label}.expect.{key}: must be a nonnegative number")
            elif not _is_int(value) or value < 0:
                errors.append(f"{label}.expect.{key}: must be a nonnegative integer")


def validate_manifest(manifest: Any, *, manifest_dir: Path | str | None = None) -> list[str]:
    """Return a list of human-readable validation errors (empty when valid)."""
    errors: list[str] = []
    if not isinstance(manifest, Mapping):
        return ["manifest: top level must be a JSON object"]
    if not _is_int(manifest.get("schema_version")) or manifest["schema_version"] != LIBRARY_SCHEMA_VERSION:
        errors.append(f"schema_version: expected integer {LIBRARY_SCHEMA_VERSION}")
    if not isinstance(manifest.get("library_version"), str) or not manifest["library_version"].strip():
        errors.append("library_version: must be a non-empty string")
    if not isinstance(manifest.get("description"), str) or not manifest["description"].strip():
        errors.append("description: must be a non-empty string")
    scenarios = manifest.get("scenarios")
    if not isinstance(scenarios, list) or not scenarios:
        errors.append("scenarios: must be a non-empty list")
        return errors
    seen: set[str] = set()
    root = Path(manifest_dir) if manifest_dir is not None else None
    for index, scenario in enumerate(scenarios):
        _validate_scenario(scenario, index, root, errors)
        if isinstance(scenario, Mapping) and isinstance(scenario.get("id"), str):
            if scenario["id"] in seen:
                errors.append(f"scenarios[{index}] ({scenario['id']}): duplicate scenario id")
            seen.add(scenario["id"])
    return errors


def load_manifest(path: Path | str) -> dict[str, Any]:
    """Load and validate a scenario manifest, raising ``ScenarioLibraryError``."""
    manifest_path = Path(path)
    try:
        text = manifest_path.read_text(encoding="utf-8-sig")
    except OSError as exc:
        raise ScenarioLibraryError(f"cannot read scenario manifest {_display_path(manifest_path)}: {exc}") from None
    try:
        manifest = json.loads(text)
    except json.JSONDecodeError as exc:
        raise ScenarioLibraryError(f"scenario manifest {_display_path(manifest_path)} is not valid JSON: {exc}") from None
    errors = validate_manifest(manifest, manifest_dir=manifest_path.parent)
    if errors:
        details = "\n  - ".join(errors)
        raise ScenarioLibraryError(
            f"invalid scenario manifest {_display_path(manifest_path)}:\n  - {details}")
    return manifest


# ---------------------------------------------------------------------------
# Deterministic order-trace construction
# ---------------------------------------------------------------------------

def _largest_free_component(planner: Any) -> list[tuple[int, int, int]]:
    """Sorted free voxels of the largest 6-connected free component."""
    neighbours = ((-1, 0, 0), (0, -1, 0), (0, 0, -1), (0, 0, 1), (0, 1, 0), (1, 0, 0))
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
            for dx, dy, dz in neighbours:
                nxt = (x + dx, y + dy, z + dz)
                if nxt in free_set and nxt not in seen:
                    seen.add(nxt)
                    stack.append(nxt)
        if len(component) > len(best):
            best = component
    return sorted(best)


def _declared_obstacle_exclusions(scenario: Mapping[str, Any], engine: str) -> dict[str, list]:
    """All obstacle volumes declared anywhere in the scenario (for endpoint safety)."""
    boxes: list[dict[str, Any]] = []
    cells: list[tuple[int, int, int]] = []
    injections = scenario.get("injections", {}) or {}
    rows = list(injections.get("obstacles", []) or []) + list(
        injections.get("obstacle_schedule", []) or [])
    for row in rows:
        for entry in row.get("add", []) or []:
            if engine == "continuous":
                boxes.append(entry)
            else:
                cells.append(tuple(int(v) for v in entry))
    return {"boxes": boxes, "cells": cells}


def _point_in_exclusion_box(point: Sequence[float], box: Mapping[str, Any], margin: float) -> bool:
    return all(float(box["min"][i]) - margin <= float(point[i]) <= float(box["max"][i]) + margin
               for i in range(3))


def _select_endpoints(engine: Any, scene: UrbanScene, *, engine_kind: str,
                      orders_spec: Mapping[str, Any], rng: random.Random,
                      exclusions: Mapping[str, list]) -> list[list[float]]:
    pool_size = int(orders_spec["endpoint_pool_size"])
    if engine_kind == "voxel":
        cells = _largest_free_component(engine.planner)
        excluded_cells = set(exclusions["cells"])
        candidates = [cell for cell in cells if cell not in excluded_cells]
        if pool_size > len(candidates):
            raise ScenarioRunError(
                f"endpoint_pool_size={pool_size} exceeds the {len(candidates)} free voxels "
                "in the largest free component after obstacle exclusions")
        chosen = sorted(rng.sample(range(len(candidates)), pool_size))
        return [[int(v) for v in candidates[index]] for index in chosen]

    scene_map = engine.planner.scene_map
    radius = float(engine.radius_m)
    boxes = exclusions["boxes"]

    def allowed(point: Sequence[float]) -> bool:
        return (scene_map.is_point_free(point)
                and not any(_point_in_exclusion_box(point, box, radius) for box in boxes))

    points: list[tuple[float, float, float]] = []
    if orders_spec.get("prefer_scene_pads"):
        for pad in scene.pads:
            point = (float(pad["x"]), float(pad["y"]), float(pad["altitude"]))
            if len(points) < pool_size and point not in points and allowed(point):
                points.append(point)
    remaining = pool_size - len(points)
    node_candidates = [tuple(float(v) for v in node) for node in engine.planner.nodes
                       if allowed(node) and tuple(float(v) for v in node) not in points]
    if remaining > len(node_candidates):
        raise ScenarioRunError(
            f"endpoint_pool_size={pool_size} cannot be filled: only {len(points) + len(node_candidates)} "
            "free planner nodes remain after obstacle exclusions")
    for index in sorted(rng.sample(range(len(node_candidates)), remaining)):
        points.append(node_candidates[index])
    return [[float(v) for v in point] for point in points]


def _realize_value(spec: Mapping[str, Any], kind: str, rng: random.Random, *,
                   index: int, distance_m: float = 0.0, reward: float = 0.0,
                   weight_kg: float = 0.0, priority: int = 0) -> Any:
    mode = spec["mode"]
    if mode == "fixed":
        return spec["value"]
    if mode == "cycle":
        return spec["values"][index % len(spec["values"])]
    if mode == "random_int":
        return rng.randint(spec["min"], spec["max"])
    if mode == "random_uniform":
        decimals = spec.get("decimals", 2)
        raw = rng.uniform(float(spec["min"]), float(spec["max"]))
        return min(max(round(raw, decimals), float(spec["min"])), float(spec["max"]))
    if mode == "distance_formula":
        value = ((float(spec["base"]) + float(spec["per_meter"]) * distance_m
                  + float(spec.get("weight_fee_per_kg", 0.0)) * weight_kg)
                 * (1.0 + float(spec.get("priority_surcharge", 0.0)) * priority))
        return round(max(0.0, value), 6)
    if mode == "fraction_of_reward":
        decimals = spec.get("decimals", 2)
        raw = rng.uniform(float(spec["min_fraction"]), float(spec["max_fraction"]))
        return round(max(0.0, min(1.0, raw)) * reward, decimals)
    raise ScenarioRunError(f"unsupported value mode {mode!r} for {kind}")


def _build_order_trace(orders_spec: Mapping[str, Any], rng: random.Random,
                       endpoints: Sequence[Sequence[Any]], *, distance_fn: Callable) -> list[dict[str, Any]]:
    """Realize the seeded order trace.  Draw order per order is fixed: priority,
    weight, deadline, reward (only if random), late penalty (if random)."""
    schedule: dict[int, int] = {}
    for tick, count in orders_spec["schedule"]:
        schedule[tick] = schedule.get(tick, 0) + count
    pool = [list(point) for point in endpoints]
    hub_every = int(orders_spec.get("hub_every", 0))
    trace: list[dict[str, Any]] = []
    serial = 0
    for tick in sorted(schedule):
        for _ in range(schedule[tick]):
            priority = _realize_value(orders_spec["priority"], "priority", rng, index=serial)
            weight_kg = float(_realize_value(orders_spec["weight_kg"], "weight_kg", rng,
                                             index=serial))
            deadline = _realize_value(orders_spec["deadline_ticks"], "deadline_ticks", rng,
                                      index=serial)
            origin = pool[0] if hub_every > 0 and serial % hub_every == 0 else rng.choice(pool)
            destination = rng.choice(pool)
            while destination == origin:
                destination = rng.choice(pool)
            distance_m = float(distance_fn(origin, destination))
            reward = float(_realize_value(orders_spec["reward"], "reward", rng, index=serial,
                                          distance_m=distance_m, weight_kg=weight_kg,
                                          priority=priority))
            late_penalty = float(_realize_value(orders_spec["late_penalty"], "late_penalty", rng,
                                                index=serial, reward=reward))
            if late_penalty > 0.0 and deadline is None:
                raise ScenarioRunError(
                    f"order {serial}: realized late_penalty={late_penalty} requires a "
                    "non-null deadline_ticks")
            trace.append({
                "task_id": serial,
                "effective_tick": int(tick),
                "origin": list(origin),
                "destination": list(destination),
                "priority": int(priority),
                "reward": reward,
                "weight_kg": weight_kg,
                "deadline_ticks": None if deadline is None else int(deadline),
                "late_penalty": late_penalty,
            })
            serial += 1
    if len(trace) != int(orders_spec["count"]):
        raise ScenarioRunError(
            f"order trace produced {len(trace)} orders but count={orders_spec['count']}")
    return trace


def _canonical_order_rows(rows: Sequence[Mapping[str, Any]], engine_kind: str) -> list[dict[str, Any]]:
    def point(value: Any) -> list[Any]:
        if engine_kind == "continuous":
            return [float(v) for v in value]
        return [int(v) for v in value]
    return [{
        "task_id": int(row["task_id"]),
        "effective_tick": int(row["effective_tick"]),
        "origin": point(row["origin"]),
        "destination": point(row["destination"]),
        "priority": int(row["priority"]),
        "reward": float(row.get("reward", 0.0)),
        "weight_kg": float(row.get("weight_kg", 0.0)),
        "deadline_ticks": (None if row.get("deadline_ticks") is None
                           else int(row["deadline_ticks"])),
        "late_penalty": float(row.get("late_penalty", 0.0)),
    } for row in rows]


def _trace_summary(trace: Sequence[Mapping[str, Any]]) -> dict[str, Any]:
    priorities = Counter(int(row["priority"]) for row in trace)
    ticks = [int(row["effective_tick"]) for row in trace]
    return {
        "order_count": len(trace),
        "total_supplied_reward": round(sum(float(row["reward"]) for row in trace), 6),
        "total_weight_kg": round(sum(float(row["weight_kg"]) for row in trace), 6),
        "priorities": {str(key): priorities[key] for key in sorted(priorities)},
        "orders_with_deadline": sum(row["deadline_ticks"] is not None for row in trace),
        "orders_with_late_penalty": sum(float(row["late_penalty"]) > 0 for row in trace),
        "first_order_tick": min(ticks) if ticks else None,
        "last_order_tick": max(ticks) if ticks else None,
    }


# ---------------------------------------------------------------------------
# Engine construction
# ---------------------------------------------------------------------------

def _load_urban_scene(path: Path) -> tuple[UrbanScene, dict[str, Any]]:
    try:
        data = json.loads(path.read_text(encoding="utf-8-sig"))
    except OSError as exc:
        raise ScenarioRunError(f"cannot read scene file {_display_path(path)}: {exc}") from None
    except json.JSONDecodeError as exc:
        raise ScenarioRunError(f"scene file {_display_path(path)} is not valid JSON: {exc}") from None
    if not isinstance(data, dict) or not {"width", "height"} <= set(data):
        raise ScenarioRunError(
            f"scene file {_display_path(path)} is not an UrbanScene JSON object; GeoJSON/"
            "CityJSON import is not supported by this runner")
    try:
        return UrbanScene.from_dict(data), data
    except (KeyError, TypeError, ValueError) as exc:
        raise ScenarioRunError(f"invalid UrbanScene in {_display_path(path)}: {exc}") from None


def _build_engine(scenario: Mapping[str, Any], scene: UrbanScene):
    engine_kind = scenario["engine"]
    config_values = dict(scenario.get("config", {}))
    config_kwargs: dict[str, Any] = {key: config_values[key] for key in config_values}
    config_kwargs.update(drone_count=int(scenario["fleet"]["count"]),
                         ticks=int(scenario["ticks"]), seed=int(scenario["seed"]),
                         arrival_rate=0.0)
    config = SimulationConfig(**config_kwargs)
    engine_options = dict(scenario.get("engine_options", {}))
    starts = scenario["fleet"].get("starts")
    if starts is not None:
        engine_options["starts"] = [list(point) for point in starts]

    if engine_kind == "continuous":
        from drone_swarm_sim.continuous_session import ContinuousUrbanSimulationEngine
        # ``planning_horizon`` lives in SimulationConfig for both engines and is
        # also the continuous constructor keyword; config is its single source.
        if config.planning_horizon is not None:
            engine_options["planning_horizon"] = config.planning_horizon
        try:
            engine = ContinuousUrbanSimulationEngine(scene, config, **engine_options)
        except (TypeError, ValueError) as exc:
            raise ScenarioRunError(f"continuous engine rejected scenario options: {exc}") from None
    else:
        from drone_swarm_sim.urban_session import UrbanSimulationEngine
        try:
            engine = UrbanSimulationEngine(scene, config, **engine_options)
        except (TypeError, ValueError) as exc:
            raise ScenarioRunError(f"legacy voxel engine rejected scenario options: {exc}") from None
    return engine, config


# ---------------------------------------------------------------------------
# Running one scenario once
# ---------------------------------------------------------------------------

def _make_check(checks: list[dict[str, Any]], name: str, ok: bool, detail: str) -> None:
    checks.append({"name": name, "ok": bool(ok), "detail": detail})


def _run_once(scenario: Mapping[str, Any], manifest_dir: Path, *,
              events_path: Path | None = None) -> dict[str, Any]:
    started = time.perf_counter()
    scenario_id = scenario["id"]
    seed = int(scenario["seed"])
    ticks = int(scenario["ticks"])
    engine_kind = scenario["engine"]
    orders_spec = scenario["orders"]

    scene_path = _resolve_asset(scenario["scene"], manifest_dir)
    scene, scene_data = _load_urban_scene(scene_path)
    engine, config = _build_engine(scenario, scene)

    resolved_options = dict(scenario.get("engine_options", {}))
    if scenario["fleet"].get("starts") is not None:
        resolved_options["starts"] = [list(point) for point in scenario["fleet"]["starts"]]
    if engine_kind == "continuous" and config.planning_horizon is not None:
        resolved_options["planning_horizon"] = config.planning_horizon
    resolved_config = {
        "drone_count": config.drone_count, "ticks": config.ticks, "seed": config.seed,
        "arrival_rate": config.arrival_rate, "planning_horizon": config.planning_horizon,
        "queue_limit": config.queue_limit, "resume_at": config.resume_at,
        "max_wait": config.max_wait, "solver": config.solver,
        "reuse_routes": config.reuse_routes, "yield_idle": config.yield_idle,
    }
    fleet = {"count": int(scenario["fleet"]["count"]),
             "starts": scenario["fleet"].get("starts")}
    config_payload = {"engine": engine_kind, "seed": seed, "ticks": ticks, "fleet": fleet,
                      "config": resolved_config, "engine_options": resolved_options}
    config_sha256 = sha256_hex(config_payload)

    exclusions = _declared_obstacle_exclusions(scenario, engine_kind)
    endpoint_rng = random.Random(_derived_seed(scenario_id, str(seed), "endpoints"))
    endpoints = _select_endpoints(engine, scene, engine_kind=engine_kind,
                                  orders_spec=orders_spec, rng=endpoint_rng,
                                  exclusions=exclusions)
    order_rng = random.Random(_derived_seed(scenario_id, str(seed), "orders"))

    if engine_kind == "continuous":
        distance_fn = lambda a, b: math.sqrt(sum((float(x) - float(y)) ** 2
                                                  for x, y in zip(a, b)))
    else:
        voxel_size_m = float(engine.planner.voxel_size_m)
        distance_fn = lambda a, b: sum(abs(int(x) - int(y)) for x, y in zip(a, b)) * voxel_size_m

    trace = _build_order_trace(orders_spec, order_rng, endpoints, distance_fn=distance_fn)
    generated_rows = _canonical_order_rows(trace, engine_kind)
    trace_sha256 = sha256_hex(generated_rows)
    orders_by_tick: dict[int, list[dict[str, Any]]] = {}
    for row in trace:
        orders_by_tick.setdefault(int(row["effective_tick"]), []).append(row)

    injections = scenario.get("injections", {}) or {}
    obstacles_by_tick: dict[int, list[Mapping[str, Any]]] = {}
    for row in injections.get("obstacles", []) or []:
        obstacles_by_tick.setdefault(int(row["at_tick"]), []).append(row)
    schedules_by_queue_tick: dict[int, list[Mapping[str, Any]]] = {}
    for row in injections.get("obstacle_schedule", []) or []:
        schedules_by_queue_tick.setdefault(int(row.get("queue_tick", 0)), []).append(row)
    status_by_tick: dict[int, list[Mapping[str, Any]]] = {}
    for row in injections.get("drone_status", []) or []:
        status_by_tick.setdefault(int(row["at_tick"]), []).append(row)

    pending_limit = resolved_options.get("pending_limit")
    if pending_limit is not None:
        for tick in range(ticks):
            queued = (len(orders_by_tick.get(tick, ())) + len(status_by_tick.get(tick, ()))
                      + len(obstacles_by_tick.get(tick, ()))
                      + len(schedules_by_queue_tick.get(tick, ())))
            if queued > pending_limit:
                raise ScenarioRunError(
                    f"tick {tick} queues {queued} commands, exceeding pending_limit="
                    f"{pending_limit}; raise pending_limit or reduce the burst at that tick")

    injections_queued: list[dict[str, Any]] = []
    injections_skipped: list[dict[str, Any]] = []
    tick_ms: list[float] = []
    recorded_orders_queued = 0

    for tick in range(ticks):
        for row in schedules_by_queue_tick.get(tick, ()):
            payload = {"effective_tick": int(row["effective_tick"]),
                       "add": row.get("add", []) or [], "remove": row.get("remove", []) or []}
            record = {"kind": "obstacle_schedule", "queued_at_tick": tick,
                      "effective_tick": int(row["effective_tick"]),
                      "add_ids": [box["id"] for box in payload["add"]] if engine_kind == "continuous"
                      else [list(cell) for cell in payload["add"]],
                      "remove": payload["remove"]}
            try:
                engine.schedule_obstacles([payload])
                injections_queued.append(record)
            except (ValueError, OverflowError, TypeError) as exc:
                injections_skipped.append(dict(record, error=str(exc)))
        for row in obstacles_by_tick.get(tick, ()):
            add = row.get("add", []) or []
            remove = row.get("remove", []) or []
            record = {"kind": "obstacle_update", "at_tick": tick,
                      "add_ids": [box["id"] for box in add] if engine_kind == "continuous"
                      else [list(cell) for cell in add],
                      "remove": remove}
            try:
                engine.update_obstacles(add=add, remove=remove)
                injections_queued.append(record)
            except (ValueError, OverflowError, TypeError) as exc:
                injections_skipped.append(dict(record, error=str(exc)))
        for row in status_by_tick.get(tick, ()):
            record = {"kind": "drone_status", "at_tick": tick,
                      "drone_id": int(row["drone_id"]), "status": row["status"],
                      "duration_ticks": row.get("duration_ticks"),
                      "reason": row.get("reason", "")}
            try:
                engine.set_drone_status(int(row["drone_id"]), row["status"],
                                        duration_ticks=row.get("duration_ticks"),
                                        reason=row.get("reason", ""))
                injections_queued.append(record)
            except (ValueError, OverflowError, TypeError) as exc:
                injections_skipped.append(dict(record, error=str(exc)))
        for row in orders_by_tick.get(tick, ()):
            try:
                engine.add_order(row["origin"], row["destination"], task_id=int(row["task_id"]),
                                 priority=int(row["priority"]), reward=float(row["reward"]),
                                 deadline_ticks=row["deadline_ticks"],
                                 late_penalty=float(row["late_penalty"]),
                                 weight_kg=float(row["weight_kg"]))
            except (ValueError, OverflowError, TypeError) as exc:
                raise ScenarioRunError(
                    f"generated order {row['task_id']} at tick {tick} was rejected by the "
                    f"engine ({type(exc).__name__}: {exc}); the trace/endpoint pool is invalid "
                    "for this scenario") from None
            recorded_orders_queued += 1
        tick_started = time.perf_counter()
        engine.step()
        tick_ms.append((time.perf_counter() - tick_started) * 1000.0)

    wall_seconds = time.perf_counter() - started
    result = engine.result()
    events = engine.event_log
    event_counts = dict(sorted(Counter(row.get("type") for row in events).items()))
    session_log = engine.session_log
    inputs = session_log.get("inputs", [])
    recorded_orders = [row for row in inputs if row.get("type") == "order"]
    recorded_rows = _canonical_order_rows(recorded_orders, engine_kind)
    recorded_sha256 = sha256_hex(recorded_rows)
    event_sha256 = sha256_hex(events)

    # Fast deterministic event-log write (JSONL, stable key order).
    events_file_display = None
    if events_path is not None:
        events_path.parent.mkdir(parents=True, exist_ok=True)
        lines = [json.dumps(_json_safe(row), sort_keys=True, ensure_ascii=False,
                            separators=(",", ":")) for row in events]
        events_path.write_text("\n".join(lines) + ("\n" if lines else ""), encoding="utf-8")
        events_file_display = _display_path(events_path)

    checks: list[dict[str, Any]] = []
    pricing_model = resolved_options.get("pricing_model", "manual")
    rewards_preserved = len(recorded_rows) == len(generated_rows) and all(
        math.isclose(got["reward"], want["reward"], rel_tol=0.0, abs_tol=1e-9)
        for got, want in zip(recorded_rows, generated_rows))
    trace_mismatches: list[str] = []
    if len(recorded_rows) != len(generated_rows):
        trace_mismatches.append(f"{len(recorded_rows)} recorded vs {len(generated_rows)} generated")
    else:
        for index, (want, got) in enumerate(zip(generated_rows, recorded_rows)):
            for key in ("task_id", "effective_tick", "origin", "destination", "priority",
                        "weight_kg", "deadline_ticks", "late_penalty"):
                if got[key] != want[key]:
                    trace_mismatches.append(f"order {index} {key}: {got[key]!r} != {want[key]!r}")
            if pricing_model == "manual" and not math.isclose(
                    got["reward"], want["reward"], rel_tol=0.0, abs_tol=1e-9):
                trace_mismatches.append(
                    f"order {index} reward: {got['reward']!r} != {want['reward']!r}")
            if len(trace_mismatches) >= 6:
                break
    _make_check(checks, "order_trace_matches", not trace_mismatches,
                (f"{len(recorded_rows)}/{len(generated_rows)} orders recorded with identical "
                 "task_id/tick/endpoints/priority/weight/deadline/penalty"
                 + ("" if pricing_model == "manual"
                    else f"; reward repriced by pricing_model={pricing_model}")
                 + ("" if not trace_mismatches else "; " + "; ".join(trace_mismatches[:5]))))

    generated = int(result.get("generated_tasks", 0))
    accounted = sum(int(result.get(key) or 0) for key in (
        "completed_tasks", "rejected_tasks", "expired_tasks", "cancelled_tasks",
        "waiting_tasks", "in_service_tasks"))
    _make_check(checks, "order_funnel_accounts",
                generated == accounted == len(trace),
                f"generated={generated}, accounted terminal+active={accounted}, "
                f"successfully queued={len(trace)}")

    rebuilt = build_ledgers(events, tasks=engine._tasks, ticks=engine.tick,
                            stats=engine._stats, completed_orders=result.get("completed_tasks"))
    order_ledger = rebuilt["order_ledger"]
    conservation = order_ledger["conservation"]
    conservation_issues = list(conservation.get("issues", []))
    _make_check(checks, "order_ledger_balanced",
                bool(conservation.get("balanced")) and not conservation_issues,
                "order event ledger rebuilt from the event log is balanced"
                if conservation.get("balanced") and not conservation_issues
                else f"balanced={conservation.get('balanced')}, issues={conservation_issues[:4]}")

    engine_ledger = None
    if engine_kind == "continuous":
        engine_ledger = engine.ledger()
        ledger_matches = (engine_ledger["order_ledger"] == order_ledger
                          and engine_ledger["safety_ledger"] == rebuilt["safety_ledger"])
        _make_check(checks, "ledger_rebuild_matches_engine", ledger_matches,
                    "engine order/safety ledgers equal the ledgers rebuilt from the event log"
                    if ledger_matches else "engine ledger view differs from the rebuilt ledger")

    lifecycle = build_lifecycle_ledger(events)
    if engine_kind == "continuous":
        lifecycle = engine.lifecycle_ledger()
    lifecycle_counts = lifecycle.get("counts", {})

    settlement = None
    if engine_kind == "continuous" and resolved_options.get("settlement_model", "none") == "basic":
        settlement_ledger = engine.settlement_ledger()
        settlement_summary = settlement_ledger["summary"]
        settlement = {"enabled": True, "model": "basic", "summary": settlement_summary,
                      "record_count": len(settlement_ledger["records"])}
        monetary_keys = ("revenue", "penalties", "energy_cost", "charging_cost",
                         "maintenance_cost", "battery_depreciation_cost", "pad_fee_cost",
                         "insurance_cost", "labor_cost", "direct_cost", "platform_commission",
                         "total_cost", "owner_net", "platform_profit", "overall_profit",
                         "settled_distance_m")
        close = lambda a, b: abs(float(a) - float(b)) <= 1e-6
        result_matches = all(close(result.get(key, 0.0), settlement_summary[key])
                             for key in monetary_keys) and all(
            int(result.get(key, 0)) == int(settlement_summary[key])
            for key in ("settled_tasks", "settled_completed_tasks"))
        identities = (
            close(settlement_summary["overall_profit"],
                  settlement_summary["owner_net"] + settlement_summary["platform_profit"]),
            close(settlement_summary["total_cost"],
                  settlement_summary["direct_cost"] + settlement_summary["platform_commission"]),
            close(settlement_summary["owner_net"],
                  settlement_summary["revenue"] - settlement_summary["penalties"]
                  - settlement_summary["direct_cost"] - settlement_summary["platform_commission"]),
            close(settlement_summary["platform_profit"],
                  settlement_summary["platform_commission"]),
        )
        terminal_count = accounted - int(result.get("waiting_tasks") or 0) - int(
            result.get("in_service_tasks") or 0)
        _make_check(checks, "settlement_ledger_consistent",
                    result_matches and all(identities)
                    and int(settlement_summary["settled_tasks"]) == terminal_count,
                    f"result fields match settlement summary={result_matches}; identities="
                    f"{identities}; settled_tasks={settlement_summary['settled_tasks']} "
                    f"vs terminal tasks={terminal_count}")
    elif engine_kind == "continuous":
        settlement = {"enabled": False, "model": "none", "summary": None, "record_count": 0}

    conflict_keys = ("collisions", "vertex_conflicts", "edge_conflicts", "separation_conflicts")
    conflict_detail = {key: int(result.get(key) or 0) for key in conflict_keys}
    _make_check(checks, "no_recorded_conflicts", all(value == 0 for value in conflict_detail.values()),
                "; ".join(f"{key}={value}" for key, value in conflict_detail.items()))

    minimum_separation = result.get("minimum_separation_m")
    radius = float(resolved_options.get("radius_m", 0.15 if engine_kind == "continuous" else 0.15))
    if minimum_separation is None:
        separation_ok, separation_detail = True, "no multi-drone separation sample was recorded"
    else:
        separation_ok = float(minimum_separation) >= 2.0 * radius - 1e-6
        separation_detail = (f"minimum_separation_m={float(minimum_separation):.6f} vs required "
                             f"2*radius_m={2.0 * radius:.6f}")
    _make_check(checks, "safety_minimum_separation", separation_ok, separation_detail)

    # Battery bounds (only when a resource layer is active and batteries are exposed).
    resource_model = resolved_options.get("resource_model", "none")
    if resource_model != "none":
        snapshot = engine.snapshot()
        batteries = [drone for drone in snapshot.get("drones", []) if "battery_wh" in drone]
        if batteries:
            bad = []
            for drone in batteries:
                battery = float(drone["battery_wh"])
                capacity = float(drone.get("battery_capacity_wh", 0.0))
                if battery < -1e-9 or battery > capacity + 1e-6:
                    bad.append({"drone_id": drone.get("drone_id"), "battery_wh": battery,
                                "battery_capacity_wh": capacity})
            _make_check(checks, "battery_within_bounds", not bad,
                        f"checked {len(batteries)} drones; violations={bad}")
        else:
            _make_check(checks, "battery_within_bounds", False,
                        "resource layer is enabled but final snapshot exposes no battery_wh fields")

    metrics: dict[str, Any] = {name: result.get(name) for name in METRIC_FIELDS}
    metrics["facility_events"] = sum(int(event_counts.get(kind, 0)) for kind in FACILITY_EVENT_TYPES)
    metrics["charge_started"] = int(event_counts.get("charge_started", 0))
    metrics["charge_finished"] = int(event_counts.get("charge_finished", 0))
    metrics["lifecycle_status_changes"] = int(lifecycle.get("change_count", 0))
    metrics["lifecycle_ignored_commands"] = int(lifecycle.get("ignored_count", 0))
    metrics["event_count"] = len(events)
    # A single comparable "emergency activity" count: new emergency decisions plus
    # requeues of pre-pickup orders (arrival/hold events are visible separately).
    metrics["emergency_events"] = sum(int(result.get(key) or 0) for key in (
        "emergency_returns", "emergency_landings", "emergency_requeues"))
    metrics = _json_safe(metrics)

    def expectation_value(key: str) -> Any:
        if key == "emergency_events_min":
            return metrics["emergency_events"]
        if key == "lifecycle_changes_min":
            return metrics["lifecycle_status_changes"]
        if key == "facility_charge_events_min":
            return metrics["charge_started"]
        if key == "settlement_records_min":
            return metrics["settled_tasks"]
        if key == "settlement_completed_min":
            return metrics["settled_completed_tasks"]
        if key == "penalized_or_expired_min":
            return int(metrics["penalized_tasks"] or 0) + int(metrics["expired_tasks"] or 0)
        return metrics[key[:-4]] if key.endswith("_min") else metrics[key]

    for key, required in (scenario.get("expect", {}) or {}).items():
        actual = expectation_value(key)
        ok = actual is not None and float(actual) >= float(required)
        _make_check(checks, f"expect_{key}", ok,
                    f"actual={actual!r}, required minimum={required!r}")

    if engine_kind == "continuous":
        decision_ledger = engine.decision_ledger()
        decision_aggregate = decision_ledger.get("aggregate", {})
        decision_summary = {key: decision_aggregate.get(key) for key in (
            "calls", "dispatch_calls", "planning_calls", "selected_count",
            "infeasible_pairs", "failed_count", "held_count", "latency_ms")}
    else:
        decision_summary = {"calls": 0, "dispatch_calls": 0, "planning_calls": 0,
                            "selected_count": 0, "infeasible_pairs": 0, "failed_count": 0,
                            "held_count": 0, "latency_ms": None}

    fingerprint = getattr(engine, "config_fingerprint", None) if engine_kind == "continuous" else None
    run_digest = sha256_hex({"result": _json_safe(result), "events_sha256": event_sha256,
                             "trace_sha256": trace_sha256, "config_fingerprint": fingerprint,
                             "settlement_summary": settlement["summary"] if settlement else None})

    ordered_ms = sorted(tick_ms)
    timings = {
        "wall_seconds": round(wall_seconds, 6),
        "tick_ms": {
            "count": len(tick_ms),
            "min": min(tick_ms) if tick_ms else None,
            "mean": statistics.fmean(tick_ms) if tick_ms else None,
            "p50": _percentile(ordered_ms, 0.50),
            "p95": _percentile(ordered_ms, 0.95),
            "max": max(tick_ms) if tick_ms else None,
        },
        "scope": TIMING_SCOPE,
    }

    failed_checks = [check for check in checks if not check["ok"]]
    status = "passed" if not failed_checks else "failed"
    failure_reasons = [f"{check['name']}: {check['detail']}" for check in failed_checks]
    if injections_skipped:
        failure_reasons.append(f"{len(injections_skipped)} injection(s) were rejected at "
                               "queue time; see injections.skipped")
        status = "failed"

    order_ledger_summary = {
        "balanced": bool(conservation.get("balanced")),
        "issues": conservation_issues,
        "funnel": order_ledger.get("funnel", {}),
        "conservation_checks": [
            {"name": check.get("name"), "ok": check.get("ok")}
            for check in conservation.get("checks", [])],
    }
    safety_ledger = rebuilt["safety_ledger"]
    ledger_summary = {
        "order": order_ledger_summary,
        "safety_counts": {key: value for key, value in safety_ledger.get("counts", {}).items()
                          if value},
        "safety_rates": safety_ledger.get("rates", {}),
        "decision": decision_summary,
        "lifecycle": {"change_count": lifecycle.get("change_count", 0),
                      "ignored_count": lifecycle.get("ignored_count", 0),
                      "counts": {key: value for key, value in lifecycle_counts.items() if value},
                      "changes": lifecycle.get("changes", [])[:20],
                      "ignored": lifecycle.get("ignored", [])[:20]},
        "settlement": settlement,
    }

    record = {
        "id": scenario_id,
        "name": scenario["name"],
        "description": scenario["description"],
        "family": scenario["family"],
        "engine": engine_kind,
        "status": status,
        "failure_reasons": failure_reasons,
        "config": {"seed": seed, "ticks": ticks, "fleet": fleet,
                   "config": resolved_config, "engine_options": resolved_options,
                   "scene": _display_path(scene_path)},
        "hashes": {
            "scenario_sha256": sha256_hex(scenario),
            "scene_sha256": sha256_hex(scene_data),
            "seed": seed,
            "config_sha256": config_sha256,
            "trace_sha256": trace_sha256,
            "recorded_trace_sha256": recorded_sha256,
            "engine_config_fingerprint": fingerprint,
            "event_log_sha256": event_sha256,
            "run_digest": run_digest,
        },
        "trace": {
            "order_count": len(trace),
            "schedule": [list(entry) for entry in orders_spec["schedule"]],
            "endpoint_pool": endpoints,
            "summary": _trace_summary(trace),
            "sha256": trace_sha256,
            "recorded_sha256": recorded_sha256,
            "rewards_preserved": rewards_preserved,
            "orders": trace,
        },
        "injections": {
            "queued": injections_queued,
            "skipped": injections_skipped,
            "counts": {
                "obstacle_updates_queued": sum(row["kind"] == "obstacle_update"
                                                for row in injections_queued),
                "obstacle_schedules_queued": sum(row["kind"] == "obstacle_schedule"
                                                  for row in injections_queued),
                "drone_status_queued": sum(row["kind"] == "drone_status"
                                           for row in injections_queued),
                "queue_time_skips": len(injections_skipped),
            },
            "runtime_effects": {
                "obstacles_updated_events": int(event_counts.get("obstacles_updated", 0)),
                "obstacles_rejected_events": int(event_counts.get("obstacles_rejected", 0)),
                "obstacles_scheduled_events": int(event_counts.get("obstacles_scheduled", 0)),
                "drone_status_changed_events": int(event_counts.get("drone_status_changed", 0)),
                "drone_status_ignored_events": int(event_counts.get("drone_status_ignored", 0)),
                "emergency_events": int(metrics["emergency_events"] or 0),
                "charge_started_events": int(event_counts.get("charge_started", 0)),
            },
        },
        "metrics": metrics,
        "engine_result": _json_safe(result),
        "event_counts": event_counts,
        "ledger": ledger_summary,
        "checks": checks,
        "timings": timings,
        "events_file": events_file_display,
        "notes": list(scenario.get("notes", []) or []),
        "tags": list(scenario.get("tags", []) or []),
        "determinism": {"repeat_count": 1, "checked": False, "matches": None,
                        "digest": run_digest, "scope": DIGEST_SCOPE},
    }
    return record


def _error_record(scenario: Mapping[str, Any], message: str, *, error: bool) -> dict[str, Any]:
    return {
        "id": scenario.get("id"), "name": scenario.get("name"),
        "description": scenario.get("description"), "family": scenario.get("family"),
        "engine": scenario.get("engine"), "status": "error" if error else "failed",
        "failure_reasons": [message], "checks": [],
        "config": {"seed": scenario.get("seed"), "ticks": scenario.get("ticks"),
                   "fleet": scenario.get("fleet"),
                   "config": scenario.get("config", {}),
                   "engine_options": scenario.get("engine_options", {}),
                   "scene": scenario.get("scene")},
        "hashes": {}, "trace": None, "injections": None, "metrics": {},
        "engine_result": None, "event_counts": {}, "ledger": None, "timings": None,
        "events_file": None, "notes": list(scenario.get("notes", []) or []),
        "tags": list(scenario.get("tags", []) or []),
        "determinism": {"repeat_count": 1, "checked": False, "matches": None,
                        "digest": None, "scope": DIGEST_SCOPE},
        "error_traceback": traceback.format_exc(limit=8),
    }


def _execute_scenario(scenario: Mapping[str, Any], manifest_dir: Path, *,
                      repeat: int, events_path: Path | None) -> dict[str, Any]:
    try:
        record = _run_once(scenario, manifest_dir, events_path=events_path)
    except ScenarioRunError as exc:
        return _error_record(scenario, str(exc), error=True)
    except Exception as exc:  # keep going: one broken scenario must not hide others
        return _error_record(scenario, f"{type(exc).__name__}: {exc}", error=True)

    determinism = record["determinism"]
    determinism["repeat_count"] = repeat
    if repeat > 1:
        digests = [record["hashes"]["run_digest"]]
        run_wall_seconds = [record["timings"]["wall_seconds"]]
        for _ in range(repeat - 1):
            try:
                again = _run_once(scenario, manifest_dir, events_path=None)
            except Exception as exc:  # a repeat failure is a determinism failure
                record["checks"].append({"name": "deterministic_repeat", "ok": False,
                                         "detail": f"repeat run raised {type(exc).__name__}: {exc}"})
                record["status"] = "failed"
                record["failure_reasons"].append(f"deterministic_repeat: {exc}")
                determinism.update(checked=True, matches=False, digests=digests)
                break
            digests.append(again["hashes"]["run_digest"])
            run_wall_seconds.append(again["timings"]["wall_seconds"])
        else:
            matches = len(set(digests)) == 1
            determinism.update(checked=True, matches=matches, digests=digests,
                               repeat_wall_seconds=run_wall_seconds)
            record["checks"].append({
                "name": "deterministic_repeat", "ok": matches,
                "detail": (f"{repeat} runs with the same seed/config produced identical "
                           "deterministic digests") if matches else
                          (f"{repeat} runs produced {len(set(digests))} distinct digests: "
                           f"{digests}")})
            if not matches:
                record["status"] = "failed"
                record["failure_reasons"].append(
                    "deterministic_repeat: repeated runs with the same seed/config differ")
    return record


# ---------------------------------------------------------------------------
# Library execution and reporting
# ---------------------------------------------------------------------------

def _planned_skip(scenario: Mapping[str, Any]) -> dict[str, Any]:
    return {"id": scenario.get("id"), "name": scenario.get("name"),
            "family": scenario.get("family"), "status": "planned",
            "reason": scenario.get("reason"), "description": scenario.get("description")}


def _selected_ids(selected: Iterable[str] | None) -> set[str] | None:
    if selected is None:
        return None
    if isinstance(selected, str):
        selected = [part.strip() for part in selected.split(",") if part.strip()]
    ids = {str(item).strip() for item in selected if str(item).strip()}
    if not ids:
        raise ScenarioLibraryError("no scenario ids were selected")
    return ids


def run_library(manifest_path: Path | str, *, output_path: Path | str | None = None,
                selected: Iterable[str] | None = None, quick: bool = False,
                repeat: int = 1, write_events: bool = True,
                events_dir: Path | str | None = None,
                progress: Callable[[dict[str, Any]], None] | None = None) -> dict[str, Any]:
    """Run the selected manifest scenarios and optionally write JSON/Markdown reports."""
    if not _is_int(repeat) or repeat < 1:
        raise ScenarioLibraryError("repeat must be a positive integer")
    manifest_path = Path(manifest_path)
    manifest = load_manifest(manifest_path)
    manifest_dir = manifest_path.parent
    manifest_sha256 = sha256_hex(manifest)
    selected_ids = _selected_ids(selected)
    all_ids = {scenario["id"] for scenario in manifest["scenarios"]}
    if selected_ids is not None:
        unknown = sorted(selected_ids - all_ids)
        if unknown:
            raise ScenarioLibraryError(
                f"unknown scenario id(s): {', '.join(unknown)}; available: "
                f"{', '.join(sorted(all_ids))}")

    output = Path(output_path) if output_path is not None else None
    if write_events and events_dir is None and output is not None:
        events_dir = output.parent / (output.stem + "_events")
    event_root = Path(events_dir) if events_dir is not None else None

    runs: list[dict[str, Any]] = []
    skipped: list[dict[str, Any]] = []
    for scenario in manifest["scenarios"]:
        scenario_id = scenario["id"]
        if scenario["status"] == "planned":
            skipped.append(_planned_skip(scenario))
            continue
        if selected_ids is not None and scenario_id not in selected_ids:
            skipped.append({"id": scenario_id, "name": scenario["name"],
                            "family": scenario["family"], "status": "filtered_out",
                            "reason": "not selected by --scenario"})
            continue
        if quick and selected_ids is None and not scenario.get("quick", False):
            skipped.append({"id": scenario_id, "name": scenario["name"],
                            "family": scenario["family"], "status": "filtered_out",
                            "reason": "not marked quick in the manifest (--quick)"})
            continue
        optional_skip = _optional_solver_skip(scenario)
        if optional_skip is not None:
            skipped.append({"id": scenario_id, "name": scenario["name"],
                            "family": scenario["family"], "status": "skipped_optional_solver",
                            "reason": optional_skip})
            continue
        events_path = (event_root / f"{scenario_id}.jsonl") if (
            write_events and event_root is not None) else None
        record = _execute_scenario(scenario, manifest_dir, repeat=repeat,
                                   events_path=events_path)
        runs.append(record)
        if progress is not None:
            progress(record)

    skipped_by_status = dict(sorted(Counter(row["status"] for row in skipped).items()))
    failed = sum(row["status"] != "passed" for row in runs)
    summary = {
        "manifest_scenarios": len(manifest["scenarios"]),
        "planned": sum(row.get("status") == "planned" for row in manifest["scenarios"]),
        "implemented": sum(row.get("status") == "implemented" for row in manifest["scenarios"]),
        "selected": len(runs) + sum(row["status"] == "skipped_optional_solver"
                                    for row in skipped),
        "executed": len(runs),
        "passed": sum(row["status"] == "passed" for row in runs),
        "failed": failed,
        "skipped": len(skipped),
        "skipped_by_status": skipped_by_status,
        "overall_status": "passed" if failed == 0 else "failed",
    }
    report: dict[str, Any] = {
        "schema_version": REPORT_SCHEMA_VERSION,
        "report_type": "scenario_library",
        "library": {"path": _display_path(manifest_path), "sha256": manifest_sha256,
                    "library_version": manifest["library_version"],
                    "schema_version": manifest["schema_version"],
                    "description": manifest["description"]},
        "runner": {"name": "run_scenario_library.py", "version": RUNNER_VERSION,
                   "python": platform.python_version(), "platform": platform.platform(),
                   "git_commit": _git_revision()},
        "generated_at_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "selection": {"scenarios": sorted(selected_ids) if selected_ids is not None else None,
                      "quick": bool(quick), "repeat": repeat,
                      "events_written": bool(write_events and event_root is not None)},
        "summary": summary,
        "metrics_dictionary": {"source": "run_scenario_library.METRIC_FIELDS",
                               "fields": list(METRIC_FIELDS),
                               "groups": [{"name": name, "fields": list(fields)}
                                          for name, fields in METRIC_GROUPS]},
        "runs": runs,
        "skipped": skipped,
        "limitations": list(LIMITATIONS),
        "determinism_scope": DIGEST_SCOPE,
        "timing_scope": TIMING_SCOPE,
        "outputs": {"json": None, "markdown": None, "events_dir": _display_path(event_root)},
    }
    report = _json_safe(report)
    if output is not None:
        markdown_path = output.with_suffix(".md")
        report["outputs"] = {"json": _display_path(output),
                             "markdown": _display_path(markdown_path),
                             "events_dir": _display_path(event_root)}
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False)
                          + "\n", encoding="utf-8")
        markdown = render_markdown(report)
        markdown_path.write_text(markdown, encoding="utf-8")
    return report


# ---------------------------------------------------------------------------
# Markdown rendering
# ---------------------------------------------------------------------------

def _cell(value: Any) -> str:
    if value is None:
        return "-"
    if isinstance(value, bool):
        return "yes" if value else "no"
    if isinstance(value, float):
        return f"{value:.6g}"
    return str(value).replace("|", "\\|").replace("\n", " ")


def _fmt_number(value: Any) -> str:
    if value is None:
        return "-"
    if isinstance(value, bool):
        return "yes" if value else "no"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        return f"{value:.4g}"
    return _cell(value)


def _table(headers: Sequence[str], rows: Sequence[Sequence[Any]]) -> list[str]:
    lines = ["| " + " | ".join(headers) + " |",
             "| " + " | ".join("---" for _ in headers) + " |"]
    for row in rows:
        lines.append("| " + " | ".join(_cell(value) for value in row) + " |")
    return lines


def render_markdown(report: Mapping[str, Any]) -> str:
    """Render the machine-readable report as a compact Markdown document."""
    library = report.get("library", {})
    summary = report.get("summary", {})
    runner = report.get("runner", {})
    selection = report.get("selection", {})
    lines: list[str] = ["# Scenario library report", ""]
    lines.append(f"- Library: `{library.get('path')}` (version "
                 f"{library.get('library_version')}, schema {library.get('schema_version')})")
    lines.append(f"- Library SHA-256: `{library.get('sha256')}`")
    lines.append(f"- Generated (UTC): {report.get('generated_at_utc')}")
    lines.append(f"- Runner: `{runner.get('name')}` v{runner.get('version')}; Python "
                 f"{runner.get('python')}; platform `{runner.get('platform')}`"
                 + (f"; git `{runner.get('git_commit')}`" if runner.get("git_commit") else ""))
    lines.append(f"- Selection: scenarios={selection.get('scenarios')}, "
                 f"quick={selection.get('quick')}, repeat={selection.get('repeat')}")
    lines.append(f"- Result: **{summary.get('passed', 0)} passed, "
                 f"{summary.get('failed', 0)} failed** of {summary.get('executed', 0)} executed; "
                 f"{summary.get('skipped', 0)} skipped "
                 f"({summary.get('skipped_by_status', {})})")
    lines.append("")

    headers = ["Scenario", "Family", "Engine", "Status", "Completed/Generated", "Admission",
               "Completion", "Revenue", "Penalties", "Net profit", "Overall profit",
               "Safety holds", "Conflicts", "Min sep m", "Wall s"]
    rows = []
    for run in report.get("runs", []):
        metrics = run.get("metrics", {}) or {}
        rows.append([
            run.get("id"), run.get("family"), run.get("engine"), run.get("status"),
            f"{_fmt_number(metrics.get('completed_tasks'))}/"
            f"{_fmt_number(metrics.get('generated_tasks'))}",
            _fmt_number(metrics.get("admission_rate")),
            _fmt_number(metrics.get("completion_rate")),
            _fmt_number(metrics.get("revenue")), _fmt_number(metrics.get("penalties")),
            _fmt_number(metrics.get("net_profit")), _fmt_number(metrics.get("overall_profit")),
            _fmt_number(metrics.get("safety_holds")),
            _fmt_number(metrics.get("separation_conflicts")),
            _fmt_number(metrics.get("minimum_separation_m")),
            _fmt_number((run.get("timings") or {}).get("wall_seconds")),
        ])
    lines.append("## Summary")
    lines.append("")
    if rows:
        lines.extend(_table(headers, rows))
    else:
        lines.append("_No scenario was executed._")
    lines.append("")
    lines.append("`Overall profit` is the settlement-aware measure and is only present when "
                 "`settlement_model=basic`; `net_profit` keeps the legacy revenue-minus-penalties "
                 "definition. `-` means the field is not available for that engine or layer.")
    lines.append("")

    lines.append("## Executed scenarios")
    lines.append("")
    for run in report.get("runs", []):
        hashes = run.get("hashes") or {}
        config = run.get("config") or {}
        metrics = run.get("metrics") or {}
        lines.append(f"### `{run.get('id')}` - {str(run.get('status')).upper()}")
        lines.append("")
        lines.append(str(run.get("description", "")))
        lines.append("")
        lines.append(f"- Family: `{run.get('family')}`; engine: `{run.get('engine')}`; "
                     f"seed: {config.get('seed')}; ticks: {config.get('ticks')}; "
                     f"fleet: {((config.get('fleet') or {}).get('count'))}")
        lines.append(f"- Scenario hash: `{hashes.get('scenario_sha256')}`; config hash: "
                     f"`{hashes.get('config_sha256')}`; trace hash: `{hashes.get('trace_sha256')}`")
        lines.append(f"- Engine config fingerprint: "
                     f"`{hashes.get('engine_config_fingerprint')}`")
        lines.append(f"- Event log SHA-256: `{hashes.get('event_log_sha256')}`; run digest: "
                     f"`{hashes.get('run_digest')}`")
        if run.get("events_file"):
            lines.append(f"- Event log: [{run['events_file']}]({run['events_file']})")
        trace = run.get("trace")
        if trace:
            trace_summary = trace.get("summary", {})
            lines.append(f"- Order trace: {trace.get('order_count')} orders; "
                         f"ticks {trace_summary.get('first_order_tick')}.."
                         f"{trace_summary.get('last_order_tick')}; supplied reward "
                         f"{trace_summary.get('total_supplied_reward')}; "
                         f"deadlines {trace_summary.get('orders_with_deadline')}; "
                         f"late penalties {trace_summary.get('orders_with_late_penalty')}")
        injections = run.get("injections")
        if injections:
            counts = injections.get("counts", {})
            lines.append(f"- Injections queued: {counts.get('obstacle_updates_queued', 0)} "
                         f"obstacle updates, {counts.get('obstacle_schedules_queued', 0)} "
                         f"obstacle schedules, {counts.get('drone_status_queued', 0)} "
                         f"lifecycle commands; queue-time skips: "
                         f"{counts.get('queue_time_skips', 0)}")
            effects = injections.get("runtime_effects", {})
            lines.append(f"- Injection effects: obstacles updated "
                         f"{effects.get('obstacles_updated_events', 0)}, rejected "
                         f"{effects.get('obstacles_rejected_events', 0)}, status changes "
                         f"{effects.get('drone_status_changed_events', 0)}, status ignored "
                         f"{effects.get('drone_status_ignored_events', 0)}, emergency events "
                         f"{effects.get('emergency_events', 0)}, charge started "
                         f"{effects.get('charge_started_events', 0)}")
        timings = run.get("timings") or {}
        tick_timings = timings.get("tick_ms") or {}
        if tick_timings:
            lines.append(f"- Wall time: {timings.get('wall_seconds')} s; per-tick ms "
                         f"mean/p50/p95/max = {_fmt_number(tick_timings.get('mean'))}/"
                         f"{_fmt_number(tick_timings.get('p50'))}/"
                         f"{_fmt_number(tick_timings.get('p95'))}/"
                         f"{_fmt_number(tick_timings.get('max'))}")
        determinism = run.get("determinism") or {}
        lines.append(f"- Determinism: repeat_count={determinism.get('repeat_count')}, "
                     f"checked={determinism.get('checked')}, matches="
                     f"{determinism.get('matches')}")
        lines.append("")
        metric_lines: list[tuple[str, str, str]] = []
        for group_name, fields in METRIC_GROUPS:
            for field in fields:
                value = metrics.get(field)
                if value is not None:
                    metric_lines.append((group_name, field, _fmt_number(value)))
        if metric_lines:
            lines.extend(_table(["Group", "Metric", "Value"], metric_lines))
            lines.append("")
        checks = run.get("checks") or []
        if checks:
            lines.extend(_table(["Check", "Result", "Detail"],
                                [[check.get("name"), "PASS" if check.get("ok") else "FAIL",
                                  check.get("detail")] for check in checks]))
            lines.append("")
        if run.get("failure_reasons"):
            lines.append("**Failure reasons**")
            lines.append("")
            for reason in run["failure_reasons"]:
                lines.append(f"- {reason}")
            lines.append("")
        notes = run.get("notes") or []
        if notes:
            lines.append("Notes:")
            lines.append("")
            for note in notes:
                lines.append(f"- {note}")
            lines.append("")

    lines.append("## Skipped and planned")
    lines.append("")
    if report.get("skipped"):
        lines.extend(_table(["Scenario", "Family", "Status", "Reason"],
                            [[row.get("id"), row.get("family"), row.get("status"),
                              row.get("reason")] for row in report["skipped"]]))
    else:
        lines.append("_No skipped scenarios._")
    lines.append("")
    lines.append("## Limitations and determinism")
    lines.append("")
    for limitation in report.get("limitations", []):
        lines.append(f"- {limitation}")
    lines.append(f"- Determinism digest scope: {report.get('determinism_scope')}")
    lines.append(f"- Timing scope: {report.get('timing_scope')}")
    lines.append("")
    return "\n".join(lines)


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def _parse_selected(values: Iterable[str] | None) -> list[str] | None:
    if not values:
        return None
    ids: list[str] = []
    for value in values:
        for part in value.split(","):
            part = part.strip()
            if part and part not in ids:
                ids.append(part)
    return ids or None


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="run_scenario_library.py",
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--manifest", default=str(DEFAULT_MANIFEST),
                        help="scenario library manifest (default: scenarios/library.json)")
    parser.add_argument("--scenario", action="append", default=None, metavar="ID[,ID...]",
                        help="run only these scenario ids; repeatable and comma-separated "
                             "(default: all implemented scenarios in the manifest)")
    parser.add_argument("--output", default=str(DEFAULT_OUTPUT),
                        help="JSON report path; a .md companion is written next to it "
                             "(default: outputs/scenario_library_report.json)")
    parser.add_argument("--quick", action="store_true",
                        help="without --scenario, run only scenarios marked quick in the manifest")
    parser.add_argument("--repeat", type=int, default=1, metavar="N",
                        help="run every selected scenario N times and compare deterministic "
                             "digests (default: 1, no repeat check)")
    parser.add_argument("--events-dir", default=None,
                        help="directory for per-scenario JSONL event logs (default: "
                             "<output stem>_events next to the report)")
    parser.add_argument("--no-events", action="store_true",
                        help="do not write per-scenario JSONL event logs")
    parser.add_argument("--list", action="store_true",
                        help="list the manifest scenarios and exit without running them")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    manifest_path = Path(args.manifest)
    if args.list:
        try:
            manifest = load_manifest(manifest_path)
        except ScenarioLibraryError as exc:
            print(f"error: {exc}", file=sys.stderr)
            return 2
        for scenario in manifest["scenarios"]:
            flags = []
            if scenario.get("quick"):
                flags.append("quick")
            if scenario.get("status") == "planned":
                flags.append("planned")
            print(f"{scenario['id']:<38} {scenario['family']:<22} "
                  f"{scenario.get('engine', '-'):<10} {scenario['status']:<11} "
                  f"{','.join(flags):<14} {scenario['name']}")
        return 0
    selected = _parse_selected(args.scenario)
    if args.repeat < 1:
        parser.error("--repeat must be a positive integer")
    completed = 0

    def progress(record: dict[str, Any]) -> None:
        nonlocal completed
        completed += 1
        metrics = record.get("metrics") or {}
        print(f"[{completed}] {record['id']}: {record['status']} "
              f"(completed={metrics.get('completed_tasks')}, "
              f"generated={metrics.get('generated_tasks')}, "
              f"wall={_fmt_number((record.get('timings') or {}).get('wall_seconds'))}s)",
              flush=True)

    try:
        report = run_library(manifest_path, output_path=Path(args.output), selected=selected,
                             quick=args.quick, repeat=args.repeat,
                             write_events=not args.no_events, events_dir=args.events_dir,
                             progress=progress)
    except ScenarioLibraryError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    summary = report["summary"]
    print(f"summary: {summary['passed']} passed, {summary['failed']} failed, "
          f"{summary['skipped']} skipped ({summary['skipped_by_status']})")
    print(f"json: {report['outputs']['json']}")
    print(f"markdown: {report['outputs']['markdown']}")
    if report.get("selection", {}).get("events_written"):
        print(f"events: {report['outputs']['events_dir']}")
    for run in report["runs"]:
        if run["status"] != "passed":
            print(f"FAILED {run['id']}: {'; '.join(run.get('failure_reasons', []))}",
                  file=sys.stderr)
    return 0 if summary["failed"] == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
