"""Deterministic audit ledgers derived from event logs and engine state.

This module is deliberately stdlib-only and side-effect free: the builder
functions never mutate the event iterables, task records or statistics passed
to them, and they return fresh dictionaries/lists.  The continuous 3D engine
uses these builders for its read-only ``order_ledger()``, ``decision_ledger()``,
``safety_ledger()`` and ``ledger()`` views; the same functions can be used by
offline analysis scripts on saved event logs.

Schemas (all include ``schema_version: 1``)
-------------------------------------------

Order ledger (``build_order_ledger``)
    ``orders`` is a list sorted by task id (numeric ids first, then strings,
    then other values by repr).  Each entry has ``events`` in input order
    (session logs are already ordered by ``(tick, seq)``), the derived
    ``state``/``terminal_state``, per-stage ``event_counts``, an optional
    ``task_record`` summary and per-order ``flags``.  ``funnel`` counts unique
    orders that reached each lifecycle stage; ``raw_event_counts`` counts
    events.  ``conservation`` contains the two explicit balance equations
    (created and admitted) and a list of boolean ``checks`` with offending task
    ids.  Duplicate single-occurrence events, missing events, conflicting
    terminal states, events after terminal states and task/event mismatches
    are reported in ``conservation.issues``.

Decision ledger (``build_decision_ledger``)
    Extracts ``dispatch_decided`` and ``planning_decided`` events (one event per
    dispatch/planning call) into normalized records, per-policy aggregates,
    per-tick aggregates and wall-clock latency statistics.  Latency values are
    wall-clock measurements in milliseconds; they are observations and are not
    part of deterministic state comparisons.

Safety ledger (``build_safety_ledger``)
    Counts safety-relevant events (``fleet_held`` split by reason,
    ``route_blocked``, ``order_penalized``, legacy/future aliases) and optional
    engine statistics, and computes rates per 1000 ticks and per 1000 completed
    orders.  A missing or zero denominator is reported as ``None`` rather than
    silently treated as zero.  ``completed_orders`` is derived from
    ``order_completed`` events when not supplied and order events are present.

Malformed optional payloads (non-mapping rows, missing task ids, missing or
non-numeric ticks/amounts/latencies) are tolerated and either skipped or
reported as issues; they never raise from these builders.  Event chains follow
caller input order, so passing an unordered set is not deterministic; pass an
event log or a sorted iterable when determinism matters.

Scope note
----------
The continuous engine emits ``dispatch_decided`` and ``planning_decided`` and
is the producer covered by the decision ledger.  The legacy 2D/voxel engines
emit the existing order and safety events, so their logs can still be passed to
the order/safety builders (their decision ledger is simply empty).
"""
from __future__ import annotations

from collections import Counter
from collections.abc import Mapping
from copy import deepcopy
from math import ceil, isfinite


LEDGER_SCHEMA_VERSION = 1

# Continuous engine event types mapped to order-ledger stages.  The legacy 2D
# and voxel engines use the same names for the shared lifecycle events.
ORDER_EVENT_STAGES = {
    "order_created": "created",
    "order_admitted": "admitted",
    "order_rejected": "rejected",
    "order_assigned": "assigned",
    "order_reassigned": "reassigned",
    "order_requeued": "requeued",
    "commitment_expired": "commitment_expired",
    "order_picked_up": "picked_up",
    "order_completed": "completed",
    "order_cancelled": "cancelled",
    "order_expired": "expired",
    "order_penalized": "penalized",
    "cancel_ignored": "cancel_ignored",
}
ORDER_FUNNEL_STAGES = (
    "created", "admitted", "assigned", "picked_up", "completed",
    "cancelled", "expired", "rejected",
)
ORDER_TERMINAL_STAGES = ("completed", "cancelled", "expired", "rejected")
# Stages that can legitimately repeat: assignment (including handover),
# reassignment, requeue and commitment expiry.
ORDER_SINGLE_OCCURRENCE_STAGES = (
    "created", "admitted", "rejected", "picked_up", "completed",
    "cancelled", "expired", "penalized",
)
# Events allowed after a terminal lifecycle event (penalty settlement can be
# emitted immediately after completion/expiry, and ignored cancellation does
# not change state).
ORDER_EVENTS_ALLOWED_AFTER_TERMINAL = ("order_penalized", "cancel_ignored")

DECISION_EVENT_TYPES = ("dispatch_decided", "planning_decided")

# Event type -> safety counter key.  ``fleet_held`` and ``order_penalized``
# receive reason-aware handling in ``build_safety_ledger``.
SAFETY_EVENT_ALIASES = {
    "fleet_held": "fleet_held",
    "route_blocked": "route_blocked",
    "blocked": "route_blocked",
    "order_penalized": "order_penalized",
    "safety_hold": "safety_holds",
    "safety_holds": "safety_holds",
    "continuous_occupancy_hold": "continuous_occupancy_holds",
    "continuous_occupancy_holds": "continuous_occupancy_holds",
    "resource_guard": "resource_holds",
    "resource_hold": "resource_holds",
    "resource_holds": "resource_holds",
    "search_failed": "search_failures",
    "route_failed": "route_failures",
    "collision": "collisions",
    "separation_conflict": "separation_conflicts",
    "vertex_conflict": "vertex_conflicts",
    "edge_conflict": "edge_conflicts",
    "drone_fault": "faults",
    "emergency_landing": "emergency_landings",
    "emergency_return": "emergency_returns",
    "emergency_hold": "low_battery_holds",
    "low_battery_hold": "low_battery_holds",
}
SAFETY_COUNT_KEYS = (
    "fleet_held", "safety_holds", "continuous_occupancy_holds",
    "resource_holds", "route_blocked", "route_failures",
    "order_penalized", "search_failures", "planning_failures",
    "collisions", "vertex_conflicts", "edge_conflicts",
    "separation_conflicts", "faults", "emergency_landings",
    "emergency_returns", "emergency_alternate_landings",
    "emergency_pad_arrivals", "emergency_requeues", "low_battery_holds",
    "status_changes", "maintenance_starts", "maintenance_finishes",
    "groundings", "restorations",
)
# Engine statistics copied into the safety ledger when supplied.  These are
# per-tick/per-pair engine counters and do not always equal event counts (for
# example ``route_failures`` counts every failed drone-tick while
# ``route_blocked`` is emitted once per blocked episode).
SAFETY_STAT_KEYS = (
    "collisions", "vertex_conflicts", "edge_conflicts",
    "separation_conflicts", "safety_holds", "route_failures",
    "continuous_occupancy_holds", "continuous_collision_holds",
    "resource_holds", "resource_infeasible_pairs",
    "dynamics_holds", "trajectory_fallbacks",
    "emergency_returns", "emergency_landings",
    "emergency_alternate_landings", "low_battery_holds",
    "emergency_requeues",
)


# ---------------------------------------------------------------------------
# Small validation/copy helpers
# ---------------------------------------------------------------------------

def _is_int(value) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def _int_or_none(value):
    return value if _is_int(value) else None


def _finite_float(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    return number if isfinite(number) else None


def _string_or_none(value):
    return value if isinstance(value, str) else None


def _task_sort_key(task_id):
    if _is_int(task_id):
        return (0, task_id, "")
    if isinstance(task_id, str):
        return (1, 0, task_id)
    return (2, 0, repr(task_id))


def _is_hashable(value) -> bool:
    try:
        hash(value)
    except TypeError:
        return False
    return True


def _event_rows(events, issues):
    """Yield mapping rows from an event iterable, reporting malformed rows."""
    if events is None:
        return
    if isinstance(events, Mapping):
        rows = [events]
    else:
        try:
            rows = iter(events)
        except TypeError:
            issues.append({"kind": "invalid_events_container"})
            return
    for index, row in enumerate(rows):
        if not isinstance(row, Mapping):
            issues.append({"kind": "malformed_event", "index": index})
            continue
        yield row


def _issue_label(issue):
    parts = [str(issue.get("kind"))]
    for key in ("event_type", "index", "stage", "task_id"):
        if key in issue and issue[key] is not None:
            parts.append(f"{key}={issue[key]}")
    return ":".join(parts)


# ---------------------------------------------------------------------------
# Order ledger
# ---------------------------------------------------------------------------

_TASK_FIELDS = (
    "task_id", "arrival_time", "origin", "destination", "assigned_time",
    "pickup_time", "completion_time", "drone_id", "rejected_time",
    "expired_time", "cancelled_time", "commitment_expiry_tick",
    "reassignment_count", "reward", "deadline_ticks", "late_penalty",
    "penalty_applied", "penalty_reason", "weight_kg",
    "pickup_distance_m", "delivery_distance_m",
)


def _record_get(record, key):
    if isinstance(record, Mapping):
        return record.get(key)
    return getattr(record, key, None)


def _iter_task_records(tasks):
    if tasks is None:
        return []
    if isinstance(tasks, Mapping):
        return list(tasks.values())
    if isinstance(tasks, (str, bytes)):
        return []
    try:
        return list(tasks)
    except TypeError:
        return [tasks]


def _task_snapshot(record):
    """Return a small JSON-friendly copy of a task record (no mutation)."""
    snapshot = {}
    status = _record_get(record, "status")
    if status is None:
        # Derive the shared Task status ordering when a record has no
        # ``status`` attribute/property.
        if _record_get(record, "cancelled_time") is not None:
            status = "cancelled"
        elif _record_get(record, "rejected_time") is not None:
            status = "rejected"
        elif _record_get(record, "expired_time") is not None:
            status = "expired"
        elif _record_get(record, "completion_time") is not None:
            status = "completed"
        elif _record_get(record, "pickup_time") is not None:
            status = "delivering"
        elif _record_get(record, "assigned_time") is not None:
            status = "to_pickup"
        else:
            status = "waiting"
    snapshot["status"] = status if isinstance(status, str) else None
    for field in _TASK_FIELDS:
        value = _record_get(record, field)
        if field in ("origin", "destination"):
            if isinstance(value, (list, tuple)):
                value = list(value)
        snapshot[field] = deepcopy(value)
    return snapshot


def build_order_ledger(events, *, tasks=None, ticks=None):
    """Derive an order ledger/funnel from an event log and optional tasks.

    ``events`` is an iterable of event mappings; ``tasks`` may be a mapping or
    iterable of task records (objects or mappings); ``ticks`` is optional
    session metadata.  The input objects are never modified.
    """
    issues = []
    chains = {}
    raw_counts = {}
    for row in _event_rows(events, issues):
        kind = row.get("type")
        stage = ORDER_EVENT_STAGES.get(kind)
        if stage is None:
            continue
        raw_counts[kind] = raw_counts.get(kind, 0) + 1
        task_id = row.get("task_id")
        if task_id is None:
            issues.append({
                "kind": "event_missing_task_id", "event_type": kind,
                "tick": _int_or_none(row.get("tick")),
                "seq": _int_or_none(row.get("seq")),
            })
            continue
        if not _is_hashable(task_id):
            issues.append({
                "kind": "event_unhashable_task_id", "event_type": kind,
                "tick": _int_or_none(row.get("tick")),
                "seq": _int_or_none(row.get("seq")),
            })
            continue
        chains.setdefault(task_id, []).append(row)

    task_records = {}
    for record in _iter_task_records(tasks):
        task_id = _record_get(record, "task_id")
        if task_id is None or not _is_hashable(task_id):
            issues.append({"kind": "malformed_task_record"})
            continue
        task_records[task_id] = _task_snapshot(record)

    order_ids = sorted(set(chains) | set(task_records), key=_task_sort_key)

    funnel = {stage: 0 for stage in ORDER_FUNNEL_STAGES}
    created_ids, admitted_ids, rejected_ids = set(), set(), set()
    assigned_ids, picked_up_ids = set(), set()
    completed_ids, cancelled_ids, expired_ids = set(), set(), set()
    orders = []

    for task_id in order_ids:
        chain = chains.get(task_id, [])
        task_record = task_records.get(task_id)
        stages = [ORDER_EVENT_STAGES[row["type"]] for row in chain]
        counts = Counter(stages)
        stage_counts = {stage: int(counts.get(stage, 0))
                        for stage in sorted(set(ORDER_EVENT_STAGES.values()))}
        stage_set = set(stages)
        for stage in ORDER_FUNNEL_STAGES:
            if stage in stage_set:
                funnel[stage] += 1
        if "created" in stage_set:
            created_ids.add(task_id)
        if "admitted" in stage_set:
            admitted_ids.add(task_id)
        if "rejected" in stage_set:
            rejected_ids.add(task_id)
        if "assigned" in stage_set:
            assigned_ids.add(task_id)
        if "picked_up" in stage_set:
            picked_up_ids.add(task_id)
        if "completed" in stage_set:
            completed_ids.add(task_id)
        if "cancelled" in stage_set:
            cancelled_ids.add(task_id)
        if "expired" in stage_set:
            expired_ids.add(task_id)

        task_status = task_record["status"] if task_record else None
        task_terminal = (task_status if task_status in ORDER_TERMINAL_STAGES
                         else None)
        terminal_stages = [stage for stage in ORDER_TERMINAL_STAGES
                           if counts.get(stage, 0) > 0]
        event_terminal = terminal_stages[0] if len(terminal_stages) == 1 else None
        flags = []

        def flag(kind, **detail):
            issue = {"kind": kind, "task_id": task_id, **detail}
            issues.append(issue)
            flags.append(kind)

        if chain:
            for stage in ORDER_SINGLE_OCCURRENCE_STAGES:
                if counts.get(stage, 0) > 1:
                    flag("duplicate_event", stage=stage, count=counts[stage])
            if counts.get("created", 0) == 0:
                flag("missing_created_event")
            if counts.get("created", 0) > 0 and not (
                    counts.get("admitted", 0) > 0
                    or counts.get("rejected", 0) > 0):
                flag("missing_admission_outcome")
            if counts.get("admitted", 0) > 0 and counts.get("rejected", 0) > 0:
                flag("conflicting_admission")
            if len(terminal_stages) > 1:
                flag("conflicting_terminal", stages=terminal_stages)
            for stage in ("completed", "cancelled", "expired"):
                if counts.get(stage, 0) > 0 and counts.get("admitted", 0) == 0:
                    flag("terminal_without_admission", stage=stage)
                    break
            if counts.get("picked_up", 0) > 0 and counts.get("assigned", 0) == 0:
                flag("picked_up_without_assignment")
            if counts.get("completed", 0) > 0 \
                    and counts.get("picked_up", 0) == 0:
                flag("completed_without_pickup")
            first_terminal = next(
                (index for index, stage in enumerate(stages)
                 if stage in ORDER_TERMINAL_STAGES), None)
            if first_terminal is not None:
                terminal_stage = stages[first_terminal]
                for index in range(first_terminal + 1, len(stages)):
                    if (chain[index].get("type")
                            not in ORDER_EVENTS_ALLOWED_AFTER_TERMINAL):
                        flag("event_after_terminal",
                             stage=stages[index],
                             terminal_stage=terminal_stage,
                             event_type=chain[index].get("type"))
        if task_record is not None:
            if not chain:
                flag("missing_events", task_status=task_status)
            elif task_terminal is not None and event_terminal is None:
                if not terminal_stages:
                    flag("missing_terminal_event", task_status=task_status)
                else:
                    # Conflicting event terminals are already flagged; still
                    # record that the task state does not match a unique event
                    # terminal.
                    flag("state_mismatch", task_status=task_status,
                         event_terminal=terminal_stages)
            elif task_terminal is None and event_terminal is not None:
                flag("state_mismatch", task_status=task_status,
                     event_terminal=event_terminal)
            elif (task_terminal is not None
                  and event_terminal is not None
                  and task_terminal != event_terminal):
                flag("state_mismatch", task_status=task_status,
                     event_terminal=event_terminal)

        if len(terminal_stages) == 1:
            terminal_state = terminal_stages[0]
            state = terminal_state
        elif len(terminal_stages) > 1:
            # Conflicting terminal events leave the order unclassified until
            # the event log is repaired; it is reported in conflict_orders.
            terminal_state = None
            state = "conflict"
        elif task_terminal is not None:
            terminal_state = task_terminal
            state = task_terminal
        elif chain or task_record is not None:
            terminal_state = None
            state = "active"
        else:
            terminal_state = None
            state = "unknown"
        if state == "conflict":
            active = False
        else:
            active = terminal_state is None
        orders.append({
            "task_id": task_id,
            "state": state,
            "active": active,
            "terminal_state": terminal_state,
            "event_count": len(chain),
            "event_counts": stage_counts,
            "events": [deepcopy(row) for row in chain],
            "task_status": task_status,
            "task_record": task_record,
            "flags": flags,
        })

    # Conservation checks.  The two explicit balance equations operate on
    # orders that have lifecycle events; task-only records are flagged above.
    created_unaccounted = sorted(
        created_ids - admitted_ids - rejected_ids, key=_task_sort_key)
    created_overlap = sorted(
        created_ids & admitted_ids & rejected_ids, key=_task_sort_key)
    created_ok = not created_unaccounted and not created_overlap

    terminal_nonrejected = completed_ids | cancelled_ids | expired_ids
    terminal_without_admission = sorted(
        terminal_nonrejected - admitted_ids, key=_task_sort_key)
    admitted_terminal = terminal_nonrejected & admitted_ids
    active_admitted = admitted_ids - admitted_terminal
    terminal_overlap = (
        (completed_ids & cancelled_ids)
        | (completed_ids & expired_ids)
        | (cancelled_ids & expired_ids))
    admitted_ok = (
        not terminal_without_admission
        and not terminal_overlap
        and (len(completed_ids & admitted_ids)
             + len(cancelled_ids & admitted_ids)
             + len(expired_ids & admitted_ids)
             + len(active_admitted)
             == len(admitted_ids)))

    checks = []

    def add_check(name, kind):
        matching = [issue for issue in issues if issue.get("kind") == kind]
        violations = sorted(
            {issue["task_id"] for issue in matching
             if "task_id" in issue and issue["task_id"] is not None},
            key=_task_sort_key)
        other = [_issue_label(issue) for issue in matching
                 if issue.get("task_id") is None]
        checks.append({
            "name": name,
            "ok": not matching,
            "violations": violations,
            "other_violations": other,
        })

    add_check("events_well_formed", "malformed_event")
    add_check("events_have_task_ids", "event_missing_task_id")
    add_check("events_have_hashable_task_ids", "event_unhashable_task_id")
    add_check("no_duplicate_single_occurrence_events", "duplicate_event")
    add_check("every_order_has_created_event", "missing_created_event")
    add_check("every_order_has_admission_outcome",
              "missing_admission_outcome")
    add_check("admission_outcome_exclusive", "conflicting_admission")
    add_check("terminal_states_exclusive", "conflicting_terminal")
    add_check("terminal_requires_admission", "terminal_without_admission")
    add_check("pickup_requires_assignment", "picked_up_without_assignment")
    add_check("completion_requires_pickup", "completed_without_pickup")
    add_check("no_events_after_terminal", "event_after_terminal")
    if tasks is not None:
        add_check("every_task_record_has_events", "missing_events")
        add_check("task_state_matches_events", "state_mismatch")
        add_check("task_terminal_event_present", "missing_terminal_event")
    checks.append({
        "name": "created_equals_admitted_plus_rejected_plus_unaccounted",
        "ok": created_ok,
        "violations": sorted(set(created_unaccounted) | set(created_overlap),
                             key=_task_sort_key),
        "other_violations": [],
    })
    checks.append({
        "name": "admitted_equals_terminal_plus_active",
        "ok": admitted_ok,
        "violations": sorted(
            set(terminal_without_admission) | set(terminal_overlap),
            key=_task_sort_key),
        "other_violations": [],
    })

    terminal_by_state = {
        "completed": 0, "cancelled": 0, "expired": 0, "rejected": 0,
    }
    for order in orders:
        if order["terminal_state"] in terminal_by_state:
            terminal_by_state[order["terminal_state"]] += 1
    terminal_orders = sum(terminal_by_state.values())
    conflict_orders = sum(order["state"] == "conflict" for order in orders)
    active_orders = sum(order["active"] for order in orders)
    event_order_count = sum(bool(chain) for chain in chains.values())

    return {
        "schema_version": LEDGER_SCHEMA_VERSION,
        "ticks": _int_or_none(ticks),
        "order_count": len(orders),
        "event_order_count": event_order_count,
        "orders": orders,
        "funnel": funnel,
        "raw_event_counts": {
            kind: int(raw_counts.get(kind, 0))
            for kind in sorted(ORDER_EVENT_STAGES)},
        "conservation": {
            "total_orders": len(orders),
            "terminal_orders": terminal_orders,
            "active_orders": active_orders,
            "conflict_orders": conflict_orders,
            "terminal_by_state": terminal_by_state,
            "created": {
                "created": len(created_ids),
                "admitted": len(admitted_ids),
                "rejected": len(rejected_ids),
                "unaccounted": created_unaccounted,
                "overlap": created_overlap,
                "ok": created_ok,
            },
            "admitted": {
                "admitted": len(admitted_ids),
                "completed": len(completed_ids & admitted_ids),
                "cancelled": len(cancelled_ids & admitted_ids),
                "expired": len(expired_ids & admitted_ids),
                "active": len(active_admitted),
                "terminal_without_admission": terminal_without_admission,
                "terminal_overlap": sorted(terminal_overlap,
                                           key=_task_sort_key),
                "ok": admitted_ok,
            },
            "checks": checks,
            "balanced": all(check["ok"] for check in checks),
            "issues": issues,
        },
    }


# ---------------------------------------------------------------------------
# Decision ledger
# ---------------------------------------------------------------------------

def _latency_summary(values):
    values = sorted(value for value in values if value is not None)
    if not values:
        return None
    count = len(values)
    total = sum(values)
    return {
        "samples": count,
        "total": total,
        "avg": total / count,
        "p50": values[ceil(0.50 * count) - 1],
        "p95": values[ceil(0.95 * count) - 1],
        "min": values[0],
        "max": values[-1],
    }


def _normalize_decision(kind, event):
    selected_pairs = []
    raw_pairs = event.get("selected_pairs")
    if isinstance(raw_pairs, (list, tuple)):
        for item in raw_pairs:
            if isinstance(item, (list, tuple)) and len(item) == 2:
                selected_pairs.append([deepcopy(item[0]), deepcopy(item[1])])
    selected_count = _int_or_none(event.get("selected_count"))
    if selected_count is None:
        selected_count = len(selected_pairs)
    solver = _string_or_none(event.get("solver"))
    fleet_planner = _string_or_none(event.get("fleet_planner"))
    policy = (_string_or_none(event.get("policy")) or solver
              or fleet_planner)
    return {
        "type": kind,
        "seq": _int_or_none(event.get("seq")),
        "tick": _int_or_none(event.get("tick")),
        "policy": policy,
        "solver": solver,
        "fleet_planner": fleet_planner,
        "idle_count": _int_or_none(event.get("idle_count")),
        "waiting_count": _int_or_none(event.get("waiting_count")),
        "candidate_rows": _int_or_none(event.get("candidate_rows")),
        "candidate_columns": _int_or_none(event.get("candidate_columns")),
        "candidate_pairs": _int_or_none(event.get("candidate_pairs")),
        "selected_count": selected_count,
        "selected_pairs": selected_pairs,
        "infeasible_pairs": _int_or_none(event.get("infeasible_pairs")),
        "failed_count": _int_or_none(event.get("failed_count")),
        "planned_count": _int_or_none(event.get("planned_count")),
        "horizon": _int_or_none(event.get("horizon")),
        "held": (event.get("held")
                 if isinstance(event.get("held"), bool) else None),
        "outcome": _string_or_none(event.get("outcome")),
        "reason": _string_or_none(event.get("reason")),
        "decision_ms": _finite_float(event.get("decision_ms")),
    }


def _decision_policy_summary(records):
    latencies = [record["decision_ms"] for record in records
                 if record["decision_ms"] is not None]
    return {
        "calls": len(records),
        "selected_count": sum(record["selected_count"] or 0
                              for record in records),
        "candidate_pairs": sum(record["candidate_pairs"] or 0
                               for record in records),
        "infeasible_pairs": sum(record["infeasible_pairs"] or 0
                                for record in records),
        "failed_count": sum(record["failed_count"] or 0
                            for record in records),
        "held_count": sum(record["held"] is True for record in records),
        "latency_ms": _latency_summary(latencies),
    }


def build_decision_ledger(events):
    """Extract decision events into normalized, per-policy/per-tick records."""
    issues = []
    records = []
    for row in _event_rows(events, issues):
        kind = row.get("type")
        if kind not in DECISION_EVENT_TYPES:
            continue
        record = _normalize_decision(kind, row)
        if record["decision_ms"] is None:
            issues.append({
                "kind": "decision_missing_latency", "event_type": kind,
                "tick": record["tick"], "seq": record["seq"],
            })
        records.append(record)

    by_type = {kind: sum(record["type"] == kind for record in records)
               for kind in DECISION_EVENT_TYPES}
    policies = {}
    for record in records:
        policy = record["policy"] or "unknown"
        policies.setdefault(policy, []).append(record)
    by_policy = {policy: _decision_policy_summary(policies[policy])
                 for policy in sorted(policies)}

    per_tick_map = {}
    for record in records:
        bucket = per_tick_map.setdefault(record["tick"], [])
        bucket.append(record)
    per_tick = []
    for tick in sorted(per_tick_map,
                       key=lambda value: (value is None,
                                          value if value is not None else 0)):
        bucket = per_tick_map[tick]
        latencies = [record["decision_ms"] for record in bucket
                     if record["decision_ms"] is not None]
        per_tick.append({
            "tick": tick,
            "calls": len(bucket),
            "dispatch_calls": sum(record["type"] == "dispatch_decided"
                                  for record in bucket),
            "planning_calls": sum(record["type"] == "planning_decided"
                                  for record in bucket),
            "selected_count": sum(record["selected_count"] or 0
                                  for record in bucket),
            "failed_count": sum(record["failed_count"] or 0
                                for record in bucket),
            "held_count": sum(record["held"] is True for record in bucket),
            "decision_ms_total": sum(latencies),
            "decision_ms_max": max(latencies) if latencies else None,
            "policies": sorted({record["policy"] or "unknown"
                                for record in bucket}),
        })

    return {
        "schema_version": LEDGER_SCHEMA_VERSION,
        "event_types": list(DECISION_EVENT_TYPES),
        "decisions": records,
        "by_type": by_type,
        "aggregate": {
            "calls": len(records),
            "dispatch_calls": by_type["dispatch_decided"],
            "planning_calls": by_type["planning_decided"],
            "selected_count": sum(record["selected_count"] or 0
                                  for record in records),
            "infeasible_pairs": sum(record["infeasible_pairs"] or 0
                                    for record in records),
            "failed_count": sum(record["failed_count"] or 0
                                for record in records),
            "held_count": sum(record["held"] is True for record in records),
            "latency_ms": _latency_summary(
                [record["decision_ms"] for record in records]),
            "by_policy": by_policy,
            "per_tick": per_tick,
        },
        "issues": issues,
    }


# ---------------------------------------------------------------------------
# Safety ledger
# ---------------------------------------------------------------------------

def _reason_key(value):
    if value is None:
        return "unspecified"
    if isinstance(value, str):
        return value
    return str(value)


def _completed_order_denominator(events, issues):
    """Derive a completed-order count from order_completed events."""
    completed = set()
    anonymous = 0
    saw_order_event = False
    for row in _event_rows(events, issues):
        kind = row.get("type")
        if isinstance(kind, str) and kind in ORDER_EVENT_STAGES:
            saw_order_event = True
        if kind != "order_completed":
            continue
        task_id = row.get("task_id")
        if task_id is not None and _is_hashable(task_id):
            completed.add(task_id)
        else:
            anonymous += 1
    if not saw_order_event:
        return None, completed, anonymous
    return len(completed) + anonymous, completed, anonymous


def _safety_rates(counts, *, ticks, completed_orders):
    tick_denominator = (ticks if _is_int(ticks) and ticks > 0 else None)
    order_denominator = (
        completed_orders if _is_int(completed_orders)
        and completed_orders > 0 else None)
    per_ticks = {}
    per_orders = {}
    for key in sorted(counts):
        per_ticks[key] = (None if tick_denominator is None
                          else counts[key] / tick_denominator * 1000.0)
        per_orders[key] = (None if order_denominator is None
                           else counts[key] / order_denominator * 1000.0)
    return {
        "denominators": {
            "ticks": tick_denominator,
            "completed_orders": order_denominator,
        },
        "per_1000_ticks": per_ticks,
        "per_1000_completed_orders": per_orders,
    }


def build_safety_ledger(events, *, ticks=None, completed_orders=None,
                        stats=None):
    """Count safety-relevant events and rates with explicit denominators."""
    issues = []
    counts = {key: 0 for key in SAFETY_COUNT_KEYS}
    fleet_held_reasons = {}
    penalty_reasons = {}
    route_blocked_reasons = {}
    penalty_amount = 0.0

    if isinstance(events, Mapping):
        rows = [events]
    else:
        try:
            rows = list(events) if events is not None else []
        except TypeError:
            issues.append({"kind": "invalid_events_container"})
            rows = []

    resolved_completed = _int_or_none(completed_orders)
    if resolved_completed is None:
        # Use a scratch issue list: malformed rows are reported once by the
        # main loop below.
        resolved_completed, _, _ = _completed_order_denominator(rows, [])
    extra_issues = []

    for index, row in enumerate(rows):
        if not isinstance(row, Mapping):
            extra_issues.append({"kind": "malformed_event", "index": index})
            continue
        kind = row.get("type")
        if not isinstance(kind, str):
            continue
        if kind == "fleet_held":
            counts["fleet_held"] += 1
            reason = _reason_key(row.get("reason"))
            fleet_held_reasons[reason] = fleet_held_reasons.get(reason, 0) + 1
            if reason == "resource_guard":
                counts["resource_holds"] += 1
            elif reason == "continuous_separation_guard":
                counts["safety_holds"] += 1
                counts["continuous_occupancy_holds"] += 1
            else:
                counts["safety_holds"] += 1
            continue
        if kind == "order_penalized":
            counts["order_penalized"] += 1
            amount = _finite_float(row.get("amount"))
            if amount is not None:
                penalty_amount += amount
            reason = _reason_key(row.get("reason"))
            penalty_reasons[reason] = penalty_reasons.get(reason, 0) + 1
            continue
        if kind == "planning_decided":
            failed = _int_or_none(row.get("failed_count"))
            if failed is not None and failed > 0:
                counts["planning_failures"] += failed
            continue
        if kind == "route_blocked":
            counts["route_blocked"] += 1
            reason = _reason_key(row.get("reason"))
            route_blocked_reasons[reason] = (
                route_blocked_reasons.get(reason, 0) + 1)
            continue
        if kind == "drone_status_changed":
            counts["status_changes"] += 1
            to_status = row.get("to_status")
            from_status = row.get("from_status")
            if to_status == "maintenance":
                counts["maintenance_starts"] += 1
            if from_status == "maintenance":
                counts["maintenance_finishes"] += 1
            if to_status == "faulted":
                counts["faults"] += 1
            if to_status == "grounded":
                counts["groundings"] += 1
            if to_status == "available" and from_status in (
                    "maintenance", "faulted", "grounded"):
                counts["restorations"] += 1
            continue
        if kind == "emergency_pad_arrived":
            counts["emergency_pad_arrivals"] += 1
            if row.get("alternate_pad") is True:
                counts["emergency_alternate_landings"] += 1
            continue
        if kind == "order_requeued":
            if row.get("reason") == "emergency_low_battery":
                counts["emergency_requeues"] += 1
            continue
        mapped = SAFETY_EVENT_ALIASES.get(kind)
        if mapped is not None:
            counts[mapped] += 1

    issues.extend(extra_issues)
    if not _is_int(completed_orders):
        # ``completed_orders`` was omitted (or invalid): the derived value may
        # be None when the log has no order events.
        if completed_orders is not None:
            issues.append({"kind": "invalid_completed_orders_denominator"})

    engine_stats = None
    if isinstance(stats, Mapping):
        engine_stats = {
            key: stats.get(key) for key in SAFETY_STAT_KEYS if key in stats
        }
    elif stats is not None:
        issues.append({"kind": "invalid_stats_mapping"})

    return {
        "schema_version": LEDGER_SCHEMA_VERSION,
        "ticks": _int_or_none(ticks),
        "completed_orders": resolved_completed,
        "counts": counts,
        "penalty_amount": penalty_amount,
        "by_reason": {
            "fleet_held": {key: fleet_held_reasons[key]
                           for key in sorted(fleet_held_reasons)},
            "order_penalized": {key: penalty_reasons[key]
                                for key in sorted(penalty_reasons)},
            "route_blocked": {key: route_blocked_reasons[key]
                              for key in sorted(route_blocked_reasons)},
        },
        "rates": _safety_rates(
            counts, ticks=ticks, completed_orders=resolved_completed),
        "engine_stats": engine_stats,
        "issues": issues,
    }


# ---------------------------------------------------------------------------
# Operational lifecycle ledger
# ---------------------------------------------------------------------------

LIFECYCLE_EVENT_TYPES = ("drone_status_changed", "drone_status_ignored")


def build_lifecycle_ledger(events):
    """Return a chronological operational-status history derived from events.

    ``drone_status_changed`` rows are copied with their transition metadata
    (``from_status``/``to_status``/``reason``/``cause``/``duration_ticks``/
    ``until_tick``/``since_tick`` and the end-of-maintenance fields).  No-op
    commands are kept separately as ``ignored`` audit rows.  The builder is
    read-only and tolerates logs without any lifecycle events (empty history).
    """
    issues = []
    if isinstance(events, Mapping):
        rows = [events]
    else:
        try:
            rows = list(events) if events is not None else []
        except TypeError:
            issues.append({"kind": "invalid_events_container"})
            rows = []
    changes = []
    ignored = []
    for index, row in enumerate(rows):
        if not isinstance(row, Mapping):
            issues.append({"kind": "malformed_event", "index": index})
            continue
        kind = row.get("type")
        if kind not in LIFECYCLE_EVENT_TYPES:
            continue
        record = {
            "seq": _int_or_none(row.get("seq")),
            "tick": _int_or_none(row.get("tick")),
            "drone_id": row.get("drone_id"),
        }
        if kind == "drone_status_ignored":
            record.update(
                requested_status=row.get("requested_status"),
                current_status=row.get("current_status"),
                reason=row.get("reason"),
                command_reason=row.get("command_reason"))
            ignored.append(record)
            continue
        record.update(
            from_status=_string_or_none(row.get("from_status")),
            to_status=_string_or_none(row.get("to_status")),
            reason=_string_or_none(row.get("reason")) or "",
            cause=_string_or_none(row.get("cause")),
            duration_ticks=_int_or_none(row.get("duration_ticks")),
            until_tick=_int_or_none(row.get("until_tick")),
            since_tick=_int_or_none(row.get("since_tick")))
        for key in ("ended_duration_ticks", "ended_until_tick"):
            if key in row:
                record[key] = _int_or_none(row.get(key))
        changes.append(record)

    counts = {
        "status_changes": len(changes),
        "maintenance_starts": 0,
        "maintenance_finishes": 0,
        "faults": 0,
        "groundings": 0,
        "restorations": 0,
        "duration_expirations": 0,
        "ignored_commands": len(ignored),
    }
    for change in changes:
        from_status, to_status = change["from_status"], change["to_status"]
        if to_status == "maintenance":
            counts["maintenance_starts"] += 1
        if from_status == "maintenance":
            counts["maintenance_finishes"] += 1
        if to_status == "faulted":
            counts["faults"] += 1
        if to_status == "grounded":
            counts["groundings"] += 1
        if to_status == "available" and from_status in (
                "maintenance", "faulted", "grounded"):
            counts["restorations"] += 1
        if change["cause"] == "duration_expired":
            counts["duration_expirations"] += 1
    drone_ids = sorted({
        row["drone_id"] for row in changes + ignored
        if _is_int(row.get("drone_id"))})
    by_drone = [{
        "drone_id": drone_id,
        "changes": [row for row in changes
                    if row["drone_id"] == drone_id],
        "ignored": [row for row in ignored
                    if row["drone_id"] == drone_id],
    } for drone_id in drone_ids]
    return {
        "schema_version": LEDGER_SCHEMA_VERSION,
        "event_types": list(LIFECYCLE_EVENT_TYPES),
        "change_count": len(changes),
        "ignored_count": len(ignored),
        "counts": counts,
        "by_drone": by_drone,
        "changes": changes,
        "ignored": ignored,
        "issues": issues,
    }


# ---------------------------------------------------------------------------
# Combined builder
# ---------------------------------------------------------------------------

def build_ledgers(events, *, tasks=None, ticks=None, stats=None,
                  completed_orders=None):
    """Return all three ledgers plus shared session metadata."""
    events_list = list(events) if events is not None and not isinstance(
        events, Mapping) else ([events] if isinstance(events, Mapping) else [])
    order = build_order_ledger(events_list, tasks=tasks, ticks=ticks)
    decision = build_decision_ledger(events_list)
    safety = build_safety_ledger(
        events_list, ticks=ticks, completed_orders=completed_orders,
        stats=stats)
    return {
        "schema_version": LEDGER_SCHEMA_VERSION,
        "ticks": _int_or_none(ticks),
        "order_ledger": order,
        "decision_ledger": decision,
        "safety_ledger": safety,
    }
