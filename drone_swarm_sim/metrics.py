"""Machine-readable metric dictionary (EXP-02 observability foundation).

The dictionary documents the core metrics already exposed by the simulation
engines and the P0 audit ledgers.  Every entry declares its name, definition,
formula, numerator/denominator when applicable, unit, applicable ``scope`` and
whether the measurement is wall-clock time.  ``sources`` lists where the value
can be read, so the dictionary can be checked against actual result fields.

Scope values
-------------
``2d``
    ``drone_swarm_sim.session.SimulationEngine.result()`` (2D session).
``3d``
    ``drone_swarm_sim.urban_session.UrbanSimulationEngine.result()`` and its
    snapshot ``summary`` (legacy voxel 3D engine).
``continuous``
    ``drone_swarm_sim.continuous_session.ContinuousUrbanSimulationEngine``
    ``result()`` and snapshot ``summary``.
``session``
    Session-level audit structures: event fields and the order/decision/safety
    ledgers returned by the continuous engine (and the minimal legacy
    ``GET /api/ledger`` view).

Source containers
-----------------
``result``
    Key in the engine's ``result()`` dictionary.
``summary``
    Key in the engine snapshot's ``summary`` dictionary (the continuous and
    voxel 3D snapshots use ``result()`` as ``summary``).
``drone_snapshot``
    Key in a snapshot ``drones[*]`` record; ``optional: true`` means the field
    exists only when the corresponding optional layer (for example the
    resource model) is enabled.
``order_ledger`` / ``decision_ledger`` / ``safety_ledger``
    Dot-separated path inside the corresponding ledger dictionary.
``event``
    Field on an event of ``event_type`` (wall-clock decision latency).

``optional`` on a source means the field is legitimately absent unless the
feature is enabled or the field was added by a newer producer.  The
``validate_metric_dictionary`` helper checks the schema and scope consistency;
unit tests additionally verify the declared source fields against small real
engine runs.

Timing: fields with ``wall_clock: true`` are measured with
``time.perf_counter`` and are observations, not deterministic state.  All other
metrics are deterministic functions of the simulation input, seed and events.
The dictionary is intentionally free of engine imports so it can be consumed by
reporting tools.
"""
from __future__ import annotations

from copy import deepcopy


METRIC_SCHEMA_VERSION = 1
METRIC_SCOPES = ("2d", "3d", "continuous", "session")
METRIC_CONTAINERS = (
    "result", "summary", "drone_snapshot", "order_ledger", "decision_ledger",
    "safety_ledger", "event",
)
_REQUIRED_KEYS = (
    "name", "definition", "formula", "numerator", "denominator", "unit",
    "scope", "wall_clock", "sources",
)


def _source(scope, container, field, *, optional=False, event_type=None):
    source = {
        "scope": scope,
        "container": container,
        "field": field,
        "optional": bool(optional),
    }
    if event_type is not None:
        source["event_type"] = event_type
    return source


def _metric(name, definition, *, formula=None, numerator=None,
            denominator=None, unit, scope, wall_clock=False, sources):
    return {
        "name": name,
        "definition": definition,
        "formula": formula,
        "numerator": numerator,
        "denominator": denominator,
        "unit": unit,
        "scope": list(scope),
        "wall_clock": bool(wall_clock),
        "sources": sources,
    }


def _build_dictionary():
    metrics = {}

    # -- order counts and funnel -------------------------------------------
    metrics["ticks"] = _metric(
        "Simulation ticks",
        "Number of simulation ticks advanced by the engine.",
        unit="ticks",
        scope=("2d", "3d", "continuous"),
        sources=[
            _source("2d", "result", "ticks"),
            _source("3d", "result", "ticks"),
            _source("continuous", "result", "ticks"),
        ],
    )
    for key, description in (
        ("generated_tasks", "Orders registered by the engine (admitted plus rejected)."),
        ("completed_tasks", "Orders with status completed."),
        ("rejected_tasks", "Orders rejected by queue-capacity admission."),
        ("expired_tasks", "Waiting orders that expired."),
        ("cancelled_tasks", "Orders cancelled before pickup."),
        ("waiting_tasks", "Orders currently waiting for admission/assignment."),
        ("in_service_tasks", "Orders currently assigned and not yet completed."),
    ):
        sources = [
            _source("2d", "result", key),
            _source("3d", "result", key),
            _source("continuous", "result", key),
        ]
        if key in ("generated_tasks", "completed_tasks", "waiting_tasks",
                   "in_service_tasks"):
            sources += [
                _source("3d", "summary", key),
                _source("continuous", "summary", key),
            ]
        metrics[key] = _metric(
            key.replace("_", " ").capitalize(), description, unit="orders",
            scope=("2d", "3d", "continuous"), sources=sources)

    metrics["admissions"] = _metric(
        "Admissions",
        "Number of orders admitted by the hysteresis admission policy.",
        unit="orders", scope=("3d", "continuous"),
        sources=[
            _source("3d", "result", "admissions"),
            _source("continuous", "result", "admissions"),
        ],
    )
    metrics["admission_rate"] = _metric(
        "Admission rate",
        "Admitted orders divided by all orders registered by the engine.",
        formula="admissions / generated_tasks",
        numerator="admissions", denominator="generated_tasks",
        unit="ratio", scope=("3d", "continuous"),
        sources=[
            _source("3d", "result", "admission_rate"),
            _source("continuous", "result", "admission_rate"),
            _source("continuous", "summary", "admission_rate"),
        ],
    )
    metrics["completion_rate"] = _metric(
        "Admitted completion rate",
        "Completed orders divided by admitted orders; cancelled, expired and "
        "still-active admitted orders remain in the denominator. Zero when no "
        "order was admitted. This is distinct from admission_rate and from the "
        "2D offline summary's completion_rate.",
        formula="completed_tasks / admissions",
        numerator="completed_tasks", denominator="admissions",
        unit="ratio", scope=("3d", "continuous"),
        sources=[
            _source("3d", "result", "completion_rate"),
            _source("continuous", "result", "completion_rate"),
            _source("continuous", "summary", "completion_rate"),
        ],
    )

    # Order-ledger funnel (unique orders reaching each stage).
    funnel_definitions = {
        "created": ("event_order_created", "Orders with an order_created event."),
        "admitted": ("event_order_admitted", "Orders with an order_admitted event."),
        "assigned": ("event_order_assigned", "Orders with at least one order_assigned event."),
        "picked_up": ("event_order_picked_up", "Orders with an order_picked_up event."),
        "completed": ("event_order_completed", "Orders with an order_completed event."),
        "cancelled": ("event_order_cancelled", "Orders with an order_cancelled event."),
        "expired": ("event_order_expired", "Orders with an order_expired event."),
        "rejected": ("event_order_rejected", "Orders with an order_rejected event."),
    }
    for stage, (name, description) in funnel_definitions.items():
        metrics["order_funnel_" + stage] = _metric(
            name, description, unit="orders", scope=("continuous", "session"),
            sources=[
                _source("session", "order_ledger", f"funnel.{stage}"),
            ],
        )
    metrics["order_reassigned_events"] = _metric(
        "Reassignment events",
        "Number of order_reassigned events (one per reassignment handover).",
        unit="events", scope=("continuous", "session"),
        sources=[
            _source("session", "order_ledger", "raw_event_counts.order_reassigned"),
        ],
    )
    metrics["order_ledger_balanced"] = _metric(
        "Order ledger conservation",
        "Boolean; true when all lifecycle event-chain conservation checks pass "
        "(duplicate/missing events, terminal/active exclusivity, task/event "
        "state consistency).",
        unit="boolean", scope=("continuous", "session"),
        sources=[
            _source("session", "order_ledger", "conservation.balanced"),
        ],
    )

    # -- response times, utilization, distance/path -----------------------
    for key, definition in (
        ("response_time_avg",
         "Mean time from order arrival to pickup over orders already picked "
         "up (including not-yet-delivered orders); null with no samples."),
        ("response_time_p95",
         "Nearest-rank 95th percentile of the same arrival-to-pickup samples; "
         "null with no samples."),
    ):
        metrics[key] = _metric(
            key.replace("_", " ").capitalize(), definition, unit="ticks",
            scope=("3d", "continuous"),
            sources=[
                _source("3d", "result", key),
                _source("continuous", "result", key),
                _source("continuous", "summary", key),
            ],
        )
    metrics["busy_utilization"] = _metric(
        "Busy utilization",
        "Drone-ticks with an assigned order divided by total drone-ticks.",
        formula="sum(ticks with drone.task_id != None) / (ticks * drone_count)",
        numerator="busy drone-ticks", denominator="ticks * drone_count",
        unit="ratio", scope=("3d", "continuous"),
        sources=[
            _source("3d", "result", "busy_utilization"),
            _source("continuous", "result", "busy_utilization"),
            _source("continuous", "summary", "busy_utilization"),
        ],
    )
    metrics["path_efficiency"] = _metric(
        "Path efficiency",
        "Sum of static shortest pickup+delivery distances over completed "
        "orders divided by actual moved steps over those orders. 1.0 when "
        "there are completed orders but zero actual moved distance; null when "
        "there are no completed orders. The continuous engine uses deterministic "
        "step lower-bound estimates as the static baseline.",
        formula="sum(static shortest segment length) / sum(actual moved steps)",
        numerator="static shortest distance", denominator="actual moved distance",
        unit="ratio", scope=("3d", "continuous"),
        sources=[
            _source("3d", "result", "path_efficiency"),
            _source("continuous", "result", "path_efficiency"),
            _source("continuous", "summary", "path_efficiency"),
        ],
    )
    for key, definition in (
        ("deadhead_distance_m", "Distance flown while assigned but before pickup, in metres."),
        ("loaded_distance_m", "Distance flown while carrying an order after pickup, in metres."),
        ("reposition_distance_m", "Distance flown while idle (no assigned order), in metres."),
    ):
        metrics[key] = _metric(
            key.replace("_", " ").capitalize(), definition, unit="m",
            scope=("3d", "continuous"),
            sources=[
                _source("3d", "result", key),
                _source("continuous", "result", key),
            ],
        )

    # -- economics ---------------------------------------------------------
    for key, definition in (
        ("revenue", "Sum of reward over completed orders (gross revenue)."),
        ("penalties", "Sum of penalty_applied over all orders (late completion and expiry)."),
        ("net_profit", "Revenue minus penalties."),
        ("late_completed_tasks", "Completed orders whose completion time is later than their deadline."),
        ("penalized_tasks", "Orders with penalty_applied > 0."),
    ):
        sources = [
            _source("2d", "result", key),
            _source("3d", "result", key),
            _source("continuous", "result", key),
        ]
        if key in ("revenue", "penalties", "net_profit"):
            sources += [
                _source("3d", "summary", key),
                _source("continuous", "summary", key),
            ]
        formula = None
        numerator = denominator = None
        if key == "net_profit":
            formula = "revenue - penalties"
            numerator, denominator = None, None
        metrics[key] = _metric(
            key.replace("_", " ").capitalize(), definition, formula=formula,
            numerator=numerator, denominator=denominator,
            unit="currency" if key in ("revenue", "penalties", "net_profit")
            else "orders",
            scope=("2d", "3d", "continuous"), sources=sources)

    # -- optional per-order cost settlement (continuous engine only) --------
    # Present only when settlement_model != "none"; sources are therefore
    # optional.  ``revenue``, ``penalties`` and ``net_profit`` keep their
    # legacy definitions (net_profit = revenue - penalties, before costs).
    settlement_definitions = {
        "settled_tasks": (
            "Terminal tasks with a settlement record (completed, cancelled, "
            "expired or rejected); active tasks are not settled yet.", "orders"),
        "settled_completed_tasks": (
            "Completed tasks with a settlement record.", "orders"),
        "settled_distance_m": (
            "Sum of actual pickup + delivery distance over settled tasks.", "m"),
        "energy_cost": (
            "Energy cost of settled tasks: energy_per_meter * distance_m.",
            "currency"),
        "charging_cost": (
            "Fixed charging fee per completed settled task.", "currency"),
        "maintenance_cost": (
            "Fixed maintenance fee per completed settled task.", "currency"),
        "battery_depreciation_cost": (
            "Battery depreciation of settled tasks: "
            "battery_depreciation_per_meter * distance_m.", "currency"),
        "pad_fee_cost": (
            "Fixed pad/vertiport fee per completed settled task.", "currency"),
        "insurance_cost": (
            "Fixed insurance fee per completed settled task.", "currency"),
        "labor_cost": (
            "Fixed labor/monitoring fee per completed settled task.",
            "currency"),
        "direct_cost": (
            "Sum of energy, charging, maintenance, battery depreciation, pad, "
            "insurance and labor costs over settled tasks.", "currency"),
        "platform_commission": (
            "Sum of commission_rate * recognised reward over settled tasks.",
            "currency"),
        "total_cost": (
            "direct_cost + platform_commission over settled tasks.",
            "currency"),
        "owner_net": (
            "Owner/operator net settlement: reward - penalties - direct_cost "
            "- platform_commission over settled tasks.", "currency"),
        "platform_profit": (
            "Platform profit: platform_commission (no platform operating cost "
            "model).", "currency"),
        "overall_profit": (
            "reward - penalties - direct_cost = owner_net + platform_profit "
            "over settled tasks.", "currency"),
        "settlement_model": (
            "Resolved settlement model name; present in result() only when "
            "settlement is enabled.", "model name"),
    }
    for key, (definition, unit) in settlement_definitions.items():
        metrics[key] = _metric(
            "Settlement " + key.replace("_", " "), definition, unit=unit,
            scope=("continuous",),
            sources=[
                _source("continuous", "result", key, optional=True),
                _source("continuous", "summary", key, optional=True),
            ])
    metrics["total_cost"]["formula"] = "direct_cost + platform_commission"
    metrics["direct_cost"]["formula"] = (
        "energy_cost + charging_cost + maintenance_cost + "
        "battery_depreciation_cost + pad_fee_cost + insurance_cost + "
        "labor_cost")
    metrics["platform_commission"]["formula"] = "commission_rate * reward"
    metrics["owner_net"]["formula"] = (
        "reward - penalties - direct_cost - platform_commission")
    metrics["platform_profit"]["formula"] = "platform_commission"
    metrics["overall_profit"]["formula"] = (
        "reward - penalties - direct_cost")

    # -- safety events and engine counters --------------------------------
    metrics["safety_holds"] = _metric(
        "Safety holds",
        "Whole-fleet safety holds emitted by the continuous separation guard "
        "(legacy voxel engine: its separation hold counter). Derived safety "
        "ledger count equals fleet_held events whose reason is not "
        "resource_guard.",
        unit="events", scope=("3d", "continuous", "session"),
        sources=[
            _source("3d", "result", "safety_holds"),
            _source("continuous", "result", "safety_holds"),
            _source("continuous", "summary", "safety_holds"),
            _source("session", "safety_ledger", "counts.safety_holds"),
        ],
    )
    metrics["continuous_occupancy_holds"] = _metric(
        "Continuous occupancy holds",
        "Whole-fleet holds emitted by the continuous separation guard in the "
        "continuous engine.",
        unit="events", scope=("continuous", "session"),
        sources=[
            _source("continuous", "result", "continuous_occupancy_holds"),
            _source("session", "safety_ledger",
                    "counts.continuous_occupancy_holds"),
        ],
    )
    metrics["continuous_collision_holds"] = _metric(
        "Continuous collision holds (legacy voxel engine)",
        "Whole-fleet holds emitted by the optional continuous occupancy layer "
        "in the legacy voxel engine.",
        unit="events", scope=("3d",),
        sources=[_source("3d", "result", "continuous_collision_holds")],
    )
    metrics["resource_holds"] = _metric(
        "Resource holds",
        "Whole-fleet holds emitted when a drone cannot afford its next move; "
        "the held step still recharges stationary drones.",
        unit="events", scope=("3d", "continuous", "session"),
        sources=[
            _source("3d", "result", "resource_holds"),
            _source("continuous", "result", "resource_holds"),
            _source("session", "safety_ledger", "counts.resource_holds"),
        ],
    )
    metrics["resource_infeasible_pairs"] = _metric(
        "Resource-infeasible pairs",
        "Number of drone-order pairs rejected by the payload/battery resource "
        "check while constructing the dispatch cost matrix.",
        unit="pairs", scope=("3d", "continuous"),
        sources=[
            _source("3d", "result", "resource_infeasible_pairs"),
            _source("continuous", "result", "resource_infeasible_pairs"),
        ],
    )
    metrics["route_failures"] = _metric(
        "Route failures",
        "Drone-ticks for which a planned route was unavailable; differs from "
        "route_blocked events (emitted once per blocked episode).",
        unit="events", scope=("3d", "continuous", "session"),
        sources=[
            _source("3d", "result", "route_failures"),
            _source("continuous", "result", "route_failures"),
            _source("session", "safety_ledger", "counts.route_failures"),
        ],
    )
    for key, definition in (
        ("collisions", "Collision counter reported by the engine/planner."),
        ("vertex_conflicts", "Vertex conflict counter."),
        ("edge_conflicts", "Edge conflict counter."),
        ("separation_conflicts", "Separation conflict counter."),
    ):
        metrics[key] = _metric(
            key.replace("_", " ").capitalize(), definition, unit="events",
            scope=("3d", "continuous"),
            sources=[
                _source("3d", "result", key),
                _source("continuous", "result", key),
            ],
        )
    metrics["trajectory_conflicts"] = _metric(
        "Trajectory conflicts",
        "Compatibility alias equal to separation_conflicts; not a guarantee "
        "that an order completes.",
        unit="events", scope=("3d", "continuous"),
        sources=[
            _source("3d", "result", "trajectory_conflicts"),
            _source("continuous", "result", "trajectory_conflicts"),
            _source("continuous", "summary", "trajectory_conflicts"),
        ],
    )
    metrics["minimum_separation_m"] = _metric(
        "Minimum separation",
        "Smallest analytic inter-drone segment separation observed over the "
        "session, in metres.",
        unit="m", scope=("3d", "continuous"),
        sources=[
            _source("3d", "result", "minimum_separation_m"),
            _source("continuous", "result", "minimum_separation_m"),
            _source("continuous", "summary", "minimum_separation_m"),
        ],
    )
    metrics["fleet_held"] = _metric(
        "Fleet-held events",
        "Number of fleet_held events of any reason (including resource_guard).",
        unit="events", scope=("3d", "continuous", "session"),
        sources=[
            _source("session", "safety_ledger", "counts.fleet_held"),
        ],
    )
    metrics["planning_failures"] = _metric(
        "Planning failures",
        "Sum of failed drone route requests reported in planning_decided "
        "events (and search_failed aliases where present).",
        unit="events", scope=("continuous", "session"),
        sources=[
            _source("session", "safety_ledger", "counts.planning_failures"),
        ],
    )
    metrics["order_penalized_events"] = _metric(
        "Penalized order events",
        "Number of order_penalized events; penalty_amount is the summed "
        "amount of those events.",
        unit="events", scope=("2d", "3d", "continuous", "session"),
        sources=[
            _source("session", "safety_ledger", "counts.order_penalized"),
        ],
    )
    for name, suffix, denominator in (
        ("Safety holds per 1000 ticks", "per_1000_ticks", "ticks"),
        ("Safety holds per 1000 completed orders", "per_1000_completed_orders",
         "completed_orders"),
    ):
        key = ("safety_holds_" + suffix)
        metrics[key] = _metric(
            name,
            "safety_holds count divided by the indicated denominator times "
            "1000; null when the denominator is missing or zero.",
            formula=f"safety_holds / {denominator} * 1000",
            numerator="safety_holds", denominator=denominator,
            unit="events per 1000 " + denominator.replace("_", " "),
            scope=("continuous", "session"),
            sources=[
                _source("session", "safety_ledger",
                        f"rates.{suffix}.safety_holds"),
            ],
        )

    # -- decision latency / decision ledger -------------------------------
    metrics["decision_ms"] = _metric(
        "Decision latency",
        "Wall-clock duration of one dispatch or planning computation, "
        "measured with time.perf_counter around the decision. For dispatch "
        "this covers candidate-matrix construction, solving and assignment; "
        "for planning it covers plan_fleet. Present on every dispatch_decided "
        "and planning_decided event, including no-candidate outcomes. Not part "
        "of deterministic state; replay preserves recorded values so event logs "
        "remain comparable.",
        unit="ms", scope=("continuous", "session"), wall_clock=True,
        sources=[
            _source("session", "event", "decision_ms",
                    event_type="dispatch_decided"),
            _source("session", "event", "decision_ms",
                    event_type="planning_decided"),
        ],
    )
    metrics["decision_latency_ms_avg"] = _metric(
        "Average decision latency",
        "Mean decision_ms over all dispatch_decided and planning_decided "
        "events in the decision ledger.",
        formula="sum(decision_ms) / decision samples",
        numerator="sum of decision_ms", denominator="decision samples",
        unit="ms", scope=("continuous", "session"), wall_clock=True,
        sources=[
            _source("session", "decision_ledger",
                    "aggregate.latency_ms.avg"),
        ],
    )
    metrics["decision_latency_ms_p95"] = _metric(
        "P95 decision latency",
        "Nearest-rank 95th percentile of decision_ms samples.",
        unit="ms", scope=("continuous", "session"), wall_clock=True,
        sources=[
            _source("session", "decision_ledger",
                    "aggregate.latency_ms.p95"),
        ],
    )
    metrics["dispatch_selected_count"] = _metric(
        "Selected dispatch pairs",
        "Sum of actually assigned drone-order pairs over dispatch_decided "
        "events in the decision ledger.",
        unit="pairs", scope=("continuous", "session"),
        sources=[
            _source("session", "decision_ledger",
                    "aggregate.selected_count"),
        ],
    )
    metrics["dispatch_infeasible_pairs"] = _metric(
        "Dispatch infeasible pairs",
        "Sum of cost-matrix pairs sentinel-marked infeasible over "
        "dispatch_decided events (unreachable or resource-infeasible).",
        unit="pairs", scope=("continuous", "session"),
        sources=[
            _source("session", "decision_ledger",
                    "aggregate.infeasible_pairs"),
        ],
    )

    # -- energy / battery (present only with the optional resource layer) --
    metrics["battery_wh"] = _metric(
        "Drone battery energy",
        "Current battery energy of a drone in Wh; present in snapshots only "
        "when the optional resource model is enabled.",
        unit="Wh", scope=("3d", "continuous"),
        sources=[
            _source("3d", "drone_snapshot", "battery_wh", optional=True),
            _source("continuous", "drone_snapshot", "battery_wh",
                    optional=True),
        ],
    )
    metrics["battery_capacity_wh"] = _metric(
        "Battery capacity",
        "Configured battery capacity per drone in Wh; present in snapshots "
        "only when the optional resource model is enabled.",
        unit="Wh", scope=("3d", "continuous"),
        sources=[
            _source("3d", "drone_snapshot", "battery_capacity_wh",
                    optional=True),
            _source("continuous", "drone_snapshot", "battery_capacity_wh",
                    optional=True),
        ],
    )
    metrics["payload_weight_kg"] = _metric(
        "Carried payload weight",
        "Weight carried by a drone after pickup, in kg; present in snapshots "
        "only when the optional resource model is enabled.",
        unit="kg", scope=("3d", "continuous"),
        sources=[
            _source("3d", "drone_snapshot", "payload_weight_kg",
                    optional=True),
            _source("continuous", "drone_snapshot", "payload_weight_kg",
                    optional=True),
        ],
    )
    metrics["obstacles_added"] = _metric(
        "Obstacle additions",
        "World-coordinate AABB obstacles added by applied obstacle "
        "transactions in the continuous engine.",
        unit="obstacles", scope=("continuous",),
        sources=[_source("continuous", "result", "obstacles_added")],
    )
    metrics["obstacles_removed"] = _metric(
        "Obstacle removals",
        "Active world-coordinate AABB obstacles actually removed by applied "
        "obstacle transactions.",
        unit="obstacles", scope=("continuous",),
        sources=[_source("continuous", "result", "obstacles_removed")],
    )
    metrics["obstacle_events"] = _metric(
        "Obstacle update events",
        "Applied obstacle transactions that changed the active world-AABB "
        "obstacle set.",
        unit="events", scope=("continuous",),
        sources=[_source("continuous", "result", "obstacle_events")],
    )
    metrics["obstacle_rejections"] = _metric(
        "Obstacle rejections",
        "Obstacle add/update transactions rejected at application time "
        "because a clearance-expanded box overlapped a drone or duplicated an "
        "active obstacle id.",
        unit="events", scope=("continuous",),
        sources=[_source("continuous", "result", "obstacle_rejections")],
    )
    return metrics


METRIC_DICTIONARY = _build_dictionary()
# Short alias used by reporting tools.
METRICS = METRIC_DICTIONARY


def metric_names():
    """Return the metric keys in deterministic sorted order."""
    return sorted(METRIC_DICTIONARY)


def get_metric(name):
    """Return a deep copy of one metric entry or raise ``KeyError``."""
    return deepcopy(METRIC_DICTIONARY[name])


def validate_metric_dictionary(dictionary=None):
    """Validate schema/scope consistency; return a list of error strings."""
    dictionary = METRIC_DICTIONARY if dictionary is None else dictionary
    errors = []
    if not isinstance(dictionary, dict):
        return ["metric dictionary must be a mapping"]
    for name, entry in dictionary.items():
        if not isinstance(entry, dict):
            errors.append(f"{name}: entry must be a mapping")
            continue
        for key in _REQUIRED_KEYS:
            if key not in entry:
                errors.append(f"{name}: missing required key {key!r}")
        if not isinstance(entry.get("name"), str) or not entry.get("name"):
            errors.append(f"{name}: name must be a nonempty string")
        if not isinstance(entry.get("definition"), str) \
                or not entry.get("definition"):
            errors.append(f"{name}: definition must be a nonempty string")
        for key in ("formula", "numerator", "denominator"):
            value = entry.get(key)
            if value is not None and (not isinstance(value, str) or not value):
                errors.append(f"{name}: {key} must be a nonempty string or None")
        if not isinstance(entry.get("unit"), str) or not entry.get("unit"):
            errors.append(f"{name}: unit must be a nonempty string")
        if not isinstance(entry.get("wall_clock"), bool):
            errors.append(f"{name}: wall_clock must be a boolean")
        scope = entry.get("scope")
        if not isinstance(scope, (list, tuple)) or not scope:
            errors.append(f"{name}: scope must be a nonempty list")
            scope = []
        for value in scope:
            if value not in METRIC_SCOPES:
                errors.append(f"{name}: unknown scope {value!r}")
        if len(set(scope)) != len(scope):
            errors.append(f"{name}: duplicate scope entries")
        sources = entry.get("sources")
        if not isinstance(sources, (list, tuple)) or not sources:
            errors.append(f"{name}: sources must be a nonempty list")
            continue
        for source in sources:
            if not isinstance(source, dict):
                errors.append(f"{name}: source must be a mapping")
                continue
            if source.get("scope") not in METRIC_SCOPES:
                errors.append(f"{name}: source has unknown scope "
                              f"{source.get('scope')!r}")
            elif source["scope"] not in scope:
                errors.append(f"{name}: source scope "
                              f"{source['scope']!r} is not listed in metric scope")
            if source.get("container") not in METRIC_CONTAINERS:
                errors.append(f"{name}: unknown source container "
                              f"{source.get('container')!r}")
            if not isinstance(source.get("field"), str) \
                    or not source.get("field"):
                errors.append(f"{name}: source field must be a nonempty string")
            if not isinstance(source.get("optional"), bool):
                errors.append(f"{name}: source optional must be a boolean")
            if source.get("container") == "event" \
                    and not isinstance(source.get("event_type"), str):
                errors.append(f"{name}: event source requires event_type")
    return errors
