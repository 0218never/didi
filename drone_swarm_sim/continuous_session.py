"""Continuous-coordinate 3D delivery session engine.

This module is the phase-1 continuous-world engine.  Drone positions, order
origins and order destinations are continuous 3D world points in metres; no
voxel grid, cell snapping or ``voxel_size_m`` is used for simulation state or
motion.  Routing is delegated to the deterministic
:class:`drone_swarm_sim.continuous_planner.ContinuousPathPlanner` over a
:class:`drone_swarm_sim.collision.ContinuousSceneMap`.

The legacy voxel engine (:mod:`drone_swarm_sim.urban_session`) and all of its
defaults are untouched.  This engine is an independent, explicitly constructed
alternative and is not the default for services, launchers or the CLI.

Scope of this first continuous engine
-------------------------------------

Implemented: continuous state, free/separated start selection, order queue and
hysteresis admission, priority/commitment/cooldown assignment through the
existing assignment-policy registry, deterministic step-estimate cost matrix,
sequential continuous fleet planning, pickup/delivery/completion, cancellation,
waiting expiry, late penalties, events, metrics, snapshots and session-log
input replay for the supported subset, plus the shared payload/battery
resource layer, order pricing/quote features and an opt-in pad/charger
facility model (``facility_model="basic"``; default ``"none"``).

Dispatch estimates
------------------

The cost matrix and the dispatch context use deterministic *step estimates*:
``ceil(Euclidean distance / (max_speed_m_s * tick_seconds))``.  The Euclidean
distance is a lower bound on any collision-free path, so the step estimate is a
lower-bound estimate of the ticks needed along that path.  It is **not** the
exact path cost; real routes may be longer because of buildings, other drones
or timing delays.  Pairs whose endpoints are not statically reachable (checked
once with the continuous planner and cached) receive a large integer
``unreachable`` sentinel that dominates any feasible assignment.  The market /
game-theoretic policies read the same step units for their risk estimates.

Resource feasibility reuses the same step estimates: pickup and delivery
distances in metres are approximated as ``step_estimate * max_step_m``.  They
are approximations (not exact collision-free route lengths and not guaranteed
lower bounds on a detour), so a route that is longer than estimated can still
trigger the runtime resource guard, which holds the fleet safely and lets
stationary drones recharge.

Not yet ported in this phase: legacy voxel dynamic obstacles (the continuous
engine uses world-coordinate AABB obstacles instead, see below),
collision-model switching, fleet planner selection, general idle
yield/repositioning, demand generation and browser UI obstacle controls
(the service/CLI obstacle API is supported through the continuous engine).
Optional trajectory smoothers and dynamics limits are ported with the same
defaults (``trajectory="linear"``, ``dynamics="none"``) as the legacy voxel
engine.  With the default facility model idle drones simply hold their current
position; with ``facility_model="basic"`` idle drones without a task return to
their assigned home pad.

Dynamic world-coordinate AABB obstacles (P0 SAF-01)
---------------------------------------------------

Continuous obstacles are world-coordinate axis-aligned boxes with stable
string ids: ``{"id": "o1", "min": [x, y, z], "max": [x, y, z]}`` (all six
coordinates finite, ``min < max`` on every axis, box inside the scene bounds).
They are **not** voxel cells and are not scene buildings.  ``update_obstacles
(add=..., remove=...)`` queues an immediate add/remove command for the next
``step()``; ``remove`` accepts id strings or mappings with an ``id``.  Adding
an id that is already active at application time (after any removals in the
same transaction) rejects the whole transaction with
``obstacles_rejected(reason="duplicate_id")``; ids within one add list must be
unique.  Removals in a transaction are applied before its additions, so the
same id may appear in both lists to atomically replace an obstacle's box
(``ValueError`` only if the replacement box overlaps a drone).  Removing an
unknown id is a no-op.  An immediate addition whose clearance-expanded box
already overlaps a
drone is rejected synchronously with ``ValueError`` (the legacy voxel
behaviour); the same overlap is re-checked when the queued command applies
and, if it exists then, rejects the transaction with
``obstacles_rejected(reason="occupied_by_drone")`` and leaves the active
obstacle set unchanged.

``schedule_obstacles(events)`` queues a list of future events
``{"effective_tick": int > tick, "add": [...], "remove": [...]}``; the
``obstacle_schedule`` input is applied on the next ``step()`` and each event
becomes due at the start of the step whose starting tick equals its
``effective_tick`` (the same boundary convention as the legacy voxel engine,
so the state after advancing to tick T still excludes events due at T).  Due
events apply in scheduling order, atomically, with the same duplicate-id and
drone-overlap checks: an event whose added box (expanded by ``radius_m``, the
same clearance as buildings) touches any *current* drone is skipped whole and
emits ``obstacles_rejected(reason="occupied_by_drone", effective_tick=...,
obstacle_ids=..., source="scheduled")``; it is not retried later.  Scheduled
removals always apply.  Scheduling only validates geometry, bounds, ids and
the future tick; it does not reserve drones for a future time.

Accepted changes emit ``route_invalidated`` for drones holding a path, then
``obstacles_updated`` (``add`` box records, ``remove`` ids, ``add_ids``,
``remove_ids``, ``effective_tick`` and ``source``), rebuild the planner
roadmap (sampled nodes, pad nodes and visibility edges) and clear the
reachability cache.  Removed obstacles restore the deterministic original
roadmap and routes.  The collision map includes active boxes in point,
segment and polyline safety queries, so the per-tick replan and the existing
pre-commit guards all see the committed active set.  Replanning is per tick
against the active set only: there is no time-indexed continuous roadmap or
look-ahead that avoids a future obstacle before it activates.  Snapshot fields
``obstacles`` and ``scheduled_obstacles`` record the active boxes (sorted by
id) and pending future events; events, inputs, stats (``obstacles_added``,
``obstacles_removed``, ``obstacle_events``, ``obstacle_rejections``) and
``obstacles_*``/``route_invalidated`` events are replayed deterministically
from ``session_log``.  Old logs without obstacle inputs replay with no
obstacles.  Scope: world AABBs only (no spheres/polygons/moving obstacles),
no weather and no browser UI obstacle controls (pending).

Endpoint policy: an obstacle accepted at an order endpoint never moves a
drone into it.  A waiting order whose endpoint is blocked is infeasible for
dispatch (it stays waiting and expires under the normal ``max_wait`` rule; it
is assigned once a route is available again).  An assigned drone whose next
goal (pickup origin or, after pickup, delivery destination) becomes blocked
fails planning safely, holds its current position, emits ``route_blocked``
with ``blocked_reason="goal_occupied"`` and resumes when the obstacle is
removed; the order is neither silently failed nor completed.

Optional trajectory and dynamics layers
---------------------------------------

``trajectory`` selects a smoother from :mod:`drone_swarm_sim.trajectory`;
``linear`` (the default) generates no curves and leaves every position,
schedule, admission, dispatch, planning and safety semantic unchanged.  Any
other smoother produces 16 world-coordinate samples between the authoritative
tick endpoints using the drone trail and planned following route point.  Every
curve is validated against the continuous scene map and against the other
drones' synchronous sample positions (minimum separation ``2 * radius_m``).  If
any curve fails, the whole tick falls back to straight motion and
``trajectory_fallbacks`` is incremented; rejected curves are not published or
counted.  Accepted curves are stored in ``last_trajectories`` (cleared at the
start of each tick) and counted in ``trajectory_curves`` once the tick's final
motion has passed all guards.

``dynamics`` selects a model from :mod:`drone_swarm_sim.dynamics`; ``none``
(the default) adds no checks.  A non-``none`` model validates the committed
motion (accepted curves, else straight segments/waits) against
``tick_seconds``, ``dynamics_max_speed_m_s`` and
``dynamics_max_acceleration_m_s2``.  When an accepted curve exceeds the limits
the tick falls back to straight motion (``dynamics_fallbacks``); if straight
motion also fails, the fleet is held safely in place, a
``fleet_held(reason="dynamics_guard")`` event is emitted and
``dynamics_holds`` is incremented.  With dynamics enabled the planner's
``max_step_m`` is additionally bounded by the rest-to-rest distance that the
configured speed/acceleration limits allow within one tick (and by the nominal
``max_speed_m_s * tick_seconds``); with ``dynamics="none"`` it remains exactly
``max_speed_m_s * tick_seconds`` as before.

Observability foundation (P0): every dispatch and planning call emits a
``dispatch_decided``/``planning_decided`` event with wall-clock ``decision_ms``
(including no-candidate outcomes); read-only order/decision/safety ledger views
are derived from the event log; and ``config_fingerprint`` hashes the canonical
scene/config/options/planner/resource/pricing selection without wall-clock or
random state.  Recorded decision timings from a replayed session log are
reused so replay reproduces the original event log.  The public ``event_log``
view and snapshot ``recent_events`` omit wall-clock ``decision_ms`` so
equivalent runs compare deterministically; timing remains in streams, session
logs and the decision ledger.

Heterogeneous resource profiles (P0 FLT-01 partial)
---------------------------------------------------

``drone_profiles`` optionally supplies one resource profile per drone, in
drone index order, with optional overrides for the six resource settings and
an optional informational ``label``.  Missing fields inherit the engine-level
resource settings.  Profiles are only accepted with an enabled resource model
that supports per-drone configuration; ``resource_model="none"`` and the
legacy voxel/2D modes reject them.  Each drone then uses its own resource
model for initial battery, dispatch feasibility, runtime consumption/recharge
and the resource guard.  With no profiles the engine keeps the single shared
model, log options, snapshot and fingerprint exactly as before.  Speed,
trajectory, dynamics, maintenance/fault lifecycles and cost settlement are not
per-drone in this round.

Facility / charging operations (P0 facility subset, opt-in)
-----------------------------------------------------------

``facility_model="basic"`` (default ``"none"``) activates the normalized
``scene.pads`` facility layer from :mod:`drone_swarm_sim.facilities`.  Each
drone is greedily assigned the nearest available pad with remaining capacity
as its home pad (pad order breaks distance ties); drones left without a home
hold their position when idle and never charge.  With ``starts=None`` starts
come from the available scene pads first, then planner nodes, so pad starts
align with homes; explicit starts are kept and homes are assigned nearest.
Idle drones without a task use their home pad position as their planner goal
and dock when they arrive.  Only a drone that is idle, at its own home pad and
stationary for the tick charges, and only if that pad is available and
charging-enabled and the resource layer is enabled.  Charging is supplied by
the per-drone resource model's ``idle_recharge_wh_per_tick`` and capped by the
battery capacity; the legacy universal stationary recharge is disabled in
basic facility mode.  Pad capacity bounds homes, docked occupants and
returning reservations.  Continuous separation stays authoritative, so a
single pad point physically hosts one drone at a time even when its capacity
is greater than one; extra home holders wait and are not docked/charging.
Pad availability/charging flags are static in this round.  Home assignment
is not released or reassigned dynamically.  Idle drones remain dispatchable
regardless of docked/charging/returning lifecycle; assignment ends charging
and releases the occupant slot.  Events: ``pad_reserved``, ``pad_released``,
``docked``, ``departed``, ``charge_started`` and ``charge_finished``.

Manual drone operational lifecycle (P0, opt-in per command)
-----------------------------------------------------------

Every drone starts ``operational_status="available"``.  The queued command
``set_drone_status(drone_id, status, *, duration_ticks=None, reason="")``
changes only the *operational* status of an idle, task-free drone:
``maintenance`` (optionally with a positive ``duration_ticks``),
``faulted`` and ``grounded`` (both persist until an explicit restore), and
``available`` (aliases ``idle`` and ``repaired``) to restore.  Commands are
validated immediately and recorded in ``_inputs``; like orders they apply at
the next ``step()``.  A command for a drone that currently has an active
task is rejected with ``ValueError`` and leaves the task ownership intact.
Same-status commands are deterministic no-ops (apart from a
``drone_status_ignored`` audit event).  Maintenance with a duration ends
automatically at the tick boundary ``since_tick + duration_ticks``.

Unavailable drones stay in snapshots and at their current position but are
excluded from idle dispatch, return-home movement and charging.  In basic
facility mode a docked unavailable drone keeps its occupant slot, ends any
charging session and stops recharging; a returning unavailable drone
releases its pad reservation.  Restoring it to ``available`` lets normal
docking/return/charging/dispatch logic resume.  The task-derived snapshot
``status`` is unchanged (unavailable idle drones still show ``idle``);
``lifecycle`` reports the operational status while a restriction is active.
``operational_status``, ``operational_since_tick``, ``operational_until_tick``
and ``operational_reason`` are present on every snapshot drone.  The
``lifecycle`` key itself is still added only in basic facility mode or after
a lifecycle command has been queued, so snapshots of runs without lifecycle
commands keep their previous shape.  Events ``drone_status_changed`` (with
``from_status``, ``to_status``, ``reason``, ``cause``, ``duration_ticks``,
``until_tick`` and ``since_tick``) and ``drone_status_ignored`` are included
  in the event log, session log and the lifecycle ledger.  This lifecycle
  layer has no probabilistic fault injection, maintenance cost settlement or
  browser form for status changes; automatic low-battery/emergency re-routing
  is the separate opt-in model described below.

Low-battery emergency return / alternate landing (P0 subset, opt-in)
--------------------------------------------------------------------

``emergency_model="none"`` (the default) leaves all historical behaviour,
events and fingerprints unchanged.  ``"basic"`` requires an enabled resource
model and ``facility_model="basic"`` (clear ``ValueError`` otherwise) and adds:

* dispatch feasibility also requires the battery to cover the estimated
  mission plus the configured reserve plus an empty return leg from the
  delivery destination to a usable pad (own home pad first, otherwise the
  nearest available statically reachable pad).  The leg distance is
  ``ceil(Euclidean / max_step_m) * max_step_m`` and the return energy is the
  per-drone resource model's ``step_energy(distance, 0)``.  This is a rounded
  straight-line approximation, not a collision-free route length, so a real
  detour can still trigger the runtime monitor;
* a deterministic monitor at each tick boundary (after queued commands, before
  dispatch/planning) that compares the current battery with the estimated
  energy to finish the task and return to a usable pad (same formula, using
  the drone's current position for the remaining leg);
* pre-pickup orders are requeued (``order_requeued(reason=
  "emergency_low_battery")``, ownership cleared, accounting preserved) and the
  drone is sent to a usable home/alternate pad;
* picked-up deliveries continue while the battery covers the remaining
  delivery, reserve and return leg.  Otherwise the drone lands at the nearest
  usable pad (own home not special-cased), keeps the order, package and
  ``pickup_time``/distance accounting, charges there when the pad is
  charging-enabled, and resumes the delivery once the full remaining leg is
  affordable again.  No order is silently completed, failed or reassigned;
* idle drones that cannot currently reach their home pad are diverted to the
  nearest usable alternate pad (capacity/occupants/reservations respected),
  recharge there while idle, and return home once that leg is affordable;
* when no usable pad is reachable with the current battery the drone is held
  in place with an ``emergency_hold(reason="no_usable_pad")`` event and the
  ``low_battery_holds`` counter (once per episode; holds are terminal in this
  phase).

Diversions use the existing pad reservation/occupant arrays and emit
``pad_reserved``/``pad_released``/``departed``/``charge_started``/
``charge_finished`` as appropriate.  Events: ``emergency_return`` (decision:
idle/pre-pickup), ``emergency_landing`` (decision: picked-up),
``emergency_pad_arrived`` (arrival; ``alternate_pad`` true when the pad is
not the own home) and ``emergency_hold``.  Every decision/arrival/hold event
carries ``drone_id``, ``task_id`` (or ``None``), ``pad_id`` where applicable,
``reason`` (``low_battery`` / ``no_usable_pad``), battery values and the
estimated required energy.  Stats/result keys: ``emergency_returns``,
``emergency_landings``, ``emergency_alternate_landings``,
``low_battery_holds`` and ``emergency_requeues``; the safety ledger counts
the matching events and copies the counters into ``engine_stats``.  The model
name is stored in session-log options, snapshot/planner metadata and (only
when enabled) the fingerprint; old logs without the option replay as
``"none"``.  Emergency diversions go through the same planner, trajectory,
continuous-separation, dynamics, resource and lifecycle guards as any other
motion; unavailable drones never charge, are not dispatched and lose their
in-transit emergency target.  Out of scope: weather/airspace/fault-triggered
rerouting, dynamic pads, queue fairness, multi-drone pad handover, delivery
reassignment after pickup, learned detour costs and any UI/launcher wiring.

Cost settlement foundation (P0 MKT-04 partial, opt-in)
------------------------------------------------------

``settlement_model="none"`` (the default) adds no settlement result fields
and leaves every existing result, event and fingerprint behaviour of this
engine unchanged.  ``settlement_model="basic"`` resolves the rate table in
``drone_swarm_sim/settlement.py`` and adds per-order settlement records,
an engine ``settlement_ledger()`` view (also included in ``ledger()``) and
cost/profit metrics to ``result()``.  The metrics are:
``settled_tasks``, ``settled_completed_tasks``, ``settled_distance_m``,
``energy_cost``, ``charging_cost``, ``maintenance_cost``,
``battery_depreciation_cost``, ``pad_fee_cost``, ``insurance_cost``,
``labor_cost``, ``direct_cost``, ``platform_commission``, ``total_cost``,
``owner_net``, ``platform_profit``, ``overall_profit`` and
``settlement_model``.  ``total_cost = direct_cost + platform_commission``;
``owner_net = reward - penalties - total_cost``; ``platform_profit =
platform_commission``; ``overall_profit = owner_net + platform_profit``.
The legacy ``revenue``, ``penalties`` and ``net_profit`` fields keep their
previous meanings (``net_profit = revenue - penalties``, i.e. before direct
costs and commission); use ``overall_profit``/``owner_net`` for the
settlement-aware view.  Only terminal tasks are settled: completed tasks
recognise reward and all cost items, while non-completed tasks have zero
reward/commission/fixed fees but still carry any distance-variable energy
and battery depreciation costs and incurred penalties.  Active tasks are
omitted until terminal.

Each task carries ``pickup_distance_m`` and ``delivery_distance_m``: the
actual distance moved by its assigned drone while on the corresponding leg
(accumulated on every committed, guard-approved continuous movement,
regardless of which drone is assigned after a handover).  The engine
accumulates these distances even when settlement is disabled; legacy
voxel/2D tasks and old task records default to 0.0.  Settlement records
contain the task id, status, reward, penalties, pickup/delivery/total
distance, each cost item, ``direct_cost``, ``platform_commission``,
``total_cost``, ``owner_net``, ``platform_profit``, ``overall_profit`` and
the formula strings.  The ledger contains no wall-clock values.
"""
from __future__ import annotations

import hashlib
import json
from collections.abc import Mapping
from copy import deepcopy
from dataclasses import asdict
from math import ceil, isfinite, hypot
from time import perf_counter

from .collision import parse_world_aabb, world_aabb_contains_point
from .continuous_planner import ContinuousPathPlanner
from .dispatch import _solve
from .dynamics import get_dynamics_model
from .emergency import validate_emergency_model
from .facilities import (
    DEFAULT_PAD_CAPACITY,
    facility_pad_records,
    normalize_facilities,
    validate_facility_model,
    validate_pad_capacity,
)
from .ledger import (
    LEDGER_SCHEMA_VERSION,
    build_decision_ledger,
    build_lifecycle_ledger,
    build_order_ledger,
    build_safety_ledger,
)
from .models import (
    Drone,
    SimulationConfig,
    Task,
    apply_timeout_penalty,
    is_task_late,
    task_deadline,
    validate_economics,
    validate_reward,
    validate_weight,
)
from .motion import (
    MAX_EASING_ACCELERATION,
    MAX_EASING_SPEED,
    minimum_segment_separation,
)
from .policies import get_admission_policy, get_assignment_policy
from .pricing import (
    ManualPricingModel,
    resolve_pricing_model,
    validate_pricing_settings,
)
from .resources import (
    RESOURCE_SETTING_NAMES,
    get_resource_model,
    normalize_drone_profiles,
    resolve_resource_model,
    validate_resource_settings,
)
from .settlement import (
    DEFAULT_SETTLEMENT_RATES,
    SETTLEMENT_RATE_NAMES,
    build_settlement_ledger,
    resolve_settlement_model,
    validate_settlement_model,
    validate_settlement_rates,
)
from .trajectory import get_trajectory_smoother
from .urban import UrbanScene


SCHEMA_VERSION = 1
MODE = "continuous_3d"
ENGINE_VERSION = "continuous_3d_v1"
# Version of the canonical payload hashed by ``config_fingerprint``.  Bumping
# this constant is the explicit way to signal a fingerprint-schema change.
# Version 3 adds the facility-model block (model, default pad capacity and,
# when enabled, normalized pads and home-pad assignments).  Version 4 adds the
# settlement block (model and resolved rate table).
FINGERPRINT_SCHEMA_VERSION = 4
_SEPARATION_TOLERANCE_M = 1e-10
_EMERGENCY_ENERGY_TOLERANCE_WH = 1e-9
_REACHABILITY_CACHE_LIMIT = 4096
_DEFAULT_PLANNING_HORIZON = 64
TRAJECTORY_SAMPLES = 16
_DECISION_EVENT_TYPES = ("dispatch_decided", "planning_decided")
OPERATIONAL_STATUSES = ("available", "maintenance", "faulted", "grounded")
_DRONE_STATUS_ALIASES = {
    "available": "available",
    "idle": "available",
    "repaired": "available",
    "maintenance": "maintenance",
    "faulted": "faulted",
    "grounded": "grounded",
}


def normalize_drone_status(status):
    """Return the canonical operational status for a command value."""
    if not isinstance(status, str) or status not in _DRONE_STATUS_ALIASES:
        raise ValueError(
            "status must be one of: available, maintenance, faulted, grounded "
            "(aliases: idle, repaired)")
    return _DRONE_STATUS_ALIASES[status]


def _canonical_json(value) -> str:
    """Stable JSON encoding used for deterministic configuration fingerprints."""
    return json.dumps(value, sort_keys=True, separators=(",", ":"),
                      ensure_ascii=True, allow_nan=False)


def _finite_number(value, label: str) -> float:
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not isfinite(float(value))):
        raise ValueError(f"{label} must be a finite number")
    return float(value)


def _positive_number(value, label: str) -> float:
    result = _finite_number(value, label)
    if result <= 0:
        raise ValueError(f"{label} must be positive")
    return result


def _point(value, label: str = "point") -> tuple[float, float, float]:
    """Validate and normalize a continuous three-dimensional world point."""
    if isinstance(value, (str, bytes)):
        raise ValueError(f"{label} must be a three-dimensional coordinate sequence")
    try:
        coordinates = list(value)
    except TypeError:
        raise ValueError(
            f"{label} must be a three-dimensional coordinate sequence") from None
    if len(coordinates) != 3:
        raise ValueError(f"{label} must contain exactly three coordinates")
    result = []
    for coordinate in coordinates:
        if isinstance(coordinate, bool):
            raise ValueError(
                f"{label} must contain finite three-dimensional coordinates")
        try:
            number = float(coordinate)
        except (TypeError, ValueError, OverflowError):
            raise ValueError(
                f"{label} must contain finite three-dimensional coordinates") from None
        if not isfinite(number):
            raise ValueError(
                f"{label} must contain finite three-dimensional coordinates")
        result.append(number)
    return (result[0], result[1], result[2])


def _distance(a, b) -> float:
    return hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _obstacle_id(value, label: str = "obstacle id") -> str:
    """Validate a stable non-empty obstacle identifier."""
    if (not isinstance(value, str) or not value.strip()
            or len(value) > 128):
        raise ValueError(
            f"{label} must be a non-empty string of at most 128 characters")
    return value


class ContinuousUrbanSimulationEngine:
    """World-coordinate continuous 3D session engine (phase 1)."""

    def __init__(self, scene: UrbanScene, config: SimulationConfig, *, starts=None,
                 max_altitude_m=20.0, radius_m=0.15, tick_seconds=1.0,
                 max_speed_m_s=2.0, commitment_ticks=24, cooldown_ticks=5,
                 pending_limit=None, max_expansions=20000,
                 planner_sample_count=384, planner_seed=0, planning_horizon=None,
                 trajectory="linear", dynamics="none",
                 dynamics_max_speed_m_s=2.0,
                 dynamics_max_acceleration_m_s2=4.0,
                 resource_model="none", resource_payload_capacity_kg=5.0,
                 resource_battery_capacity_wh=500.0,
                 resource_energy_per_meter_wh=1.0,
                 resource_payload_energy_factor=0.1,
                 resource_battery_reserve_fraction=0.1,
                 resource_idle_recharge_wh_per_tick=2.0,
                 pricing_model="manual", pricing_base_fare=5.0,
                 pricing_per_meter=0.2, pricing_weight_fee_per_kg=2.0,
                 pricing_priority_surcharge=0.2,
                 settlement_model="none",
                 settlement_energy_per_meter=(
                     DEFAULT_SETTLEMENT_RATES["energy_per_meter"]),
                 settlement_battery_depreciation_per_meter=(
                     DEFAULT_SETTLEMENT_RATES[
                         "battery_depreciation_per_meter"]),
                 settlement_charging_fee_per_order=(
                     DEFAULT_SETTLEMENT_RATES["charging_fee_per_order"]),
                 settlement_maintenance_fee_per_order=(
                     DEFAULT_SETTLEMENT_RATES["maintenance_fee_per_order"]),
                 settlement_pad_fee_per_order=(
                     DEFAULT_SETTLEMENT_RATES["pad_fee_per_order"]),
                 settlement_insurance_fee_per_order=(
                     DEFAULT_SETTLEMENT_RATES["insurance_fee_per_order"]),
                 settlement_labor_fee_per_order=(
                     DEFAULT_SETTLEMENT_RATES["labor_fee_per_order"]),
                 settlement_commission_rate=(
                     DEFAULT_SETTLEMENT_RATES["commission_rate"]),
                 drone_profiles=None,
                 facility_model="none", pad_capacity=DEFAULT_PAD_CAPACITY,
                 emergency_model="none",
                 recorded_decision_ms=None):
        if type(config.drone_count) is not int or config.drone_count < 1:
            raise ValueError("drone_count must be positive")
        self.radius_m = _positive_number(radius_m, "radius_m")
        self.max_altitude_m = _positive_number(max_altitude_m, "max_altitude_m")
        self.tick_seconds = _positive_number(tick_seconds, "tick_seconds")
        self.max_speed_m_s = _positive_number(max_speed_m_s, "max_speed_m_s")
        if type(commitment_ticks) is not int or commitment_ticks < 1:
            raise ValueError("commitment_ticks must be a positive integer")
        if type(cooldown_ticks) is not int or cooldown_ticks < 0:
            raise ValueError("cooldown_ticks must be a nonnegative integer")
        if config.max_wait is not None and (
                type(config.max_wait) is not int or config.max_wait < 1):
            raise ValueError("max_wait must be positive")
        get_assignment_policy(config.solver)
        self.admission_policy_name = "hysteresis"
        self._admission_policy = get_admission_policy("hysteresis")

        trajectory_smoother = get_trajectory_smoother(trajectory)
        self.trajectory_name = trajectory
        self._trajectory_smoother = trajectory_smoother
        dynamics_model = get_dynamics_model(dynamics)
        self.dynamics_name = dynamics
        self._dynamics_model = dynamics_model
        self.dynamics_max_speed_m_s = _positive_number(
            dynamics_max_speed_m_s, "dynamics_max_speed_m_s")
        self.dynamics_max_acceleration_m_s2 = _positive_number(
            dynamics_max_acceleration_m_s2,
            "dynamics_max_acceleration_m_s2")
        nominal_max_step_m = self.max_speed_m_s * self.tick_seconds
        if self.dynamics_name == "none":
            self.max_step_m = nominal_max_step_m
        else:
            # Rest-to-rest quintic motion over one tick can cover at most the
            # distance allowed by the configured speed/acceleration limits.
            # Bounding the planner's per-tick step by that distance keeps the
            # straight motion accepted by the dynamics guard instead of
            # systematically exceeding the limits.
            safe_dynamics_step_m = min(
                self.dynamics_max_speed_m_s * self.tick_seconds
                / MAX_EASING_SPEED,
                self.dynamics_max_acceleration_m_s2
                * self.tick_seconds * self.tick_seconds
                / MAX_EASING_ACCELERATION)
            self.max_step_m = min(nominal_max_step_m, safe_dynamics_step_m)

        if not isinstance(resource_model, str):
            raise ValueError(f"Unknown resource model: {resource_model!r}")
        resource_settings = validate_resource_settings(
            payload_capacity_kg=resource_payload_capacity_kg,
            battery_capacity_wh=resource_battery_capacity_wh,
            energy_per_meter_wh=resource_energy_per_meter_wh,
            payload_energy_factor=resource_payload_energy_factor,
            battery_reserve_fraction=resource_battery_reserve_fraction,
            idle_recharge_wh_per_tick=resource_idle_recharge_wh_per_tick)
        resource_model_impl = resolve_resource_model(
            resource_model, **resource_settings)
        self.resource_model_name = resource_model
        self.resource_name = resource_model
        self._resource_model = resource_model_impl
        self._resource_enabled = bool(getattr(
            resource_model_impl, "enabled", resource_model != "none"))
        self.resource_payload_capacity_kg = \
            resource_settings["payload_capacity_kg"]
        self.resource_battery_capacity_wh = \
            resource_settings["battery_capacity_wh"]
        self.resource_energy_per_meter_wh = \
            resource_settings["energy_per_meter_wh"]
        self.resource_payload_energy_factor = \
            resource_settings["payload_energy_factor"]
        self.resource_battery_reserve_fraction = \
            resource_settings["battery_reserve_fraction"]
        self.resource_idle_recharge_wh_per_tick = \
            resource_settings["idle_recharge_wh_per_tick"]
        # Optional heterogeneous fleet: one resource profile per drone, in
        # drone index order.  Missing fields inherit the engine-level resource
        # settings above.  With no profiles the engine keeps using exactly the
        # single shared model and settings as before.
        self.drone_profiles = None
        self._drone_resource_models = None
        self._drone_payload_capacity_kg = None
        self._drone_battery_capacity_wh = None
        if drone_profiles is not None:
            if not self._resource_enabled or resource_model == "none":
                raise ValueError(
                    "drone_profiles require an enabled resource model other "
                    "than 'none'")
            base_resource = get_resource_model(resource_model)
            if not callable(getattr(base_resource, "configured", None)):
                raise ValueError(
                    f"resource model {resource_model!r} does not support "
                    "drone_profiles")
            normalized_profiles = normalize_drone_profiles(
                drone_profiles, drone_count=config.drone_count,
                defaults=resource_settings)
            self.drone_profiles = normalized_profiles
            self._drone_resource_models = [
                resolve_resource_model(
                    resource_model,
                    **{name: profile[name]
                       for name in RESOURCE_SETTING_NAMES})
                for profile in normalized_profiles]
            self._drone_payload_capacity_kg = [
                profile["payload_capacity_kg"]
                for profile in normalized_profiles]
            self._drone_battery_capacity_wh = [
                profile["battery_capacity_wh"]
                for profile in normalized_profiles]
        if not isinstance(pricing_model, str):
            raise ValueError(f"Unknown pricing model: {pricing_model!r}")
        pricing_settings = validate_pricing_settings(
            base_fare=pricing_base_fare,
            per_meter=pricing_per_meter,
            weight_fee_per_kg=pricing_weight_fee_per_kg,
            priority_surcharge=pricing_priority_surcharge)
        pricing_model_impl = resolve_pricing_model(
            pricing_model, **pricing_settings)
        self.pricing_model_name = pricing_model
        self._pricing_model = pricing_model_impl
        self.pricing_base_fare = pricing_settings["base_fare"]
        self.pricing_per_meter = pricing_settings["per_meter"]
        self.pricing_weight_fee_per_kg = pricing_settings["weight_fee_per_kg"]
        self.pricing_priority_surcharge = pricing_settings["priority_surcharge"]
        # Opt-in cost settlement (MKT-04 foundation).  Rates are validated even
        # with settlement_model="none" so a misconfigured rate table is never
        # silently accepted; with "none" no record or extra result is produced.
        self.settlement_model_name = validate_settlement_model(
            settlement_model)
        self.settlement_rates = validate_settlement_rates(
            energy_per_meter=settlement_energy_per_meter,
            battery_depreciation_per_meter=(
                settlement_battery_depreciation_per_meter),
            charging_fee_per_order=settlement_charging_fee_per_order,
            maintenance_fee_per_order=settlement_maintenance_fee_per_order,
            pad_fee_per_order=settlement_pad_fee_per_order,
            insurance_fee_per_order=settlement_insurance_fee_per_order,
            labor_fee_per_order=settlement_labor_fee_per_order,
            commission_rate=settlement_commission_rate)
        for _rate_name in SETTLEMENT_RATE_NAMES:
            setattr(self, "settlement_" + _rate_name,
                    self.settlement_rates[_rate_name])
        self._settlement_model = resolve_settlement_model(
            self.settlement_model_name, self.settlement_rates)

        self.scene, self.config = deepcopy(scene), deepcopy(config)
        self.planner = ContinuousPathPlanner(
            self.scene, max_altitude_m=self.max_altitude_m,
            clearance_m=self.radius_m, sample_count=planner_sample_count,
            seed=planner_seed, max_expansions=max_expansions)
        self._map = self.planner.scene_map
        self.planner_sample_count = planner_sample_count
        self.planner_seed = planner_seed
        self.max_expansions = max_expansions

        # Opt-in facility layer.  With "none" no pads are normalized and the
        # legacy start/idle/recharge behaviour is untouched.
        self.facility_model_name = validate_facility_model(facility_model)
        self.pad_capacity = validate_pad_capacity(pad_capacity)
        self._facility_enabled = self.facility_model_name == "basic"
        self.facility_pads = []
        self._pad_by_id = {}
        if self._facility_enabled:
            self.facility_pads = normalize_facilities(
                self.scene.pads, default_capacity=self.pad_capacity)
            for pad in self.facility_pads:
                if not self._map.is_point_free(pad["position"]):
                    raise ValueError(
                        f"pad {pad['id']!r} must be free and inside the "
                        "continuous scene bounds and altitude range")
            self._pad_by_id = {
                pad["id"]: pad for pad in self.facility_pads}

        # Opt-in low-battery emergency policy.  The default "none" leaves every
        # existing decision path untouched.  "basic" needs the resource layer
        # (to know and enforce a battery budget) and the facility pads (to know
        # where a drone may return or land).
        self.emergency_model_name = validate_emergency_model(emergency_model)
        self._emergency_enabled = self.emergency_model_name == "basic"
        if self._emergency_enabled:
            if not self._resource_enabled or resource_model == "none":
                raise ValueError(
                    "emergency_model='basic' requires an enabled "
                    "resource_model other than 'none'")
            if not self._facility_enabled:
                raise ValueError(
                    "emergency_model='basic' requires facility_model='basic'")

        effective_horizon = (
            planning_horizon if planning_horizon is not None
            else config.planning_horizon)
        if effective_horizon is not None and (
                type(effective_horizon) is not int or effective_horizon < 1):
            raise ValueError("planning_horizon must be a positive integer")
        self.planning_horizon = effective_horizon

        self.commitment_ticks = commitment_ticks
        self.cooldown_ticks = cooldown_ticks
        self.max_wait = config.max_wait
        self.limit = (config.queue_limit if config.queue_limit is not None
                      else 2 * config.drone_count)
        if type(self.limit) is not int or self.limit < 1:
            raise ValueError("queue_limit must be positive")
        self.resume_at = (self.limit // 2 if config.resume_at is None
                          else config.resume_at)
        if type(self.resume_at) is not int or not 0 <= self.resume_at < self.limit:
            raise ValueError("resume_at must be below queue_limit")
        self.pending_limit = (pending_limit if pending_limit is not None
                              else max(32, 4 * self.limit))
        if type(self.pending_limit) is not int or self.pending_limit < 1:
            raise ValueError("pending_limit must be positive")

        maximum_steps = max(
            1, ceil(hypot(self._map.width, self._map.height,
                          self._map.max_altitude_m) / self.max_step_m))
        self._maximum_route_steps = maximum_steps

        if starts is None:
            positions = self._select_starts()
        else:
            positions = self._validate_starts(starts)
        self.starts = positions
        self.drones = [Drone(index, position, trail=[position])
                       for index, position in enumerate(positions)]
        self._battery_wh = ({
            drone.drone_id: self._battery_capacity_for(drone.drone_id)
            for drone in self.drones} if self._resource_enabled else {})
        self._initialize_facility_state()
        # Operational availability is independent of task-derived ``status``
        # and of the facility ``lifecycle`` label.  Every drone starts
        # available; only explicit queued commands change these maps.
        self._operational_status = {
            drone.drone_id: "available" for drone in self.drones}
        self._status_since = {drone.drone_id: 0 for drone in self.drones}
        self._status_until = {drone.drone_id: None for drone in self.drones}
        self._status_reason = {drone.drone_id: "" for drone in self.drones}
        self._status_duration = {drone.drone_id: None for drone in self.drones}
        self._lifecycle_used = False
        # Emergency-return / landing state, keyed by drone id.  The dictionaries
        # stay empty (and are never consulted) with emergency_model="none".
        self._emergency_target = {}
        self._emergency_landed = {}
        self._emergency_hold = {}

        self.tick = 0
        self._tasks, self._priority, self._cooldown = {}, {}, {}
        self._pending, self._inputs, self._events = [], [], []
        # Active dynamic world AABBs keyed by stable id (insertion order is not
        # used for snapshots; they are sorted by id) and pending future
        # obstacle events keyed by effective tick, in scheduling order.
        self._obstacles = {}
        self._obstacle_schedule = {}
        self._ids = set()
        self._next_id = 0
        self._paused = False
        self._old_owner = {}
        self._pickup_leg_start = {}
        self._blocked_status = {}
        self._reachability_cache: dict[tuple, bool] = {}
        self._minimum_separation = min(
            (_distance(p, q) for i, p in enumerate(positions)
             for q in positions[:i]), default=None)
        self._busy_ticks = 0
        self.last_trajectories = {}
        self._stats = dict(
            collisions=0, vertex_conflicts=0, edge_conflicts=0,
            separation_conflicts=0, safety_holds=0, route_failures=0,
            reassigned_tasks=0, idle_yield_moves=0, planning_calls=0,
            admissions=0, queue_peak=0, route_reuses=0,
            planned=0, failed=0, retried_delays=0, path_failures=0,
            dropped_routes=0, continuous_occupancy_holds=0,
            trajectory_curves=0, trajectory_fallbacks=0,
            dynamics_holds=0, dynamics_fallbacks=0,
            resource_holds=0, resource_infeasible_pairs=0,
            emergency_returns=0, emergency_landings=0,
            emergency_alternate_landings=0, low_battery_holds=0,
            emergency_requeues=0,
            obstacles_added=0, obstacles_removed=0,
            obstacle_events=0, obstacle_rejections=0,
            deadhead_distance_m=0.0, loaded_distance_m=0.0,
            reposition_distance_m=0.0)
        # Deterministic-replay support: recorded wall-clock decision durations
        # from the session log being replayed are consumed in emission order so
        # that replay reproduces the original event log (including timing).
        if recorded_decision_ms is None:
            recorded_decision_ms = {}
        if not isinstance(recorded_decision_ms, Mapping):
            raise ValueError("recorded_decision_ms must be a mapping")
        replay_timings = {}
        for kind in _DECISION_EVENT_TYPES:
            values = recorded_decision_ms.get(kind, [])
            if not isinstance(values, (list, tuple)):
                raise ValueError(
                    "recorded_decision_ms values must be finite durations")
            checked = []
            for value in values:
                number = (None if isinstance(value, bool)
                          or not isinstance(value, (int, float))
                          else float(value))
                if number is None or not isfinite(number) or number < 0:
                    raise ValueError(
                        "recorded_decision_ms values must be finite durations")
                checked.append(number)
            replay_timings[kind] = checked
        self._recorded_decision_ms = replay_timings
        self._recorded_decision_index = {
            kind: 0 for kind in _DECISION_EVENT_TYPES}
        self._config_fingerprint = self._compute_config_fingerprint()

    # -- construction helpers ---------------------------------------------
    def _select_starts(self):
        """Deterministically choose pads, then free planner nodes, as starts."""
        selected = []
        if self._facility_enabled:
            # In basic facility mode unavailable pads must not become starts,
            # so every pad-based start can be aligned with a home pad.
            pad_points = [pad["position"] for pad in self.facility_pads
                          if pad["available"]]
        else:
            pad_points = []
            for pad in self.scene.pads:
                try:
                    pad_points.append(
                        _point((pad["x"], pad["y"], pad["altitude"]), "pad"))
                except (KeyError, TypeError):
                    raise ValueError(
                        "scene pads must provide x, y and altitude") from None
        for point in pad_points:
            self._try_start(selected, point)
        for node in self.planner.nodes:
            self._try_start(selected, _point(node, "planner node"))
        if len(selected) != self.config.drone_count:
            raise ValueError(
                f"could not choose {self.config.drone_count} free, separated "
                "continuous start positions from scene pads and planner nodes")
        return selected

    def _try_start(self, selected, point):
        if len(selected) >= self.config.drone_count:
            return
        if not self._map.is_point_free(point):
            return
        if any(_distance(point, other) < 2 * self.radius_m
               - _SEPARATION_TOLERANCE_M for other in selected):
            return
        selected.append(point)

    def _validate_starts(self, starts):
        if isinstance(starts, (str, bytes)):
            raise ValueError("starts must be an iterable of world points")
        try:
            raw = list(starts)
        except TypeError:
            raise ValueError("starts must be an iterable of world points") from None
        if len(raw) != self.config.drone_count:
            raise ValueError("starts must match drone_count")
        positions = [_point(point, "start") for point in raw]
        if len(set(positions)) != len(positions):
            raise ValueError("starts must be distinct")
        for position in positions:
            if not self._map.is_point_free(position):
                raise ValueError("starts must be free and in bounds")
        for index, position in enumerate(positions):
            for other in positions[:index]:
                if _distance(position, other) < 2 * self.radius_m \
                        - _SEPARATION_TOLERANCE_M:
                    raise ValueError("starts violate minimum separation")
        return positions

    # -- facility / charging helpers ----------------------------------------
    def _initialize_facility_state(self):
        """Assign home pads and seed occupancy/reservation state silently.

        Initial home assignments and the initial docked/reserved state are
        recorded in snapshots and fixtures but emit no events; events describe
        transitions observed after construction (starting with the first
        step).
        """
        self.home_pads = [None] * len(self.drones)
        self._home_positions = {}
        self._pad_occupants = {}
        self._pad_reservations = {}
        self._docked = {drone.drone_id: False for drone in self.drones}
        self._charging = {drone.drone_id: False for drone in self.drones}
        self._reserved = {drone.drone_id: False for drone in self.drones}
        if not self._facility_enabled:
            return
        remaining = {pad["id"]: pad["capacity"]
                     for pad in self.facility_pads}
        for drone in self.drones:
            chosen = None
            chosen_distance = None
            for pad in self.facility_pads:
                if not pad["available"] or remaining[pad["id"]] <= 0:
                    continue
                distance = _distance(drone.position, pad["position"])
                # Pad order breaks distance ties; iteration in scene order.
                if chosen is None or distance < chosen_distance:
                    chosen, chosen_distance = pad, distance
            if chosen is None:
                continue
            remaining[chosen["id"]] -= 1
            self.home_pads[drone.drone_id] = chosen["id"]
            self._home_positions[drone.drone_id] = chosen["position"]
        for pad in self.facility_pads:
            self._pad_occupants[pad["id"]] = []
            self._pad_reservations[pad["id"]] = []
        for drone in self.drones:
            pad_id = self.home_pads[drone.drone_id]
            if pad_id is None:
                continue
            if drone.position == self._home_positions[drone.drone_id]:
                self._docked[drone.drone_id] = True
                self._pad_occupants[pad_id].append(drone.drone_id)
            else:
                self._reserved[drone.drone_id] = True
                self._pad_reservations[pad_id].append(drone.drone_id)

    def _is_operational(self, drone_id) -> bool:
        """True when ``drone_id`` is available for normal operations."""
        return self._operational_status.get(drone_id, "available") == "available"

    def _validate_drone_id(self, drone_id):
        if type(drone_id) is not int or not 0 <= drone_id < len(self.drones):
            raise ValueError("drone_id must be a valid integer drone index")
        return drone_id

    def _lifecycle_for(self, drone):
        """Return the snapshot lifecycle label for ``drone``.

        An active operational restriction overrides the facility/task label;
        with no restriction the historical facility lifecycle is unchanged.
        """
        operational = self._operational_status.get(
            drone.drone_id, "available")
        if operational != "available":
            return operational
        if drone.task_id is not None:
            return "delivering" if drone.picked_up else "to_pickup"
        if self._charging.get(drone.drone_id, False):
            return "charging"
        if self._docked.get(drone.drone_id, False):
            return "docked"
        if self.home_pads[drone.drone_id] is not None:
            return "returning"
        return "idle"

    def _sync_facility_state(self):
        """Reconcile docked/returning states and emit changed transitions."""
        if not self._facility_enabled:
            return
        for drone in self.drones:
            drone_id = drone.drone_id
            pad_id = self.home_pads[drone_id]
            if pad_id is None:
                continue
            if self._emergency_enabled and (
                    drone_id in self._emergency_target
                    or drone_id in self._emergency_landed
                    or drone_id in self._emergency_hold):
                # Emergency diversions own their reservation/occupant and
                # charging transitions; the normal home-pad pass must not
                # also reserve, dock or release them.
                continue
            if not self._is_operational(drone_id):
                # Unavailable drones never charge or return.  A docked drone
                # keeps its existing occupant slot (accounting stays
                # consistent) but any charging session ends; a returning
                # drone gives up its reservation until it is restored.
                if self._charging[drone_id]:
                    self._charging[drone_id] = False
                    self._emit(
                        "charge_finished", drone_id=drone_id, pad_id=pad_id,
                        reason=self._operational_status[drone_id],
                        battery_wh=self._battery_wh.get(drone_id, 0.0))
                if self._reserved[drone_id]:
                    self._reserved[drone_id] = False
                    self._pad_reservations[pad_id].remove(drone_id)
                    self._emit(
                        "pad_released", drone_id=drone_id, pad_id=pad_id,
                        reason="unavailable",
                        operational_status=self._operational_status[drone_id])
                continue
            home = self._home_positions[drone_id]
            pad = self._pad_by_id[pad_id]
            desired_docked = drone.task_id is None and drone.position == home
            if desired_docked and not self._docked[drone_id]:
                occupants = self._pad_occupants[pad_id]
                if len(occupants) < pad["capacity"]:
                    occupants.append(drone_id)
                    self._docked[drone_id] = True
                    if self._reserved[drone_id]:
                        self._reserved[drone_id] = False
                        self._pad_reservations[pad_id].remove(drone_id)
                        self._emit("pad_released", drone_id=drone_id,
                                   pad_id=pad_id, reason="docked")
                    self._emit("docked", drone_id=drone_id, pad_id=pad_id,
                               reason="at_home")
            elif self._docked[drone_id] and not desired_docked:
                reason = ("assigned_task" if drone.task_id is not None
                          else "left_home")
                if self._charging[drone_id]:
                    self._charging[drone_id] = False
                    self._emit("charge_finished", drone_id=drone_id,
                               pad_id=pad_id, reason=reason,
                               battery_wh=self._battery_wh.get(
                                   drone_id, 0.0))
                occupants = self._pad_occupants[pad_id]
                if drone_id in occupants:
                    occupants.remove(drone_id)
                self._docked[drone_id] = False
                self._emit("departed", drone_id=drone_id, pad_id=pad_id,
                           reason=reason)
            if not desired_docked and drone.task_id is None \
                    and not self._reserved[drone_id]:
                # Idle and away from home: reserve a return slot.  Because
                # home assignments already fit within capacity this never
                # exceeds the pad's slot count.
                self._reserved[drone_id] = True
                self._pad_reservations[pad_id].append(drone_id)
                self._emit("pad_reserved", drone_id=drone_id, pad_id=pad_id,
                           reason="returning_home")
            elif drone.task_id is not None and self._reserved[drone_id]:
                self._reserved[drone_id] = False
                self._pad_reservations[pad_id].remove(drone_id)
                self._emit("pad_released", drone_id=drone_id, pad_id=pad_id,
                           reason="assigned_task")

    def _apply_facility_charging(self, moved):
        """Recharge only idle docked drones at their own enabled home pad."""
        if not self._facility_enabled or not self._resource_enabled:
            return
        for index, drone in enumerate(self.drones):
            drone_id = drone.drone_id
            if not self._is_operational(drone_id):
                # Never charge maintenance/faulted/grounded drones.  Their
                # charging flag was already cleared by the sync pass.
                continue
            if moved[index]:
                continue
            if self._docked.get(drone_id, False):
                pad_id = self.home_pads[drone_id]
                charge_reason = "docked"
            elif self._emergency_enabled and \
                    drone_id in self._emergency_landed:
                # Emergency landings at an alternate (or package-carrying
                # landing at home) occupy a slot and may recharge there.
                pad_id = self._emergency_landed[drone_id]
                charge_reason = "emergency_landed"
            else:
                continue
            if pad_id is None:
                continue
            pad = self._pad_by_id[pad_id]
            if not pad["available"] or not pad["charging"]:
                continue
            model = self._resource_model_for(drone_id)
            rate = float(getattr(model, "idle_recharge_wh_per_tick", 0.0))
            capacity = self._battery_capacity_for(drone_id)
            battery = self._battery_wh.get(drone_id, capacity)
            if not self._charging[drone_id]:
                if rate <= 0.0 or battery >= capacity:
                    continue
                self._charging[drone_id] = True
                self._emit("charge_started", drone_id=drone_id,
                           pad_id=pad_id, reason=charge_reason,
                           battery_wh=battery, battery_capacity_wh=capacity,
                           charge_rate_wh_per_tick=rate)
            battery = min(capacity, max(0.0, model.recharge(battery)))
            self._battery_wh[drone_id] = battery
            if battery >= capacity - 1e-9:
                self._battery_wh[drone_id] = capacity
                self._charging[drone_id] = False
                self._emit("charge_finished", drone_id=drone_id,
                           pad_id=pad_id, reason="battery_full",
                           battery_wh=capacity)

    def _facility_pad_snapshot(self):
        records = []
        for pad in self.facility_pads:
            pad_id = pad["id"]
            records.append({
                "id": pad_id,
                "position": list(pad["position"]),
                "capacity": pad["capacity"],
                "available": pad["available"],
                "charging": pad["charging"],
                "occupants": sorted(self._pad_occupants[pad_id]),
                "reservations": sorted(self._pad_reservations[pad_id]),
                "home_drones": sorted(
                    drone_id for drone_id, home in enumerate(self.home_pads)
                    if home == pad_id),
            })
        return records

    # -- emergency return / alternate landing (opt-in "basic") -------------
    def _emergency_battery(self, drone_id):
        return self._battery_wh.get(
            drone_id, self._battery_capacity_for(drone_id))

    def _return_pad_for(self, drone_id, origin, *, prefer_home=True):
        """Choose the estimated return pad from ``origin`` without a capacity
        or current-battery filter.

        The own home pad (when available and statically reachable) is tried
        first; otherwise available pads are ordered by Euclidean distance from
        ``origin`` with scene order breaking ties.  The return distance is the
        rounded-up Euclidean step estimate ``ceil(d / max_step_m) *
        max_step_m`` and the empty return energy is ``model.step_energy(m, 0)``.
        """
        if not self._facility_enabled:
            return None
        home_id = self.home_pads[drone_id]
        model = self._resource_model_for(drone_id)
        candidates = []
        for index, pad in enumerate(self.facility_pads):
            if not pad["available"]:
                continue
            is_home = pad["id"] == home_id
            distance = _distance(origin, pad["position"])
            key = ((0 if is_home else 1, distance, index) if prefer_home
                   else (distance, index))
            candidates.append((key, index, pad))
        candidates.sort(key=lambda item: item[0])
        for _key, _index, pad in candidates:
            if not self._reachable(origin, pad["position"]):
                continue
            metres = self._estimate_steps(
                origin, pad["position"]) * self.max_step_m
            return {
                "pad": pad,
                "pad_id": pad["id"],
                "distance_m": metres,
                "energy_wh": model.step_energy(metres, 0.0),
            }
        return None

    def _task_required_energy(self, drone, task):
        """Estimated energy needed to finish ``task`` and return to a pad.

        Returns ``(required_wh, return_info)``.  ``required_wh == mission +
        reserve_fraction * battery_capacity + empty return leg`` using the
        drone's own resource model.  Pre-pickup missions include the pickup leg
        from the current position and the delivery leg from the order origin;
        picked-up missions include only the remaining delivery leg from the
        current position.  ``required_wh`` is ``None`` when no usable return
        pad is statically reachable.
        """
        drone_id = drone.drone_id
        model = self._resource_model_for(drone_id)
        if drone.picked_up:
            pickup_m = 0.0
            delivery_m = self._estimate_steps(
                drone.position, task.destination) * self.max_step_m
        else:
            pickup_m = self._estimate_steps(
                drone.position, task.origin) * self.max_step_m
            delivery_m = self._estimate_steps(
                task.origin, task.destination) * self.max_step_m
        return_info = self._return_pad_for(
            drone_id, task.destination, prefer_home=True)
        if return_info is None:
            return None, None
        reserve = (getattr(model, "battery_reserve_fraction", 0.0)
                   * getattr(model, "battery_capacity_wh",
                             self._battery_capacity_for(drone_id)))
        required = (model.mission_energy(pickup_m, delivery_m, task.weight_kg)
                    + reserve + return_info["energy_wh"])
        return required, return_info

    def _selection_for_pad(self, drone, pad_id):
        """Build a diversion selection record for a specific pad."""
        pad = self._pad_by_id[pad_id]
        metres = self._estimate_steps(
            drone.position, pad["position"]) * self.max_step_m
        model = self._resource_model_for(drone.drone_id)
        return {
            "pad": pad,
            "pad_id": pad_id,
            "distance_m": metres,
            "energy_wh": model.step_energy(
                metres, self._carried_weight(drone)),
        }

    def _carried_weight(self, drone):
        """Payload currently carried (only picked-up tasks are loaded)."""
        if drone.task_id is not None and drone.picked_up:
            task = self._tasks.get(drone.task_id)
            if task is not None:
                return task.weight_kg
        return 0.0

    def _select_emergency_pad(self, drone, *, prefer_home):
        """Pick a usable pad for an actual diversion.

        Unlike :meth:`_return_pad_for` this runtime selection also requires a
        free slot (capacity minus occupants minus other reservations) and that
        the drone's current battery can pay the estimated empty leg to the pad.
        ``prefer_home`` tries the own home pad first; otherwise candidates are
        ordered by distance then scene order.
        """
        drone_id = drone.drone_id
        home_id = self.home_pads[drone_id]
        model = self._resource_model_for(drone_id)
        battery = self._emergency_battery(drone_id)
        candidates = []
        for index, pad in enumerate(self.facility_pads):
            if not pad["available"]:
                continue
            pad_id = pad["id"]
            used = (len(self._pad_occupants.get(pad_id, ()))
                    + len(self._pad_reservations.get(pad_id, ())))
            if (self._reserved.get(drone_id)
                    and drone_id in self._pad_reservations.get(pad_id, ())):
                used -= 1
            if used >= pad["capacity"]:
                continue
            distance = _distance(drone.position, pad["position"])
            key = ((0 if pad_id == home_id else 1, distance, index)
                   if prefer_home else (distance, index))
            candidates.append((key, pad))
        candidates.sort(key=lambda item: item[0])
        for _key, pad in candidates:
            if not self._reachable(drone.position, pad["position"]):
                continue
            selection = self._selection_for_pad(drone, pad["id"])
            if selection["energy_wh"] > battery + _EMERGENCY_ENERGY_TOLERANCE_WH:
                continue
            return selection
        return None

    def _home_return_feasible(self, drone, home_id):
        """Whether the drone can currently fly home to ``home_id`` normally."""
        pad = self._pad_by_id.get(home_id)
        if pad is None or not pad["available"]:
            return False
        drone_id = drone.drone_id
        used = (len(self._pad_occupants.get(home_id, ()))
                + len(self._pad_reservations.get(home_id, ())))
        if drone_id in self._pad_occupants.get(home_id, ()):
            # An emergency-landed occupant at its own home already holds the
            # slot; leaving/re-docking must not be blocked by its own presence.
            used -= 1
        if (self._reserved.get(drone_id)
                and drone_id in self._pad_reservations.get(home_id, ())):
            used -= 1
        if used >= pad["capacity"]:
            return False
        if not self._reachable(drone.position, pad["position"]):
            return False
        metres = self._estimate_steps(
            drone.position, pad["position"]) * self.max_step_m
        needed = self._resource_model_for(drone_id).step_energy(metres, 0.0)
        return (self._emergency_battery(drone_id)
                + _EMERGENCY_ENERGY_TOLERANCE_WH >= needed)

    def _release_reservation(self, drone_id, *, reason):
        """Release an emergency-managed pad reservation, emitting the event."""
        if not self._reserved.get(drone_id):
            return None
        released_pad = None
        for pad_id, reservations in self._pad_reservations.items():
            if drone_id in reservations:
                reservations.remove(drone_id)
                released_pad = pad_id
                break
        self._reserved[drone_id] = False
        if released_pad is not None:
            self._emit("pad_released", drone_id=drone_id, pad_id=released_pad,
                       reason=reason)
        return released_pad

    def _reserve_pad(self, drone_id, pad_id, *, reason):
        """Reserve ``pad_id`` for an emergency diversion (capacity checked)."""
        if self._reserved.get(drone_id):
            if drone_id in self._pad_reservations.get(pad_id, ()):
                return
            self._release_reservation(drone_id, reason="emergency_retarget")
        self._reserved[drone_id] = True
        self._pad_reservations[pad_id].append(drone_id)
        self._emit("pad_reserved", drone_id=drone_id, pad_id=pad_id,
                   reason=reason)

    def _start_emergency_target(self, drone, selection, *, action, task_id,
                                required_energy_wh, reason="low_battery"):
        """Commit a drone to fly to ``selection['pad_id']`` under emergency."""
        drone_id = drone.drone_id
        pad_id = selection["pad_id"]
        home_id = self.home_pads[drone_id]
        alternate = pad_id != home_id
        reserve_reason = ("emergency_return" if action == "return"
                          else "emergency_landing")
        self._reserve_pad(drone_id, pad_id, reason=reserve_reason)
        self._emergency_target[drone_id] = pad_id
        self._emergency_hold.pop(drone_id, None)
        battery = self._emergency_battery(drone_id)
        capacity = self._battery_capacity_for(drone_id)
        if action == "return":
            self._stats["emergency_returns"] += 1
            event = "emergency_return"
        else:
            self._stats["emergency_landings"] += 1
            event = "emergency_landing"
        self._emit(
            event, drone_id=drone_id, task_id=task_id, pad_id=pad_id,
            alternate_pad=alternate, reason=reason, battery_wh=battery,
            battery_capacity_wh=capacity,
            required_energy_wh=required_energy_wh,
            energy_to_pad_wh=selection["energy_wh"],
            distance_to_pad_m=selection["distance_m"])

    def _enter_emergency_hold(self, drone, *, task_id, reason,
                              required_energy_wh):
        """Hold the drone safely in place when no usable pad is reachable."""
        drone_id = drone.drone_id
        if drone_id in self._emergency_hold:
            return
        self._release_reservation(drone_id, reason="emergency_hold")
        self._emergency_hold[drone_id] = reason
        self._stats["low_battery_holds"] += 1
        self._emit(
            "emergency_hold", drone_id=drone_id, task_id=task_id,
            pad_id=None, reason=reason,
            battery_wh=self._emergency_battery(drone_id),
            battery_capacity_wh=self._battery_capacity_for(drone_id),
            required_energy_wh=required_energy_wh,
            picked_up=bool(drone.picked_up))

    def _complete_emergency_arrival(self, drone, pad_id):
        """Finalize an emergency diversion when the drone reaches its pad."""
        drone_id = drone.drone_id
        self._emergency_target.pop(drone_id, None)
        home_id = self.home_pads[drone_id]
        alternate = pad_id != home_id
        self._release_reservation(drone_id, reason="emergency_landed")
        if not (pad_id == home_id and drone.task_id is None):
            # Alternate landings and package-carrying landings occupy a slot and
            # are managed by the emergency state machine until they leave.
            occupants = self._pad_occupants[pad_id]
            if drone_id not in occupants:
                occupants.append(drone_id)
            self._emergency_landed[drone_id] = pad_id
        if alternate:
            self._stats["emergency_alternate_landings"] += 1
        self._emit(
            "emergency_pad_arrived", drone_id=drone_id,
            task_id=drone.task_id, pad_id=pad_id, alternate_pad=alternate,
            reason="low_battery", battery_wh=self._emergency_battery(drone_id),
            battery_capacity_wh=self._battery_capacity_for(drone_id),
            picked_up=bool(drone.picked_up))

    def _leave_emergency_pad(self, drone_id, *, reason):
        """Release an emergency-landed drone's slot and stop its charging."""
        pad_id = self._emergency_landed.pop(drone_id, None)
        if pad_id is None:
            return None
        if self._charging.get(drone_id):
            self._charging[drone_id] = False
            self._emit(
                "charge_finished", drone_id=drone_id, pad_id=pad_id,
                reason=reason, battery_wh=self._emergency_battery(drone_id),
                battery_capacity_wh=self._battery_capacity_for(drone_id))
        occupants = self._pad_occupants.get(pad_id, ())
        if drone_id in occupants:
            occupants.remove(drone_id)
            self._emit("departed", drone_id=drone_id, pad_id=pad_id,
                       reason=reason)
        return pad_id

    def _pause_unavailable_emergency(self, drone):
        """Keep unavailable drones safe: stop charging, drop in-transit target."""
        drone_id = drone.drone_id
        if drone_id in self._emergency_landed:
            # Like a docked unavailable drone it keeps its occupant slot but
            # ends any charging session until it is operational again.
            if self._charging.get(drone_id):
                self._charging[drone_id] = False
                self._emit(
                    "charge_finished", drone_id=drone_id,
                    pad_id=self._emergency_landed[drone_id],
                    reason=self._operational_status[drone_id],
                    battery_wh=self._emergency_battery(drone_id),
                    battery_capacity_wh=self._battery_capacity_for(drone_id))
        if drone_id in self._emergency_target:
            # An in-transit emergency return is cancelled and its reservation
            # released, mirroring normal returning-home behaviour.  Once the
            # drone is restored it is re-evaluated by the monitor.
            self._release_reservation(drone_id, reason="unavailable")
            self._emergency_target.pop(drone_id, None)

    def _abort_pre_pickup(self, drone, task, *, required_energy_wh):
        """Safely requeue a pre-pickup order and divert the drone to a pad."""
        drone_id = drone.drone_id
        old_drone = drone_id
        battery = self._emergency_battery(drone_id)
        self._finish_pickup_leg(task, drone)
        self._old_owner[task.task_id] = old_drone
        task.reassignment_count += 1
        drone.task_id, drone.picked_up = None, False
        drone.path, drone.waiting_steps = [], 0
        task.assigned_time = None
        task.drone_id = None
        task.commitment_expiry_tick = None
        self._cooldown[task.task_id] = self.tick + self.cooldown_ticks
        self._stats["emergency_requeues"] += 1
        self._emit(
            "order_requeued", task_id=task.task_id, old_drone_id=old_drone,
            new_drone_id=None, reason="emergency_low_battery",
            battery_wh=battery,
            battery_capacity_wh=self._battery_capacity_for(drone_id),
            required_energy_wh=required_energy_wh)
        selection = self._select_emergency_pad(drone, prefer_home=True)
        if selection is None:
            self._enter_emergency_hold(
                drone, task_id=task.task_id, reason="no_usable_pad",
                required_energy_wh=required_energy_wh)
        else:
            self._start_emergency_target(
                drone, selection, action="return", task_id=task.task_id,
                required_energy_wh=required_energy_wh)

    def _divert_picked_up(self, drone, task, *, required_energy_wh):
        """Emergency-land a picked-up delivery without changing ownership."""
        selection = self._select_emergency_pad(drone, prefer_home=False)
        if selection is None:
            self._enter_emergency_hold(
                drone, task_id=task.task_id, reason="no_usable_pad",
                required_energy_wh=required_energy_wh)
        else:
            self._start_emergency_target(
                drone, selection, action="landing", task_id=task.task_id,
                required_energy_wh=required_energy_wh)

    def _picked_up_can_continue(self, drone):
        task = self._tasks.get(drone.task_id)
        if task is None or not drone.picked_up:
            return False
        required, _info = self._task_required_energy(drone, task)
        return (required is not None
                and self._emergency_battery(drone.drone_id)
                + _EMERGENCY_ENERGY_TOLERANCE_WH >= required)

    def _monitor_emergency(self):
        """Deterministic low-battery monitor run before every planning call."""
        if not self._emergency_enabled:
            return
        for drone in self.drones:
            drone_id = drone.drone_id
            if not self._is_operational(drone_id):
                self._pause_unavailable_emergency(drone)
                continue

            # Already diverted: complete arrival, or re-target if the battery
            # can no longer pay the estimated remaining leg to the pad.
            if drone_id in self._emergency_target:
                pad_id = self._emergency_target[drone_id]
                pad = self._pad_by_id[pad_id]
                if drone.position == pad["position"]:
                    self._complete_emergency_arrival(drone, pad_id)
                    continue
                remaining = self._selection_for_pad(drone, pad_id)
                if pad["available"] and self._reachable(
                        drone.position, pad["position"]) and (
                        remaining["energy_wh"]
                        <= self._emergency_battery(drone_id)
                        + _EMERGENCY_ENERGY_TOLERANCE_WH):
                    continue
                self._release_reservation(drone_id, reason="emergency_retarget")
                self._emergency_target.pop(drone_id, None)
                # Fall through to re-decide from the current position.

            # Parked in emergency mode at a pad.
            if drone_id in self._emergency_landed:
                if drone.task_id is not None:
                    if drone.picked_up and self._picked_up_can_continue(drone):
                        self._leave_emergency_pad(
                            drone_id, reason="resume_delivery")
                    else:
                        continue
                else:
                    home_id = self.home_pads[drone_id]
                    if home_id is not None and self._home_return_feasible(
                            drone, home_id):
                        self._leave_emergency_pad(
                            drone_id, reason="return_home")
                        selection = self._selection_for_pad(drone, home_id)
                        self._start_emergency_target(
                            drone, selection, action="return", task_id=None,
                            required_energy_wh=selection["energy_wh"])
                    else:
                        continue

            battery = self._emergency_battery(drone_id)

            # Active task: pre-pickup abort or picked-up emergency landing.
            if drone.task_id is not None:
                task = self._tasks.get(drone.task_id)
                if task is None:
                    continue
                required, _info = self._task_required_energy(drone, task)
                if required is not None and (
                        battery + _EMERGENCY_ENERGY_TOLERANCE_WH >= required):
                    continue
                if drone.picked_up:
                    self._divert_picked_up(
                        drone, task, required_energy_wh=required)
                else:
                    self._abort_pre_pickup(
                        drone, task, required_energy_wh=required)
                continue

            # Idle (no task): holds are terminal for this phase.
            if drone_id in self._emergency_hold:
                continue
            if self._docked.get(drone_id):
                continue
            home_id = self.home_pads[drone_id]
            if home_id is None:
                # No assigned home: keep the historical facility "idle" hold.
                continue
            if self._home_return_feasible(drone, home_id):
                continue
            home = self._pad_by_id[home_id]
            home_energy = self._resource_model_for(
                drone_id).step_energy(
                    self._estimate_steps(
                        drone.position, home["position"]) * self.max_step_m,
                    0.0)
            selection = self._select_emergency_pad(drone, prefer_home=False)
            if selection is None:
                self._enter_emergency_hold(
                    drone, task_id=None, reason="no_usable_pad",
                    required_energy_wh=home_energy)
            elif selection["pad_id"] == home_id:
                # Defensive: home is feasible after all, use normal returning.
                continue
            else:
                self._start_emergency_target(
                    drone, selection, action="return", task_id=None,
                    required_energy_wh=home_energy)

    # -- per-drone resource helpers ----------------------------------------
    def _resource_model_for(self, drone_id):
        if self._drone_resource_models is not None:
            return self._drone_resource_models[drone_id]
        return self._resource_model

    def _battery_capacity_for(self, drone_id):
        if self._drone_battery_capacity_wh is not None:
            return self._drone_battery_capacity_wh[drone_id]
        return self.resource_battery_capacity_wh

    def _payload_capacity_for(self, drone_id):
        if self._drone_payload_capacity_kg is not None:
            return self._drone_payload_capacity_kg[drone_id]
        return self.resource_payload_capacity_kg

    # -- public read-only views -------------------------------------------
    @property
    def effective_tick(self):
        return self.tick

    @property
    def event_log(self):
        """Deterministic projection of the event log.

        Wall-clock ``decision_ms`` fields are omitted so two independently
        constructed equivalent runs compare equal.  Full events including
        timing remain available through ``events_since()``,
        ``session_log["engine_events"]``, the HTTP event stream and the
        decision ledger.
        """
        return [self._deterministic_event(row) for row in self._events]

    @staticmethod
    def _deterministic_event(row):
        return {key: deepcopy(value) for key, value in row.items()
                if key != "decision_ms"}

    def events_since(self, after, limit=512):
        if (type(after) is not int or after < 0 or type(limit) is not int
                or not 0 <= limit <= 512):
            raise ValueError("invalid event cursor or limit")
        return deepcopy(self._events[after:after + limit])

    @property
    def config_fingerprint(self):
        """Deterministic SHA-256 fingerprint of scene/config/options.

        The fingerprint covers the canonical JSON of the fingerprint schema
        version, engine/session version, scene, ``SimulationConfig`` fields,
        deterministic start positions, the planner/fleet-planner selection and
        sampling parameters, solver, admission policy, and resource/pricing
        selections and parameters.  It excludes wall-clock timings, event
        logs, random IDs and run state, so two identically configured engines
        have the same fingerprint before and after stepping.
        """
        return self._config_fingerprint

    def _option_values(self):
        """Return the constructor options recorded in logs/fingerprints."""
        options = dict(
            max_altitude_m=self.max_altitude_m, radius_m=self.radius_m,
            tick_seconds=self.tick_seconds,
            max_speed_m_s=self.max_speed_m_s,
            commitment_ticks=self.commitment_ticks,
            cooldown_ticks=self.cooldown_ticks,
            pending_limit=self.pending_limit,
            max_expansions=self.max_expansions,
            planner_sample_count=self.planner_sample_count,
            planner_seed=self.planner_seed,
            planning_horizon=self.planning_horizon,
            trajectory=self.trajectory_name,
            dynamics=self.dynamics_name,
            dynamics_max_speed_m_s=self.dynamics_max_speed_m_s,
            dynamics_max_acceleration_m_s2=(
                self.dynamics_max_acceleration_m_s2),
            resource_model=self.resource_model_name,
            resource_payload_capacity_kg=self.resource_payload_capacity_kg,
            resource_battery_capacity_wh=self.resource_battery_capacity_wh,
            resource_energy_per_meter_wh=self.resource_energy_per_meter_wh,
            resource_payload_energy_factor=self.resource_payload_energy_factor,
            resource_battery_reserve_fraction=(
                self.resource_battery_reserve_fraction),
            resource_idle_recharge_wh_per_tick=(
                self.resource_idle_recharge_wh_per_tick),
            facility_model=self.facility_model_name,
            pad_capacity=self.pad_capacity,
            emergency_model=self.emergency_model_name,
            pricing_model=self.pricing_model_name,
            pricing_base_fare=self.pricing_base_fare,
            pricing_per_meter=self.pricing_per_meter,
            pricing_weight_fee_per_kg=self.pricing_weight_fee_per_kg,
            pricing_priority_surcharge=self.pricing_priority_surcharge)
        options["settlement_model"] = self.settlement_model_name
        for rate_name in SETTLEMENT_RATE_NAMES:
            options["settlement_" + rate_name] = self.settlement_rates[
                rate_name]
        if self.drone_profiles is not None:
            options["drone_profiles"] = deepcopy(self.drone_profiles)
        return options

    def _compute_config_fingerprint(self):
        fingerprint_options = self._option_values()
        if not self._emergency_enabled:
            # The emergency option was added after the existing fingerprints
            # were defined.  With the default "none" it has no effect, so omit
            # it from the hashed options to keep every historical fingerprint
            # (and the "none" behaviour) byte-for-byte unchanged.
            fingerprint_options.pop("emergency_model", None)
        payload = {
            "fingerprint_schema_version": FINGERPRINT_SCHEMA_VERSION,
            "engine_version": ENGINE_VERSION,
            "schema_version": SCHEMA_VERSION,
            "mode": MODE,
            "scene": self.scene.to_dict(),
            "config": asdict(self.config),
            "starts": [list(point) for point in self.starts],
            "options": fingerprint_options,
            "planner": {
                "name": "continuous_prm_sequential",
                "fleet_planner": "continuous_sequential",
                "coordinate_space": "world_m",
                "sample_count": self.planner_sample_count,
                "seed": self.planner_seed,
                "max_expansions": self.max_expansions,
            },
            "solver": self.config.solver,
            "admission_policy": self.admission_policy_name,
            "resource": {
                "model": self.resource_model_name,
                "payload_capacity_kg": self.resource_payload_capacity_kg,
                "battery_capacity_wh": self.resource_battery_capacity_wh,
                "energy_per_meter_wh": self.resource_energy_per_meter_wh,
                "payload_energy_factor": self.resource_payload_energy_factor,
                "battery_reserve_fraction": (
                    self.resource_battery_reserve_fraction),
                "idle_recharge_wh_per_tick": (
                    self.resource_idle_recharge_wh_per_tick),
            },
            "pricing": {
                "model": self.pricing_model_name,
                "base_fare": self.pricing_base_fare,
                "per_meter": self.pricing_per_meter,
                "weight_fee_per_kg": self.pricing_weight_fee_per_kg,
                "priority_surcharge": self.pricing_priority_surcharge,
            },
            "settlement": {
                "model": self.settlement_model_name,
                **self.settlement_rates,
            },
            "facility": {
                "model": self.facility_model_name,
                "pad_capacity": self.pad_capacity,
                **({"pads": facility_pad_records(self.facility_pads),
                    "home_pads": list(self.home_pads)}
                   if self._facility_enabled else {}),
            },
        }
        if self.drone_profiles is not None:
            # Only present for heterogeneous fleets: identical fleets keep
            # exactly the previous canonical payload (and fingerprint).
            payload["resource"]["drone_profiles"] = deepcopy(
                self.drone_profiles)
        if self._emergency_enabled:
            # Only present when the opt-in policy is on: default "none" runs
            # keep exactly the previous canonical payload and fingerprint.
            payload["emergency"] = {"model": self.emergency_model_name}
        digest = hashlib.sha256(
            _canonical_json(payload).encode("utf-8")).hexdigest()
        return "sha256:" + digest

    def _decision_duration(self, kind, measured):
        """Return recorded replay timing when available, else ``measured``."""
        values = self._recorded_decision_ms.get(kind, ())
        index = self._recorded_decision_index.get(kind, 0)
        if index < len(values):
            self._recorded_decision_index[kind] = index + 1
            return values[index]
        number = float(measured)
        return number if isfinite(number) else 0.0

    def order_ledger(self):
        """Derive the order ledger/funnel from current events (read-only)."""
        return build_order_ledger(
            self._events, tasks=self._tasks, ticks=self.tick)

    def decision_ledger(self):
        """Derive dispatch/planning decision records from current events."""
        return build_decision_ledger(self._events)

    def safety_ledger(self):
        """Derive safety-event counts/rates from current events and stats."""
        completed_orders = sum(
            task.status == "completed" for task in self._tasks.values())
        return build_safety_ledger(
            self._events, ticks=self.tick,
            completed_orders=completed_orders, stats=self._stats)

    def lifecycle_ledger(self):
        """Derive operational-status transition/audit history from events."""
        return build_lifecycle_ledger(self._events)

    def settlement_ledger(self):
        """Derive the read-only per-order settlement ledger from task state.

        With ``settlement_model="none"`` the ledger is a valid disabled view
        (``enabled=False``, no records, zero summary).  With ``"basic"`` each
        terminal task has one deterministic record derived from its reward,
        penalties and pickup/delivery distances and the configured rates.
        Active tasks are omitted until terminal.  Calling this method never
        mutates engine state.
        """
        return build_settlement_ledger(self._tasks, self._settlement_model)

    def ledger(self):
        """Return all ledgers plus mode/tick/fingerprint metadata."""
        return {
            "schema_version": LEDGER_SCHEMA_VERSION,
            "mode": MODE,
            "engine": ENGINE_VERSION,
            "tick": self.tick,
            "config_fingerprint": self.config_fingerprint,
            "order_ledger": self.order_ledger(),
            "decision_ledger": self.decision_ledger(),
            "safety_ledger": self.safety_ledger(),
            "lifecycle_ledger": self.lifecycle_ledger(),
            "settlement_ledger": self.settlement_ledger(),
        }

    # -- events and command queue -----------------------------------------
    def _emit(self, kind, **payload):
        self._events.append(dict(version=1, seq=len(self._events) + 1,
                                 tick=self.tick, type=kind, **payload))

    def _queue(self, kind, **payload):
        if len(self._pending) >= self.pending_limit:
            raise OverflowError("pending command capacity exceeded")
        row = dict(type=kind, effective_tick=self.tick,
                   input_seq=len(self._inputs) + 1, **payload)
        self._pending.append(row)
        self._inputs.append(deepcopy(row))
        return self.tick

    # -- dynamic world-coordinate AABB obstacles ---------------------------
    def _normalize_obstacle_additions(self, value, label="add"):
        if value is None or isinstance(value, (str, bytes, Mapping)):
            raise ValueError(
                f"{label} must be an iterable of obstacle mappings")
        try:
            raw = list(value)
        except TypeError:
            raise ValueError(
                f"{label} must be an iterable of obstacle mappings") from None
        result = []
        seen = set()
        for index, entry in enumerate(raw):
            item_label = f"obstacle {index}"
            if not isinstance(entry, Mapping):
                raise ValueError(
                    f"{item_label} must be a mapping with id, min and max")
            if "id" not in entry:
                raise ValueError(f"{item_label} must provide an id")
            obstacle_id = _obstacle_id(entry["id"], f"{item_label} id")
            if obstacle_id in seen:
                raise ValueError(f"duplicate obstacle id: {obstacle_id!r}")
            low, high = parse_world_aabb(
                entry, label=f"obstacle {obstacle_id!r}")
            self._validate_obstacle_bounds(low, high, obstacle_id)
            seen.add(obstacle_id)
            result.append({"id": obstacle_id, "min": low, "max": high})
        return result

    def _normalize_obstacle_removals(self, value, label="remove"):
        if value is None or isinstance(value, (str, bytes, Mapping)):
            raise ValueError(
                f"{label} must be an iterable of obstacle ids")
        try:
            raw = list(value)
        except TypeError:
            raise ValueError(
                f"{label} must be an iterable of obstacle ids") from None
        result = []
        for index, entry in enumerate(raw):
            if isinstance(entry, Mapping):
                if "id" not in entry:
                    raise ValueError(
                        f"{label} obstacle {index} must provide an id")
                obstacle_id = _obstacle_id(
                    entry["id"], f"{label} obstacle {index} id")
            else:
                obstacle_id = _obstacle_id(
                    entry, f"{label} obstacle {index} id")
            if obstacle_id not in result:
                result.append(obstacle_id)
        return result

    def _validate_obstacle_bounds(self, low, high, obstacle_id):
        if (low[0] < 0.0 or low[1] < 0.0 or low[2] < 0.0
                or high[0] > self._map.width or high[1] > self._map.height
                or high[2] > self._map.max_altitude_m):
            raise ValueError(
                f"obstacle {obstacle_id!r} must be inside scene bounds "
                f"[0,{self._map.width}] x [0,{self._map.height}] x "
                f"[0,{self._map.max_altitude_m}]")

    def _overlapping_drones(self, obstacles):
        """Drone ids whose point touches an obstacle's clearance-expanded box."""
        return [drone.drone_id for drone in self.drones
                if any(world_aabb_contains_point(
                    obstacle["min"], obstacle["max"], drone.position,
                    self.radius_m) for obstacle in obstacles)]

    @staticmethod
    def _obstacle_snapshot_record(obstacle):
        return {"id": obstacle["id"], "min": list(obstacle["min"]),
                "max": list(obstacle["max"])}

    def _active_obstacle_records(self):
        return [self._obstacle_snapshot_record(self._obstacles[obstacle_id])
                for obstacle_id in sorted(self._obstacles)]

    def _scheduled_obstacle_records(self):
        rows = []
        for tick in sorted(self._obstacle_schedule):
            for event in self._obstacle_schedule[tick]:
                rows.append(dict(
                    effective_tick=event["effective_tick"],
                    add=[self._obstacle_snapshot_record(obstacle)
                         for obstacle in event.get("add", [])],
                    remove=list(event.get("remove", []))))
        return rows

    def update_obstacles(self, add=(), remove=()):
        """Queue adding/removing world-coordinate AABB obstacles.

        ``add`` entries are ``{"id": str, "min": [x, y, z], "max": [x, y,
        z]}``; ``remove`` entries are id strings or mappings with an ``id``.
        Geometry, bounds, ids and batch uniqueness are validated now and any
        error raises ``ValueError`` without queueing anything.  Removals are
        applied before additions, so listing the same id in both replaces its
        box atomically.  An addition whose box (expanded by ``radius_m``) already
        contains/touches a current drone is also rejected now with
        ``ValueError``.  Otherwise the command is recorded in ``_inputs``
        (``type="obstacles"``) and applied atomically at the start of the next
        ``step()``; the return value is the current tick.  At application time
        the drone overlap is re-checked and duplicate active ids are rejected
        with an ``obstacles_rejected`` event instead of overwriting state.
        Removing an unknown id is a no-op.
        """
        additions = self._normalize_obstacle_additions(add, "add")
        removals = self._normalize_obstacle_removals(remove, "remove")
        if additions and self._overlapping_drones(additions):
            raise ValueError("obstacle overlaps current drone")
        return self._queue("obstacles", add=additions, remove=removals)

    def schedule_obstacles(self, events):
        """Queue future world-AABB obstacle add/remove events.

        ``events`` is a non-empty iterable of mappings with integer
        ``effective_tick`` strictly after the current tick, optional ``add``
        (world-AABB mappings as in :meth:`update_obstacles`) and optional
        ``remove`` (id strings or ``{"id": ...}`` mappings).  The whole call is
        validated atomically and raises ``ValueError`` without queueing
        anything on malformed input; it is queued as one
        ``type="obstacle_schedule"`` input for the next ``step()``.  Drone
        overlap is intentionally *not* checked now: it is checked when an
        event becomes due, and a due event that would touch a drone is skipped
        as a whole with ``obstacles_rejected``.  There is no look-ahead
        planning for scheduled obstacles until they activate.
        """
        if isinstance(events, (str, bytes, Mapping)):
            raise ValueError(
                "events must be an iterable of obstacle event mappings")
        try:
            raw = list(events)
        except TypeError:
            raise ValueError(
                "events must be an iterable of obstacle event mappings") from None
        normalized = []
        for index, event in enumerate(raw):
            if not isinstance(event, Mapping):
                raise ValueError("obstacle events must be mappings")
            tick = event.get("effective_tick")
            if type(tick) is not int or tick <= self.tick:
                raise ValueError(
                    "effective_tick must be an integer after the current tick")
            additions = self._normalize_obstacle_additions(
                event.get("add", []), f"event {index} add")
            removals = self._normalize_obstacle_removals(
                event.get("remove", []), f"event {index} remove")
            normalized.append(dict(effective_tick=tick, add=additions,
                                   remove=removals))
        if not normalized:
            raise ValueError("events must not be empty")
        return self._queue("obstacle_schedule", events=normalized)

    def _refresh_planner_obstacles(self):
        changed = self.planner.set_dynamic_obstacles(
            [self._obstacles[obstacle_id]
             for obstacle_id in sorted(self._obstacles)])
        if changed:
            self._reachability_cache.clear()
        return changed

    def _reject_obstacles(self, obstacle_ids, *, reason, effective_tick,
                          source, drone_ids=()):
        self._stats["obstacle_rejections"] += 1
        self._emit("obstacles_rejected", obstacle_ids=list(obstacle_ids),
                   reason=reason, effective_tick=effective_tick,
                   source=source, drone_ids=list(drone_ids))

    def _apply_obstacle_event(self, event, *, source, effective_tick):
        """Apply one add/remove transaction atomically or reject it whole."""
        additions = [dict(obstacle) for obstacle in event.get("add", [])]
        remove_ids = list(event.get("remove", []))
        add_ids = [obstacle["id"] for obstacle in additions]
        remaining_ids = set(self._obstacles) - set(remove_ids)
        duplicates = sorted(set(add_ids) & remaining_ids)
        if duplicates:
            self._reject_obstacles(
                duplicates, reason="duplicate_id",
                effective_tick=effective_tick, source=source)
            return False
        if additions:
            overlapping = self._overlapping_drones(additions)
            if overlapping:
                self._reject_obstacles(
                    add_ids, reason="occupied_by_drone",
                    effective_tick=effective_tick, source=source,
                    drone_ids=overlapping)
                return False
        removed = [obstacle_id for obstacle_id in remove_ids
                   if obstacle_id in self._obstacles]
        for obstacle_id in removed:
            del self._obstacles[obstacle_id]
        for obstacle in additions:
            self._obstacles[obstacle["id"]] = obstacle
        if not additions and not removed:
            return False
        self._refresh_planner_obstacles()
        self._stats["obstacles_added"] += len(additions)
        self._stats["obstacles_removed"] += len(removed)
        self._stats["obstacle_events"] += 1
        for drone in self.drones:
            if drone.path:
                self._emit("route_invalidated", drone_id=drone.drone_id,
                           task_id=drone.task_id,
                           reason="obstacles_updated")
        self._emit(
            "obstacles_updated",
            add=[self._obstacle_snapshot_record(obstacle)
                 for obstacle in additions],
            remove=remove_ids, add_ids=add_ids, remove_ids=remove_ids,
            effective_tick=effective_tick, source=source)
        return True

    def _apply_due_obstacles(self):
        for event in self._obstacle_schedule.pop(self.tick, ()):
            self._apply_obstacle_event(
                event, source="scheduled",
                effective_tick=event.get("effective_tick", self.tick))

    # -- order lifecycle ---------------------------------------------------
    def add_order(self, origin, destination, *, task_id=None, priority=0,
                  reward=0.0, deadline_ticks=None, late_penalty=0.0,
                  weight_kg=0.0):
        origin = _point(origin, "origin")
        destination = _point(destination, "destination")
        if type(priority) is not int:
            raise ValueError("priority must be an integer")
        reward = validate_reward(reward)
        deadline_ticks, late_penalty = validate_economics(
            deadline_ticks, late_penalty)
        weight_kg = validate_weight(weight_kg)
        task_id = self._next_id if task_id is None else task_id
        if type(task_id) is not int or task_id < 0 or task_id in self._ids:
            raise ValueError("task_id must be a unique nonnegative integer")
        if not self._map.is_point_free(origin) or not self._map.is_point_free(
                destination):
            raise ValueError("endpoints must be free and in bounds")
        if len(self._pending) >= self.pending_limit:
            raise OverflowError("pending command capacity exceeded")
        if type(self._pricing_model) is ManualPricingModel:
            reward = self._pricing_model.quote(
                0.0, weight_kg, priority, supplied_reward=reward)
        else:
            # The continuous delivery leg is the static straight-line Euclidean
            # distance origin -> destination (unlike the legacy voxel engine's
            # static shortest-path distance in metres).
            reward = self._pricing_model.quote(
                _distance(origin, destination), weight_kg, priority,
                supplied_reward=reward)
        # Static route reachability is checked at dispatch time (with a cached
        # planner query) rather than here, so order creation stays cheap; an
        # unreachable order stays waiting and is handled by expiry/queue rules.
        self._queue("order", task_id=task_id, origin=origin,
                    destination=destination, priority=priority, reward=reward,
                    deadline_ticks=deadline_ticks, late_penalty=late_penalty,
                    weight_kg=weight_kg)
        self._ids.add(task_id)
        self._next_id = max(self._next_id, task_id + 1)
        return task_id

    def quote_order(self, origin, destination, *, weight_kg=0.0, priority=0):
        """Return a deterministic delivery quote without creating an order.

        Endpoints, weight and priority are validated with the same rules as
        ``add_order``.  With automatic pricing the quote uses the continuous
        delivery-leg straight-line distance in metres (static Euclidean
        origin -> destination) and matches the reward ``add_order`` would
        assign.  With manual pricing there is no automatic quote, so
        ``reward`` is ``None`` and ``manual`` is ``True``.  The quote is
        read-only: it never mutates tick, inputs or events.
        """
        origin = _point(origin, "origin")
        destination = _point(destination, "destination")
        if type(priority) is not int:
            raise ValueError("priority must be an integer")
        weight_kg = validate_weight(weight_kg)
        if not self._map.is_point_free(origin) or not self._map.is_point_free(
                destination):
            raise ValueError("endpoints must be free and in bounds")
        delivery_distance_m = _distance(origin, destination)
        manual = type(self._pricing_model) is ManualPricingModel
        reward = None if manual else self._pricing_model.quote(
            delivery_distance_m, weight_kg, priority, supplied_reward=0.0)
        return dict(pricing_model=self.pricing_model_name, reward=reward,
                    delivery_distance_m=delivery_distance_m,
                    weight_kg=weight_kg, priority=priority, manual=manual)

    def cancel_order(self, task_id, *, reason="user"):
        task = self._tasks.get(task_id)
        pending = any(row["type"] == "order" and row["task_id"] == task_id
                      for row in self._pending)
        if (task is None and not pending) or (
                task is not None and task.status not in ("waiting", "to_pickup")):
            raise ValueError("only pending or pre-pickup orders can be cancelled")
        return self._queue("cancel", task_id=task_id, reason=str(reason))

    def set_drone_status(self, drone_id, status, *, duration_ticks=None,
                         reason=""):
        """Queue an operational-status change for an idle drone.

        ``status`` is one of ``available``, ``maintenance``, ``faulted`` or
        ``grounded`` (``idle`` and ``repaired`` are accepted aliases for
        ``available``).  ``duration_ticks`` is only valid for a positive
        integer maintenance duration; all other statuses persist until they
        are explicitly changed.  Commands for a drone with an active task are
        rejected and leave the task ownership untouched.  The command is
        validated now, recorded in ``_inputs`` in submission order, and
        applied during the next ``step()``; its return value is the current
        tick (the tick the command was accepted).  A same-status command is
        applied as a deterministic no-op with a ``drone_status_ignored``
        event and does not extend or replace an existing duration.
        """
        drone_id = self._validate_drone_id(drone_id)
        normalized = normalize_drone_status(status)
        if (not isinstance(reason, str) or len(reason) > 256):
            raise ValueError("reason must be a string of at most 256 characters")
        if duration_ticks is not None:
            if type(duration_ticks) is not int or duration_ticks < 1:
                raise ValueError(
                    "duration_ticks must be a positive integer or None")
            if normalized != "maintenance":
                raise ValueError(
                    "duration_ticks is only supported for maintenance")
        if self.drones[drone_id].task_id is not None:
            raise ValueError(
                "cannot change drone status while the drone has an active task")
        accepted_tick = self._queue(
            "drone_status", drone_id=drone_id, status=normalized,
            duration_ticks=duration_ticks, reason=reason)
        # Snapshots keep their historical shape when lifecycle is unused.
        self._lifecycle_used = True
        return accepted_tick

    def lifecycle_state(self, drone_id):
        """Return the current operational lifecycle details of one drone."""
        drone_id = self._validate_drone_id(drone_id)
        drone = self.drones[drone_id]
        return deepcopy(dict(
            drone_id=drone_id,
            available=self._is_operational(drone_id),
            operational_status=self._operational_status[drone_id],
            operational_since_tick=self._status_since[drone_id],
            operational_until_tick=self._status_until[drone_id],
            operational_reason=self._status_reason[drone_id],
            task_id=drone.task_id,
            status=("idle" if drone.task_id is None else
                    "delivering" if drone.picked_up else "to_pickup"),
            lifecycle=self._lifecycle_for(drone)))

    # -- continuous reachability and step estimates -----------------------
    def _estimate_steps(self, a, b) -> int:
        """Deterministic Euclidean lower-bound estimate in whole ticks."""
        return int(ceil(_distance(a, b) / self.max_step_m))

    def _reachable(self, start, goal) -> bool:
        key = (start, goal)
        cached = self._reachability_cache.get(key)
        if cached is not None:
            return cached
        try:
            reachable = self.planner.plan(start, goal) is not None
        except ValueError:
            reachable = False
        if len(self._reachability_cache) >= _REACHABILITY_CACHE_LIMIT:
            self._reachability_cache.clear()
        self._reachability_cache[key] = reachable
        return reachable

    # -- command application and dispatch ---------------------------------
    def _apply(self):
        # Prescheduled obstacles become due at the start of the step whose
        # starting tick equals their effective_tick (legacy voxel boundary
        # convention); they are applied before any queued command/order.
        self._apply_due_obstacles()
        pending, self._pending = self._pending, []
        for row in pending:
            kind = row["type"]
            if kind == "obstacles":
                self._apply_obstacle_event(
                    dict(add=row.get("add", []), remove=row.get("remove", [])),
                    source="immediate", effective_tick=self.tick)
                continue
            if kind == "obstacle_schedule":
                for event in row["events"]:
                    if type(event["effective_tick"]) is not int or \
                            event["effective_tick"] <= self.tick:
                        raise ValueError(
                            "scheduled effective_tick must be after the "
                            "current tick")
                for event in row["events"]:
                    self._obstacle_schedule.setdefault(
                        event["effective_tick"], []).append(deepcopy(event))
                self._emit(
                    "obstacles_scheduled", events=deepcopy(row["events"]),
                    effective_ticks=[event["effective_tick"]
                                     for event in row["events"]])
                continue
            task_id = row.get("task_id")
            if kind == "order":
                waiting = sum(task.status == "waiting"
                              for task in self._tasks.values())
                admit, self._paused = self._admission_policy.decide(
                    waiting, self.limit, self.resume_at, self._paused)
                task = Task(
                    task_id, self.tick, tuple(row["origin"]),
                    tuple(row["destination"]), reward=row.get("reward", 0.0),
                    deadline_ticks=row.get("deadline_ticks"),
                    late_penalty=row.get("late_penalty", 0.0),
                    weight_kg=row.get("weight_kg", 0.0))
                self._tasks[task_id] = task
                self._priority[task_id] = row["priority"]
                self._emit("order_created", task_id=task_id, origin=task.origin,
                           destination=task.destination,
                           priority=row["priority"], weight_kg=task.weight_kg)
                if not admit:
                    task.rejected_time = self.tick
                    self._emit("order_rejected", task_id=task_id,
                               reason="queue_capacity")
                else:
                    self._stats["admissions"] += 1
                    self._stats["queue_peak"] = max(
                        self._stats["queue_peak"], waiting + 1)
                    self._emit("order_admitted", task_id=task_id)
            elif kind == "cancel":
                task = self._tasks.get(task_id)
                if task is None or task.status not in ("waiting", "to_pickup"):
                    self._emit("cancel_ignored", task_id=task_id,
                               reason="terminal_or_unknown")
                    continue
                task.cancelled_time = self.tick
                self._pickup_leg_start.pop(task_id, None)
                for drone in self.drones:
                    if drone.task_id == task_id:
                        drone.task_id, drone.picked_up, drone.path = None, False, []
                self._emit("order_cancelled", task_id=task_id,
                           reason=row["reason"])
            elif kind == "drone_status":
                self._apply_drone_status(row)
            else:
                raise ValueError(
                    f"unsupported pending command type: {kind!r}")

    def _apply_drone_status(self, row):
        """Apply one queued operational-status command at the tick boundary."""
        drone_id = row["drone_id"]
        drone = self.drones[drone_id]
        requested = row["status"]
        current = self._operational_status[drone_id]
        command_reason = row.get("reason", "")
        if drone.task_id is not None:
            # The queue-time check normally prevents this.  Keep task
            # ownership intact if state changed between queueing and apply.
            self._emit(
                "drone_status_ignored", drone_id=drone_id,
                requested_status=requested, current_status=current,
                reason="active_task", command_reason=command_reason)
            return
        if requested == current:
            # Deterministic idempotent no-op: do not extend an existing
            # maintenance duration or replace its reason/since tick.
            self._emit(
                "drone_status_ignored", drone_id=drone_id,
                requested_status=requested, current_status=current,
                reason="unchanged", command_reason=command_reason)
            return
        since = self.tick + 1
        duration = row.get("duration_ticks") if requested == "maintenance" \
            else None
        until = since + duration if duration is not None else None
        self._operational_status[drone_id] = requested
        self._status_since[drone_id] = since
        self._status_until[drone_id] = until
        self._status_duration[drone_id] = duration
        # The reason describes an active restriction; available carries none.
        self._status_reason[drone_id] = (
            "" if requested == "available" else command_reason)
        self._emit(
            "drone_status_changed", drone_id=drone_id,
            from_status=current, to_status=requested,
            reason=command_reason, cause="command",
            duration_ticks=duration, until_tick=until, since_tick=since)

    def _expire_operational_status(self):
        """End due maintenance at a tick boundary before facility sync."""
        for drone in self.drones:
            drone_id = drone.drone_id
            until = self._status_until.get(drone_id)
            if until is None or self._operational_status.get(
                    drone_id) != "maintenance" or self.tick < until:
                continue
            duration = self._status_duration.get(drone_id)
            reason = self._status_reason.get(drone_id, "")
            self._operational_status[drone_id] = "available"
            self._status_since[drone_id] = self.tick
            self._status_until[drone_id] = None
            self._status_duration[drone_id] = None
            self._status_reason[drone_id] = ""
            self._emit(
                "drone_status_changed", drone_id=drone_id,
                from_status="maintenance", to_status="available",
                reason=reason, cause="duration_expired",
                ended_duration_ticks=duration, ended_until_tick=until,
                duration_ticks=None, until_tick=None, since_tick=self.tick)

    def _finish_pickup_leg(self, task, drone):
        owner, start = self._pickup_leg_start.pop(task.task_id)
        assert owner == drone.drone_id
        task.pickup_shortest_length += self._estimate_steps(
            start, drone.position)

    def _assign(self, drone, task):
        if self._emergency_enabled and drone.drone_id in self._emergency_landed:
            # A drone parked at an emergency pad becomes dispatchable again;
            # release its emergency occupant slot before taking the task.
            self._leave_emergency_pad(drone.drone_id, reason="assigned_task")
        drone.task_id, drone.picked_up, drone.waiting_steps = task.task_id, False, 0
        drone.path = []
        task.drone_id = drone.drone_id
        task.assigned_time = self.tick
        task.commitment_expiry_tick = self.tick + self.commitment_ticks
        self._pickup_leg_start[task.task_id] = (drone.drone_id, drone.position)
        task.delivery_shortest_length = self._estimate_steps(
            task.origin, task.destination)
        self._emit("order_assigned", task_id=task.task_id,
                   drone_id=drone.drone_id)
        if task.task_id in self._old_owner:
            self._emit("order_reassigned", task_id=task.task_id,
                       old_drone_id=self._old_owner.pop(task.task_id),
                       new_drone_id=drone.drone_id)

    def _dispatch(self):
        started = perf_counter()
        # Commitment expiry / cooldown reassignment, using step estimates.
        for drone in self.drones:
            if drone.task_id is None or drone.picked_up:
                continue
            task = self._tasks[drone.task_id]
            if self.tick < (task.commitment_expiry_tick or 0) or self.tick \
                    < self._cooldown.get(task.task_id, 0):
                continue
            current = self._estimate_steps(drone.position, task.origin)
            alternatives = sorted(
                (self._estimate_steps(other.position, task.origin),
                 other.drone_id, other)
                for other in self.drones if other.task_id is None
                and self._is_operational(other.drone_id))
            candidate = alternatives[0] if alternatives else None
            beneficial = candidate is not None and candidate[0] + 1 < current
            stalled = drone.waiting_steps >= self.commitment_ticks
            if not beneficial and not stalled:
                continue
            if not beneficial and sum(
                    order.status == "waiting"
                    for order in self._tasks.values()) >= self.limit:
                continue
            old = drone.drone_id
            self._finish_pickup_leg(task, drone)
            self._emit("commitment_expired", task_id=task.task_id,
                       old_drone_id=old,
                       new_drone_id=candidate[1] if beneficial else None)
            self._old_owner[task.task_id] = old
            task.reassignment_count += 1
            self._stats["reassigned_tasks"] += 1
            drone.task_id, drone.path, drone.waiting_steps = None, [], 0
            task.assigned_time = task.drone_id = task.commitment_expiry_tick = None
            self._cooldown[task.task_id] = self.tick + self.cooldown_ticks
            self._emit("order_requeued", task_id=task.task_id,
                       old_drone_id=old, new_drone_id=None,
                       reason=("beneficial_handover" if beneficial
                               else "stalled_commitment"))
            if beneficial:
                self._assign(candidate[2], task)

        for task in self._tasks.values():
            if task.status == "waiting" and self.max_wait is not None and \
                    self.tick - task.arrival_time >= self.max_wait:
                task.expired_time = self.tick
                self._emit("order_expired", task_id=task.task_id)
                amount = apply_timeout_penalty(task, task.expired_time, "expired")
                if amount > 0:
                    self._emit("order_penalized", task_id=task.task_id,
                               amount=amount, reason=task.penalty_reason)

        idle = [drone for drone in self.drones
                if drone.task_id is None
                and self._is_operational(drone.drone_id)
                and drone.drone_id not in self._emergency_target
                and drone.drone_id not in self._emergency_hold]
        queue = sorted(
            (task for task in self._tasks.values()
             if task.status == "waiting"
             and self.tick >= self._cooldown.get(task.task_id, 0)),
            key=lambda task: (-self._priority[task.task_id],
                              task.arrival_time, task.task_id))
        # Priority plus waiting age (one priority unit per commitment period)
        # ranks per dispatch; a rank dominates all feasible fleet step costs.
        queue.sort(key=lambda task: (
            -(self._priority[task.task_id]
              + (self.tick - task.arrival_time) // self.commitment_ticks),
            task.arrival_time, task.task_id))
        waiting_total = sum(task.status == "waiting"
                            for task in self._tasks.values())
        selected_pairs = []
        infeasible_pairs = 0
        reason = None
        if not idle:
            reason = "no_idle_drones"
        elif not queue:
            reason = "no_waiting_orders"
        else:
            urgency_weight = max(1, len(idle)) * self._maximum_route_steps + 1
            unreachable = ((len(queue) + 1) * urgency_weight
                           * max(1, len(idle)) + self._maximum_route_steps + 1)
            costs = [[] for _ in idle]
            raw_distances = [[] for _ in idle]
            delivery_distances = []
            delivery_cache = {}

            def delivery_steps(task):
                if task.task_id not in delivery_cache:
                    if self._reachable(task.origin, task.destination):
                        delivery_cache[task.task_id] = self._estimate_steps(
                            task.origin, task.destination)
                    else:
                        delivery_cache[task.task_id] = None
                return delivery_cache[task.task_id]

            for rank, task in enumerate(queue):
                delivery = delivery_steps(task)
                delivery_distances.append(delivery)
                for cost_row, raw_row, drone in zip(costs, raw_distances, idle):
                    if delivery is None:
                        distance, feasible = unreachable, False
                        if self._resource_enabled:
                            self._stats["resource_infeasible_pairs"] += 1
                    else:
                        distance = self._estimate_steps(
                            drone.position, task.origin)
                        feasible = self._reachable(drone.position, task.origin)
                        if not feasible:
                            distance = unreachable
                        elif self._resource_enabled:
                            # Approximate mission energy from the deterministic
                            # step estimates.  These are not exact route lengths,
                            # so a longer actual route may still trigger the
                            # runtime resource guard.
                            feasible = self._resource_model_for(
                                drone.drone_id).can_mission(
                                self._battery_wh.get(
                                    drone.drone_id,
                                    self._battery_capacity_for(
                                        drone.drone_id)),
                                distance * self.max_step_m,
                                delivery * self.max_step_m,
                                task.weight_kg)
                            if feasible and self._emergency_enabled:
                                # Emergency basic: the same mission must also
                                # fit the estimated empty return leg from the
                                # delivery destination to a usable pad.  The
                                # existing payload/reserve rules are kept by
                                # asking the per-drone model with the battery
                                # left after paying that return leg.
                                battery = self._battery_wh.get(
                                    drone.drone_id,
                                    self._battery_capacity_for(
                                        drone.drone_id))
                                return_info = self._return_pad_for(
                                    drone.drone_id, task.destination,
                                    prefer_home=True)
                                if return_info is None or \
                                        return_info["energy_wh"] > \
                                        battery + _EMERGENCY_ENERGY_TOLERANCE_WH:
                                    feasible = False
                                else:
                                    feasible = self._resource_model_for(
                                        drone.drone_id).can_mission(
                                            battery - return_info["energy_wh"],
                                            distance * self.max_step_m,
                                            delivery * self.max_step_m,
                                            task.weight_kg)
                            if not feasible:
                                self._stats["resource_infeasible_pairs"] += 1
                    cost_row.append(
                        rank * urgency_weight + distance
                        if feasible else unreachable)
                    raw_row.append(distance if feasible else unreachable)
            infeasible_pairs = sum(
                cost >= unreachable for row in costs for cost in row)
            context = {
                "mode": "3d",
                "engine_mode": MODE,
                "engine": self,
                "tick": self.tick,
                "planner": self.planner,
                "idle_drones": idle,
                "orders": queue,
                "unreachable": unreachable,
                "urgency_weight": urgency_weight,
                "distances": raw_distances,
                "rewards": [task.reward for task in queue],
                "priorities": [self._priority[task.task_id] for task in queue],
                "deadline_ticks": [task.deadline_ticks for task in queue],
                "deadlines": [task_deadline(task) for task in queue],
                "remaining_ticks": [
                    None if task.deadline_ticks is None
                    else task_deadline(task) - self.tick for task in queue],
                "late_penalties": [task.late_penalty for task in queue],
                "weights": [task.weight_kg for task in queue],
                "delivery_distances": delivery_distances,
                "max_step_m": self.max_step_m,
                "estimate": "euclidean_step_lower_bound",
            }
            for i, j in _solve(costs, self.config.solver, context):
                if costs[i][j] >= unreachable:
                    continue
                self._assign(idle[i], queue[j])
                selected_pairs.append([idle[i].drone_id, queue[j].task_id])
            if not selected_pairs:
                reason = "no_feasible_assignment"
        decision_ms = self._decision_duration(
            "dispatch_decided", (perf_counter() - started) * 1000.0)
        self._emit(
            "dispatch_decided", solver=self.config.solver,
            idle_count=len(idle), waiting_count=waiting_total,
            candidate_rows=len(idle), candidate_columns=len(queue),
            candidate_pairs=len(idle) * len(queue),
            selected_count=len(selected_pairs),
            selected_pairs=selected_pairs,
            infeasible_pairs=infeasible_pairs,
            outcome="assigned" if selected_pairs else "no_assignment",
            reason=reason, decision_ms=decision_ms)

    def _arrivals(self):
        for drone in self.drones:
            if drone.task_id is None:
                continue
            task = self._tasks[drone.task_id]
            if not drone.picked_up and drone.position == task.origin:
                self._finish_pickup_leg(task, drone)
                drone.picked_up = True
                task.pickup_time = self.tick
                drone.path = []
                self._emit("order_picked_up", task_id=task.task_id,
                           drone_id=drone.drone_id)
            if drone.picked_up and drone.position == task.destination:
                task.completion_time = self.tick
                drone.task_id, drone.picked_up = None, False
                drone.path, drone.waiting_steps = [], 0
                self._emit("order_completed", task_id=task.task_id,
                           drone_id=drone.drone_id)
                amount = apply_timeout_penalty(
                    task, task.completion_time, "late_completion")
                if amount > 0:
                    self._emit("order_penalized", task_id=task.task_id,
                               amount=amount, reason=task.penalty_reason)

    def _trajectory_curves(self, old, nxt, plans):
        """Build and validate optional smooth world-coordinate curves.

        Returns a mapping drone_id -> world-coordinate samples, or ``None``
        when any candidate curve fails and the whole tick must stay straight.
        Curves are validated against the continuous scene map and against all
        other drones' synchronous sample positions.
        """
        count = TRAJECTORY_SAMPLES
        candidates = {}
        for drone, start, end, route in zip(self.drones, old, nxt, plans):
            if route is None or start == end:
                continue
            following = route[2] if len(route) > 2 else end
            previous = drone.trail[-2] if len(drone.trail) > 1 else start
            try:
                sampled = self._trajectory_smoother.sample(
                    previous, start, end, following, samples=count)
                points = [tuple(float(value) for value in point)
                          for point in sampled]
            except Exception:
                return None
            if len(points) != count:
                return None
            if any(len(point) != 3
                   or not all(isfinite(value) for value in point)
                   for point in points):
                return None
            if points[0] != start or points[-1] != end:
                return None
            candidates[drone.drone_id] = points
        if not candidates:
            return {}
        for points in candidates.values():
            try:
                if not self._map.is_polyline_free(points):
                    return None
            except ValueError:
                return None
        # All drones share the same sample times.  Drones without a curve are
        # treated as stationary so a curved move cannot approach a parked one.
        constant = {index: [tuple(float(value) for value in old[index])] * count
                    for index in range(len(self.drones))}
        for i in range(len(self.drones)):
            first = candidates.get(self.drones[i].drone_id, constant[i])
            for j in range(i):
                second = candidates.get(self.drones[j].drone_id, constant[j])
                for a, b in zip(first, second):
                    if _distance(a, b) < (
                            2 * self.radius_m - _SEPARATION_TOLERANCE_M):
                        return None
        return candidates

    @staticmethod
    def _straight_world_paths(old, nxt):
        """World-coordinate straight paths, or single points for waits."""
        return [[a] if a == b else [a, b] for a, b in zip(old, nxt)]

    def _dynamics_ok(self, paths):
        return all(self._dynamics_model.check(
            path, duration_s=self.tick_seconds,
            max_speed_m_s=self.dynamics_max_speed_m_s,
            max_acceleration_m_s2=self.dynamics_max_acceleration_m_s2)
            for path in paths)

    # -- simulation step ---------------------------------------------------
    def step(self, *, return_snapshot=True):
        self.last_trajectories = {}
        self._apply()
        if self._emergency_enabled:
            # Low-battery monitor runs after queued commands are applied and
            # before dispatch/planning, using the battery left by the previous
            # committed tick.  Emergency diversions therefore never bypass the
            # dispatch, trajectory, continuous-separation, dynamics, resource
            # or facility guards below.
            self._monitor_emergency()
        self._dispatch()
        self._arrivals()
        if self._facility_enabled:
            # Assignment/cancellation/completion may have changed who is idle
            # at a home pad; emit the corresponding facility transitions.
            self._sync_facility_state()
        old = [drone.position for drone in self.drones]
        goals = []
        for drone in self.drones:
            drone_id = drone.drone_id
            if drone_id in self._emergency_target:
                # Emergency return / alternate landing: the pad replaces the
                # normal home or task goal.
                goals.append(
                    self._pad_by_id[self._emergency_target[drone_id]]["position"])
            elif drone_id in self._emergency_hold or \
                    drone_id in self._emergency_landed:
                # Held drones stay put; emergency-landed drones wait at the pad
                # (charging/resume) until the monitor releases them.
                goals.append(drone.position)
            elif drone.task_id is None:
                if self._is_operational(drone.drone_id) and \
                        self._facility_enabled and \
                        self.home_pads[drone.drone_id] is not None:
                    # Idle drones return to their own home pad; docked ones
                    # already are at the goal and therefore hold position.
                    goals.append(
                        self._home_positions[drone.drone_id])
                else:
                    goals.append(drone.position)
            else:
                task = self._tasks[drone.task_id]
                goals.append(task.destination if drone.picked_up
                             else task.origin)
        estimates = [self._estimate_steps(old[i], goals[i])
                     for i in range(len(self.drones))]
        base_horizon = (self.planning_horizon if self.planning_horizon is not None
                        else _DEFAULT_PLANNING_HORIZON)
        horizon = max(base_horizon,
                      2 * max(estimates, default=0) + 2 * len(self.drones))
        planning_started = perf_counter()
        planned = self.planner.plan_fleet(
            [(old[i], goals[i]) for i in range(len(self.drones))],
            horizon=horizon, max_step_m=self.max_step_m,
            minimum_separation_m=2 * self.radius_m, stats=self._stats)
        planning_ms = (perf_counter() - planning_started) * 1000.0
        self._stats["planning_calls"] += 1
        planned_count = sum(
            index < len(planned) and planned[index] is not None
            for index in range(len(self.drones)))
        failed_count = len(self.drones) - planned_count
        nxt = []
        for index, drone in enumerate(self.drones):
            route = planned[index] if index < len(planned) else None
            nxt.append(route[1] if route is not None and len(route) > 1
                       else old[index])
        valid = all(self._map.is_point_free(position) for position in nxt)
        if valid:
            valid = all(self._map.is_segment_free(old[i], nxt[i])
                        for i in range(len(old)))
        if valid:
            for i in range(len(old)):
                for j in range(i):
                    if minimum_segment_separation(
                            old[i], nxt[i], old[j], nxt[j]) \
                            < 2 * self.radius_m - _SEPARATION_TOLERANCE_M:
                        valid = False
                        break
                if not valid:
                    break
        held = False
        if not valid:
            nxt = list(old)
            planned = [None] * len(old)
            held = True
            self._stats["safety_holds"] += 1
            self._stats["continuous_occupancy_holds"] += 1
            self._emit("fleet_held", reason="continuous_separation_guard")
        curves = {}
        if self.trajectory_name != "linear":
            candidates = self._trajectory_curves(old, nxt, planned)
            if candidates is None:
                self._stats["trajectory_fallbacks"] += 1
            else:
                curves = candidates
        if self.dynamics_name != "none":
            straight_paths = self._straight_world_paths(old, nxt)
            paths = [curves.get(drone.drone_id, straight_paths[index])
                     for index, drone in enumerate(self.drones)]
            if not self._dynamics_ok(paths):
                if curves:
                    self._stats["dynamics_fallbacks"] += 1
                    curves = {}
                if not self._dynamics_ok(straight_paths):
                    nxt = list(old)
                    planned = [None] * len(old)
                    curves = {}
                    held = True
                    self._stats["dynamics_holds"] += 1
                    self._emit("fleet_held", reason="dynamics_guard")
        if self._resource_enabled:
            # Validate the final committed continuous motion after the
            # occupancy/separation guard.  A drone that cannot afford its next
            # move holds the whole fleet safely in place; the held step still
            # recharges stationary drones so they can recover.
            for index, drone in enumerate(self.drones):
                if nxt[index] == old[index]:
                    continue
                weight = (self._tasks[drone.task_id].weight_kg
                          if drone.task_id is not None and drone.picked_up
                          else 0.0)
                if not self._resource_model_for(drone.drone_id).can_step(
                        self._battery_wh.get(
                            drone.drone_id,
                            self._battery_capacity_for(drone.drone_id)),
                        _distance(old[index], nxt[index]), weight):
                    nxt = list(old)
                    planned = [None] * len(old)
                    curves = {}
                    held = True
                    self._stats["resource_holds"] += 1
                    self._emit("fleet_held", reason="resource_guard")
                    break
        self._emit(
            "planning_decided",
            fleet_planner="continuous_sequential",
            horizon=horizon, request_count=len(self.drones),
            planned_count=planned_count, failed_count=failed_count,
            held=held,
            decision_ms=self._decision_duration(
                "planning_decided", planning_ms))
        separations = [
            minimum_segment_separation(old[i], nxt[i], old[j], nxt[j])
            for i in range(len(old)) for j in range(i)]
        minimum = min(separations, default=None)
        if minimum is not None:
            self._minimum_separation = (
                minimum if self._minimum_separation is None
                else min(self._minimum_separation, minimum))
        if curves:
            self.last_trajectories = curves
            self._stats["trajectory_curves"] += len(curves)
        self._busy_ticks += sum(drone.task_id is not None
                                for drone in self.drones)
        moved_flags = []
        for index, drone in enumerate(self.drones):
            position = nxt[index]
            route = planned[index] if index < len(planned) else None
            moved = position != old[index]
            moved_flags.append(moved)
            if route is None and drone.task_id is not None:
                self._stats["route_failures"] += 1
                if drone.waiting_steps == 0:
                    self._emit("route_blocked", drone_id=drone.drone_id,
                               task_id=drone.task_id)
                reason = ("goal_occupied"
                          if not self._map.is_point_free(goals[index])
                          else "no_safe_route")
                previous = self._blocked_status.get(drone.drone_id, {})
                self._blocked_status[drone.drone_id] = dict(
                    blocked_reason=reason,
                    blocked_ticks=previous.get("blocked_ticks", 0) + 1)
            else:
                self._blocked_status.pop(drone.drone_id, None)
            if moved:
                distance = _distance(old[index], position)
                category = ("reposition" if drone.task_id is None else
                            "loaded" if drone.picked_up else "deadhead")
                self._stats[category + "_distance_m"] += distance
                if drone.task_id is None:
                    self._stats["idle_yield_moves"] += 1
                else:
                    task = self._tasks[drone.task_id]
                    if drone.picked_up:
                        task.delivery_path_length += 1
                        task.delivery_distance_m += distance
                    else:
                        task.pickup_path_length += 1
                        task.pickup_distance_m += distance
            drone.waiting_steps = 0 if moved else drone.waiting_steps + 1
            drone.position = position
            drone.path = list(route[1:]) if route is not None else [position]
            drone.trail.append(position)
            if self._resource_enabled:
                battery = self._battery_wh.get(
                    drone.drone_id,
                    self._battery_capacity_for(drone.drone_id))
                model = self._resource_model_for(drone.drone_id)
                if moved:
                    weight = (self._tasks[drone.task_id].weight_kg
                              if drone.task_id is not None and drone.picked_up
                              else 0.0)
                    battery = battery - model.step_energy(
                        _distance(old[index], position), weight)
                elif not self._facility_enabled and \
                        self._is_operational(drone.drone_id):
                    # Legacy stationary recharge.  In basic facility mode only
                    # the docked-home-pad pass below may recharge a drone.
                    battery = model.recharge(battery)
                self._battery_wh[drone.drone_id] = min(
                    self._battery_capacity_for(drone.drone_id),
                    max(0.0, battery))
        self.tick += 1
        self._expire_operational_status()
        self._arrivals()
        if self._facility_enabled:
            self._sync_facility_state()
            self._apply_facility_charging(moved_flags)
        self._emit("tick_completed")
        return self.snapshot() if return_snapshot else None

    # -- results and snapshots --------------------------------------------
    def result(self):
        result = dict(generated_tasks=len(self._tasks), ticks=self.tick,
                      **self._stats)
        for status in ("completed", "rejected", "expired", "cancelled",
                       "waiting"):
            result[status + "_tasks"] = sum(
                task.status == status for task in self._tasks.values())
        result["in_service_tasks"] = sum(
            task.status in ("to_pickup", "delivering")
            for task in self._tasks.values())
        picked = [task.pickup_time - task.arrival_time
                  for task in self._tasks.values()
                  if task.pickup_time is not None]
        completed = [task for task in self._tasks.values()
                     if task.status == "completed"]
        flown = sum(task.pickup_path_length + task.delivery_path_length
                    for task in completed)
        shortest = sum(task.pickup_shortest_length
                       + task.delivery_shortest_length for task in completed)
        admitted = self._stats["admissions"]
        result.update(
            response_time_avg=(sum(picked) / len(picked)) if picked else None,
            response_time_p95=(sorted(picked)[ceil(0.95 * len(picked)) - 1]
                               if picked else None),
            completion_rate=len(completed) / admitted if admitted else 0.0,
            admission_rate=(admitted / len(self._tasks)
                            if self._tasks else 0.0),
            path_efficiency=(shortest / flown if flown else
                             (1.0 if completed else None)),
            minimum_separation_m=self._minimum_separation,
            busy_utilization=(self._busy_ticks / (self.tick * len(self.drones))
                              if self.tick else 0.0),
            revenue=sum(task.reward for task in completed),
            penalties=sum(task.penalty_applied
                          for task in self._tasks.values()),
            late_completed_tasks=sum(
                is_task_late(task, task.completion_time)
                for task in completed),
            penalized_tasks=sum(task.penalty_applied > 0
                                for task in self._tasks.values()))
        result["net_profit"] = result["revenue"] - result["penalties"]
        result["trajectory_conflicts"] = result["separation_conflicts"]
        if self._settlement_model.enabled:
            # Additive cost/profit metrics only when settlement is enabled;
            # with the default model "none" the result keeps its exact
            # historical key set.  ``revenue``/``penalties`` already exist and
            # keep their legacy definitions (gross revenue, all penalties);
            # ``net_profit`` likewise remains revenue - penalties.
            summary = self.settlement_ledger()["summary"]
            for key, value in summary.items():
                if key not in result:
                    result[key] = value
            result["settlement_model"] = self.settlement_model_name
        return result

    def snapshot(self, *, include_trails=False, history_limit=None,
                 trail_limit=None, include_scene=True):
        if history_limit is not None and (
                type(history_limit) is not int
                or not 0 <= history_limit <= 1000):
            raise ValueError("history_limit must be an integer from 0 to 1000")
        if trail_limit is not None and (
                type(trail_limit) is not int or not 0 <= trail_limit <= 512):
            raise ValueError("trail_limit must be an integer from 0 to 512")
        terminal = {"completed", "rejected", "expired", "cancelled"}
        records = list(self._tasks.values())
        active = [task for task in records if task.status not in terminal]
        history = [task for task in records if task.status in terminal]
        shown = (history if history_limit is None
                 else (history[-history_limit:] if history_limit else []))
        selected = {task.task_id for task in active + shown}
        orders = [dict(asdict(task), status=task.status,
                       priority=self._priority[task.task_id])
                  for task in records if task.task_id in selected]
        pending_orders = [dict(row, status="pending") for row in self._pending
                          if row["type"] == "order"]
        window = {} if history_limit is None else {"order_window": dict(
            total=len(records), active=len(active), history_shown=len(shown),
            history_limit=history_limit, truncated=len(shown) < len(history))}
        drones = []
        for drone in self.drones:
            record = dict(
                drone_id=drone.drone_id,
                position=list(drone.position),
                previous_position=list(
                    drone.trail[-2] if len(drone.trail) > 1 else drone.position),
                blocked_reason=self._blocked_status.get(
                    drone.drone_id, {}).get("blocked_reason"),
                blocked_ticks=self._blocked_status.get(
                    drone.drone_id, {}).get("blocked_ticks", 0),
                task_id=drone.task_id,
                status=("idle" if drone.task_id is None else
                        "delivering" if drone.picked_up else "to_pickup"),
                available=self._is_operational(drone.drone_id),
                operational_status=self._operational_status[drone.drone_id],
                operational_since_tick=self._status_since[drone.drone_id],
                operational_until_tick=self._status_until[drone.drone_id],
                operational_reason=self._status_reason[drone.drone_id],
                path=[list(point) for point in drone.path])
            if self._facility_enabled:
                record.update(
                    lifecycle=self._lifecycle_for(drone),
                    home_pad=self.home_pads[drone.drone_id])
            elif self._lifecycle_used:
                record["lifecycle"] = self._lifecycle_for(drone)
            if self._emergency_enabled:
                state = None
                pad_id = None
                if drone.drone_id in self._emergency_target:
                    state = "returning"
                    pad_id = self._emergency_target[drone.drone_id]
                elif drone.drone_id in self._emergency_landed:
                    state = "landed"
                    pad_id = self._emergency_landed[drone.drone_id]
                elif drone.drone_id in self._emergency_hold:
                    state = "holding"
                record["emergency_state"] = state
                record["emergency_pad"] = pad_id
            if self._resource_enabled:
                record.update(
                    battery_wh=self._battery_wh.get(drone.drone_id, 0.0),
                    battery_capacity_wh=self._battery_capacity_for(
                        drone.drone_id),
                    payload_capacity_kg=self._payload_capacity_for(
                        drone.drone_id),
                    payload_weight_kg=(
                        self._tasks[drone.task_id].weight_kg
                        if drone.task_id is not None and drone.picked_up
                        else 0.0))
                if self.drone_profiles is not None and \
                        "label" in self.drone_profiles[drone.drone_id]:
                    record["profile_label"] = self.drone_profiles[
                        drone.drone_id]["label"]
            if include_trails or trail_limit is not None:
                trail = drone.trail
                if trail_limit is not None:
                    trail = (trail[-trail_limit:] if trail_limit else [])
                record["trail"] = [list(point) for point in trail]
            drones.append(record)
        return deepcopy(dict(
            mode=MODE, tick=self.tick, orders=orders, **window,
            config_fingerprint=self.config_fingerprint,
            facility_model=self.facility_model_name,
            emergency_model=self.emergency_model_name,
            settlement_model=self.settlement_model_name,
            pending_orders=pending_orders,
            capacity=dict(
                waiting=sum(task.status == "waiting" for task in records),
                queue_limit=self.limit, resume_at=self.resume_at,
                admission_paused=self._paused,
                pending_commands=len(self._pending),
                pending_limit=self.pending_limit,
                pending_orders=len(pending_orders)),
            drones=drones,
            unavailable_drones=[
                drone.drone_id for drone in self.drones
                if not self._is_operational(drone.drone_id)],
            waiting=[task.task_id for task in self._tasks.values()
                     if task.status == "waiting"],
            obstacles=self._active_obstacle_records(),
            scheduled_obstacles=self._scheduled_obstacle_records(),
            summary=self.result(), stats=self._stats,
            # Snapshot state is deterministic: wall-clock decision timing is
            # omitted here and remains available from events_since()/logs.
            recent_events=[self._deterministic_event(row)
                           for row in self._events[-20:]],
            **({"urban_scene": self.scene.to_dict()} if include_scene else {}),
            **({"last_trajectories": {
                drone_id: [list(point) for point in points]
                for drone_id, points in self.last_trajectories.items()}}
               if self.last_trajectories else {}),
            **({"drone_profiles": deepcopy(self.drone_profiles)}
               if self.drone_profiles is not None else {}),
            **({"home_pads": list(self.home_pads),
                "facilities": self._facility_pad_snapshot()}
               if self._facility_enabled else {}),
            planner=dict(
                name="continuous_prm_sequential",
                engine_version=ENGINE_VERSION,
                config_fingerprint=self.config_fingerprint,
                coordinate_space="world_m",
                max_altitude_m=self.max_altitude_m,
                radius_m=self.radius_m,
                tick_seconds=self.tick_seconds,
                max_speed_m_s=self.max_speed_m_s,
                max_step_m=self.max_step_m,
                planning_horizon=self.planning_horizon,
                fleet_planner="continuous_sequential",
                solver=self.config.solver,
                admission_policy=self.admission_policy_name,
                commitment_ticks=self.commitment_ticks,
                cooldown_ticks=self.cooldown_ticks,
                sample_count=self.planner_sample_count,
                seed=self.planner_seed,
                max_expansions=self.max_expansions,
                trajectory=self.trajectory_name,
                dynamics=self.dynamics_name,
                dynamics_max_speed_m_s=self.dynamics_max_speed_m_s,
                dynamics_max_acceleration_m_s2=(
                    self.dynamics_max_acceleration_m_s2),
                node_count=self.planner.node_count,
                edge_count=self.planner.edge_count,
                max_wait=self.max_wait,
                resource_model=self.resource_model_name,
                resource_payload_capacity_kg=self.resource_payload_capacity_kg,
                resource_battery_capacity_wh=self.resource_battery_capacity_wh,
                resource_energy_per_meter_wh=self.resource_energy_per_meter_wh,
                resource_payload_energy_factor=self.resource_payload_energy_factor,
                resource_battery_reserve_fraction=(
                    self.resource_battery_reserve_fraction),
                resource_idle_recharge_wh_per_tick=(
                    self.resource_idle_recharge_wh_per_tick),
                facility_model=self.facility_model_name,
                emergency_model=self.emergency_model_name,
                pad_capacity=self.pad_capacity,
                pricing_model=self.pricing_model_name,
                pricing_base_fare=self.pricing_base_fare,
                pricing_per_meter=self.pricing_per_meter,
                pricing_weight_fee_per_kg=self.pricing_weight_fee_per_kg,
                pricing_priority_surcharge=self.pricing_priority_surcharge,
                settlement_model=self.settlement_model_name,
                **{"settlement_" + rate_name: self.settlement_rates[rate_name]
                   for rate_name in SETTLEMENT_RATE_NAMES},
                **({"drone_profiles": deepcopy(self.drone_profiles)}
                   if self.drone_profiles is not None else {}),
                **({"facility_pads": facility_pad_records(
                        self.facility_pads),
                    "home_pads": list(self.home_pads)}
                   if self._facility_enabled else {}))))

    # -- session log and deterministic input replay -----------------------
    @property
    def session_log(self):
        return deepcopy(dict(
            schema_version=SCHEMA_VERSION, mode=MODE,
            engine_version=ENGINE_VERSION,
            config_fingerprint=self.config_fingerprint,
            scene=self.scene.to_dict(), config=asdict(self.config),
            starts=[list(point) for point in self.starts], ticks=self.tick,
            inputs=self._inputs, engine_events=self._events,
            options=self._option_values(),
            obstacles=self._active_obstacle_records(),
            scheduled_obstacles=self._scheduled_obstacle_records(),
            **({"home_pads": list(self.home_pads),
                "facility_pads": facility_pad_records(self.facility_pads)}
               if self._facility_enabled else {})))

    @classmethod
    def from_session_log(cls, log, *, ticks=None):
        """Replay the supported continuous session-log input subset.

        The supported inputs are ``order``, ``cancel``, ``drone_status``,
        ``obstacles`` (immediate world-AABB add/remove) and
        ``obstacle_schedule`` (future world-AABB events).  Obstacle inputs are
        replayed through :meth:`update_obstacles` / :meth:`schedule_obstacles`
        at their original ticks, so active boxes, pending future events,
        rejections and route invalidations are reconstructed from the inputs
        (the informational ``obstacles``/``scheduled_obstacles`` log fields are
        not trusted).  Logs without obstacle inputs replay with no obstacles;
        logs without lifecycle inputs replay with every drone available.
        ``ticks`` truncates replay
        at an earlier tick.  The replay rebuilds the same scene, config,
        starts, options, planner roadmap and deterministic policies.  Logs
        that predate ``config_fingerprint``, ``engine_version`` or decision
        events replay normally: the fingerprint is recomputed from the
        reconstructed inputs and missing decision timings are measured fresh.
        When decision events are present their recorded ``decision_ms`` values
        are reused in emission order so replay reproduces the original event
        log; the stored fingerprint is informational and is not used to reject
        a log.
        """
        if not isinstance(log, Mapping):
            raise ValueError("unsupported continuous session log")
        if log.get("schema_version") != SCHEMA_VERSION or \
                log.get("mode") != MODE:
            raise ValueError("unsupported continuous session log")
        options = log.get("options", {})
        if not isinstance(options, Mapping):
            raise ValueError("unsupported continuous session log")
        recorded_decision_ms = {}
        raw_events = log.get("engine_events", [])
        if isinstance(raw_events, (list, tuple)):
            for event in raw_events:
                if not isinstance(event, Mapping):
                    continue
                kind = event.get("type")
                if kind not in _DECISION_EVENT_TYPES:
                    continue
                value = event.get("decision_ms")
                if (isinstance(value, bool)
                        or not isinstance(value, (int, float))
                        or not isfinite(float(value)) or float(value) < 0):
                    continue
                recorded_decision_ms.setdefault(kind, []).append(float(value))
        engine = cls(
            UrbanScene.from_dict(log["scene"]),
            SimulationConfig(**log["config"]), starts=log["starts"],
            recorded_decision_ms=recorded_decision_ms or None, **options)
        if ticks is not None and (type(ticks) is not int or ticks < 0):
            raise ValueError("ticks must be a nonnegative integer")
        inputs = sorted(log["inputs"],
                        key=lambda row: (row["effective_tick"],
                                         row["input_seq"]))
        target = log["ticks"] if ticks is None else ticks
        index = 0
        while engine.tick <= target:
            while index < len(inputs) and \
                    inputs[index]["effective_tick"] == engine.tick:
                row = inputs[index]
                if row["type"] == "order":
                    engine.add_order(
                        row["origin"], row["destination"],
                        task_id=row["task_id"], priority=row["priority"],
                        reward=row.get("reward", 0.0),
                        deadline_ticks=row.get("deadline_ticks"),
                        late_penalty=row.get("late_penalty", 0.0),
                        weight_kg=row.get("weight_kg", 0.0))
                elif row["type"] == "cancel":
                    engine.cancel_order(row["task_id"], reason=row["reason"])
                elif row["type"] == "drone_status":
                    engine.set_drone_status(
                        row["drone_id"], row["status"],
                        duration_ticks=row.get("duration_ticks"),
                        reason=row.get("reason", ""))
                elif row["type"] == "obstacles":
                    engine.update_obstacles(
                        add=row.get("add", []), remove=row.get("remove", []))
                elif row["type"] == "obstacle_schedule":
                    engine.schedule_obstacles(row["events"])
                else:
                    raise ValueError(
                        "unsupported continuous session log input: "
                        f"{row['type']!r}")
                index += 1
            if engine.tick == target:
                break
            engine.step(return_snapshot=False)
        return engine


def replay_continuous_session_log(log, *, ticks=None):
    """Convenience wrapper around :meth:`ContinuousUrbanSimulationEngine.from_session_log`."""
    return ContinuousUrbanSimulationEngine.from_session_log(log, ticks=ticks)
