"""Optional game-theoretic assignment policy based on stable matching.

This module implements a cooperative, full-information matching baseline for
the drone "ride-hailing" task market. Idle drones and waiting tasks are matched
one-to-one with the Gale-Shapley deferred-acceptance algorithm. The policy is
registered as ``stable_matching`` and only runs when a session explicitly
selects that name; the default dispatcher is unchanged.

It is a *cooperative matching / game-theoretic baseline*: all preferences are
common knowledge, there are no payments, no strategic bidding and no
equilibrium computation beyond stability. This differs from the other market
policies:

* ``greedy`` orders individual edges by the supplied cost matrix and takes the
  cheapest non-conflicting edges; it has no two-sided preferences.
* ``auction`` runs a sequential sealed-bid first-price auction over tasks with
  reputation-adjusted bids.
* ``contract_net`` runs iterative per-task lowest-bid awards with profit-based
  drone choices.

Preference model (no tunable weights; context values are used as supplied):

* Feasibility: an edge must be reachable (below the ``unreachable`` sentinel
  when one is given) and, when ``reward > 0``, satisfy
  ``reward - expected_penalty - pickup_distance >= 0``. With ``reward == 0``
  the policy is cost-only and all reachable edges are allowed, matching the
  market helpers. When the context lacks deadline risk data the expected
  penalty is zero and the historical ``reward - pickup_distance`` test applies.
* Drone preference over feasible tasks: higher ``priority`` first, then higher
  monetary profit ``reward - expected_penalty - pickup_distance``, then
  shorter pickup distance, then lower task id (falling back to the column
  index when the context does not provide task ids).
* Task preference over feasible drones: shorter pickup distance first, then
  lower drone id (falling back to the row index when the context does not
  provide drone ids).

The expected penalty is the flat ``late_penalty`` of a task when its
conservative duration estimate ``pickup + delivery`` (static shortest
distances) is strictly greater than the remaining deadline ticks, and zero
otherwise. It ignores traffic, queueing, waiting, handovers and per-tick
accrual; see :func:`drone_swarm_sim.market.expected_late_penalty`. Only the
optional market/game policies use this risk model: the default ``python``,
``greedy``, ``scipy`` and ``ortools`` solvers are unchanged.

Drones propose in preference order; each task tentatively holds its preferred
proposer and rejected drones continue until no feasible tasks remain. Task
capacity is one and each drone receives at most one task. The final
``(row, column)`` pairs are sorted deterministically and the input context and
engine state are never mutated. Stable matching is not optimal in total cost
and is not a full Bayesian or Stackelberg game; reputation feedback is
intentionally left for future integration, while deadline risk is accounted
for by the conservative expected-penalty estimate described above.
"""
from __future__ import annotations

from collections import deque
from collections.abc import Mapping
from typing import Any

from .market import (
    _distances,
    _feasible,
    _field,
    _priorities,
    _rewards,
    _unreachable,
    effective_rewards,
    expected_penalty_matrix,
)

__all__ = ["StableMatchingAssignmentPolicy"]


def _shape(costs: Any) -> tuple[int, int]:
    """Return ``(rows, cols)`` for a rectangular matrix, else ``(0, 0)``.

    Malformed or ragged inputs fall back to an empty result instead of raising.
    """
    if not isinstance(costs, (list, tuple)) or not costs:
        return 0, 0
    first = costs[0]
    if not isinstance(first, (list, tuple)) or not first:
        return 0, 0
    cols = len(first)
    for row in costs:
        if not isinstance(row, (list, tuple)) or len(row) != cols:
            return 0, 0
    return len(costs), cols


def _number(value: Any) -> float | None:
    """Return a finite-ish numeric value, or ``None`` for unusable input."""
    try:
        result = float(value)
    except (TypeError, ValueError):
        return None
    return result if result == result else None


def _context(context: Any) -> Mapping[str, Any] | None:
    """Normalize a possibly malformed context to a mapping or ``None``."""
    return context if isinstance(context, Mapping) and context else None


def _fallback_ids(
    context: Mapping[str, Any] | None, keys: tuple[str, ...], field: str,
    count: int,
) -> list[Any]:
    """Read stable item ids from context, falling back to indices."""
    if context is not None:
        for key in keys:
            items = context.get(key)
            if not isinstance(items, (list, tuple)) or len(items) != count:
                continue
            ids: list[Any] = []
            for index, item in enumerate(items):
                value = _field(item, field)
                ids.append(index if value is None else value)
            return ids
    return list(range(count))


def _id_key(value: Any) -> tuple[int, Any]:
    """Make mixed or unusual ids safely comparable while keeping ints ordered."""
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        return (0, value)
    return (1, str(value))


class StableMatchingAssignmentPolicy:
    """One-to-one stable matching of idle drones to waiting tasks."""

    def solve(
        self, costs: list[list[int]],
        context: Mapping[str, Any] | None = None,
    ) -> list[tuple[int, int]]:
        rows, cols = _shape(costs)
        if not rows or not cols:
            return []
        context = _context(context)
        distances = _distances(costs, context, rows, cols)
        rewards = _rewards(context, cols)
        penalties = expected_penalty_matrix(costs, context)
        effective = effective_rewards(costs, context)
        try:
            priorities = _priorities(context, cols)
        except (TypeError, ValueError):
            priorities = [0] * cols
        try:
            raw_unreachable = _unreachable(context)
            unreachable = _number(raw_unreachable)
        except (TypeError, ValueError):
            unreachable = None
        drone_ids = _fallback_ids(context, ("idle_drones",), "drone_id", rows)
        task_ids = _fallback_ids(
            context, ("orders", "waiting_tasks"), "task_id", cols)

        # Normalize distances and build the feasible edge set once.
        distance: list[list[float | None]] = [
            [_number(value) for value in row] for row in distances]
        feasible: list[list[bool]] = []
        for i in range(rows):
            feasible_row = []
            for j in range(cols):
                cost = _number(costs[i][j])
                dist = distance[i][j]
                feasible_row.append(
                    cost is not None and dist is not None
                    and _feasible(cost, dist, rewards[j], unreachable,
                                  penalties[i][j]))
            feasible.append(feasible_row)

        # Drone preference: higher priority, higher profit, shorter distance,
        # lower task id, then column index as a final deterministic fallback.
        drone_prefs: list[list[int]] = []
        for i in range(rows):
            choices = [j for j in range(cols) if feasible[i][j]]
            choices.sort(key=lambda j: (
                -priorities[j],
                -(effective[i][j] - distance[i][j]),  # type: ignore[operator]
                distance[i][j],
                _id_key(task_ids[j]),
                j,
            ))
            drone_prefs.append(choices)

        # Task preference: shorter pickup distance, lower drone id, then row.
        task_prefs: list[list[int]] = []
        for j in range(cols):
            choices = [i for i in range(rows) if feasible[i][j]]
            choices.sort(key=lambda i: (
                distance[i][j],
                _id_key(drone_ids[i]),
                i,
            ))
            task_prefs.append(choices)
        task_rank = [
            {drone: rank for rank, drone in enumerate(choices)}
            for choices in task_prefs
        ]

        # Gale-Shapley deferred acceptance with drones as proposers.
        next_choice = [0] * rows
        held: dict[int, int] = {}
        free = deque(i for i in range(rows) if drone_prefs[i])
        while free:
            i = free.popleft()
            prefs = drone_prefs[i]
            position = next_choice[i]
            if position >= len(prefs):
                continue
            j = prefs[position]
            next_choice[i] = position + 1
            current = held.get(j)
            if current is None:
                held[j] = i
            elif task_rank[j][i] < task_rank[j][current]:
                held[j] = i
                free.append(current)
            else:
                free.append(i)

        return sorted((i, j) for j, i in held.items())
