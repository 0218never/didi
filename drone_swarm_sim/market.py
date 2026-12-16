"""Optional market-based assignment policies for the 2D and 3D dispatchers.

These are simplified research implementations of auction and contract-net
dispatch. They are registered as ``auction`` and ``contract_net`` and only run
when a session explicitly selects one of those names; the default dispatcher
is unchanged.

The auction is a sequential sealed-bid first-price auction: waiting orders are
visited by descending priority and then queue order, and each order takes the
available idle drone with the lowest reputation-adjusted pickup bid. The
contract net is an iterative award protocol: every remaining idle drone
proposes to at most one task, each task manager awards its lowest bid, and the
round repeats until no award is made.

Both policies share the same small profit model. The raw pickup distance is
the bid, an order reward of zero disables profit filtering (cost-only mode as
before), and a positive reward makes a pair economically infeasible when the
pickup bid exceeds the reward. When the context also carries deadline risk
data (``delivery_distances``, ``remaining_ticks`` and ``late_penalties``), a
conservative expected late penalty is subtracted from the reward; missing risk
data reproduces the historical behaviour exactly. These optional policies are
the only solvers that read deadline risk: the default ``python``, ``greedy``,
``scipy`` and ``ortools`` policies ignore the context.
"""
from __future__ import annotations

import math
from collections.abc import Mapping
from typing import Any

#: Reputation of a drone with no dispatch history (or without an engine).
DEFAULT_REPUTATION = 1.0
#: Reputation floor for a drone that has never completed an assigned task.
REPUTATION_BASE = 0.5
#: Share of the remaining range earned by completed/assigned history.
REPUTATION_HISTORY_WEIGHT = 0.5
#: Maximum bid increase applied to a drone with the worst possible reputation.
MAX_REPUTATION_PENALTY = 0.15


def _shape(costs: list[list[int]]) -> tuple[int, int]:
    if not costs or not costs[0]:
        return 0, 0
    return len(costs), len(costs[0])


def _field(item: Any, name: str, default: Any = None) -> Any:
    if isinstance(item, Mapping):
        return item.get(name, default)
    return getattr(item, name, default)


def _context_matrix(
    key: str, costs: list[list[int]], context: Mapping[str, Any] | None,
    rows: int, cols: int,
) -> list[list[Any]] | None:
    """Return a context matrix when its shape matches ``costs``."""
    if not context:
        return None
    matrix = context.get(key)
    if not isinstance(matrix, (list, tuple)) or len(matrix) != rows:
        return None
    if any(not isinstance(row, (list, tuple)) or len(row) != cols for row in matrix):
        return None
    return [list(row) for row in matrix]


def _distances(
    costs: list[list[int]], context: Mapping[str, Any] | None,
    rows: int, cols: int,
) -> list[list[Any]]:
    """Raw pickup distances, falling back to the supplied cost matrix."""
    matrix = _context_matrix("distances", costs, context, rows, cols)
    return matrix if matrix is not None else [list(row) for row in costs]


def _rewards(
    context: Mapping[str, Any] | None, cols: int,
) -> list[float]:
    """Per-order rewards from context, then task objects, defaulting to zero."""
    if not context:
        return [0.0] * cols
    values = context.get("rewards")
    if not isinstance(values, (list, tuple)) or len(values) != cols:
        tasks = context.get("orders")
        if tasks is None:
            tasks = context.get("waiting_tasks")
        if isinstance(tasks, (list, tuple)) and len(tasks) == cols:
            values = [_field(task, "reward", 0.0) for task in tasks]
        else:
            values = [0.0] * cols
    result = []
    for value in values:
        try:
            reward = float(value)
        except (TypeError, ValueError):
            reward = 0.0
        result.append(reward if reward > 0 else 0.0)
    return result


def _number(value: Any) -> float | None:
    """Return a finite float, or ``None`` for unusable/missing input."""
    if isinstance(value, bool):
        return None
    try:
        result = float(value)
    except (TypeError, ValueError):
        return None
    return result if math.isfinite(result) else None


def _late_penalties(
    context: Mapping[str, Any] | None, cols: int,
) -> list[float]:
    """Per-order flat late penalties from context, defaulting to zero."""
    if not context:
        return [0.0] * cols
    values = context.get("late_penalties")
    if not isinstance(values, (list, tuple)) or len(values) != cols:
        tasks = context.get("orders")
        if tasks is None:
            tasks = context.get("waiting_tasks")
        if isinstance(tasks, (list, tuple)) and len(tasks) == cols:
            values = [_field(task, "late_penalty", 0.0) for task in tasks]
        else:
            return [0.0] * cols
    result = []
    for value in values:
        penalty = _number(value)
        result.append(penalty if penalty is not None and penalty > 0 else 0.0)
    return result


def _remaining_ticks(
    context: Mapping[str, Any] | None, cols: int,
) -> list[float | None]:
    """Per-order remaining deadline ticks from context, else ``None``."""
    if not context:
        return [None] * cols
    values = context.get("remaining_ticks")
    if not isinstance(values, (list, tuple)) or len(values) != cols:
        return [None] * cols
    return [_number(value) for value in values]


def _delivery_distances(
    context: Mapping[str, Any] | None, rows: int, cols: int,
) -> list[list[Any]] | None:
    """Delivery-leg distances as a row matrix or a per-task vector.

    The engines provide one origin-to-destination distance per queued task, so
    a length-``cols`` vector is broadcast to every drone row. A full
    ``rows x cols`` matrix is also accepted for custom callers. Missing or
    malformed data returns ``None`` and disables risk adjustment.
    """
    if not context:
        return None
    values = context.get("delivery_distances")
    if not isinstance(values, (list, tuple)):
        return None
    if len(values) == rows and all(
            isinstance(row, (list, tuple)) and len(row) == cols for row in values):
        return [list(row) for row in values]
    if len(values) == cols and not any(
            isinstance(value, (list, tuple)) for value in values):
        return [[values[j] for j in range(cols)] for _ in range(rows)]
    return None


def expected_late_penalty(
    pickup: Any, delivery: Any, remaining_ticks: Any, late_penalty: Any,
    unreachable: Any = None,
) -> float:
    """Return the conservative expected late penalty for one drone-task pair.

    The task duration is estimated as ``pickup + delivery`` static shortest
    distances (planner cells/ticks). The flat ``late_penalty`` is charged when
    that estimate is strictly greater than ``remaining_ticks``; equality is on
    time, matching :func:`drone_swarm_sim.models.is_task_late`. Missing,
    malformed, negative, or unreachable distances, a missing remaining time,
    and non-positive penalties all yield zero. This is a deterministic lower
    bound on the flight duration: it ignores traffic, queueing, handovers,
    waiting and any per-tick accrual, and assumes no uncertainty.
    """
    pickup_value = _number(pickup)
    delivery_value = _number(delivery)
    remaining = _number(remaining_ticks)
    penalty = _number(late_penalty)
    if (pickup_value is None or delivery_value is None or remaining is None
            or penalty is None or penalty <= 0):
        return 0.0
    if pickup_value < 0 or delivery_value < 0:
        return 0.0
    limit = _number(unreachable)
    if limit is not None and (
            pickup_value >= limit or delivery_value >= limit):
        return 0.0
    return penalty if pickup_value + delivery_value > remaining else 0.0


def expected_penalty_matrix(
    costs: list[list[int]], context: Mapping[str, Any] | None = None,
) -> list[list[float]]:
    """Expected late penalty for every ``(drone row, task column)`` pair.

    Reads ``distances`` (falling back to ``costs``), ``delivery_distances``,
    ``remaining_ticks``, ``late_penalties`` and ``unreachable`` from context.
    Any missing risk input returns an all-zero matrix, preserving existing
    choices for orders without a deadline/penalty or for older contexts.
    """
    rows, cols = _shape(costs)
    if not rows or not cols:
        return []
    deliveries = _delivery_distances(context, rows, cols)
    if deliveries is None:
        return [[0.0] * cols for _ in range(rows)]
    distances = _distances(costs, context, rows, cols)
    remaining = _remaining_ticks(context, cols)
    penalties = _late_penalties(context, cols)
    unreachable = _unreachable(context)
    return [
        [
            expected_late_penalty(
                distances[i][j], deliveries[i][j], remaining[j],
                penalties[j], unreachable)
            for j in range(cols)
        ]
        for i in range(rows)
    ]


def effective_rewards(
    costs: list[list[int]], context: Mapping[str, Any] | None = None,
) -> list[list[float]]:
    """Reward minus expected late penalty for every drone-task pair.

    ``reward == 0`` keeps the historical cost-only mode and therefore remains
    zero regardless of the risk matrix; positive rewards may become negative
    when the expected penalty exceeds the reward, which feasibility rejects.
    """
    rows, cols = _shape(costs)
    if not rows or not cols:
        return []
    rewards = _rewards(context, cols)
    penalties = expected_penalty_matrix(costs, context)
    return [
        [
            0.0 if rewards[j] <= 0 else rewards[j] - penalties[i][j]
            for j in range(cols)
        ]
        for i in range(rows)
    ]


def _priorities(
    context: Mapping[str, Any] | None, cols: int,
) -> list[int]:
    """Per-order priorities from context, defaulting to zero."""
    if not context:
        return [0] * cols
    values = context.get("priorities")
    if not isinstance(values, (list, tuple)) or len(values) != cols:
        return [0] * cols
    return [int(value) for value in values]


def _unreachable(context: Mapping[str, Any] | None) -> Any:
    if not context:
        return None
    return context.get("unreachable")


def _feasible(
    cost: Any, distance: Any, reward: float, unreachable: Any,
    expected_penalty: float = 0.0,
) -> bool:
    """An edge is usable when reachable and, with a reward, non-loss-making.

    A positive reward is reduced by the conservative expected late penalty
    before the pickup distance is charged. ``reward == 0`` keeps the old
    cost-only behaviour, so absent penalty data changes nothing.
    """
    if unreachable is not None:
        if cost >= unreachable or distance >= unreachable:
            return False
    if reward > 0 and reward - expected_penalty - distance < 0:
        return False
    return True


def reputation_scores(context: Mapping[str, Any] | None) -> list[float]:
    """Return a deterministic reputation score per idle drone row.

    When context carries an ``engine`` with a ``_tasks`` mapping, each drone's
    score uses tasks whose ``drone_id`` is that drone::

        score = 1.0                                  # no history
        score = 0.5 + 0.5 * completed / assigned     # otherwise

    Engine state is only read, never mutated. Without an engine or task
    history every drone scores 1.0.
    """
    if not context:
        return []
    drones = context.get("idle_drones") or []
    engine = context.get("engine")
    tasks = getattr(engine, "_tasks", None) if engine is not None else None
    scores = []
    for drone in drones:
        drone_id = _field(drone, "drone_id")
        if not tasks or drone_id is None:
            scores.append(DEFAULT_REPUTATION)
            continue
        assigned = completed = 0
        for task in tasks.values():
            if _field(task, "drone_id") != drone_id:
                continue
            assigned += 1
            if _field(task, "status") == "completed":
                completed += 1
        if assigned == 0:
            scores.append(DEFAULT_REPUTATION)
        else:
            scores.append(
                REPUTATION_BASE + REPUTATION_HISTORY_WEIGHT * completed / assigned)
    return scores


def reputation_adjusted_bid(bid: float, reputation: float) -> float:
    """Apply the documented, replaceable reputation penalty to a bid."""
    clamped = min(1.0, max(0.0, reputation))
    return bid * (1.0 + MAX_REPUTATION_PENALTY * (1.0 - clamped))


def _reputation_rows(
    context: Mapping[str, Any] | None, rows: int,
) -> list[float]:
    scores = reputation_scores(context)
    if len(scores) == rows:
        return scores
    return [DEFAULT_REPUTATION] * rows


def _adjusted_bids(
    costs: list[list[int]], context: Mapping[str, Any] | None,
    rows: int, cols: int,
) -> tuple[
    list[list[Any]], list[list[float]], list[float], list[int], Any,
    list[float], list[list[float]], list[list[float]],
]:
    distances = _distances(costs, context, rows, cols)
    rewards = _rewards(context, cols)
    priorities = _priorities(context, cols)
    unreachable = _unreachable(context)
    reputations = _reputation_rows(context, rows)
    penalties = expected_penalty_matrix(costs, context)
    effective = effective_rewards(costs, context)
    bids = [
        [reputation_adjusted_bid(distances[i][j], reputations[i])
         for j in range(cols)]
        for i in range(rows)
    ]
    return (distances, bids, rewards, priorities, unreachable, reputations,
            penalties, effective)


class AuctionAssignmentPolicy:
    """Sequential sealed-bid first-price auction over waiting orders."""

    def solve(
        self, costs: list[list[int]],
        context: Mapping[str, Any] | None = None,
    ) -> list[tuple[int, int]]:
        rows, cols = _shape(costs)
        if not rows or not cols:
            return []
        distances, bids, rewards, priorities, unreachable, _, penalties, _ = (
            _adjusted_bids(costs, context, rows, cols))
        order = sorted(range(cols), key=lambda j: (-priorities[j], j))
        available = set(range(rows))
        pairs: list[tuple[int, int]] = []
        for j in order:
            best: tuple[float, int] | None = None
            for i in range(rows):
                if i not in available:
                    continue
                if not _feasible(costs[i][j], distances[i][j], rewards[j],
                                 unreachable, penalties[i][j]):
                    continue
                candidate = (bids[i][j], i)
                if best is None or candidate < best:
                    best = candidate
            if best is None:
                continue
            available.remove(best[1])
            pairs.append((best[1], j))
        return pairs


class ContractNetAssignmentPolicy:
    """Iterative contract net with per-task lowest-bid award and profit choice."""

    def solve(
        self, costs: list[list[int]],
        context: Mapping[str, Any] | None = None,
    ) -> list[tuple[int, int]]:
        rows, cols = _shape(costs)
        if not rows or not cols:
            return []
        distances, bids, rewards, _, unreachable, _, penalties, effective = (
            _adjusted_bids(costs, context, rows, cols))
        remaining_drones = set(range(rows))
        remaining_tasks = set(range(cols))
        pairs: list[tuple[int, int]] = []
        while remaining_drones and remaining_tasks:
            proposals: dict[int, list[tuple[float, int]]] = {}
            for i in sorted(remaining_drones):
                preference: tuple[Any, ...] | None = None
                choice: int | None = None
                for j in sorted(remaining_tasks):
                    if not _feasible(costs[i][j], distances[i][j], rewards[j],
                                     unreachable, penalties[i][j]):
                        continue
                    bid = bids[i][j]
                    if rewards[j] > 0:
                        profit = effective[i][j] - distances[i][j]
                        key = (0, -profit, bid, j)
                    else:
                        key = (1, bid, j)
                    if preference is None or key < preference:
                        preference, choice = key, j
                if choice is not None:
                    proposals.setdefault(choice, []).append((bids[i][choice], i))
            if not proposals:
                break
            awards = []
            for j in sorted(proposals):
                bid, i = min(proposals[j], key=lambda item: (item[0], item[1]))
                awards.append((i, j))
            for i, j in sorted(awards):
                remaining_drones.discard(i)
                remaining_tasks.discard(j)
                pairs.append((i, j))
        return pairs


__all__ = [
    "AuctionAssignmentPolicy",
    "ContractNetAssignmentPolicy",
    "DEFAULT_REPUTATION",
    "MAX_REPUTATION_PENALTY",
    "REPUTATION_BASE",
    "REPUTATION_HISTORY_WEIGHT",
    "effective_rewards",
    "expected_late_penalty",
    "expected_penalty_matrix",
    "reputation_adjusted_bid",
    "reputation_scores",
]
