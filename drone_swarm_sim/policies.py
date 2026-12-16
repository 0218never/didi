"""Explicit extension registries for assignment, admission and 3D fleet policies.

Built-in policies preserve the historical ``python``, ``greedy`` and optional
``scipy`` solvers, the ``hysteresis`` admission policy and the
``space_time_astar`` fleet planner, plus the optional ``prioritized_astar``
alternative. Additional policies may be registered by plugins imported through
``--plugin-module``; session replay requires the same named policy to be
registered again.
"""
from __future__ import annotations

from typing import Any, Mapping, Protocol, runtime_checkable

from .dispatch import _hungarian


@runtime_checkable
class AssignmentPolicy(Protocol):
    """Maps a cost matrix to (row, column) matches.

    The optional ``context`` is read-only by convention and lets custom policies
    use different dispatch criteria. Built-in policies ignore it. The 2D
    dispatcher supplies ``mode``, ``grid``, ``now``, ``idle_drones``,
    ``waiting_tasks``, ``unreachable`` and ``discounts``; the 3D engine supplies
    ``mode``, ``engine``, ``tick``, ``planner``, ``idle_drones``, ``orders``,
    ``unreachable`` and ``urgency_weight``.
    """

    def solve(self, costs: list[list[int]],
              context: Mapping[str, Any] | None = None) -> list[tuple[int, int]]:
        ...


@runtime_checkable
class AdmissionPolicy(Protocol):
    """Decides whether the next 3D order is admitted and the pause state."""

    def decide(self, waiting: int, limit: int, resume_at: int,
               paused: bool) -> tuple[bool, bool]:
        ...


@runtime_checkable
class FleetPlanner(Protocol):
    """Plans collision-aware routes for a fleet with a horizon and budget."""

    def plan(self, planner, requests, *, horizon: int, blocked=(),
             blocked_by_tick=None, max_expansions: int = 50000,
             minimum_separation_m: float = 0., stats=None, heuristic=None):
        ...


_assignment_policies: dict[str, AssignmentPolicy] = {}
_admission_policies: dict[str, AdmissionPolicy] = {}
_fleet_planners: dict[str, FleetPlanner] = {}


def _validate_name(name: object, kind: str) -> None:
    if not isinstance(name, str) or not name:
        raise ValueError(f"{kind} name must be a nonempty string")


def register_assignment_policy(name: str, policy: AssignmentPolicy) -> None:
    """Register an assignment policy under a nonempty name."""
    _validate_name(name, "assignment policy")
    if not callable(getattr(policy, "solve", None)):
        raise TypeError("assignment policy must provide a callable solve() method")
    _assignment_policies[name] = policy


def unregister_assignment_policy(name: str) -> None:
    if not isinstance(name, str):
        raise ValueError("Unknown assignment solver")
    try:
        del _assignment_policies[name]
    except KeyError:
        raise ValueError("Unknown assignment solver") from None


def get_assignment_policy(name: str) -> AssignmentPolicy:
    if not isinstance(name, str) or name not in _assignment_policies:
        raise ValueError("Unknown assignment solver")
    return _assignment_policies[name]


def assignment_policy_names() -> list[str]:
    return list(_assignment_policies)


def register_admission_policy(name: str, policy: AdmissionPolicy) -> None:
    """Register an admission policy under a nonempty name."""
    _validate_name(name, "admission policy")
    if not callable(getattr(policy, "decide", None)):
        raise TypeError("admission policy must provide a callable decide() method")
    _admission_policies[name] = policy


def unregister_admission_policy(name: str) -> None:
    if not isinstance(name, str):
        raise ValueError("Unknown admission policy")
    try:
        del _admission_policies[name]
    except KeyError:
        raise ValueError("Unknown admission policy") from None


def get_admission_policy(name: str) -> AdmissionPolicy:
    if not isinstance(name, str) or name not in _admission_policies:
        raise ValueError("Unknown admission policy")
    return _admission_policies[name]


def admission_policy_names() -> list[str]:
    return list(_admission_policies)


def register_fleet_planner(name: str, planner: FleetPlanner) -> None:
    """Register a fleet planner under a nonempty name."""
    _validate_name(name, "fleet planner")
    if not callable(getattr(planner, "plan", None)):
        raise TypeError("fleet planner must provide a callable plan() method")
    _fleet_planners[name] = planner


def unregister_fleet_planner(name: str) -> None:
    if not isinstance(name, str):
        raise ValueError("Unknown fleet planner")
    try:
        del _fleet_planners[name]
    except KeyError:
        raise ValueError("Unknown fleet planner") from None


def get_fleet_planner(name: str) -> FleetPlanner:
    if not isinstance(name, str) or name not in _fleet_planners:
        raise ValueError("Unknown fleet planner")
    return _fleet_planners[name]


def fleet_planner_names() -> list[str]:
    return list(_fleet_planners)


class _PythonAssignmentPolicy:
    def solve(self, costs: list[list[int]],
              context: Mapping[str, Any] | None = None) -> list[tuple[int, int]]:
        return _hungarian(costs)


class _GreedyAssignmentPolicy:
    def solve(self, costs: list[list[int]],
              context: Mapping[str, Any] | None = None) -> list[tuple[int, int]]:
        pairs = []
        used_rows, used_cols = set(), set()
        edges = sorted((cost, i, j) for i, row in enumerate(costs) for j, cost in enumerate(row))
        for _, i, j in edges:
            if i not in used_rows and j not in used_cols:
                pairs.append((i, j))
                used_rows.add(i)
                used_cols.add(j)
        return pairs


class _ScipyAssignmentPolicy:
    def solve(self, costs: list[list[int]],
              context: Mapping[str, Any] | None = None) -> list[tuple[int, int]]:
        try:
            from scipy.optimize import linear_sum_assignment
        except ImportError as exc:
            raise RuntimeError("Install SciPy with python -m pip install -r requirements-scipy.txt") from exc
        rows, cols = linear_sum_assignment(costs)
        return list(zip(rows.tolist(), cols.tolist()))


class _HysteresisAdmissionPolicy:
    """High-water pause, low-water resume admission with the historical semantics."""

    def decide(self, waiting: int, limit: int, resume_at: int,
               paused: bool) -> tuple[bool, bool]:
        if paused and waiting <= resume_at:
            paused = False
        if paused or waiting >= limit:
            return (False, paused)
        return (True, waiting + 1 >= limit)


class _SpaceTimeAStarFleetPlanner:
    def plan(self, planner, requests, *, horizon: int, blocked=(),
             blocked_by_tick=None, max_expansions: int = 50000,
             minimum_separation_m: float = 0., stats=None, heuristic=None):
        from .voxel_fleet import plan_fleet_3d
        return plan_fleet_3d(planner, requests, horizon=horizon, blocked=blocked,
                             blocked_by_tick=blocked_by_tick,
                             max_expansions=max_expansions,
                             minimum_separation_m=minimum_separation_m,
                             stats=stats, heuristic=heuristic)


SPACE_TIME_ASTAR_PLANNER = _SpaceTimeAStarFleetPlanner()


class _PrioritizedSpaceTimeFleetPlanner:
    def plan(self, planner, requests, *, horizon: int, blocked=(),
             blocked_by_tick=None, max_expansions: int = 50000,
             minimum_separation_m: float = 0., stats=None, heuristic=None):
        from .prioritized_fleet import plan_fleet_prioritized
        return plan_fleet_prioritized(planner, requests, horizon=horizon,
                                      blocked=blocked,
                                      blocked_by_tick=blocked_by_tick,
                                      max_expansions=max_expansions,
                                      minimum_separation_m=minimum_separation_m,
                                      stats=stats, heuristic=heuristic)


PRIORITIZED_SPACE_TIME_ASTAR_PLANNER = _PrioritizedSpaceTimeFleetPlanner()

register_assignment_policy("python", _PythonAssignmentPolicy())
register_assignment_policy("greedy", _GreedyAssignmentPolicy())
register_assignment_policy("scipy", _ScipyAssignmentPolicy())
register_admission_policy("hysteresis", _HysteresisAdmissionPolicy())
register_fleet_planner("space_time_astar", SPACE_TIME_ASTAR_PLANNER)
register_fleet_planner("prioritized_astar", PRIORITIZED_SPACE_TIME_ASTAR_PLANNER)

try:
    from .ortools_policy import OrToolsAssignmentPolicy
except ImportError:
    pass
else:
    register_assignment_policy("ortools", OrToolsAssignmentPolicy())

# Optional market-based policies. They depend only on the standard library and
# are explicitly selected by name, so the default solver behavior is unchanged.
from .market import AuctionAssignmentPolicy, ContractNetAssignmentPolicy

register_assignment_policy("auction", AuctionAssignmentPolicy())
register_assignment_policy("contract_net", ContractNetAssignmentPolicy())

# Optional cooperative matching / game-theoretic policy. It depends only on the
# standard library and is explicitly selected by name.
from .game_theory import StableMatchingAssignmentPolicy

register_assignment_policy("stable_matching", StableMatchingAssignmentPolicy())
