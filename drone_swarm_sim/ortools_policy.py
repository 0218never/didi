"""Optional assignment policy backed by Google OR-Tools CP-SAT.

The module requires the optional ``ortools`` distribution. Importing this
module fails with ``ImportError`` when it is not installed, which lets
``drone_swarm_sim.policies`` register the ``ortools`` policy only when the
dependency is available.
"""
from __future__ import annotations

from typing import Any, Mapping

from ortools.sat.python import cp_model


class OrToolsAssignmentPolicy:
    """Minimum-cost rectangular assignment using the CP-SAT solver."""

    def solve(self, costs: list[list[int]],
              context: Mapping[str, Any] | None = None) -> list[tuple[int, int]]:
        rows, cols = _validate_costs(costs)
        if rows == 0 or cols == 0:
            return []

        model = cp_model.CpModel()
        new_bool_var = getattr(model, "new_bool_var", None) or getattr(model, "NewBoolVar")
        add = getattr(model, "add", None) or getattr(model, "Add")
        minimize = getattr(model, "minimize", None) or getattr(model, "Minimize")

        variables = [
            [new_bool_var(f"x_{i}_{j}") for j in range(cols)]
            for i in range(rows)
        ]
        for i in range(rows):
            add(sum(variables[i]) <= 1)
        for j in range(cols):
            add(sum(variables[i][j] for i in range(rows)) <= 1)
        pairs_needed = min(rows, cols)
        add(sum(variables[i][j] for i in range(rows) for j in range(cols))
            == pairs_needed)
        minimize(sum(costs[i][j] * variables[i][j]
                     for i in range(rows) for j in range(cols)))

        solver = cp_model.CpSolver()
        solver.parameters.num_search_workers = 1
        solver.parameters.random_seed = 0
        solve = getattr(solver, "solve", None) or getattr(solver, "Solve")
        status = solve(model)
        if status != cp_model.OPTIMAL:
            status_name = getattr(solver, "status_name", None)
            name = status_name(status) if callable(status_name) else str(status)
            raise RuntimeError(f"CP-SAT did not find an optimal assignment: {name}")

        value = getattr(solver, "value", None) or getattr(solver, "Value")
        return [(i, j) for i in range(rows) for j in range(cols)
                if value(variables[i][j]) == 1]


def _validate_costs(costs: object) -> tuple[int, int]:
    """Validate a rectangular integer cost matrix and return (rows, cols)."""
    if not isinstance(costs, (list, tuple)):
        raise ValueError("costs must be a rectangular matrix of integers")
    if not costs:
        return 0, 0
    first = costs[0]
    if not isinstance(first, (list, tuple)):
        raise ValueError("costs must contain row sequences")
    cols = len(first)
    for row in costs:
        if not isinstance(row, (list, tuple)):
            raise ValueError("costs must contain row sequences")
        if len(row) != cols:
            raise ValueError("cost matrix must be rectangular with consistent row lengths")
        for cost in row:
            if type(cost) is not int:
                raise ValueError("cost matrix values must be integers")
    return len(costs), cols
