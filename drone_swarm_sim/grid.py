"""Two-dimensional four-connected grid and shortest-path utilities."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from functools import lru_cache
from typing import Callable

from .models import Position


@dataclass(frozen=True, eq=False, init=False)
class Grid:
    width: int
    height: int
    obstacles: frozenset[Position]
    _adjacency: dict[Position, tuple[Position, ...]] = field(repr=False)
    _distances: Callable[[Position], dict[Position, int]] = field(repr=False)

    def __init__(self, width: int, height: int, obstacles: set[Position] | None = None):
        object.__setattr__(self, "width", width)
        object.__setattr__(self, "height", height)
        object.__setattr__(self, "obstacles", frozenset(obstacles or ()))
        object.__setattr__(self, "_adjacency", {})
        object.__setattr__(self, "_distances", lru_cache(maxsize=128)(self._bfs))

    def contains(self, position: Position) -> bool:
        x, y = position
        return 0 <= x < self.width and 0 <= y < self.height

    def is_free(self, position: Position) -> bool:
        return self.contains(position) and position not in self.obstacles

    def neighbors(self, position: Position, allow_wait: bool = False) -> list[Position]:
        result = list(self._edges(position))
        if allow_wait and self.is_free(position):
            result.append(position)
        return result

    def _edges(self, position: Position) -> tuple[Position, ...]:
        if position not in self._adjacency:
            x, y = position
            candidates = [(x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)]
            self._adjacency[position] = tuple(p for p in candidates if self.is_free(p))
        return self._adjacency[position]

    def _bfs(self, start: Position) -> dict[Position, int]:
        distances = {start: 0}
        queue = deque([start])
        while queue:
            current = queue.popleft()
            for neighbor in self._edges(current):
                if neighbor not in distances:
                    distances[neighbor] = distances[current] + 1
                    queue.append(neighbor)
        return distances

    def distance(self, start: Position, goal: Position) -> int | None:
        """Reuse a bounded per-grid cache of single-source distance maps."""
        if not self.is_free(start) or not self.is_free(goal):
            return None
        if not self.obstacles:
            return abs(start[0] - goal[0]) + abs(start[1] - goal[1])
        return self._distances(start).get(goal)

    def shortest_path(self, start: Position, goal: Position) -> list[Position] | None:
        if not self.is_free(start) or not self.is_free(goal):
            return None
        if start == goal:
            return [start]
        queue = deque([start])
        parent: dict[Position, Position | None] = {start: None}
        while queue:
            current = queue.popleft()
            for neighbor in self.neighbors(current):
                if neighbor in parent:
                    continue
                parent[neighbor] = current
                if neighbor == goal:
                    path = [goal]
                    while path[-1] != start:
                        path.append(parent[path[-1]])  # type: ignore[arg-type]
                    path.reverse()
                    return path
                queue.append(neighbor)
        return None


def demo_grid(width: int, height: int) -> Grid:
    """Create a connected map with a wall and two passages for routing tests."""
    if width < 7 or height < 5:
        return Grid(width, height)
    wall_x = width // 2
    gate_a, gate_b = height // 3, (2 * height) // 3
    obstacles = {
        (wall_x, y)
        for y in range(1, height - 1)
        if y not in (gate_a, gate_b)
    }
    return Grid(width, height, obstacles)

