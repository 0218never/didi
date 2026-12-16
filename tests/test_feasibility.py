import random
import unittest

from drone_swarm_sim.grid import Grid
from drone_swarm_sim.planner import plan_path


def distance(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def earliest_arrival(cells, start, goal, horizon, vertices, edges):
    """Breadth-first traversal by time layer, without heuristic or pruning."""
    layer = {start}
    for t in range(horizon + 1):
        if goal in layer and all((k, goal) not in vertices for k in range(t, horizon + 1)):
            return t
        # A visit must commit to holding the goal. Starting there may require departure.
        if t:
            layer.discard(goal)
        layer = {
            dest for src in layer for dest in cells
            if distance(src, dest) <= 1 and (t + 1, dest) not in vertices
            and (t + 1, dest, src) not in edges
        }
    return None


class FeasibilityTests(unittest.TestCase):
    def test_random_small_graphs_against_bfs(self):
        rng = random.Random(41731)
        for case in range(1000):
            width, height, horizon = rng.randint(2, 4), rng.randint(1, 4), rng.randint(1, 9)
            board = [(x, y) for x in range(width) for y in range(height)]
            start, goal = rng.choices(board, k=2)
            walls = {p for p in board if p not in (start, goal) and rng.random() < .2}
            cells = [p for p in board if p not in walls]
            vertices = {(t, p): 1 for t in range(1, horizon + 1) for p in cells if rng.random() < .15}
            edges = {(t, a, b): 1 for t in range(1, horizon + 1) for a in cells for b in cells
                     if distance(a, b) == 1 and rng.random() < .1}
            with self.subTest(case=case):
                expected = earliest_arrival(cells, start, goal, horizon, vertices, edges)
                route = plan_path(Grid(width, height, walls), start, goal, horizon, vertices, edges, 0)
                if expected is None:
                    self.assertIsNone(route)
                    continue
                self.assertIsNotNone(route)
                self.assertEqual(len(route), horizon + 1)
                self.assertEqual(route[0], start)
                self.assertNotIn(goal, route[1:expected])
                self.assertEqual(route[expected:], [goal] * (horizon + 1 - expected))
                for t, (src, dest) in enumerate(zip(route, route[1:]), 1):
                    self.assertIn(dest, cells)
                    self.assertLessEqual(distance(src, dest), 1)
                    self.assertNotIn((t, dest), vertices)
                    self.assertNotIn((t, dest, src), edges)
