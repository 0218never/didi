from importlib.util import find_spec
import unittest

from drone_swarm_sim.dispatch import assign_tasks
from drone_swarm_sim.grid import Grid
from drone_swarm_sim.models import Drone, Task


class DispatchTests(unittest.TestCase):
    def test_cache_and_unreachable_legs(self):
        grid = Grid(5, 3, {(2, y) for y in range(3)})
        for solver in ("python", "greedy"):
            tasks = [
                Task(1, 0, (3, 0), (4, 0)),
                Task(2, 0, (0, 0), (3, 0)),
                Task(3, 1, (1, 2), (0, 1)),
            ]
            result = assign_tasks([Drone(1, (0, 0))], tasks, grid, 21, solver)
            self.assertEqual(result, [(1, 3)])
            self.assertEqual(tasks[2].pickup_shortest_length, 3)
        self.assertEqual(grid._distances.cache_info().misses, 1)

    def cost(self, solver, drone_count, task_count):
        drones = [Drone(i, (x, 0)) for i, x in enumerate([3, 6, 9][:drone_count])]
        tasks = [Task(i, i, (x, 0), (0, 0)) for i, x in enumerate([4, 0, 8][:task_count])]
        result = assign_tasks(drones, tasks, Grid(10, 1), 20, solver)
        self.assertEqual(len(result), min(drone_count, task_count))
        return sum(tasks[j].pickup_shortest_length - (20 - j) for _, j in result)

    def test_greedy_baseline(self):
        self.assertEqual(self.cost("python", 2, 2), 5 - 39)
        self.assertEqual(self.cost("greedy", 2, 2), 7 - 39)

    @unittest.skipUnless(find_spec("scipy"), "optional SciPy dependency")
    def test_exact_solvers_agree(self):
        for n, m in [(2, 2), (2, 3), (3, 2)]:
            with self.subTest(drones=n, tasks=m):
                self.assertEqual(self.cost("python", n, m), self.cost("scipy", n, m))
