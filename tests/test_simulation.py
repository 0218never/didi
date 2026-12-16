import unittest

from drone_swarm_sim.dispatch import _hungarian
from drone_swarm_sim.grid import Grid
from drone_swarm_sim.models import Drone, SimulationConfig, Task
from drone_swarm_sim.planner import plan_fleet
from drone_swarm_sim.simulation import run_simulation


class SimulationTests(unittest.TestCase):
    def test_hungarian_rectangular_assignment(self):
        self.assertEqual(sum([[0, 1], [1, 0]][r][c] for r, c in _hungarian([[0, 5, 9], [5, 0, 9]])), 0)

    def test_space_time_plans_avoid_vertex_and_edge_conflicts(self):
        grid = Grid(5, 3)
        drones = [Drone(0, (0, 1), task_id=0, picked_up=True),
                  Drone(1, (4, 1), task_id=1, picked_up=True)]
        tasks = {
            0: Task(0, 0, (0, 1), (4, 1), assigned_time=0, drone_id=0),
            1: Task(1, 0, (4, 1), (0, 1), assigned_time=0, drone_id=1),
        }
        failed, plans = plan_fleet(drones, tasks, grid, 0, 24)
        self.assertFalse(failed)
        self.assertEqual(plans[0][-1], (4, 1))
        self.assertEqual(plans[1][-1], (0, 1))
        for t in range(25):
            positions = [plans[d.drone_id][t] for d in drones]
            self.assertEqual(len(positions), len(set(positions)))
            if t:
                self.assertFalse(
                    plans[0][t - 1] == plans[1][t]
                    and plans[1][t - 1] == plans[0][t]
                    and plans[0][t - 1] != plans[0][t]
                )

    def test_unresolvable_corridor_waits_remain_collision_free(self):
        grid = Grid(2, 1)
        drones = [Drone(0, (0, 0), task_id=0, picked_up=True), Drone(1, (1, 0), task_id=1, picked_up=True)]
        tasks = {
            0: Task(0, 0, (0, 0), (1, 0), assigned_time=0, drone_id=0),
            1: Task(1, 0, (1, 0), (0, 0), assigned_time=0, drone_id=1),
        }
        failed, plans = plan_fleet(drones, tasks, grid, 0, 8)
        self.assertEqual(failed, {0, 1})
        for t in range(9):
            positions = [plans[d.drone_id][t] for d in drones]
            self.assertEqual(len(positions), len(set(positions)))

    def test_seeded_run_is_repeatable_and_metrics_are_bounded(self):
        config = SimulationConfig(ticks=70, arrival_rate=0.15, seed=31)
        first = run_simulation(config)
        second = run_simulation(config)
        self.assertEqual(first["summary"], second["summary"])
        self.assertEqual(first["tasks"], second["tasks"])
        efficiency = first["summary"]["path_efficiency"]
        if efficiency is not None:
            self.assertGreaterEqual(efficiency, 0)
            self.assertLessEqual(efficiency, 1)
        self.assertEqual(first["summary"]["trajectory_conflicts"], 0)


if __name__ == "__main__":
    unittest.main()

