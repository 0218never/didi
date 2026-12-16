import unittest

from drone_swarm_sim.grid import Grid
from drone_swarm_sim.models import SimulationConfig, Task
from drone_swarm_sim.simulation import run_simulation


class EngineTests(unittest.TestCase):
    def test_immediate_pickup_and_idle_yield(self):
        config = SimulationConfig(ticks=1, drone_count=2)
        request = Task(10, 0, (0, 0), (1, 0))
        result = run_simulation(config, grid=Grid(3, 1), starts=[(0, 0), (1, 0)], requests=[request])
        self.assertIsNone(request.assigned_time)
        self.assertEqual(result["tasks"][0]["pickup_time"], 0)
        self.assertEqual(result["tasks"][0]["completion_time"], 1)
        self.assertEqual(result["drones"][1]["final_position"], (2, 0))
        self.assertEqual(result["summary"]["trajectory_conflicts"], 0)

    def test_queue_expiration_and_recovery(self):
        config = SimulationConfig(ticks=3, drone_count=1, queue_limit=2, resume_at=0, max_wait=2)
        requests = [Task(i, t, (0, 0), (5, 0)) for i, t in enumerate([0, 0, 0, 1, 2])]
        result = run_simulation(config, grid=Grid(6, 1), starts=[(0, 0)], requests=requests)
        self.assertEqual([t["status"] for t in result["tasks"]],
                         ["delivering", "expired", "rejected", "rejected", "waiting"])
        for row in result["timeline"]:
            self.assertEqual(row["arrived"], sum(row[k] for k in
                             ("completed", "in_service", "waiting", "expired", "rejected")))

    def test_continuous_block_counts_once(self):
        config = SimulationConfig(ticks=5, drone_count=2)
        result = run_simulation(config, grid=Grid(2, 1), starts=[(0, 0), (1, 0)],
                                requests=[Task(4, 0, (0, 0), (1, 0))])
        self.assertEqual(result["summary"]["blocked_events"], 1)
        self.assertEqual(result["summary"]["route_planning_failures"], 5)

    def test_default_limit_and_unlimited_replay(self):
        requests = [Task(i, 0, (1, 0), (2, 0)) for i in range(5)]
        for limit, rejected in [(None, 3), (0, 0)]:
            config = SimulationConfig(ticks=1, drone_count=1, queue_limit=limit)
            result = run_simulation(config, grid=Grid(3, 1), requests=requests)
            self.assertEqual(result["summary"]["rejected_tasks"], rejected)
            self.assertEqual(result["summary"]["p95_pickup_response_time"], 1)

    def test_invalid_queue_options(self):
        for params in (dict(max_wait=0), dict(queue_limit=1, resume_at=1), dict(queue_limit=0, resume_at=1), dict(queue_limit=-1)):
            with self.assertRaises(ValueError):
                run_simulation(SimulationConfig(**params))
