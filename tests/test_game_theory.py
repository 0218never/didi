from types import SimpleNamespace
import unittest

import run_launcher
from drone_swarm_sim.game_theory import StableMatchingAssignmentPolicy
from drone_swarm_sim.grid import Grid
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.policies import (
    assignment_policy_names,
    get_assignment_policy,
)
from drone_swarm_sim.session import SimulationEngine
from drone_swarm_sim.urban import UrbanScene
from drone_swarm_sim.urban_session import UrbanSimulationEngine


def _context(costs, *, distances=None, rewards=None, priorities=None,
             unreachable=10**6, drone_ids=None, task_ids=None):
    rows, cols = len(costs), len(costs[0])
    if drone_ids is None:
        drone_ids = list(range(rows))
    if task_ids is None:
        task_ids = list(range(cols))
    return {
        "mode": "2d",
        "distances": [list(row) for row in (costs if distances is None else distances)],
        "rewards": [0.0] * cols if rewards is None else list(rewards),
        "priorities": [0] * cols if priorities is None else list(priorities),
        "unreachable": unreachable,
        "idle_drones": [SimpleNamespace(drone_id=d) for d in drone_ids],
        "waiting_tasks": [SimpleNamespace(task_id=t) for t in task_ids],
    }


class StableMatchingPolicyTests(unittest.TestCase):
    def setUp(self):
        self.policy = StableMatchingAssignmentPolicy()

    def test_basic_deferred_acceptance_is_deterministic_and_duplicate_free(self):
        costs = [[1, 2], [2, 1]]
        first = self.policy.solve(costs, _context(costs))
        second = self.policy.solve(costs, _context(costs))
        self.assertEqual(first, [(0, 0), (1, 1)])
        self.assertEqual(first, second)
        # Context is optional and falls back to the cost matrix.
        self.assertEqual(self.policy.solve(costs), [(0, 0), (1, 1)])
        for pairs in (first,):
            self.assertEqual(len({i for i, _ in pairs}), len(pairs))
            self.assertEqual(len({j for _, j in pairs}), len(pairs))

    def test_priority_ordering_differs_from_greedy_cost_order(self):
        # Task 1 has higher priority, so both drones prefer it even though task
        # 0 is cheaper for drone 0. Greedy (cost only) takes the cheapest edge.
        costs = [[1, 3], [2, 10]]
        context = _context(costs, priorities=[0, 1])
        self.assertEqual(self.policy.solve(costs, context), [(0, 1), (1, 0)])
        self.assertEqual(
            get_assignment_policy("greedy").solve(costs, context),
            [(0, 0), (1, 1)])

    def test_profit_ordering_and_reward_feasibility(self):
        # Single drone: higher profit wins even with a longer pickup distance.
        costs = [[1, 2]]
        pairs = self.policy.solve(costs, _context(costs, rewards=[0.0, 10.0]))
        self.assertEqual(pairs, [(0, 1)])

        # A positive reward below the pickup distance makes an edge infeasible;
        # reward == 0 keeps cost-only behavior; profit zero remains feasible.
        self.assertEqual(
            self.policy.solve([[5]], _context([[5]], rewards=[1.0])), [])
        self.assertEqual(
            self.policy.solve([[5]], _context([[5]], rewards=[5.0])), [(0, 0)])
        self.assertEqual(
            self.policy.solve([[5]], _context([[5]], rewards=[0.0])), [(0, 0)])
        self.assertEqual(self.policy.solve([[5]], None), [(0, 0)])

    def test_unreachable_edges_are_excluded(self):
        unreachable = 100
        costs = [[unreachable, 5], [3, 4]]
        self.assertEqual(
            self.policy.solve(
                costs,
                _context(costs, rewards=[0.0, 0.0], unreachable=unreachable)),
            [(0, 1), (1, 0)])
        # The distance matrix sentinel also removes an otherwise cheap edge.
        distances = [[unreachable, 2], [3, 4]]
        self.assertEqual(
            self.policy.solve(
                [[1, 2], [3, 4]],
                _context([[1, 2], [3, 4]], distances=distances,
                         unreachable=unreachable)),
            [(0, 1), (1, 0)])

    def test_context_ids_break_ties(self):
        # Equal distances: task ids decide the drone's choice (task id 3 first).
        costs = [[1, 1]]
        self.assertEqual(
            self.policy.solve(costs, _context(costs, task_ids=[5, 3])),
            [(0, 1)])
        # Equal distances: lower drone id wins the task's preference.
        costs = [[5], [5]]
        self.assertEqual(
            self.policy.solve(costs, _context(costs, drone_ids=[2, 1])),
            [(1, 0)])

    def test_absent_empty_and_malformed_contexts(self):
        self.assertEqual(self.policy.solve([], None), [])
        self.assertEqual(self.policy.solve([[]], None), [])
        self.assertEqual(self.policy.solve([[1]], None), [(0, 0)])
        self.assertEqual(self.policy.solve([[1]], {}), [(0, 0)])
        # Non-mapping or malformed shapes fall back safely instead of raising.
        self.assertEqual(self.policy.solve([[1]], []), [(0, 0)])
        malformed = {
            "distances": [[1, 2]],  # shape mismatches the 1x1 cost matrix
            "rewards": [1.0, 2.0],
            "priorities": "not-a-list",
            "unreachable": "not-a-number",
        }
        self.assertEqual(self.policy.solve([[1]], malformed), [(0, 0)])
        self.assertEqual(self.policy.solve([[1, 2], [3]], None), [])

    def test_2d_engine_integration(self):
        config = SimulationConfig(
            drone_count=2, arrival_rate=0, planning_horizon=24,
            queue_limit=4, max_wait=40, solver="stable_matching")
        engine = SimulationEngine(
            config, grid=Grid(8, 6), starts=[(0, 0), (0, 2)])
        engine.add_order((6, 0), (7, 0))
        engine.add_order((6, 2), (7, 2))
        for _ in range(20):
            engine.step()
        self.assertEqual(engine.result()["completed_tasks"], 2)
        assignments = [event for event in engine.event_log
                       if event["type"] == "order_assigned"]
        self.assertTrue(assignments)
        for event in assignments:
            self.assertIn(event["drone_id"], (0, 1))
            self.assertIn(event["task_id"], (0, 1))

    def test_3d_engine_integration(self):
        def build():
            config = SimulationConfig(
                drone_count=2, arrival_rate=0, planning_horizon=24,
                queue_limit=4, max_wait=40, solver="stable_matching")
            engine = UrbanSimulationEngine(
                UrbanScene(8, 6), config,
                starts=[(0, 0, 0), (0, 2, 0)], max_altitude_m=3)
            engine.add_order((0, 0, 0), (7, 0, 0), priority=1, reward=1000.0)
            for i in range(2):
                engine.add_order((1, i + 1, 0), (6, i + 1, 0), reward=1000.0)
            return engine

        first, second = build(), build()
        for engine in (first, second):
            for _ in range(30):
                engine.step()
        self.assertEqual(first.result()["completed_tasks"], 3)
        self.assertEqual(first.result()["trajectory_conflicts"], 0)
        self.assertEqual(first.result(), second.result())
        self.assertEqual(first.snapshot(), second.snapshot())
        self.assertEqual(first.event_log, second.event_log)
        self.assertEqual(first.snapshot()["planner"]["solver"], "stable_matching")

        # Every dispatch tick assigns each idle drone and task at most once.
        seen_drones, seen_tasks = set(), set()
        for event in first.event_log:
            if event["type"] in ("tick_completed",):
                seen_drones.clear()
                seen_tasks.clear()
            elif event["type"] == "order_assigned":
                self.assertNotIn(event["drone_id"], seen_drones)
                self.assertNotIn(event["task_id"], seen_tasks)
                seen_drones.add(event["drone_id"])
                seen_tasks.add(event["task_id"])

    def test_registry_launcher_and_default_solver(self):
        self.assertIn("stable_matching", assignment_policy_names())
        self.assertIsInstance(
            get_assignment_policy("stable_matching"),
            StableMatchingAssignmentPolicy)
        page = run_launcher.render_page()
        self.assertIn('<option value="stable_matching">', page)
        self.assertIn('<option value="python" selected>', page)
        self.assertEqual(SimulationConfig().solver, "python")
        command = run_launcher.build_command({})
        self.assertEqual(command[command.index("--solver") + 1], "python")


if __name__ == "__main__":
    unittest.main()
