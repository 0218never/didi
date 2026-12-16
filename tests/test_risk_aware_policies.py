from types import SimpleNamespace
import unittest
from unittest.mock import patch

from drone_swarm_sim.grid import Grid
from drone_swarm_sim.market import (
    effective_rewards,
    expected_late_penalty,
    expected_penalty_matrix,
)
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.policies import get_assignment_policy
from drone_swarm_sim.session import SimulationEngine
from drone_swarm_sim.urban import UrbanScene
from drone_swarm_sim.urban_session import UrbanSimulationEngine

RISK_POLICIES = ("auction", "contract_net", "stable_matching")


def _context(costs, *, distances=None, rewards=None, priorities=None,
             unreachable=10**6, drone_ids=None, task_ids=None,
             delivery_distances=None, remaining_ticks=None,
             late_penalties=None):
    rows, cols = len(costs), len(costs[0])
    if drone_ids is None:
        drone_ids = list(range(rows))
    if task_ids is None:
        task_ids = list(range(cols))
    context = {
        "mode": "2d",
        "distances": [
            list(row) for row in (costs if distances is None else distances)
        ],
        "rewards": [0.0] * cols if rewards is None else list(rewards),
        "priorities": [0] * cols if priorities is None else list(priorities),
        "unreachable": unreachable,
        "idle_drones": [SimpleNamespace(drone_id=d) for d in drone_ids],
        "waiting_tasks": [
            SimpleNamespace(task_id=t) for t in task_ids
        ],
    }
    if delivery_distances is not None:
        context["delivery_distances"] = list(delivery_distances)
    if remaining_ticks is not None:
        context["remaining_ticks"] = list(remaining_ticks)
    if late_penalties is not None:
        context["late_penalties"] = list(late_penalties)
    return context


class RiskHelperTests(unittest.TestCase):
    def test_expected_penalty_strict_deadline_boundary_and_missing_data(self):
        # duration == remaining is on time; strictly greater is late.
        self.assertEqual(expected_late_penalty(2, 3, 5, 7.0), 0.0)
        self.assertEqual(expected_late_penalty(2, 3, 4, 7.0), 7.0)
        self.assertEqual(expected_late_penalty(0, 0, -1, 7.0), 7.0)
        # Missing delivery, remaining time, non-positive penalty, or an
        # unreachable sentinel all disable the risk estimate.
        self.assertEqual(expected_late_penalty(2, None, 1, 7.0), 0.0)
        self.assertEqual(expected_late_penalty(2, 3, None, 7.0), 0.0)
        self.assertEqual(expected_late_penalty(2, 3, 1, 0.0), 0.0)
        self.assertEqual(
            expected_late_penalty(2, 10, 1, 7.0, unreachable=10), 0.0)
        self.assertEqual(
            expected_late_penalty(10, 3, 1, 7.0, unreachable=10), 0.0)
        self.assertEqual(expected_late_penalty("bad", 3, 1, 7.0), 0.0)

    def test_risk_matrices_missing_delivery_and_cost_only_zero_reward(self):
        costs = [[1, 2], [3, 4]]
        context = _context(
            costs, rewards=[10.0, 0.0],
            delivery_distances=[5, 10],
            remaining_ticks=[5, 5],
            late_penalties=[4.0, 9.0])
        # Every pair is late; task 1 still computes a penalty even though its
        # reward is zero, while effective_rewards keeps zero rewards cost-only.
        self.assertEqual(
            expected_penalty_matrix(costs, context),
            [[4.0, 9.0], [4.0, 9.0]])
        self.assertEqual(
            effective_rewards(costs, context),
            [[6.0, 0.0], [6.0, 0.0]])

        # Missing delivery distances or remaining ticks disable risk entirely.
        missing_delivery = _context(
            costs, rewards=[10.0, 0.0],
            remaining_ticks=[0, 0], late_penalties=[99.0, 99.0])
        self.assertEqual(
            expected_penalty_matrix(costs, missing_delivery),
            [[0.0, 0.0], [0.0, 0.0]])
        self.assertEqual(
            effective_rewards(costs, missing_delivery),
            [[10.0, 0.0], [10.0, 0.0]])
        missing_remaining = _context(
            costs, rewards=[10.0, 10.0],
            delivery_distances=[5, 5], late_penalties=[99.0, 99.0])
        self.assertEqual(
            expected_penalty_matrix(costs, missing_remaining),
            [[0.0, 0.0], [0.0, 0.0]])


class RiskAwarePolicyTests(unittest.TestCase):
    def test_late_penalty_makes_high_reward_pair_infeasible(self):
        costs = [[1, 5]]
        base = {
            "rewards": [100.0, 10.0],
            "priorities": [0, 0],
            "task_ids": [0, 1],
            "delivery_distances": [100, 1],
            "remaining_ticks": [5, 20],
        }
        # Without a penalty the high-reward task wins under every policy.
        no_risk = _context(costs, **base)
        for name in RISK_POLICIES:
            with self.subTest(policy=name, case="no_penalty"):
                self.assertEqual(
                    get_assignment_policy(name).solve(costs, no_risk),
                    [(0, 0)])
        # A zero penalty reproduces exactly the same choice.
        zero_risk = _context(costs, late_penalties=[0.0, 0.0], **base)
        for name in RISK_POLICIES:
            with self.subTest(policy=name, case="zero_penalty"):
                self.assertEqual(
                    get_assignment_policy(name).solve(costs, zero_risk),
                    [(0, 0)])
        # The expected penalty exceeds the reward, making task 0 infeasible;
        # the on-time alternative task 1 is chosen instead.
        risky = _context(costs, late_penalties=[150.0, 0.0], **base)
        for name in RISK_POLICIES:
            with self.subTest(policy=name, case="penalized"):
                self.assertEqual(
                    get_assignment_policy(name).solve(costs, risky),
                    [(0, 1)])

    def test_penalty_can_reorder_profitable_choices(self):
        costs = [[1, 2]]
        context = _context(
            costs, rewards=[100.0, 50.0], priorities=[0, 0],
            delivery_distances=[10, 1], remaining_ticks=[5, 20],
            late_penalties=[80.0, 0.0])
        # Task 0 stays feasible but its risk-adjusted profit (19) falls below
        # task 1's on-time profit (48), so profit-sorting policies prefer task 1.
        for name in ("contract_net", "stable_matching"):
            with self.subTest(policy=name):
                self.assertEqual(
                    get_assignment_policy(name).solve(costs, context),
                    [(0, 1)])
        # The auction sorts tasks by priority and picks the lowest bid among
        # feasible drones, so a still-feasible task 0 keeps its by-rule win.
        self.assertEqual(
            get_assignment_policy("auction").solve(costs, context),
            [(0, 0)])

    def test_zero_reward_remains_cost_only_with_late_risk_data(self):
        costs = [[5]]
        context = _context(
            costs, rewards=[0.0], delivery_distances=[100],
            remaining_ticks=[0], late_penalties=[1000.0])
        for name in RISK_POLICIES:
            with self.subTest(policy=name):
                self.assertEqual(
                    get_assignment_policy(name).solve(costs, context),
                    [(0, 0)])

    def test_missing_delivery_distance_disables_risk_adjustment(self):
        costs = [[5]]
        context = _context(
            costs, rewards=[10.0], remaining_ticks=[0],
            late_penalties=[1000.0])
        for name in RISK_POLICIES:
            with self.subTest(policy=name):
                self.assertEqual(
                    get_assignment_policy(name).solve(costs, context),
                    [(0, 0)])


class DeliveryDistanceContextTests(unittest.TestCase):
    def test_3d_dispatch_context_includes_delivery_distances(self):
        from drone_swarm_sim import urban_session
        config = SimulationConfig(
            drone_count=1, arrival_rate=0, planning_horizon=24,
            queue_limit=4, max_wait=40)
        engine = UrbanSimulationEngine(
            UrbanScene(8, 6), config, starts=[(0, 0, 0)], max_altitude_m=3)
        engine.add_order((1, 0, 0), (4, 0, 0), reward=3.0,
                         deadline_ticks=5, late_penalty=1.5)
        engine._apply()
        captured = {}
        real_solve = urban_session._solve

        def capture(costs, solver, context=None):
            captured.update(context)
            return real_solve(costs, solver, context)

        with patch("drone_swarm_sim.urban_session._solve", side_effect=capture):
            engine._dispatch()
        self.assertIn("delivery_distances", captured)
        self.assertEqual(captured["delivery_distances"], [3])
        for key in ("mode", "engine", "tick", "planner", "idle_drones",
                    "orders", "unreachable", "urgency_weight", "distances",
                    "rewards", "priorities", "deadline_ticks", "deadlines",
                    "remaining_ticks", "late_penalties", "weights"):
            self.assertIn(key, captured)

    def test_2d_dispatch_context_includes_delivery_distances(self):
        from drone_swarm_sim import dispatch
        config = SimulationConfig(
            width=8, height=6, drone_count=1, arrival_rate=0,
            planning_horizon=24, queue_limit=4, max_wait=40)
        engine = SimulationEngine(
            config, grid=Grid(8, 6), starts=[(0, 0)])
        engine.add_order((0, 0), (3, 0), reward=3.0,
                         deadline_ticks=5, late_penalty=1.5)
        captured = {}
        real_solve = dispatch._solve

        def capture(costs, solver, context=None):
            captured.update(context)
            return real_solve(costs, solver, context)

        with patch("drone_swarm_sim.dispatch._solve", side_effect=capture):
            engine.step()
        self.assertIn("delivery_distances", captured)
        self.assertEqual(captured["delivery_distances"], [3])
        for key in ("mode", "grid", "now", "idle_drones", "waiting_tasks",
                    "unreachable", "discounts", "distances", "rewards",
                    "priorities", "deadline_ticks", "deadlines",
                    "remaining_ticks", "late_penalties"):
            self.assertIn(key, captured)


if __name__ == "__main__":
    unittest.main()
