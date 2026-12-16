from types import SimpleNamespace
import unittest

from drone_swarm_sim.market import (
    MAX_REPUTATION_PENALTY,
    reputation_adjusted_bid,
    reputation_scores,
)
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.policies import (
    assignment_policy_names,
    get_assignment_policy,
)
from drone_swarm_sim.urban import UrbanScene
from drone_swarm_sim.urban_session import UrbanSimulationEngine

MARKET_POLICIES = ("auction", "contract_net")


class _FakeTask:
    def __init__(self, drone_id, status):
        self.drone_id = drone_id
        self.status = status


def _context(costs, *, distances=None, rewards=None, priorities=None,
             unreachable=10**6, engine=None, drone_ids=None):
    rows, cols = len(costs), len(costs[0])
    if drone_ids is None:
        drone_ids = list(range(rows))
    return {
        "mode": "2d",
        "distances": [list(row) for row in (costs if distances is None else distances)],
        "rewards": [0.0] * cols if rewards is None else list(rewards),
        "priorities": [0] * cols if priorities is None else list(priorities),
        "unreachable": unreachable,
        "idle_drones": [SimpleNamespace(drone_id=d) for d in drone_ids],
        "engine": engine,
    }


class MarketPolicyTests(unittest.TestCase):
    def engine(self, solver="auction", count=2):
        config = SimulationConfig(drone_count=count, arrival_rate=0,
                                  planning_horizon=24, queue_limit=4,
                                  max_wait=40, solver=solver)
        return UrbanSimulationEngine(
            UrbanScene(8, 6), config,
            starts=[(0, i * 2, 0) for i in range(count)], max_altitude_m=3)

    def trace(self, engine):
        engine.add_order((0, 0, 0), (7, 0, 0))
        for i in range(2):
            engine.add_order((1, i + 1, 0), (6, i + 1, 0))
        for _ in range(30):
            engine.step()

    def orders(self, engine):
        return {order["task_id"]: order for order in engine.snapshot()["orders"]}

    def test_policy_names_are_registered(self):
        names = assignment_policy_names()
        for name in MARKET_POLICIES:
            self.assertIn(name, names)

    def test_direct_solve_returns_valid_matching(self):
        costs = [[1, 2, 3], [4, 1, 2]]
        for name in MARKET_POLICIES:
            pairs = get_assignment_policy(name).solve(
                costs, _context(costs, priorities=[1, 0, 1]))
            self.assertTrue(pairs)
            self.assertEqual(len({i for i, _ in pairs}), len(pairs))
            self.assertEqual(len({j for _, j in pairs}), len(pairs))
            for i, j in pairs:
                self.assertLess(costs[i][j], 10**6)

    def test_direct_solve_skips_unreachable_and_unprofitable_pairs(self):
        unreachable = 100
        costs = [[unreachable, 5], [3, 4]]
        for name in MARKET_POLICIES:
            pairs = get_assignment_policy(name).solve(
                costs,
                _context(costs, rewards=[0.0, 1.0], unreachable=unreachable))
            self.assertEqual(pairs, [(1, 0)])
            # A positive reward below the pickup bid makes the only task
            # unprofitable for every drone; a zero reward stays cost-only.
            self.assertEqual(
                get_assignment_policy(name).solve(
                    costs,
                    _context(costs, rewards=[0.0, 1.0],
                             priorities=[1, 0], unreachable=unreachable)),
                [(1, 0)])
            self.assertEqual(
                get_assignment_policy(name).solve(
                    [[unreachable]],
                    _context([[unreachable]], rewards=[0.0],
                             unreachable=unreachable)),
                [])
            self.assertEqual(
                get_assignment_policy(name).solve(
                    [[5]],
                    _context([[5]], rewards=[1.0], unreachable=unreachable)),
                [])
            self.assertEqual(
                get_assignment_policy(name).solve(
                    [[5]],
                    _context([[5]], rewards=[0.0], unreachable=unreachable)),
                [(0, 0)])

    def test_profit_filtering_through_engine(self):
        for name in MARKET_POLICIES:
            with self.subTest(policy=name):
                engine = self.engine(name, count=1)
                unprofitable = engine.add_order(
                    (7, 0, 0), (7, 5, 0), priority=2, reward=0.01)
                profitable = engine.add_order(
                    (1, 0, 0), (2, 0, 0), priority=0, reward=100.0)
                engine.step()
                orders = self.orders(engine)
                self.assertEqual(orders[unprofitable]["status"], "waiting")
                self.assertNotEqual(orders[profitable]["status"], "waiting")
                self.assertEqual(engine.snapshot()["waiting"], [unprofitable])

                # The reward field, not priority alone, decides feasibility.
                engine = self.engine(name, count=1)
                rewarded = engine.add_order(
                    (7, 0, 0), (7, 5, 0), priority=2, reward=1000.0)
                cheap = engine.add_order(
                    (1, 0, 0), (2, 0, 0), priority=0, reward=100.0)
                engine.step()
                orders = self.orders(engine)
                self.assertNotEqual(orders[rewarded]["status"], "waiting")
                self.assertEqual(orders[cheap]["status"], "waiting")

    def test_zero_default_reward_is_cost_only(self):
        for name in MARKET_POLICIES:
            with self.subTest(policy=name):
                engine = self.engine(name, count=1)
                task_id = engine.add_order((7, 0, 0), (7, 5, 0), priority=0)
                engine.step()
                self.assertEqual(self.orders(engine)[task_id]["reward"], 0.0)
                self.assertNotEqual(
                    self.orders(engine)[task_id]["status"], "waiting")

    def test_policies_are_deterministic_and_conflict_free(self):
        for name in MARKET_POLICIES:
            with self.subTest(policy=name):
                first, second = self.engine(name), self.engine(name)
                for engine in (first, second):
                    self.trace(engine)
                self.assertEqual(first.result()["completed_tasks"], 3)
                self.assertEqual(first.result()["trajectory_conflicts"], 0)
                self.assertEqual(first.result(), second.result())
                self.assertEqual(first.snapshot(), second.snapshot())
                self.assertEqual(first.event_log, second.event_log)

    def test_auction_differs_from_default_python_on_crafted_case(self):
        # The high-priority order grabs its cheap drone, forcing the other
        # order onto an expensive drone; minimum-total-cost Hungarian differs.
        costs = [[1, 1], [2, 100]]
        context = _context(costs, priorities=[1, 0])
        default = get_assignment_policy("python").solve(costs, context)
        auction = get_assignment_policy("auction").solve(costs, context)
        self.assertEqual(default, [(1, 0), (0, 1)])
        self.assertEqual(auction, [(0, 0), (1, 1)])
        self.assertNotEqual(default, auction)

    def test_reputation_helper_and_bid_penalty(self):
        tasks = {
            0: _FakeTask(0, "completed"),
            1: _FakeTask(0, "completed"),
            2: _FakeTask(1, "completed"),
            3: _FakeTask(1, "cancelled"),
            4: _FakeTask(1, "expired"),
            5: _FakeTask(1, "waiting"),
        }
        engine = SimpleNamespace(_tasks=tasks)
        context = {
            "idle_drones": [SimpleNamespace(drone_id=0),
                            SimpleNamespace(drone_id=1),
                            SimpleNamespace(drone_id=2)],
            "engine": engine,
        }
        scores = reputation_scores(context)
        self.assertEqual(scores, [1.0, 0.625, 1.0])
        self.assertEqual(reputation_adjusted_bid(10, 1.0), 10.0)
        self.assertAlmostEqual(reputation_adjusted_bid(10, 0.5),
                               10 * (1 + MAX_REPUTATION_PENALTY * 0.5))
        # No engine, or an engine without tasks, yields no penalty.
        self.assertEqual(reputation_scores({"idle_drones": [
            SimpleNamespace(drone_id=0)]}), [1.0])
        self.assertEqual(reputation_scores({"engine": SimpleNamespace()}),
                         [])

        # Equal raw bids: the drone with poor history loses to the good one,
        # even when it has the lower row index.
        costs = [[5], [5]]
        profitable = _context(costs, engine=engine, drone_ids=[1, 0])
        for name in MARKET_POLICIES:
            self.assertEqual(
                get_assignment_policy(name).solve(costs, profitable), [(1, 0)])


if __name__ == "__main__":
    unittest.main()
