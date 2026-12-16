import json
import unittest

import run_launcher
from drone_swarm_sim import policies
from drone_swarm_sim.motion import minimum_segment_separation
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.prioritized_fleet import plan_fleet_prioritized
from drone_swarm_sim.urban import UrbanScene
from drone_swarm_sim.urban_session import UrbanSimulationEngine, segment_separation
from drone_swarm_sim.voxel_planner import Voxel3DPlanner


class PrioritizedFleetTests(unittest.TestCase):
    def planner(self, width=5, height=3, altitude=2):
        return Voxel3DPlanner(UrbanScene(width, height), max_altitude_m=altitude)

    def assert_safe(self, planner, requests, routes, horizon, *,
                    blocked=(), blocked_by_tick=None, minimum_separation_m=0.):
        blocked_by_tick = blocked_by_tick or {}
        actual = []
        for (start, goal), route in zip(requests, routes):
            if route is None:
                route = [start] * (horizon + 1)
            else:
                self.assertEqual(len(route), horizon + 1)
                self.assertEqual(route[0], start)
                self.assertEqual(route[-1], goal)
            for tick, position in enumerate(route):
                self.assertTrue(planner.in_bounds(position), position)
                self.assertFalse(planner.is_occupied(position, blocked), position)
                self.assertNotIn(position, blocked_by_tick.get(tick, ()))
            self.assertTrue(all(sum(abs(a[k] - b[k]) for k in range(3)) <= 1
                                for a, b in zip(route, route[1:])))
            actual.append(route)
        for tick in range(horizon + 1):
            self.assertEqual(len({route[tick] for route in actual}), len(actual))
            if tick:
                for i, a in enumerate(actual):
                    for b in actual[i + 1:]:
                        self.assertFalse(a[tick - 1] == b[tick] and a[tick] == b[tick - 1])
                        self.assertGreaterEqual(
                            minimum_segment_separation(a[tick - 1], a[tick],
                                                       b[tick - 1], b[tick]),
                            minimum_separation_m - 1e-10)

    def test_empty_requests(self):
        planner = self.planner()
        stats = {}
        self.assertEqual(plan_fleet_prioritized(planner, [], horizon=5, stats=stats), [])
        self.assertEqual(stats["search_expansions"], 0)
        self.assertEqual(stats["astar_searches"], 0)

    def test_single_route_is_deterministic_with_horizon_plus_one(self):
        planner = self.planner()
        requests = [((0, 0, 0), (3, 0, 0))]
        stats = {}
        first = plan_fleet_prioritized(planner, requests, horizon=6, stats=stats)
        second = plan_fleet_prioritized(planner, requests, horizon=6)
        self.assertEqual(first, second)
        self.assertIsNotNone(first[0])
        self.assertEqual(len(first[0]), 7)
        self.assertEqual(first[0][0], (0, 0, 0))
        self.assertEqual(first[0][-1], (3, 0, 0))
        self.assertEqual(first[0][1], (1, 0, 0))
        self.assertEqual(stats["astar_searches"], 1)
        self.assertGreater(stats["search_expansions"], 0)
        self.assert_safe(planner, requests, first, 6)

    def test_two_agent_conflict_respects_priority_and_is_safe(self):
        planner = self.planner()
        requests = [((0, 1, 0), (4, 1, 0)), ((4, 1, 0), (0, 1, 0))]
        routes = plan_fleet_prioritized(planner, requests, horizon=12)
        self.assertTrue(all(route is not None for route in routes))
        self.assert_safe(planner, requests, routes, 12)
        # The first request is planned as if alone; the second must detour.
        alone_first = plan_fleet_prioritized(planner, [requests[0]], horizon=12)
        alone_second = plan_fleet_prioritized(planner, [requests[1]], horizon=12)
        self.assertEqual(routes[0], alone_first[0])
        self.assertNotEqual(routes[1], alone_second[0])
        for tick in range(13):
            self.assertNotEqual(routes[0][tick], routes[1][tick])

    def test_failed_request_stays_stationary_and_later_route_avoids_start(self):
        planner = self.planner()
        requests = [((2, 1, 0), (4, 1, 0)), ((0, 1, 0), (4, 0, 0))]
        blocked = [(4, 1, 0)]
        stats = {}
        routes = plan_fleet_prioritized(planner, requests, horizon=10,
                                        blocked=blocked, stats=stats)
        self.assertIsNone(routes[0])
        self.assertIsNotNone(routes[1])
        self.assertNotIn((2, 1, 0), routes[1])
        self.assertEqual(stats["prioritized_failures"], 1)
        self.assertEqual(stats["precheck_rejections"], 1)
        self.assertEqual(stats["budget_retained_routes"], 1)
        self.assert_safe(planner, requests, routes, 10, blocked=blocked)

    def test_dropping_conflicting_earlier_routes_propagates(self):
        planner = self.planner(7, 3, 1)
        # Request 0 crosses request 1's start. Request 1 fails and becomes
        # stationary there, forcing request 0 to stop at its own start.
        # Request 2 reaches request 0's start later, so it must stop as well.
        requests = [((0, 1, 0), (4, 1, 0)),
                    ((2, 1, 0), (2, 2, 0)),
                    ((6, 1, 0), (0, 1, 0))]
        blocked = [(2, 2, 0)]
        stats = {}
        routes = plan_fleet_prioritized(planner, requests, horizon=14,
                                        blocked=blocked, stats=stats)
        self.assertEqual(routes, [None, None, None])
        self.assertEqual(stats["prioritized_failures"], 1)
        self.assertEqual(stats["budget_dropped_routes"], 2)
        self.assertEqual(stats["budget_retained_routes"], 0)
        self.assert_safe(planner, requests, routes, 14, blocked=blocked)

    def test_time_indexed_blocker_forces_avoidance(self):
        planner = self.planner(5, 2, 1)
        start, goal = (0, 0, 0), (4, 0, 0)
        blocked_by_tick = {2: [(2, 0, 0)]}
        routes = plan_fleet_prioritized(planner, [(start, goal)], horizon=8,
                                        blocked_by_tick=blocked_by_tick)
        self.assertIsNotNone(routes[0])
        self.assertNotEqual(routes[0][2], (2, 0, 0))
        self.assert_safe(planner, [(start, goal)], routes, 8,
                         blocked_by_tick=blocked_by_tick)

    def test_horizon_and_budget_failures_stay_stationary_without_overrun(self):
        planner = self.planner()
        requests = [((0, 0, 0), (4, 0, 0))]
        stats = {}
        routes = plan_fleet_prioritized(planner, requests, horizon=2, stats=stats)
        self.assertEqual(routes, [None])
        self.assertEqual(stats["precheck_rejections"], 1)
        self.assertEqual(stats["search_expansions"], 0)
        self.assertEqual(stats["prioritized_failures"], 1)

        stats = {}
        routes = plan_fleet_prioritized(planner, requests, horizon=8,
                                        max_expansions=2, stats=stats)
        self.assertEqual(routes, [None])
        self.assertLessEqual(stats["search_expansions"], 2)
        self.assertEqual(stats["astar_searches"], 1)
        self.assertEqual(stats["astar_failures"], 1)
        self.assertEqual(stats["budget_exhaustions"], 1)
        self.assert_safe(planner, requests, routes, 8)

        stats = {}
        two = [((0, 0, 0), (3, 0, 0)), ((0, 2, 0), (3, 2, 0))]
        routes = plan_fleet_prioritized(planner, two, horizon=8,
                                        max_expansions=0, stats=stats)
        self.assertEqual(routes, [None, None])
        self.assertEqual(stats["search_expansions"], 0)
        self.assertEqual(stats["budget_exhaustions"], 1)
        self.assertEqual(stats["budget_skipped_searches"], 1)
        self.assertEqual(stats["prioritized_failures"], 2)
        self.assert_safe(planner, two, routes, 8)

    def test_invalid_inputs_are_rejected(self):
        planner = self.planner()
        request = [((0, 0, 0), (1, 0, 0))]
        for start in ((-1, 0, 0), (0.0, 0, 0), (True, 0, 0), (0, 0)):
            with self.subTest(start=start):
                with self.assertRaises(ValueError):
                    plan_fleet_prioritized(planner, [(start, (1, 0, 0))])
        with self.subTest(case="duplicate starts"):
            with self.assertRaises(ValueError):
                plan_fleet_prioritized(planner, [((0, 0, 0), (1, 0, 0))] * 2)
        with self.subTest(case="blocked start"):
            with self.assertRaises(ValueError):
                plan_fleet_prioritized(planner, request, blocked=[(0, 0, 0)])
        with self.subTest(case="start separation"):
            with self.assertRaises(ValueError):
                plan_fleet_prioritized(
                    planner, [((0, 0, 0), (0, 1, 0)), ((1, 0, 0), (1, 1, 0))],
                    minimum_separation_m=1.1)
        for kwargs in ({"horizon": True}, {"horizon": 0}, {"max_expansions": -1},
                       {"max_expansions": True}, {"minimum_separation_m": -1},
                       {"minimum_separation_m": float("nan")},
                       {"minimum_separation_m": float("inf")},
                       {"minimum_separation_m": True},
                       {"minimum_separation_m": "x"}):
            with self.subTest(kwargs=kwargs):
                with self.assertRaises(ValueError):
                    plan_fleet_prioritized(planner, [], **kwargs)
        for bad_requests in (None, [((0, 0, 0),)], ["bad"], [((0, 0, 0), (1, 0))]):
            with self.subTest(bad_requests=bad_requests):
                with self.assertRaises(ValueError):
                    plan_fleet_prioritized(planner, bad_requests)
        for bad_blocked in ([0], [(0, 0)], [(0.0, 0, 0)], [(True, 0, 0)], 5):
            with self.subTest(bad_blocked=bad_blocked):
                with self.assertRaises(ValueError):
                    plan_fleet_prioritized(planner, request, blocked=bad_blocked)
        malformed = [
            [], "not-a-mapping", {-1: [(1, 0, 0)]}, {5: [(1, 0, 0)]},
            {"0": [(1, 0, 0)]}, {True: [(1, 0, 0)]}, {0: 5}, {0: [(1, 0)]},
            {0: [(1.0, 0, 0)]}, {0: [(True, 0, 0)]}, {0: ["bad"]},
        ]
        for blocked_by_tick in malformed:
            with self.subTest(blocked_by_tick=blocked_by_tick):
                with self.assertRaises(ValueError):
                    plan_fleet_prioritized(planner, request, horizon=4,
                                           blocked_by_tick=blocked_by_tick)

    def test_registry_and_launcher_expose_prioritized_planner_only_as_alternative(self):
        names = policies.fleet_planner_names()
        self.assertIn("space_time_astar", names)
        self.assertIn("prioritized_astar", names)
        self.assertIs(policies.get_fleet_planner("space_time_astar"),
                      policies.SPACE_TIME_ASTAR_PLANNER)
        planner = self.planner()
        requests = [((0, 0, 0), (2, 0, 0))]
        self.assertEqual(
            policies.get_fleet_planner("prioritized_astar").plan(
                planner, requests, horizon=5),
            plan_fleet_prioritized(planner, requests, horizon=5))
        page = run_launcher.render_page()
        self.assertIn('name="fleet_planner"', page)
        self.assertIn('value="space_time_astar"', page)
        self.assertIn('value="prioritized_astar"', page)
        default = run_launcher.build_command({})
        self.assertEqual(default[default.index("--fleet-planner") + 1],
                         "space_time_astar")
        selected = run_launcher.build_command({"fleet_planner": "prioritized_astar"})
        self.assertEqual(selected[selected.index("--fleet-planner") + 1],
                         "prioritized_astar")

    def test_engine_integration_with_prioritized_planner(self):
        config = SimulationConfig(drone_count=2, arrival_rate=0, planning_horizon=24,
                                  queue_limit=4, max_wait=40)
        engine = UrbanSimulationEngine(
            UrbanScene(8, 6), config, starts=[(0, 0, 0), (0, 2, 0)],
            max_altitude_m=3, fleet_planner="prioritized_astar")
        engine.add_order((0, 0, 0), (7, 0, 0))
        for i in range(2):
            engine.add_order((1, i + 1, 0), (6, i + 1, 0))
        for _ in range(30):
            engine.step()
        result = engine.result()
        self.assertEqual(result["completed_tasks"], 3)
        self.assertEqual(result["collisions"], 0)
        self.assertEqual(result["trajectory_conflicts"], 0)
        self.assertEqual(engine.session_log["options"]["fleet_planner"],
                         "prioritized_astar")
        self.assertEqual(engine.snapshot()["planner"]["fleet_planner"],
                         "prioritized_astar")
        for tick in range(len(engine.drones[0].trail) - 1):
            a, b = engine.drones
            self.assertGreaterEqual(
                segment_separation(a.trail[tick], a.trail[tick + 1],
                                   b.trail[tick], b.trail[tick + 1]),
                0.3 - 1e-9)
        clone = UrbanSimulationEngine.from_session_log(
            json.loads(json.dumps(engine.session_log)))
        self.assertEqual(engine.snapshot(include_trails=True),
                         clone.snapshot(include_trails=True))


if __name__ == "__main__":
    unittest.main()
