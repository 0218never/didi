import unittest

from drone_swarm_sim.motion import minimum_segment_separation
from drone_swarm_sim.urban import UrbanScene
from drone_swarm_sim.voxel_fleet import plan_fleet_3d
from drone_swarm_sim.voxel_planner import Voxel3DPlanner


class TimeIndexedObstacleTests(unittest.TestCase):
    def planner(self, width=5, height=3, altitude=2):
        return Voxel3DPlanner(UrbanScene(width, height), max_altitude_m=altitude)

    def assert_route_valid(self, planner, route, start, goal, horizon):
        self.assertIsNotNone(route)
        self.assertEqual(len(route), horizon + 1)
        self.assertEqual(route[0], start)
        self.assertEqual(route[-1], goal)
        for cell in route:
            self.assertTrue(planner.in_bounds(cell), cell)
        self.assertTrue(all(sum(abs(a[k] - b[k]) for k in range(3)) <= 1
                            for a, b in zip(route, route[1:])))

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
            for tick, pos in enumerate(route):
                self.assertTrue(planner.in_bounds(pos), pos)
                self.assertFalse(planner.is_occupied(pos, blocked), pos)
                self.assertNotIn(pos, blocked_by_tick.get(tick, ()))
            self.assertTrue(all(sum(abs(a[k] - b[k]) for k in range(3)) <= 1
                                for a, b in zip(route, route[1:])))
            actual.append(route)
        for tick in range(horizon + 1):
            self.assertEqual(len({r[tick] for r in actual}), len(actual))
            if tick:
                for i, a in enumerate(actual):
                    for b in actual[i + 1:]:
                        self.assertFalse(a[tick - 1] == b[tick] and a[tick] == b[tick - 1])
                        self.assertGreaterEqual(
                            minimum_segment_separation(a[tick - 1], a[tick],
                                                       b[tick - 1], b[tick]),
                            minimum_separation_m - 1e-10)

    def test_time_block_on_straight_path_forces_avoidance_at_that_tick(self):
        planner = self.planner(5, 2, 1)
        start, goal = (0, 0, 0), (4, 0, 0)
        horizon = 8
        obstacle = (2, 0, 0)
        blocked_by_tick = {2: [obstacle]}
        routes = plan_fleet_3d(planner, [(start, goal)], horizon=horizon,
                               blocked_by_tick=blocked_by_tick)
        self.assert_route_valid(planner, routes[0], start, goal, horizon)
        self.assertNotEqual(routes[0][2], obstacle)
        stats = {}
        routes_with_stats = plan_fleet_3d(planner, [(start, goal)],
                                          horizon=horizon,
                                          blocked_by_tick=blocked_by_tick,
                                          stats=stats)
        self.assertEqual(routes, routes_with_stats)
        self.assertGreater(stats["astar_searches"], 0)

    def test_block_that_disappears_permits_later_passage(self):
        planner = self.planner(4, 1, 1)
        start, goal = (0, 0, 0), (3, 0, 0)
        horizon = 6
        obstacle = (2, 0, 0)
        blocked_by_tick = {0: [obstacle], 1: [obstacle]}
        routes = plan_fleet_3d(planner, [(start, goal)], horizon=horizon,
                               blocked_by_tick=blocked_by_tick)
        self.assert_route_valid(planner, routes[0], start, goal, horizon)
        self.assertNotEqual(routes[0][0], obstacle)
        self.assertNotEqual(routes[0][1], obstacle)
        self.assertEqual(routes[0][2], obstacle)

    def test_goal_blocked_all_horizon_rejected_but_early_block_allowed(self):
        planner = self.planner(4, 1, 1)
        start, goal = (0, 0, 0), (3, 0, 0)
        horizon = 6
        always = {tick: [goal] for tick in range(horizon + 1)}
        self.assertEqual(plan_fleet_3d(planner, [(start, goal)],
                                       horizon=horizon,
                                       blocked_by_tick=always), [None])
        # Blocked only before the earliest possible arrival.
        early = {0: [goal], 1: [goal]}
        routes = plan_fleet_3d(planner, [(start, goal)], horizon=horizon,
                               blocked_by_tick=early)
        self.assert_route_valid(planner, routes[0], start, goal, horizon)
        self.assertNotEqual(routes[0][0], goal)
        self.assertNotEqual(routes[0][1], goal)
        # Blocked only after arrival still violates goal-hold semantics.
        late = {horizon: [goal]}
        self.assertEqual(plan_fleet_3d(planner, [(start, goal)],
                                       horizon=horizon,
                                       blocked_by_tick=late), [None])
        stats = {}
        self.assertEqual(plan_fleet_3d(planner, [(start, goal)],
                                       horizon=horizon,
                                       blocked_by_tick=always, stats=stats), [None])
        self.assertEqual(stats["precheck_rejections"], 1)
        self.assertEqual(stats["search_expansions"], 0)

    def test_goal_blocked_at_one_middle_tick_is_reached_later(self):
        planner = self.planner(4, 1, 1)
        start, goal = (0, 0, 0), (3, 0, 0)
        horizon = 10
        routes = plan_fleet_3d(planner, [(start, goal)], horizon=horizon,
                               blocked_by_tick={5: [goal]})
        self.assert_route_valid(planner, routes[0], start, goal, horizon)
        self.assertNotEqual(routes[0][5], goal)
        self.assertEqual(routes[0][6], goal)

    def test_start_blocked_at_tick_zero_is_rejected(self):
        planner = self.planner()
        start, goal = (0, 0, 0), (1, 0, 0)
        with self.assertRaises(ValueError):
            plan_fleet_3d(planner, [(start, goal)], horizon=4,
                          blocked_by_tick={0: [start]})
        # A later block at the start does not prevent departure.
        routes = plan_fleet_3d(planner, [(start, goal)], horizon=4,
                               blocked_by_tick={1: [start]})
        self.assert_route_valid(planner, routes[0], start, goal, 4)

    def test_default_behavior_matches_existing_scenario(self):
        planner = self.planner()
        requests = [((0, 1, 0), (4, 1, 0)), ((4, 1, 0), (0, 1, 0))]
        default = plan_fleet_3d(planner, requests, horizon=12)
        explicit_none = plan_fleet_3d(planner, requests, horizon=12,
                                      blocked_by_tick=None)
        empty = plan_fleet_3d(planner, requests, horizon=12,
                              blocked_by_tick={})
        self.assertEqual(default, explicit_none)
        self.assertEqual(default, empty)
        stats_default, stats_none = {}, {}
        plan_fleet_3d(planner, requests, horizon=12, stats=stats_default)
        plan_fleet_3d(planner, requests, horizon=12, blocked_by_tick=None,
                      stats=stats_none)
        self.assertEqual(stats_default, stats_none)
        self.assertTrue(all(route is not None for route in default))

    def test_multi_drone_time_indexed_blockers_remain_collision_free(self):
        planner = self.planner(6, 2, 1)
        requests = [((0, 0, 0), (5, 0, 0)), ((5, 1, 0), (0, 1, 0))]
        horizon = 15
        blocked_by_tick = {2: [(2, 0, 0)], 3: [(2, 1, 0)], 5: [(3, 0, 0)]}
        routes = plan_fleet_3d(planner, requests, horizon=horizon,
                               blocked_by_tick=blocked_by_tick,
                               minimum_separation_m=0.3)
        self.assertTrue(any(route is not None for route in routes))
        self.assert_safe(planner, requests, routes, horizon,
                         blocked_by_tick=blocked_by_tick,
                         minimum_separation_m=0.3)

    def test_malformed_blocked_by_tick_raises_value_error(self):
        planner = self.planner()
        request = [((0, 0, 0), (1, 0, 0))]
        malformed = [
            [],
            "not-a-mapping",
            {-1: [(1, 0, 0)]},
            {5: [(1, 0, 0)]},
            {"0": [(1, 0, 0)]},
            {True: [(1, 0, 0)]},
            {0: 5},
            {0: [(1, 0)]},
            {0: [(1.0, 0, 0)]},
            {0: [(True, 0, 0)]},
            {0: ["bad"]},
        ]
        for blocked_by_tick in malformed:
            with self.subTest(blocked_by_tick=blocked_by_tick):
                with self.assertRaises(ValueError):
                    plan_fleet_3d(planner, request, horizon=4,
                                  blocked_by_tick=blocked_by_tick)


if __name__ == "__main__":
    unittest.main()
