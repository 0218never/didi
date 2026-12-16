import random
import unittest

from drone_swarm_sim.urban import UrbanScene
from drone_swarm_sim.voxel_planner import Voxel3DPlanner
from drone_swarm_sim.voxel_fleet import plan_fleet_3d


class VoxelFleetTests(unittest.TestCase):
    def planner(self, width=5, height=3, altitude=2):
        return Voxel3DPlanner(UrbanScene(width, height), max_altitude_m=altitude)

    def assert_safe(self, planner, requests, routes, horizon, blocked=()):
        actual = []
        for (start, goal), route in zip(requests, routes):
            if route is None:
                route = [start] * (horizon + 1)
            else:
                self.assertEqual(len(route), horizon + 1)
                self.assertEqual(route[0], start)
                self.assertEqual(route[-1], goal)
            self.assertTrue(all(not planner.is_occupied(pos, blocked) for pos in route))
            self.assertTrue(all(sum(abs(a[k]-b[k]) for k in range(3)) <= 1
                                for a, b in zip(route, route[1:])))
            actual.append(route)
        for t in range(horizon + 1):
            self.assertEqual(len({r[t] for r in actual}), len(actual))
            if t:
                for i, a in enumerate(actual):
                    for b in actual[i+1:]:
                        self.assertFalse(a[t-1] == b[t] and a[t] == b[t-1])

    def test_opposing_edges_with_detour(self):
        planner = self.planner()
        requests = [((0, 1, 0), (4, 1, 0)), ((4, 1, 0), (0, 1, 0))]
        routes = plan_fleet_3d(planner, requests, horizon=12)
        self.assertTrue(all(r is not None for r in routes))
        self.assert_safe(planner, requests, routes, 12)

    def test_failed_agent_stays_and_forces_replan(self):
        planner = self.planner(3, 1, 1)
        requests = [((0, 0, 0), (2, 0, 0)), ((1, 0, 0), (9, 0, 0))]
        routes = plan_fleet_3d(planner, requests, horizon=8)
        self.assertEqual(routes, [None, None])
        self.assert_safe(planner, requests, routes, 8)

    def test_goal_hold_avoids_later_passage(self):
        planner = self.planner(5, 2, 1)
        requests = [((0, 0, 0), (4, 0, 0)), ((2, 1, 0), (2, 0, 0))]
        routes = plan_fleet_3d(planner, requests, horizon=10)
        self.assertTrue(all(r is not None for r in routes))
        self.assert_safe(planner, requests, routes, 10)

    def test_same_goal_and_bottleneck(self):
        planner = self.planner(5, 1, 1)
        for requests in ([((0, 0, 0), (2, 0, 0)), ((4, 0, 0), (2, 0, 0))],
                         [((0, 0, 0), (4, 0, 0)), ((4, 0, 0), (0, 0, 0))]):
            routes = plan_fleet_3d(planner, requests, horizon=10)
            self.assertTrue(any(r is None for r in routes))
            self.assert_safe(planner, requests, routes, 10)

    def test_invalid_starts_and_parameters(self):
        planner = self.planner()
        for start in ((-1, 0, 0), (0.0, 0, 0), (True, 0, 0), (0, 0)):
            with self.assertRaises(ValueError):
                plan_fleet_3d(planner, [(start, (1, 0, 0))])
        with self.assertRaises(ValueError):
            plan_fleet_3d(planner, [((0, 0, 0), (1, 0, 0))] * 2)
        with self.assertRaises(ValueError):
            plan_fleet_3d(planner, [((0, 0, 0), (1, 0, 0))], blocked=[(0, 0, 0)])
        for kwargs in ({"horizon": True}, {"horizon": 0}, {"max_expansions": -1}):
            with self.assertRaises(ValueError):
                plan_fleet_3d(planner, [], **kwargs)

    def test_blocked_goal_and_budget(self):
        planner = self.planner()
        requests = [((0, 0, 0), (4, 0, 0))]
        self.assertEqual(plan_fleet_3d(planner, requests, blocked=[(4, 0, 0)]), [None])
        stats = {}
        routes = plan_fleet_3d(planner, requests, max_expansions=2, stats=stats)
        self.assertEqual(routes, [None])
        self.assertLessEqual(stats['search_expansions'], 2)
        self.assertEqual(stats['budget_exhaustions'], 1)

    def test_random_fleets_are_safe_and_deterministic(self):
        rng = random.Random(451)
        planner = self.planner(4, 4, 2)
        cells = [(x, y, z) for x in range(4) for y in range(4) for z in range(2)]
        for _ in range(60):
            starts = rng.sample(cells, 7)
            requests = [(start, rng.choice(cells)) for start in starts]
            blocked = set(rng.sample([c for c in cells if c not in starts], 4))
            stats = {}
            routes = plan_fleet_3d(planner, requests, horizon=12, blocked=blocked,
                                   max_expansions=2000, stats=stats)
            self.assertLessEqual(stats['search_expansions'], 2000)
            self.assert_safe(planner, requests, routes, 12, blocked)
            self.assertEqual(routes, plan_fleet_3d(planner, requests, horizon=12,
                             blocked=blocked, max_expansions=2000))


if __name__ == '__main__':
    unittest.main()


class ContinuousFleetRegressionTests(unittest.TestCase):
    def test_random_radius_routes_have_analytic_clearance(self):
        from drone_swarm_sim.motion import minimum_segment_separation
        rng=random.Random(17)
        planner=Voxel3DPlanner(UrbanScene(4,4),max_altitude_m=1)
        cells=[(x,y,0) for x in range(4) for y in range(4)]
        for _ in range(20):
            starts=rng.sample(cells,3)
            goals=rng.sample(cells,3)
            requests=list(zip(starts,goals))
            radius=rng.choice([.15,.4,.5])
            routes=plan_fleet_3d(planner,requests,horizon=15,minimum_separation_m=2*radius)
            actual=[r if r is not None else [start]*16 for start,r in zip(starts,routes)]
            for tick in range(1,16):
                for i,a in enumerate(actual):
                    for b in actual[:i]:
                        self.assertGreaterEqual(minimum_segment_separation(a[tick-1],a[tick],b[tick-1],b[tick]),2*radius-1e-10)

    def test_invalid_start_separation(self):
        planner=Voxel3DPlanner(UrbanScene(4,4),max_altitude_m=1)
        with self.assertRaises(ValueError):
            plan_fleet_3d(planner,[((0,0,0),(0,1,0)),((1,0,0),(1,1,0))],minimum_separation_m=1.1)


class BudgetRetentionTests(unittest.TestCase):
    planner = VoxelFleetTests.planner
    assert_safe = VoxelFleetTests.assert_safe
    def test_exhaustion_retains_independent_success_and_counts_skips(self):
        planner = self.planner(6, 4, 1)
        requests = [((0,0,0),(1,0,0)), ((0,2,0),(5,2,0)),
                    ((5,3,0),(0,3,0))]
        stats = {}
        routes = plan_fleet_3d(planner, requests, horizon=10,
                               max_expansions=2, stats=stats)
        self.assertIsNotNone(routes[0])
        self.assertEqual(routes[1:], [None, None])
        self.assertEqual(stats['budget_exhaustions'], 1)
        self.assertEqual(stats['budget_skipped_searches'], 1)
        self.assertEqual(stats['budget_retained_routes'], 1)
        self.assertEqual(stats['search_expansions'], 2)
        self.assert_safe(planner, requests, routes, 10)

    def test_exhaustion_drops_stationary_conflicts_to_closure(self):
        planner = self.planner(7, 3, 1)
        # Route 0 crosses start 1. Route 1 crosses start 2. Request 2
        # exhausts the budget, forcing both earlier successes to stop.
        requests = [((0,0,0),(4,0,0)), ((2,0,0),(2,2,0)),
                    ((2,1,0),(6,2,0))]
        stats = {}
        routes = plan_fleet_3d(planner, requests, horizon=12,
                               max_expansions=7, stats=stats)
        self.assertEqual(routes, [None, None, None])
        self.assertEqual(stats['budget_dropped_routes'], 2)
        self.assert_safe(planner, requests, routes, 12)

    def test_deep_tie_break_reaches_open_goal_with_tight_budget(self):
        planner = self.planner(15, 15, 1)
        requests = [((0,0,0),(14,14,0))]
        stats = {}
        routes = plan_fleet_3d(planner, requests, horizon=40,
                               max_expansions=28, stats=stats)
        self.assertIsNotNone(routes[0])
        self.assertEqual(stats['search_expansions'], 28)
        self.assertEqual(routes, plan_fleet_3d(planner, requests,
                         horizon=40, max_expansions=28))


    def test_obstacle_heuristic_is_used_and_rejects_unreachable_start(self):
        planner = self.planner(5, 3, 1)
        calls = []
        def unreachable(position, goal):
            calls.append((position, goal))
            return 10**9
        stats = {}
        routes = plan_fleet_3d(planner, [((0,0,0),(4,0,0))],
                               horizon=20, heuristic=unreachable, stats=stats)
        self.assertEqual(routes, [None])
        self.assertTrue(calls)
        self.assertEqual(stats['search_expansions'], 0)
        self.assertEqual(stats['precheck_rejections'], 1)
