"""Fast checks for the deterministic continuous-space planner and scheduler."""
import inspect
import math
import time
import unittest

from drone_swarm_sim.collision import ContinuousSceneMap
from drone_swarm_sim.continuous_planner import ContinuousPathPlanner
from drone_swarm_sim.motion import minimum_segment_separation
from drone_swarm_sim.urban import UrbanScene, demo_urban_scene


def _distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2])


class ContinuousPathPlannerTests(unittest.TestCase):
    def test_direct_free_space_path_preserves_endpoints(self):
        scene = UrbanScene(8, 6)
        planner = ContinuousPathPlanner(
            scene, max_altitude_m=4, sample_count=64, neighbor_count=8)
        start = (1.25, 2.5, 1.0)
        goal = (6.75, 5.25, 2.0)
        path = planner.plan(start, goal)
        self.assertEqual(path, [start, goal])
        self.assertEqual(len(path), 2)

    def test_invalid_or_non_free_endpoints_are_rejected(self):
        scene = UrbanScene(10, 8, buildings=[
            {"x": 2, "y": 2, "width": 2, "depth": 2, "height": 3}])
        planner = ContinuousPathPlanner(
            scene, max_altitude_m=5, sample_count=48, neighbor_count=8)
        free_start, free_goal = (0.5, 0.5, 1.0), (8.5, 6.5, 1.0)
        for bad in ((float("nan"), 0, 0), (0, float("inf"), 0),
                    (True, 0, 0), (0, 1), (0, 1, 2, 3), None, "abc", 5):
            with self.subTest(point=bad):
                with self.assertRaises(ValueError):
                    planner.plan(bad, free_goal)
                with self.assertRaises(ValueError):
                    planner.plan(free_start, bad)
        # Inside a building, outside bounds and above the altitude cap.
        for occupied in ((3, 3, 1), (-0.1, 0, 0), (10.1, 0, 0),
                         (0, 8.1, 0), (0, 0, 5.1)):
            with self.subTest(occupied=occupied):
                with self.assertRaises(ValueError):
                    planner.plan(occupied, free_goal)
                with self.assertRaises(ValueError):
                    planner.plan(free_start, occupied)
        for bad_budget in (True, -1, 1.5, "10"):
            with self.subTest(budget=bad_budget):
                with self.assertRaises(ValueError):
                    planner.plan(free_start, free_goal,
                                 max_expansions=bad_budget)

    def test_path_goes_around_building_and_respects_clearance(self):
        scene = UrbanScene(10, 10, buildings=[
            {"x": 4, "y": 2, "width": 2, "depth": 6, "height": 4}])
        clearance = 0.25
        planner = ContinuousPathPlanner(
            scene, max_altitude_m=5, clearance_m=clearance,
            sample_count=120, neighbor_count=10)
        start, goal = (1.0, 5.0, 2.0), (8.5, 5.0, 2.0)
        scene_map = ContinuousSceneMap(scene, 5, clearance_m=clearance)
        self.assertFalse(scene_map.is_segment_free(start, goal))
        path = planner.plan(start, goal)
        self.assertIsNotNone(path)
        self.assertEqual(path[0], start)
        self.assertEqual(path[-1], goal)
        self.assertGreater(len(path), 2)
        self.assertTrue(all(scene_map.is_segment_free(a, b)
                            for a, b in zip(path, path[1:])))
        for point in path:
            self.assertTrue(scene_map.is_point_free(point), point)
            self.assertTrue(planner.scene_map.is_point_free(point), point)

    def test_construction_and_planning_are_deterministic(self):
        scene = UrbanScene(10, 10, buildings=[
            {"x": 4, "y": 2, "width": 2, "depth": 6, "height": 4}])
        kwargs = dict(max_altitude_m=5, clearance_m=0.2, sample_count=96,
                      neighbor_count=8, seed=17, max_expansions=5000)
        first = ContinuousPathPlanner(scene, **kwargs)
        second = ContinuousPathPlanner(scene, **kwargs)
        self.assertEqual(first.nodes, second.nodes)
        self.assertEqual(first.node_count, second.node_count)
        self.assertEqual(first.edge_count, second.edge_count)
        self.assertEqual(first.pad_node_count, second.pad_node_count)
        start, goal = (1, 5, 2), (8.5, 5, 2)
        self.assertEqual(first.plan(start, goal), second.plan(start, goal))
        self.assertEqual(
            first.plan_fleet([(start, goal)], horizon=12, max_step_m=1.0,
                             minimum_separation_m=0.3),
            second.plan_fleet([(start, goal)], horizon=12, max_step_m=1.0,
                              minimum_separation_m=0.3))
        # Different seeds are allowed to sample differently, but must remain
        # valid and deterministic for their own seed.
        other = ContinuousPathPlanner(scene, **{**kwargs, "seed": 18})
        self.assertEqual(other.nodes,
                         ContinuousPathPlanner(
                             scene, **{**kwargs, "seed": 18}).nodes)
        self.assertTrue(other.nodes)

    def test_sampling_is_continuous_and_not_voxel_based(self):
        parameters = inspect.signature(ContinuousPathPlanner).parameters
        self.assertNotIn("voxel_size", parameters)
        self.assertNotIn("voxel_size_m", parameters)
        # Scene dimensions and endpoints are not multiples of any voxel size.
        scene = UrbanScene(7.3, 5.7, pads=[
            {"x": 0.37, "y": 0.41, "altitude": 1.13}])
        planner = ContinuousPathPlanner(
            scene, max_altitude_m=3.7, sample_count=80, neighbor_count=8)
        self.assertGreaterEqual(planner.node_count, 1)
        start = (0.37, 0.41, 1.13)
        goal = (6.93, 5.09, 2.27)
        path = planner.plan(start, goal)
        self.assertEqual(path, [start, goal])
        self.assertTrue(any(not float(v).is_integer()
                            for point in path for v in point))
        # Pads are candidate nodes when they are free.
        self.assertIn(start, planner.nodes)

    def test_unreachable_enclosed_goal_returns_none(self):
        scene = UrbanScene(12, 12, buildings=[
            {"x": 4.5, "y": 4.5, "width": 3.0, "depth": 0.5, "height": 3.0},
            {"x": 4.5, "y": 7.0, "width": 3.0, "depth": 0.5, "height": 3.0},
            {"x": 4.5, "y": 5.0, "width": 0.5, "depth": 2.0, "height": 3.0},
            {"x": 7.0, "y": 5.0, "width": 0.5, "depth": 2.0, "height": 3.0},
        ])
        planner = ContinuousPathPlanner(
            scene, max_altitude_m=3, sample_count=150, neighbor_count=10)
        start, goal = (1.0, 1.0, 1.0), (6.0, 6.0, 1.0)
        self.assertTrue(planner.scene_map.is_point_free(goal))
        self.assertIsNone(planner.plan(start, goal))
        # A tiny budget also fails cleanly without raising.
        self.assertIsNone(planner.plan(start, goal, max_expansions=3))

    def test_roadmap_counts_are_bounded_and_small_demo_is_fast(self):
        scene = demo_urban_scene(20, 14)
        began = time.perf_counter()
        planner = ContinuousPathPlanner(
            scene, max_altitude_m=20, clearance_m=0.15,
            sample_count=128, neighbor_count=10)
        start = (scene.pads[0]["x"], scene.pads[0]["y"],
                 scene.pads[0]["altitude"])
        goal = (scene.pads[2]["x"], scene.pads[2]["y"],
                scene.pads[2]["altitude"])
        path = planner.plan(start, goal)
        elapsed = time.perf_counter() - began
        self.assertIsNotNone(path)
        self.assertEqual(path[0], start)
        self.assertEqual(path[-1], goal)
        self.assertTrue(planner.scene_map.is_polyline_free(path))
        self.assertLessEqual(planner.node_count, 128 + len(scene.pads))
        self.assertLessEqual(planner.edge_count, planner.node_count * 10)
        self.assertLess(elapsed, 15.0)


class ContinuousFleetPlannerTests(unittest.TestCase):
    def planner(self, scene, **kwargs):
        options = dict(max_altitude_m=4, sample_count=160, neighbor_count=10)
        options.update(kwargs)
        return ContinuousPathPlanner(scene, **options)

    def assert_routes_safe(self, planner, requests, routes, horizon, *,
                           max_step_m, separation):
        self.assertEqual(len(routes), len(requests))
        actual = []
        for (start, goal), route in zip(requests, routes):
            if route is None:
                route = [start] * (horizon + 1)
            else:
                self.assertEqual(len(route), horizon + 1)
                self.assertEqual(route[0], start)
                self.assertEqual(route[-1], goal)
                self.assertTrue(all(
                    _distance(a, b) <= max_step_m + 1e-9
                    for a, b in zip(route, route[1:])))
                self.assertTrue(planner.scene_map.is_polyline_free(route))
            actual.append(route)
        for tick in range(horizon + 1):
            self.assertEqual(
                len({route[tick] for route in actual}), len(actual))
            if not tick:
                continue
            for i, a in enumerate(actual):
                for b in actual[i + 1:]:
                    self.assertGreaterEqual(
                        minimum_segment_separation(
                            a[tick - 1], a[tick], b[tick - 1], b[tick]),
                        separation - 1e-9)

    def test_single_route_has_horizon_plus_one_and_holds_goal(self):
        scene = UrbanScene(8, 6)
        planner = self.planner(scene, max_altitude_m=3)
        start, goal = (0.5, 1.0, 1.0), (5.0, 1.0, 1.0)
        stats = {}
        routes = planner.plan_fleet(
            [(start, goal)], horizon=10, max_step_m=1.0,
            minimum_separation_m=0.4, stats=stats)
        route = routes[0]
        self.assertIsNotNone(route)
        self.assertEqual(len(route), 11)
        self.assertEqual(route[0], start)
        self.assertEqual(route[-1], goal)
        arrival = route.index(goal)
        self.assertTrue(all(position == goal for position in route[arrival:]))
        self.assertTrue(all(
            _distance(a, b) <= 1.0 + 1e-9
            for a, b in zip(route, route[1:])))
        self.assertEqual(stats["planned"], 1)
        self.assertEqual(stats["failed"], 0)
        self.assertEqual(stats["path_failures"], 0)
        self.assertEqual(stats["dropped_routes"], 0)
        self.assertEqual(
            routes, planner.plan_fleet(
                [(start, goal)], horizon=10, max_step_m=1.0,
                minimum_separation_m=0.4))
        self.assert_routes_safe(
            planner, [(start, goal)], routes, 10,
            max_step_m=1.0, separation=0.4)

    def test_crossing_requests_stay_separated_at_and_between_ticks(self):
        scene = UrbanScene(8, 8)
        planner = self.planner(scene, max_altitude_m=4)
        requests = [((0.5, 3.0, 1.0), (6.5, 3.0, 1.0)),
                    ((3.0, 0.5, 1.0), (3.0, 6.5, 1.0))]
        stats = {}
        routes = planner.plan_fleet(
            requests, horizon=12, max_step_m=1.0,
            minimum_separation_m=0.5, stats=stats)
        self.assertTrue(all(route is not None for route in routes))
        self.assertEqual(stats["planned"], 2)
        self.assertEqual(stats["failed"], 0)
        self.assertGreater(stats["retried_delays"], 0)
        self.assert_routes_safe(
            planner, requests, routes, 12,
            max_step_m=1.0, separation=0.5)
        # The first (highest-priority) request is planned as if alone.
        alone = planner.plan_fleet(
            [requests[0]], horizon=12, max_step_m=1.0,
            minimum_separation_m=0.5)
        self.assertEqual(routes[0], alone[0])

    def test_failed_request_is_stationary_and_drops_propagate(self):
        scene = UrbanScene(10, 7, buildings=[
            {"x": 2.0, "y": 3.2, "width": 1.0, "depth": 0.6, "height": 3.0}])
        planner = self.planner(
            scene, max_altitude_m=3, clearance_m=0.0, sample_count=200)
        requests = [
            ((0.5, 2.0, 1.0), (5.0, 2.0, 1.0)),
            ((2.5, 2.0, 1.0), (2.5, 3.5, 1.0)),  # goal inside a building
            ((8.0, 5.0, 1.0), (0.5, 2.0, 1.0)),
        ]
        stats = {}
        routes = planner.plan_fleet(
            requests, horizon=20, max_step_m=1.0,
            minimum_separation_m=0.5, stats=stats)
        self.assertEqual(routes, [None, None, None])
        self.assertEqual(stats["path_failures"], 1)
        self.assertEqual(stats["dropped_routes"], 2)
        self.assertEqual(stats["planned"], 0)
        self.assertEqual(stats["failed"], 3)
        self.assert_routes_safe(
            planner, requests, routes, 20,
            max_step_m=1.0, separation=0.5)

    def test_blocked_goal_fails_without_raising(self):
        scene = UrbanScene(8, 6, buildings=[
            {"x": 4, "y": 2, "width": 2, "depth": 2, "height": 3}])
        planner = self.planner(scene, max_altitude_m=3)
        start, goal = (0.5, 0.5, 1.0), (5.0, 3.0, 1.0)
        stats = {}
        routes = planner.plan_fleet(
            [(start, goal)], horizon=8, max_step_m=1.0,
            minimum_separation_m=0.2, stats=stats)
        self.assertEqual(routes, [None])
        self.assertEqual(stats["path_failures"], 1)
        self.assertEqual(stats["failed"], 1)

    def test_invalid_fleet_inputs_are_rejected(self):
        scene = UrbanScene(8, 6, buildings=[
            {"x": 3, "y": 3, "width": 2, "depth": 2, "height": 3}])
        planner = self.planner(scene, max_altitude_m=3)
        start, goal = (0.5, 0.5, 1.0), (6.0, 0.5, 1.0)
        request = [(start, goal)]
        for kwargs in ({"horizon": True}, {"horizon": 0}, {"horizon": -1},
                       {"horizon": 1.5},
                       {"max_step_m": 0}, {"max_step_m": -1},
                       {"max_step_m": float("nan")},
                       {"max_step_m": float("inf")},
                       {"max_step_m": True}, {"max_step_m": "1"},
                       {"minimum_separation_m": -0.1},
                       {"minimum_separation_m": float("nan")},
                       {"minimum_separation_m": float("inf")},
                       {"minimum_separation_m": True},
                       {"minimum_separation_m": "x"}):
            arguments = {"horizon": 5, "max_step_m": 1.0,
                         "minimum_separation_m": 0.2}
            arguments.update(kwargs)
            with self.subTest(kwargs=kwargs):
                with self.assertRaises(ValueError):
                    planner.plan_fleet(request, **arguments)
        with self.subTest(case="stats"):
            with self.assertRaises(ValueError):
                planner.plan_fleet(request, horizon=5, max_step_m=1.0,
                                   minimum_separation_m=0.2, stats=[])
        for bad_requests in (None, ["bad"], [(start,)],
                             [((0, 0), goal)],
                             [((float("nan"), 0, 0), goal)],
                             [(start, (float("inf"), 0, 0))],
                             [((True, 0, 0), goal)]):
            with self.subTest(requests=bad_requests):
                with self.assertRaises(ValueError):
                    planner.plan_fleet(
                        bad_requests, horizon=5, max_step_m=1.0,
                        minimum_separation_m=0.2)
        # Start inside building / outside bounds.
        for occupied in ((4.0, 4.0, 1.0), (-0.5, 0.0, 1.0),
                         (0.0, 6.5, 1.0), (0.0, 0.0, 3.5)):
            with self.subTest(start=occupied):
                with self.assertRaises(ValueError):
                    planner.plan_fleet(
                        [(occupied, goal)], horizon=5, max_step_m=1.0,
                        minimum_separation_m=0.2)
        with self.subTest(case="duplicate starts"):
            with self.assertRaises(ValueError):
                planner.plan_fleet([(start, goal)] * 2, horizon=5,
                                   max_step_m=1.0,
                                   minimum_separation_m=0.0)
        with self.subTest(case="start separation"):
            with self.assertRaises(ValueError):
                planner.plan_fleet(
                    [((1.0, 1.0, 1.0), (6.0, 1.0, 1.0)),
                     ((1.5, 1.0, 1.0), (6.0, 1.5, 1.0))],
                    horizon=5, max_step_m=1.0, minimum_separation_m=0.75)

    def test_empty_fleet_returns_empty_list(self):
        planner = self.planner(UrbanScene(6, 4), max_altitude_m=3)
        stats = {}
        self.assertEqual(
            planner.plan_fleet([], horizon=5, max_step_m=1.0,
                               minimum_separation_m=0.2, stats=stats), [])
        self.assertEqual(stats["planned"], 0)
        self.assertEqual(stats["failed"], 0)


if __name__ == "__main__":
    unittest.main()
