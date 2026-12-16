import unittest

from drone_swarm_sim.urban import UrbanScene
from drone_swarm_sim.voxel_planner import Voxel3DPlanner


class VoxelPlannerTests(unittest.TestCase):
    def setUp(self):
        self.scene = UrbanScene(8, 8, buildings=[
            {"id": "tower", "x": 3, "y": 3, "width": 2, "depth": 2, "height": 6}
        ])
        self.planner = Voxel3DPlanner(self.scene, max_altitude_m=8)

    def test_routes_around_building_or_over_it(self):
        route = self.planner.plan((0, 0, 0), (7, 7, 0))
        self.assertIsNotNone(route)
        self.assertEqual(route[0], (0, 0, 0)); self.assertEqual(route[-1], (7, 7, 0))
        self.assertTrue(all(not self.planner.is_occupied(v) for v in route))
        self.assertGreaterEqual(max(v[2] for v in route), 0)

    def test_dynamic_blocked_voxel_forces_replan(self):
        baseline = self.planner.plan((0, 0, 7), (7, 0, 7))
        self.assertIsNotNone(baseline)
        blocked = set(baseline[1:-1])
        replanned = self.planner.plan((0, 0, 7), (7, 0, 7), blocked=blocked)
        self.assertIsNotNone(replanned)
        self.assertTrue(blocked.isdisjoint(replanned))

    def test_building_and_out_of_bounds_are_occupied(self):
        self.assertTrue(self.planner.is_occupied((3, 3, 0)))
        self.assertFalse(self.planner.is_occupied((3, 3, 7)))
        self.assertTrue(self.planner.is_occupied((-1, 0, 0)))
        self.assertIsNone(self.planner.plan((3, 3, 0), (0, 0, 0)))

    def test_smooth_route_is_validated_and_deterministic(self):
        route = self.planner.plan((0, 0, 7), (0, 7, 7))
        self.assertIsNotNone(route)
        smooth = self.planner.smooth_route(route)
        self.assertIsNotNone(smooth)
        self.assertEqual(smooth[0], self.planner.to_world(route[0]))
        self.assertEqual(smooth, self.planner.smooth_route(route))

    def test_budget_and_deeper_ties(self):
        planner = Voxel3DPlanner(UrbanScene(1000, 1000, buildings=[]), max_altitude_m=1)
        stats = {}
        self.assertIsNone(planner.plan((0, 0, 0), (999, 999, 0), max_expansions=5, stats=stats))
        self.assertEqual(stats["expansions"], 5)
        self.assertTrue(stats["budget_exhausted"])
        route = planner.plan((0, 0, 0), (999, 999, 0), stats=stats)
        self.assertEqual(len(route), 1999)
        self.assertEqual(stats["expansions"], 1999)
        for value in (True, 0, -1, 50001, 1.5):
            with self.assertRaises(ValueError):
                planner.plan((0, 0, 0), (1, 0, 0), max_expansions=value)

    def test_static_cache_is_lazy_bounded_and_dynamic_blocks_are_separate(self):
        planner = self.planner
        self.assertEqual(len(planner._occupancy_cache), 0)
        planner._occupancy_cache_limit = 2
        for cell in ((0, 0, 7), (1, 0, 7), (2, 0, 7)):
            self.assertFalse(planner.is_occupied(cell))
        self.assertEqual(len(planner._occupancy_cache), 2)
        self.assertTrue(planner.is_occupied((2, 0, 7), {(2, 0, 7)}))
        self.assertFalse(planner.is_occupied((2, 0, 7)))

    def test_malformed_cells(self):
        for cell in (None, 3, (), (1, 2), (True, 0, 0), (float("nan"), 0, 0), [0, 0, 0]):
            self.assertFalse(self.planner.in_bounds(cell))
            with self.assertRaises(ValueError):
                self.planner.to_world(cell)
        for blocked in (None, [[0, 0, 0]], [(0, 0)], [(True, 0, 0)]):
            with self.assertRaises(ValueError):
                self.planner.plan((0, 0, 7), (1, 0, 7), blocked=blocked)

    def test_smooth_waits_generator_and_parameter_validation(self):
        a, b, c = (0, 0, 7), (1, 0, 7), (1, 1, 7)
        self.assertEqual(self.planner.smooth_route([a, a, a]), [self.planner.to_world(a)])
        self.assertEqual(self.planner.smooth_route([a, a, b, b, c]),
                         self.planner.smooth_route([a, b, c]))
        self.assertIsNone(self.planner.smooth_route([a, b, c], blocked=(v for v in [b])))
        with self.assertRaises(ValueError):
            self.planner.smooth_route([a, c])
        for route in ([], [a], [a, b]):
            for value in (True, 0, -1, float("nan"), float("inf")):
                with self.assertRaises(ValueError):
                    self.planner.smooth_route(route, radius_m=value)
                with self.assertRaises(ValueError):
                    self.planner.smooth_route(route, sample_spacing_m=value)


if __name__ == "__main__":
    unittest.main()
