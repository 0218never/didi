"""Dense-fleet progress, deterministic replay, and stationary-tail regressions."""
import unittest
from benchmark_urban import run_profile
from drone_swarm_sim.urban import UrbanScene
from drone_swarm_sim.voxel_planner import Voxel3DPlanner
from drone_swarm_sim.voxel_fleet import plan_fleet_3d


class DenseFleetTests(unittest.TestCase):
    def test_original_dense_seed_progress_and_replay(self):
        result = run_profile(30, 20, 32, 2, 120, replay=True)
        self.assertGreaterEqual(result['metrics']['completed_tasks'], 40)
        self.assertEqual(result['safety_violations'], 0)
        self.assertEqual(result['metrics']['safety_holds'], 0)
        self.assertTrue(result['replay_verified'])
        self.assertLessEqual(result['metrics']['search_expansions'], 120 * 12000)

    def test_stationary_tail_closes_impossible_search(self):
        planner = Voxel3DPlanner(UrbanScene(8, 3), max_altitude_m=1)
        requests = [((3,0,0),(3,0,0)), ((3,1,0),(3,1,0)),
                    ((3,2,0),(3,2,0)), ((0,1,0),(7,1,0))]
        stats = {}
        routes = plan_fleet_3d(planner, requests, horizon=100,
                               max_expansions=1000, stats=stats)
        self.assertEqual(routes[-1], None)
        self.assertTrue(all(route is not None for route in routes[:-1]))
        self.assertLess(stats['search_expansions'], 30)
        self.assertEqual(stats['budget_exhaustions'], 0)
