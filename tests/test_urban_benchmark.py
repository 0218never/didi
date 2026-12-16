import unittest
from benchmark_urban import run_profile


class UrbanBenchmarkTests(unittest.TestCase):
    def test_seeded_safety_all_scene_and_fleet_profiles(self):
        for width,height in ((20,14),(30,20)):
            for fleet in (5,20,32):
                with self.subTest(width=width,height=height,fleet=fleet):
                    result=run_profile(width,height,fleet,seed=17,ticks=16)
                    self.assertEqual(result['safety_violations'],0)
                    self.assertGreaterEqual(result['independent_minimum_separation_m'],.3-1e-9)
                    self.assertGreater(result['obstacles_added'],0)
                    self.assertGreater(result['obstacles_removed'],0)
                    self.assertGreater(result['pending_overflow'],0)
                    self.assertGreater(result['pickup_legs'],0)
                    self.assertEqual(result['metrics']['collisions'],0)

    def test_exact_per_tick_replay_and_metrics(self):
        result=run_profile(seed=3,ticks=24,replay=True)
        self.assertTrue(result['replay_verified'])
        self.assertEqual(result['config']['injection_stop_tick'],12)
        self.assertEqual(set(result['tick_ms']),{'min','median','p95','max'})
        self.assertLessEqual(result['tick_ms']['min'],result['tick_ms']['median'])
        self.assertGreater(result['metrics']['admissions'],0)
        self.assertGreater(result['pickup_legs'],0)
        self.assertIsNone(result['informational_threshold_ms'])


if __name__=='__main__':
    unittest.main()
