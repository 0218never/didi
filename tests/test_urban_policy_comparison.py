import unittest

from compare_urban_policies import run_comparison
from drone_swarm_sim.urban import UrbanScene


class UrbanPolicyComparisonTests(unittest.TestCase):
    def test_tiny_shared_trace_comparison(self):
        # Small scene, short run, two policies, two orders: no SciPy required.
        report = run_comparison(
            seed=0,
            ticks=12,
            drones=2,
            policies=("python", "greedy"),
            scene=UrbanScene(8, 6),
            voxel_size_m=2.0,
            max_altitude_m=6.0,
            planning_horizon=24,
            bursts=((0, 2),),
            endpoint_count=8,
        )
        self.assertEqual(set(report["policies"]), {"python", "greedy"})
        for policy in ("python", "greedy"):
            record = report["policies"][policy]
            self.assertFalse(record.get("skipped", False))
            self.assertIn("completed_tasks", record)
            self.assertTrue(record["input_trace_matches"])
            self.assertEqual(record["input_trace_sha256"], report["input_trace_sha256"])
        self.assertTrue(report["same_input_trace"])
        self.assertRegex(report["input_trace_sha256"], r"^[0-9a-f]{64}$")
        self.assertEqual(report["input_trace"]["order_count"], 2)


if __name__ == "__main__":
    unittest.main()
