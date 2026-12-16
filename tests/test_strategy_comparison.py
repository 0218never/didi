import json
import random
import unittest

from compare_urban_strategies import (_build_trace, _default_schedule,
                                      _normalize_orders, _orders_digest,
                                      _rewards_preserved, _trace_matches,
                                      render_markdown, run_strategy_comparison)
from drone_swarm_sim.urban import UrbanScene


class StrategyComparisonHelperTests(unittest.TestCase):
    def test_trace_is_deterministic_and_carries_economic_fields(self):
        endpoints = [(0, 0, 0), (1, 0, 0), (2, 2, 2), (0, 2, 1)]

        def build(seed):
            return _build_trace(random.Random(seed), endpoints,
                                _default_schedule(4, 16), voxel_size_m=5.0)

        trace = build(0)
        self.assertEqual(len(trace), 4)
        self.assertEqual(trace, build(0))
        self.assertNotEqual(_orders_digest(_normalize_orders(trace)),
                            _orders_digest(_normalize_orders(build(1))))
        for row in trace:
            for field in ("task_id", "effective_tick", "origin", "destination",
                          "priority", "reward", "weight_kg", "deadline_ticks",
                          "late_penalty"):
                self.assertIn(field, row)
            self.assertIsNotNone(row["deadline_ticks"])
            self.assertGreater(row["late_penalty"], 0.0)
            self.assertGreaterEqual(row["priority"], 0)

    def test_repricing_is_distinguished_from_structural_trace_mismatch(self):
        endpoints = [(0, 0, 0), (1, 0, 0), (2, 2, 2)]
        trace = _normalize_orders(
            _build_trace(random.Random(0), endpoints,
                         _default_schedule(2, 16), voxel_size_m=5.0))
        repriced = [dict(row, reward=row["reward"] * 2.0) for row in trace]
        self.assertTrue(_trace_matches(trace, trace, reprices_reward=False))
        self.assertTrue(_rewards_preserved(trace, trace))
        self.assertFalse(_trace_matches(repriced, trace, reprices_reward=False))
        self.assertTrue(_trace_matches(repriced, trace, reprices_reward=True))
        self.assertFalse(_rewards_preserved(repriced, trace))
        changed = [dict(trace[0], weight_kg=trace[0]["weight_kg"] + 1.0)] + trace[1:]
        self.assertFalse(_trace_matches(changed, trace, reprices_reward=True))


class StrategyComparisonTinyRunTests(unittest.TestCase):
    def test_tiny_report_renders_and_serializes(self):
        report = run_strategy_comparison(
            [UrbanScene(20, 14)], seeds=(0,), ticks=10, drones=2, orders=2,
            voxel_size_m=2.0, max_altitude_m=16.0, planning_horizon=24,
            max_expansions=12000, queue_limit=4, pending_limit=32,
            max_wait=80, endpoint_count=8,
            assignment_policies=("python", "greedy"),
            fleet_planners=("space_time_astar",),
            include_features=True, verify_replay=False)
        self.assertEqual(len(report["scenes"]), 1)
        experiments = report["scenes"][0]["experiments"]
        self.assertEqual({experiment["id"] for experiment in experiments},
                         {"assignment_policies", "path_planners", "feature_presets"})
        digests = {experiment["input_trace"]["sha256"]
                   for experiment in experiments}
        self.assertEqual(len(digests), 1)
        for experiment in experiments:
            self.assertTrue(experiment["same_input_trace"])
            for record in experiment["runs"].values():
                if record.get("skipped"):
                    continue
                self.assertTrue(record["input_trace_matches"])
                self.assertIn("completed_tasks", record)
                self.assertIn("net_profit", record)
                self.assertIn("local_tick_ms_p95", record)
                self.assertEqual(record["input_trace_sha256"],
                                 experiment["input_trace"]["sha256"])
        text = render_markdown(report)
        self.assertIn("# Urban strategy comparison", text)
        self.assertIn("### assignment_policies", text)
        self.assertIn("### path_planners", text)
        self.assertIn("### feature_presets", text)
        self.assertIn("same input trace across runs: True", text)
        self.assertIn("Timings are local wall-clock", text)
        json.dumps(report)


if __name__ == "__main__":
    unittest.main()
