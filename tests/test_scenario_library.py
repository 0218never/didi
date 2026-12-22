"""Fast tests for the versioned scenario library and its stdlib-only runner.

These tests never execute the full shipped library.  They validate the manifest
and its failure paths in memory, then run two tiny synthetic scenarios
(continuous and legacy voxel) in a temporary directory.
"""
import copy
import json
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import run_scenario_library as sl

REPO_ROOT = Path(__file__).resolve().parent.parent
SCENARIOS = REPO_ROOT / "scenarios"
DEMO_SCENE = str(SCENARIOS / "urban_demo.json")


def tiny_continuous(scenario_id="tiny_continuous", *, seed=3, quick=True, ticks=12):
    return {
        "id": scenario_id,
        "name": "Tiny continuous test scenario",
        "description": "A bounded two-drone continuous run used only by the test suite.",
        "family": "normal_baseline",
        "status": "implemented",
        "quick": quick,
        "engine": "continuous",
        "scene": DEMO_SCENE,
        "seed": seed,
        "ticks": ticks,
        "fleet": {"count": 2},
        "engine_options": {
            "max_altitude_m": 16.0,
            "radius_m": 0.15,
            "tick_seconds": 1.0,
            "max_speed_m_s": 2.0,
            "pending_limit": 16,
            "max_expansions": 2000,
            "planner_sample_count": 96,
            "planner_seed": 0,
        },
        "config": {
            "planning_horizon": 24,
            "queue_limit": 4,
            "max_wait": 40,
            "solver": "python",
        },
        "orders": {
            "count": 2,
            "schedule": [[0, 2]],
            "endpoint_pool_size": 6,
            "hub_every": 0,
            "priority": {"mode": "fixed", "value": 0},
            "reward": {"mode": "fixed", "value": 10.0},
            "weight_kg": {"mode": "fixed", "value": 1.0},
            "deadline_ticks": {"mode": "fixed", "value": 40},
            "late_penalty": {"mode": "fixed", "value": 1.0},
        },
    }


def tiny_voxel(scenario_id="tiny_voxel", *, seed=4, ticks=10):
    scenario = tiny_continuous(scenario_id, seed=seed, ticks=ticks)
    scenario.update({
        "name": "Tiny legacy voxel test scenario",
        "description": "A bounded two-drone legacy voxel run used only by the test suite.",
        "family": "legacy_voxel_baseline",
        "quick": False,
        "engine": "voxel",
        "orders": {
            "count": 1,
            "schedule": [[0, 1]],
            "endpoint_pool_size": 4,
            "hub_every": 0,
            "priority": {"mode": "fixed", "value": 0},
            "reward": {"mode": "fixed", "value": 8.0},
            "weight_kg": {"mode": "fixed", "value": 0.5},
            "deadline_ticks": {"mode": "fixed", "value": 20},
            "late_penalty": {"mode": "fixed", "value": 1.0},
        },
    })
    scenario["engine_options"] = {
        "voxel_size_m": 2.0,
        "max_altitude_m": 16.0,
        "radius_m": 0.15,
        "pending_limit": 16,
        "max_expansions": 2000,
        "fleet_planner": "space_time_astar",
        "admission_policy": "hysteresis",
        "trajectory": "linear",
        "dynamics": "none",
        "collision_model": "voxel",
        "resource_model": "none",
        "pricing_model": "manual",
    }
    scenario["config"] = {
        "planning_horizon": 24,
        "queue_limit": 4,
        "max_wait": 30,
        "solver": "python",
        "reuse_routes": True,
        "yield_idle": True,
    }
    return scenario


def manifest(*scenarios):
    return {
        "schema_version": 1,
        "library_version": "test-v1",
        "description": "Synthetic manifest used only by test_scenario_library.",
        "scenarios": list(scenarios),
    }


def planned(scenario_id="planned_bad_weather"):
    return {
        "id": scenario_id,
        "name": "Planned test family",
        "family": "bad_weather",
        "description": "A planned family that the runner must report as skipped.",
        "status": "planned",
        "reason": "Not implemented in the test fixture.",
    }


class ShippedManifestTests(unittest.TestCase):
    def test_shipped_manifest_is_valid_and_covers_implemented_and_planned_families(self):
        path = SCENARIOS / "library.json"
        data = json.loads(path.read_text(encoding="utf-8"))
        self.assertEqual(sl.validate_manifest(data, manifest_dir=SCENARIOS), [])
        loaded = sl.load_manifest(path)
        self.assertEqual(loaded["schema_version"], 1)
        self.assertRegex(loaded["library_version"], r"^\S+$")

        implemented = [row for row in loaded["scenarios"] if row["status"] == "implemented"]
        planned_rows = [row for row in loaded["scenarios"] if row["status"] == "planned"]
        ids = [row["id"] for row in loaded["scenarios"]]
        self.assertEqual(len(ids), len(set(ids)))
        self.assertEqual({row["engine"] for row in implemented}, {"continuous", "voxel"})
        self.assertGreaterEqual(len(implemented), 8)
        self.assertGreaterEqual(len(planned_rows), 6)
        for row in implemented:
            for key in ("engine", "scene", "seed", "ticks", "fleet", "engine_options",
                        "config", "orders"):
                self.assertIn(key, row, row["id"])
            orders = row["orders"]
            for key in ("count", "schedule", "endpoint_pool_size", "priority", "reward",
                        "weight_kg", "deadline_ticks", "late_penalty"):
                self.assertIn(key, orders, row["id"])
            self.assertEqual(sum(count for _, count in orders["schedule"]), orders["count"])
        for row in planned_rows:
            self.assertTrue(row["reason"].strip(), row["id"])
        self.assertTrue(any(row.get("quick") for row in implemented))

        planned_families = {row["family"] for row in planned_rows}
        self.assertEqual(planned_families, {
            "bad_weather", "drone_fault", "pad_outage", "no_fly_zone", "comm_loss",
            "multi_operator"})
        families = {row["family"] for row in implemented}
        for required in ("normal_baseline", "peak_surge", "heterogeneous_fleet",
                         "facility_charging", "low_battery_emergency",
                         "dynamic_obstacles", "settlement_cost",
                         "lifecycle_maintenance", "legacy_voxel_baseline"):
            self.assertIn(required, families)

        emergency = next(row for row in implemented
                         if row["family"] == "low_battery_emergency")
        options = emergency["engine_options"]
        self.assertEqual(options["emergency_model"], "basic")
        self.assertNotEqual(options["resource_model"], "none")
        self.assertEqual(options["facility_model"], "basic")


class ManifestValidationTests(unittest.TestCase):
    def assertInvalid(self, data, expected, *, manifest_dir=SCENARIOS):
        errors = sl.validate_manifest(data, manifest_dir=manifest_dir)
        self.assertTrue(errors, "manifest unexpectedly validated")
        joined = "\n".join(errors)
        self.assertIn(expected, joined)

    def test_base_fixture_and_wrong_schema_version(self):
        self.assertEqual(sl.validate_manifest(manifest(tiny_continuous(),
                                                       planned()), manifest_dir=SCENARIOS), [])
        data = manifest(tiny_continuous(), planned())
        data["schema_version"] = 2
        self.assertInvalid(data, "schema_version")

    def test_duplicate_ids_missing_scene_and_unknown_engine_options(self):
        first = tiny_continuous()
        second = tiny_continuous()
        self.assertInvalid(manifest(first, second), "duplicate scenario id")

        missing_scene = tiny_continuous("missing_scene")
        missing_scene["scene"] = "definitely_not_a_scene.json"
        self.assertInvalid(manifest(missing_scene), "scene file not found")

        unsupported = tiny_continuous("unsupported_option")
        unsupported["engine_options"]["fleet_planner"] = "prioritized_astar"
        self.assertInvalid(manifest(unsupported), "unsupported option for engine 'continuous'")

        wrong_engine = tiny_voxel("wrong_engine_option")
        wrong_engine["engine_options"]["settlement_model"] = "basic"
        self.assertInvalid(manifest(wrong_engine), "unsupported option for engine 'voxel'")

        misplaced = tiny_continuous("misplaced_config_option")
        misplaced["engine_options"]["planning_horizon"] = 24
        self.assertInvalid(manifest(misplaced), "put it in .config")

    def test_invalid_order_specs_injections_and_expectations(self):
        bad_mode = tiny_continuous("bad_order_mode")
        bad_mode["orders"]["priority"] = {"mode": "bogus", "values": [0, 1]}
        self.assertInvalid(manifest(bad_mode), "not supported for priority")

        bad_sum = tiny_continuous("bad_schedule_sum")
        bad_sum["orders"]["schedule"] = [[0, 1]]
        self.assertInvalid(manifest(bad_sum), "counts sum to 1, expected count=2")

        negative_reward = tiny_continuous("negative_reward")
        negative_reward["orders"]["reward"] = {"mode": "fixed", "value": -1}
        self.assertInvalid(manifest(negative_reward), "finite nonnegative number")

        bad_obstacle = tiny_continuous("bad_obstacle")
        bad_obstacle["injections"] = {"obstacles": [{
            "at_tick": 2,
            "add": [{"id": "o1", "min": [1, 1, 1], "max": [1, 2, 2]}],
            "remove": []}]}
        self.assertInvalid(manifest(bad_obstacle), "strictly below max")

        bad_schedule = tiny_continuous("bad_obstacle_schedule")
        bad_schedule["injections"] = {"obstacle_schedule": [{
            "queue_tick": 4, "effective_tick": 4,
            "add": [{"id": "o1", "min": [1, 1, 1], "max": [2, 2, 2]}], "remove": []}]}
        self.assertInvalid(manifest(bad_schedule), "strictly after queue_tick")

        bad_status = tiny_continuous("bad_status")
        bad_status["injections"] = {"drone_status": [{
            "at_tick": 1, "drone_id": 9, "status": "maintenance"}]}
        self.assertInvalid(manifest(bad_status), "outside fleet count 2")

        bad_expect = tiny_continuous("bad_expectation")
        bad_expect["expect"] = {"not_a_real_metric_min": 1}
        self.assertInvalid(manifest(bad_expect), "unsupported expectation")

    def test_planned_reason_and_emergency_prerequisites(self):
        no_reason = planned()
        del no_reason["reason"]
        self.assertInvalid(manifest(no_reason), "planned scenarios require a non-empty reason")

        emergency = tiny_continuous("emergency_without_prerequisites")
        emergency["engine_options"]["emergency_model"] = "basic"
        self.assertInvalid(manifest(emergency), "requires resource_model other than 'none'")

        emergency["engine_options"]["resource_model"] = "basic"
        self.assertInvalid(manifest(emergency), "requires facility_model 'basic'")

        engine_missing = tiny_continuous("missing_engine")
        del engine_missing["engine"]
        self.assertInvalid(manifest(engine_missing), "engine: must be one of")


class TinyRunnerTests(unittest.TestCase):
    def _write_manifest(self, directory, data):
        path = Path(directory) / "library.json"
        path.write_text(json.dumps(data, indent=2), encoding="utf-8")
        return path

    def test_tiny_continuous_run_repeat_report_and_events(self):
        with tempfile.TemporaryDirectory() as tmp:
            manifest_path = self._write_manifest(tmp, manifest(tiny_continuous(),
                                                               planned()))
            report_path = Path(tmp) / "nested" / "report.json"
            report = sl.run_library(manifest_path, output_path=report_path, repeat=2,
                                    write_events=True)
            self.assertTrue(report_path.is_file())
            markdown_path = report_path.with_suffix(".md")
            self.assertTrue(markdown_path.is_file())
            self.assertEqual(report["summary"]["executed"], 1)
            self.assertEqual(report["summary"]["passed"], 1)
            self.assertEqual(report["summary"]["failed"], 0)
            self.assertEqual(report["summary"]["skipped_by_status"], {"planned": 1})
            self.assertEqual(json.loads(report_path.read_text(encoding="utf-8")),
                             report)

            self.assertEqual(len(report["runs"]), 1)
            run = report["runs"][0]
            self.assertEqual(run["id"], "tiny_continuous")
            self.assertEqual(run["status"], "passed", run.get("failure_reasons"))
            self.assertEqual(run["failure_reasons"], [])
            self.assertEqual(run["engine"], "continuous")
            self.assertEqual(run["trace"]["order_count"], 2)
            self.assertEqual(run["hashes"]["seed"], 3)
            self.assertRegex(run["hashes"]["scenario_sha256"], r"^[0-9a-f]{64}$")
            self.assertRegex(run["hashes"]["config_sha256"], r"^[0-9a-f]{64}$")
            self.assertRegex(run["hashes"]["trace_sha256"], r"^[0-9a-f]{64}$")
            self.assertRegex(run["hashes"]["event_log_sha256"], r"^[0-9a-f]{64}$")
            self.assertTrue(run["hashes"]["engine_config_fingerprint"].startswith("sha256:"))
            self.assertEqual(set(run["metrics"]), set(sl.METRIC_FIELDS) | {
                "facility_events", "charge_started", "charge_finished",
                "lifecycle_status_changes", "lifecycle_ignored_commands", "event_count",
                "emergency_events"})
            self.assertEqual(run["metrics"]["generated_tasks"], 2)
            check_names = {check["name"] for check in run["checks"]}
            for expected in ("order_trace_matches", "order_funnel_accounts",
                             "order_ledger_balanced", "ledger_rebuild_matches_engine",
                             "no_recorded_conflicts", "safety_minimum_separation",
                             "deterministic_repeat"):
                self.assertIn(expected, check_names)
            self.assertTrue(all(check["ok"] for check in run["checks"]))
            self.assertEqual(run["determinism"]["repeat_count"], 2)
            self.assertTrue(run["determinism"]["checked"])
            self.assertTrue(run["determinism"]["matches"])
            self.assertEqual(len(set(run["determinism"]["digests"])), 1)
            self.assertEqual(run["injections"]["counts"]["queue_time_skips"], 0)

            events_file = Path(run["events_file"])
            self.assertTrue(events_file.is_file())
            self.assertEqual(events_file.name, "tiny_continuous.jsonl")
            rows = [json.loads(line) for line in
                    events_file.read_text(encoding="utf-8").splitlines()]
            self.assertEqual(len(rows), run["metrics"]["event_count"])
            self.assertTrue(any(row["type"] == "order_created" for row in rows))

            markdown = markdown_path.read_text(encoding="utf-8")
            for expected in ("# Scenario library report", "## Summary",
                             "## Executed scenarios", "`tiny_continuous`",
                             "## Skipped and planned", "planned_bad_weather",
                             "order_ledger_balanced"):
                self.assertIn(expected, markdown)
            self.assertIsNone(report["skipped"][0].get("engine"))
            self.assertEqual(report["skipped"][0]["status"], "planned")

    def test_tiny_legacy_voxel_run(self):
        with tempfile.TemporaryDirectory() as tmp:
            manifest_path = self._write_manifest(tmp, manifest(tiny_voxel()))
            report = sl.run_library(manifest_path, write_events=False)
            run = report["runs"][0]
            self.assertEqual(run["status"], "passed", run.get("failure_reasons"))
            self.assertEqual(run["engine"], "voxel")
            self.assertIsNone(run["hashes"]["engine_config_fingerprint"])
            self.assertRegex(run["hashes"]["config_sha256"], r"^[0-9a-f]{64}$")
            self.assertEqual(run["metrics"]["generated_tasks"], 1)
            order = run["trace"]["orders"][0]
            self.assertTrue(all(type(value) is int for value in order["origin"]))
            self.assertTrue(all(type(value) is int for value in order["destination"]))
            check_names = {check["name"] for check in run["checks"]}
            self.assertIn("order_ledger_balanced", check_names)
            self.assertNotIn("ledger_rebuild_matches_engine", check_names)
            self.assertIsNone(run["events_file"])
            self.assertTrue(all(check["ok"] for check in run["checks"]))
            self.assertEqual(report["selection"]["events_written"], False)

    def test_quick_filter_selection_and_unknown_ids(self):
        fixture = manifest(tiny_continuous("tiny_quick", quick=True),
                           tiny_continuous("tiny_not_quick", seed=7, quick=False),
                           planned())
        with tempfile.TemporaryDirectory() as tmp:
            manifest_path = self._write_manifest(tmp, fixture)
            report = sl.run_library(manifest_path, quick=True, write_events=False)
            self.assertEqual(report["summary"]["executed"], 1)
            self.assertEqual([run["id"] for run in report["runs"]], ["tiny_quick"])
            skipped = {row["id"]: row["status"] for row in report["skipped"]}
            self.assertEqual(skipped["tiny_not_quick"], "filtered_out")
            self.assertEqual(skipped["planned_bad_weather"], "planned")
            self.assertEqual(report["selection"]["quick"], True)

            only = sl.run_library(manifest_path, selected=["tiny_not_quick"],
                                  write_events=False)
            self.assertEqual([run["id"] for run in only["runs"]], ["tiny_not_quick"])
            self.assertEqual(only["summary"]["selected"], 1)
            self.assertEqual(only["summary"]["executed"], 1)
            self.assertEqual(
                {row["id"]: row["status"] for row in only["skipped"]}["tiny_quick"],
                "filtered_out")

            with self.assertRaises(sl.ScenarioLibraryError) as context:
                sl.run_library(manifest_path, selected=["does_not_exist"],
                               write_events=False)
            self.assertIn("unknown scenario id", str(context.exception))

    def test_optional_solver_is_skipped_instead_of_failed(self):
        scenario = tiny_continuous("tiny_optional_solver")
        scenario["config"]["solver"] = "scipy"
        with tempfile.TemporaryDirectory() as tmp:
            manifest_path = self._write_manifest(tmp, manifest(scenario))
            with mock.patch.object(sl, "find_spec", return_value=None):
                report = sl.run_library(manifest_path, write_events=False)
            self.assertEqual(report["summary"]["executed"], 0)
            self.assertEqual(report["summary"]["failed"], 0)
            self.assertEqual(report["summary"]["selected"], 1)
            self.assertEqual(report["skipped"][0]["status"], "skipped_optional_solver")
            self.assertIn("optional solver 'scipy'", report["skipped"][0]["reason"])

    def test_manifest_errors_are_raised_by_loader_not_runner(self):
        with tempfile.TemporaryDirectory() as tmp:
            bad = manifest(tiny_continuous())
            bad["schema_version"] = 99
            bad_path = Path(tmp) / "bad.json"
            bad_path.write_text(json.dumps(bad), encoding="utf-8")
            with self.assertRaises(sl.ScenarioLibraryError) as context:
                sl.run_library(bad_path, write_events=False)
            self.assertIn("invalid scenario manifest", str(context.exception))
            self.assertIn("schema_version", str(context.exception))
            self.assertFalse((Path(tmp) / "report.json").exists())


if __name__ == "__main__":
    unittest.main()
