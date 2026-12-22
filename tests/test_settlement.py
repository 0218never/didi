"""Fast checks for the opt-in per-order cost/settlement foundation (MKT-04)."""
import contextlib
import io
import json
import math
import sys
import threading
import unittest
from copy import deepcopy
from types import SimpleNamespace
from unittest.mock import patch
from urllib.request import Request, urlopen

from drone_swarm_sim.continuous_session import ContinuousUrbanSimulationEngine
from drone_swarm_sim.grid import Grid
from drone_swarm_sim.models import SimulationConfig, Task
from drone_swarm_sim.service import create_server
from drone_swarm_sim.settlement import (
    DEFAULT_SETTLEMENT_RATES,
    FORMULAS,
    SETTLEMENT_RATE_NAMES,
    SETTLEMENT_SUMMARY_FIELDS,
    build_settlement_ledger,
    resolve_settlement_model,
    validate_settlement_model,
    validate_settlement_rates,
)
from drone_swarm_sim.urban import UrbanScene
import run_session_server


START = (0.37, 0.41, 1.13)
PICKUP = (1.37, 0.41, 1.13)
DESTINATION = (4.37, 0.41, 1.13)


def _distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _task(**overrides):
    values = dict(
        task_id=7, status="completed", reward=100.0, penalty_applied=0.0,
        pickup_distance_m=4.0, delivery_distance_m=6.0)
    values.update(overrides)
    return SimpleNamespace(**values)


def _custom_rates():
    return dict(
        energy_per_meter=0.5, battery_depreciation_per_meter=0.25,
        charging_fee_per_order=1.0, maintenance_fee_per_order=2.0,
        pad_fee_per_order=0.5, insurance_fee_per_order=0.25,
        labor_fee_per_order=3.0, commission_rate=0.2)


class SettlementModelUnitTests(unittest.TestCase):
    def test_registry_and_default_rates(self):
        self.assertEqual(validate_settlement_model("none"), "none")
        self.assertEqual(validate_settlement_model("basic"), "basic")
        for invalid in ("bogus", "NONE", "", None, 1, True):
            with self.subTest(invalid=invalid):
                with self.assertRaises(ValueError):
                    validate_settlement_model(invalid)
        self.assertEqual(set(DEFAULT_SETTLEMENT_RATES), set(SETTLEMENT_RATE_NAMES))
        for name, value in DEFAULT_SETTLEMENT_RATES.items():
            self.assertTrue(math.isfinite(value))
            self.assertGreaterEqual(value, 0.0)
            self.assertNotIsInstance(value, bool)
        self.assertTrue(0.0 <= DEFAULT_SETTLEMENT_RATES["commission_rate"] <= 1.0)
        with self.assertRaises(ValueError):
            resolve_settlement_model("does_not_exist")
        none = resolve_settlement_model("none")
        self.assertFalse(none.enabled)
        self.assertEqual(none.name, "none")
        self.assertIsNone(none.settle(_task()))
        basic = resolve_settlement_model("basic", _custom_rates())
        self.assertTrue(basic.enabled)
        self.assertEqual(basic.name, "basic")

    def test_rate_validation_rejects_negative_nan_infinity_bool_and_strings(self):
        for name in SETTLEMENT_RATE_NAMES:
            for bad in (-0.01, float("nan"), float("inf"), float("-inf"),
                        True, "0.1", None):
                with self.subTest(name=name, bad=bad):
                    with self.assertRaises(ValueError):
                        validate_settlement_rates(**{name: bad})
        for bad in (1.0000001, 2.0, -0.1, float("nan"), True, "0.2"):
            with self.subTest(commission=bad):
                with self.assertRaises(ValueError):
                    validate_settlement_rates(commission_rate=bad)
        # Zero is valid for every item (it disables that item), and the
        # commission rate boundaries 0 and 1 are valid.
        zeros = validate_settlement_rates(**{name: 0 for name in SETTLEMENT_RATE_NAMES})
        self.assertTrue(all(value == 0.0 for value in zeros.values()))
        self.assertEqual(validate_settlement_rates(commission_rate=1)["commission_rate"], 1.0)
        # Values normalize to plain finite floats.
        normalized = validate_settlement_rates(energy_per_meter=2)
        self.assertIsInstance(normalized["energy_per_meter"], float)

    def test_basic_completed_order_formulas(self):
        model = resolve_settlement_model("basic", _custom_rates())
        record = model.settle(_task(reward=100.0, penalty_applied=10.0))
        self.assertEqual(record["status"], "completed")
        self.assertTrue(record["completed"])
        self.assertEqual(record["task_id"], 7)
        self.assertEqual(record["quoted_reward"], 100.0)
        self.assertEqual(record["reward"], 100.0)
        self.assertEqual(record["penalties"], 10.0)
        self.assertEqual(record["pickup_distance_m"], 4.0)
        self.assertEqual(record["delivery_distance_m"], 6.0)
        self.assertEqual(record["distance_m"], 10.0)
        self.assertAlmostEqual(record["energy_cost"], 5.0)
        self.assertAlmostEqual(record["battery_depreciation_cost"], 2.5)
        self.assertAlmostEqual(record["charging_cost"], 1.0)
        self.assertAlmostEqual(record["maintenance_cost"], 2.0)
        self.assertAlmostEqual(record["pad_fee_cost"], 0.5)
        self.assertAlmostEqual(record["insurance_cost"], 0.25)
        self.assertAlmostEqual(record["labor_cost"], 3.0)
        direct = 5.0 + 2.5 + 1.0 + 2.0 + 0.5 + 0.25 + 3.0
        self.assertAlmostEqual(record["direct_cost"], direct)
        self.assertAlmostEqual(record["platform_commission"], 20.0)
        self.assertAlmostEqual(record["total_cost"], direct + 20.0)
        self.assertAlmostEqual(record["owner_net"], 100.0 - 10.0 - direct - 20.0)
        self.assertAlmostEqual(record["platform_profit"], 20.0)
        self.assertAlmostEqual(record["overall_profit"], 100.0 - 10.0 - direct)
        self.assertAlmostEqual(
            record["overall_profit"],
            record["owner_net"] + record["platform_profit"])
        self.assertAlmostEqual(
            record["owner_net"],
            record["reward"] - record["penalties"] - record["total_cost"])
        self.assertEqual(record["formulas"], FORMULAS)
        for key in ("decision_ms", "tick", "wall_clock", "timestamp"):
            self.assertNotIn(key, record)

    def test_non_completed_treatment_is_consistent(self):
        model = resolve_settlement_model("basic", _custom_rates())
        expired = model.settle(_task(status="expired", reward=100.0,
                                     penalty_applied=5.0, pickup_distance_m=3.0,
                                     delivery_distance_m=2.0))
        self.assertFalse(expired["completed"])
        self.assertEqual(expired["status"], "expired")
        self.assertEqual(expired["quoted_reward"], 100.0)
        self.assertEqual(expired["reward"], 0.0)
        self.assertEqual(expired["penalties"], 5.0)
        self.assertEqual(expired["distance_m"], 5.0)
        self.assertAlmostEqual(expired["energy_cost"], 2.5)
        self.assertAlmostEqual(expired["battery_depreciation_cost"], 1.25)
        for key in ("charging_cost", "maintenance_cost", "pad_fee_cost",
                    "insurance_cost", "labor_cost", "platform_commission",
                    "platform_profit"):
            self.assertEqual(expired[key], 0.0)
        self.assertAlmostEqual(expired["direct_cost"], 3.75)
        self.assertAlmostEqual(expired["total_cost"], 3.75)
        self.assertAlmostEqual(expired["owner_net"], -8.75)
        self.assertAlmostEqual(expired["overall_profit"], -8.75)

        cancelled = model.settle(_task(status="cancelled", reward=50.0,
                                       pickup_distance_m=0.0,
                                       delivery_distance_m=0.0))
        self.assertFalse(cancelled["completed"])
        self.assertEqual(cancelled["reward"], 0.0)
        self.assertEqual(cancelled["quoted_reward"], 50.0)
        for key in ("distance_m", "energy_cost", "charging_cost",
                    "maintenance_cost", "battery_depreciation_cost",
                    "pad_fee_cost", "insurance_cost", "labor_cost",
                    "direct_cost", "platform_commission", "total_cost",
                    "owner_net", "platform_profit", "overall_profit"):
            self.assertEqual(cancelled[key], 0.0, key)

        rejected = model.settle(_task(status="rejected", reward=10.0,
                                      pickup_distance_m=0.0,
                                      delivery_distance_m=0.0))
        self.assertEqual(rejected["reward"], 0.0)
        self.assertEqual(rejected["overall_profit"], 0.0)

        # Active tasks are not settled; rejected/cancelled records are kept.
        for status in ("waiting", "to_pickup", "delivering"):
            self.assertIsNone(model.settle(_task(status=status)))
        tasks = [
            _task(task_id=1, status="waiting"),
            _task(task_id=2, status="completed"),
            _task(task_id=3, status="cancelled"),
        ]
        ledger = build_settlement_ledger(tasks, model)
        self.assertEqual([row["task_id"] for row in ledger["records"]], [2, 3])
        self.assertEqual(ledger["summary"]["settled_tasks"], 2)
        self.assertEqual(ledger["summary"]["settled_completed_tasks"], 1)
        self.assertEqual(ledger["summary"]["revenue"], 100.0)

    def test_none_model_ledger_is_disabled_and_zero(self):
        model = resolve_settlement_model("none")
        ledger = build_settlement_ledger(
            [_task(status="completed"), _task(task_id=8, status="expired")],
            model)
        self.assertFalse(ledger["enabled"])
        self.assertEqual(ledger["model"], "none")
        self.assertEqual(ledger["records"], [])
        self.assertEqual(ledger["rates"], {})
        self.assertEqual(ledger["formulas"], {})
        for key in SETTLEMENT_SUMMARY_FIELDS:
            self.assertEqual(ledger["summary"][key], 0, key)

    def test_zero_rates_produce_zero_costs(self):
        model = resolve_settlement_model(
            "basic", {name: 0.0 for name in SETTLEMENT_RATE_NAMES})
        record = model.settle(_task(reward=40.0, penalty_applied=2.0))
        self.assertEqual(record["direct_cost"], 0.0)
        self.assertEqual(record["platform_commission"], 0.0)
        self.assertEqual(record["total_cost"], 0.0)
        self.assertAlmostEqual(record["owner_net"], 38.0)
        self.assertAlmostEqual(record["overall_profit"], 38.0)
        self.assertEqual(record["platform_profit"], 0.0)

    def test_task_distance_fields_default_to_zero(self):
        task = Task(1, 0, (0, 0), (2, 0))
        self.assertEqual(task.pickup_distance_m, 0.0)
        self.assertEqual(task.delivery_distance_m, 0.0)


class SettlementEngineTests(unittest.TestCase):
    def engine(self, **options):
        scene = options.pop("scene", None) or UrbanScene(10, 6)
        config = SimulationConfig(
            drone_count=options.pop("count", 1), arrival_rate=0,
            queue_limit=options.pop("queue_limit", 8),
            max_wait=options.pop("max_wait", None), solver="python")
        defaults = dict(
            starts=[START], max_altitude_m=4.0, radius_m=0.15,
            tick_seconds=1.0, max_speed_m_s=2.0, planner_sample_count=32)
        defaults.update(options)
        return ContinuousUrbanSimulationEngine(scene, config, **defaults)

    def _run_until(self, engine, predicate, limit=80):
        for _ in range(limit):
            if predicate():
                return
            engine.step(return_snapshot=False)
        self.fail("condition not reached within tick limit")

    def test_none_is_default_and_adds_no_result_fields(self):
        default = self.engine()
        explicit = self.engine(settlement_model="none")
        self.assertEqual(default.settlement_model_name, "none")
        self.assertFalse(default._settlement_model.enabled)
        self.assertEqual(default.config_fingerprint,
                         explicit.config_fingerprint)
        baseline_keys = set(default.result())
        self.assertNotIn("settled_tasks", baseline_keys)
        self.assertNotIn("settlement_model", baseline_keys)
        for key in SETTLEMENT_SUMMARY_FIELDS:
            self.assertEqual(explicit.settlement_ledger()["summary"][key], 0)
        self.assertEqual(explicit.settlement_ledger()["records"], [])
        self.assertFalse(explicit.settlement_ledger()["enabled"])
        self.assertEqual(explicit.ledger(), default.ledger())
        self.assertIn("settlement_ledger", default.ledger())

        # Even after a completed order the default/explicit-none results and
        # events match and contain no settlement metrics.
        for engine in (default, explicit):
            engine.add_order(PICKUP, DESTINATION, reward=10.0)
            self._run_until(engine, lambda: engine.result()["completed_tasks"] == 1)
        self.assertEqual(default.result(), explicit.result())
        self.assertEqual(set(default.result()), baseline_keys)
        self.assertEqual(default.event_log, explicit.event_log)
        self.assertEqual(default.snapshot(), explicit.snapshot())
        self.assertTrue(default.settlement_ledger()["enabled"] is False)
        self.assertEqual(default.settlement_ledger()["records"], [])

    def test_basic_workload_ledger_and_metrics(self):
        rates = _custom_rates()
        engine = self.engine(
            settlement_model="basic",
            **{"settlement_" + name: value for name, value in rates.items()})
        self.assertEqual(engine.settlement_model_name, "basic")
        self.assertEqual(engine.settlement_rates, rates)
        engine.add_order(PICKUP, DESTINATION, reward=100.0)
        self._run_until(engine, lambda: engine.result()["completed_tasks"] == 1)
        task = engine._tasks[0]
        self.assertEqual(task.status, "completed")
        self.assertAlmostEqual(task.pickup_distance_m, _distance(START, PICKUP),
                               places=9)
        self.assertAlmostEqual(task.delivery_distance_m,
                               _distance(PICKUP, DESTINATION), places=9)
        self.assertGreater(task.pickup_distance_m, 0.0)
        self.assertGreater(task.delivery_distance_m, 0.0)
        # The per-task actual leg distances match the engine-wide distance stats.
        result = engine.result()
        self.assertAlmostEqual(result["deadhead_distance_m"],
                               task.pickup_distance_m, places=9)
        self.assertAlmostEqual(result["loaded_distance_m"],
                               task.delivery_distance_m, places=9)

        ledger = engine.settlement_ledger()
        self.assertTrue(ledger["enabled"])
        self.assertEqual(ledger["model"], "basic")
        self.assertEqual(ledger["rates"], rates)
        self.assertEqual(len(ledger["records"]), 1)
        record = ledger["records"][0]
        self.assertEqual(record["task_id"], 0)
        self.assertEqual(record["status"], "completed")
        distance = task.pickup_distance_m + task.delivery_distance_m
        self.assertAlmostEqual(record["distance_m"], distance)
        self.assertAlmostEqual(record["pickup_distance_m"], task.pickup_distance_m)
        self.assertAlmostEqual(record["delivery_distance_m"], task.delivery_distance_m)
        self.assertAlmostEqual(record["energy_cost"],
                               rates["energy_per_meter"] * distance)
        self.assertAlmostEqual(record["battery_depreciation_cost"],
                               rates["battery_depreciation_per_meter"] * distance)
        expected_direct = (
            record["energy_cost"] + record["battery_depreciation_cost"]
            + rates["charging_fee_per_order"] + rates["maintenance_fee_per_order"]
            + rates["pad_fee_per_order"] + rates["insurance_fee_per_order"]
            + rates["labor_fee_per_order"])
        self.assertAlmostEqual(record["direct_cost"], expected_direct)
        self.assertAlmostEqual(record["platform_commission"], 20.0)
        self.assertAlmostEqual(record["total_cost"], expected_direct + 20.0)
        self.assertAlmostEqual(record["owner_net"], 100.0 - expected_direct - 20.0)
        self.assertAlmostEqual(record["platform_profit"], 20.0)
        self.assertAlmostEqual(record["overall_profit"], 100.0 - expected_direct)
        self.assertEqual(record["formulas"], FORMULAS)

        # Result cost metrics equal the ledger summary; legacy fields keep
        # their gross-minus-penalties definitions.
        for key in SETTLEMENT_SUMMARY_FIELDS:
            if key in ("revenue", "penalties"):
                continue
            self.assertAlmostEqual(result[key], ledger["summary"][key], msg=key)
        self.assertEqual(result["settled_tasks"], 1)
        self.assertEqual(result["settled_completed_tasks"], 1)
        self.assertAlmostEqual(result["settled_distance_m"], distance)
        self.assertEqual(result["revenue"], 100.0)
        self.assertEqual(result["penalties"], 0.0)
        self.assertEqual(result["net_profit"], 100.0)
        self.assertAlmostEqual(result["overall_profit"], 100.0 - expected_direct)
        self.assertEqual(result["settlement_model"], "basic")

        # settlement_ledger() is read-only and deterministic.
        before = (engine.tick, deepcopy(engine.result()), len(engine.event_log))
        first = engine.settlement_ledger()
        second = engine.settlement_ledger()
        self.assertEqual(first, second)
        self.assertEqual(engine.tick, before[0])
        self.assertEqual(engine.result(), before[1])
        self.assertEqual(len(engine.event_log), before[2])

        twin = self.engine(
            settlement_model="basic",
            **{"settlement_" + name: value for name, value in rates.items()})
        twin.add_order(PICKUP, DESTINATION, reward=100.0)
        self._run_until(twin, lambda: twin.result()["completed_tasks"] == 1)
        self.assertEqual(twin.settlement_ledger(), ledger)
        self.assertEqual(twin.result(), result)

    def test_completed_versus_non_completed_in_engine(self):
        engine = self.engine(settlement_model="basic", max_wait=2)
        engine.add_order(PICKUP, DESTINATION, task_id=0, reward=100.0)
        engine.add_order((7.37, 0.41, 1.13), (8.37, 0.41, 1.13), task_id=1,
                         reward=20.0, deadline_ticks=0, late_penalty=5.0)
        self._run_until(
            engine,
            lambda: engine.result()["completed_tasks"] == 1
            and engine.result()["expired_tasks"] == 1)
        records = {row["task_id"]: row for row in
                   engine.settlement_ledger()["records"]}
        self.assertEqual(set(records), {0, 1})
        completed = records[0]
        expired = records[1]
        self.assertTrue(completed["completed"])
        self.assertEqual(completed["reward"], 100.0)
        self.assertEqual(expired["status"], "expired")
        self.assertFalse(expired["completed"])
        self.assertEqual(expired["quoted_reward"], 20.0)
        self.assertEqual(expired["reward"], 0.0)
        self.assertEqual(expired["penalties"], 5.0)
        self.assertEqual(expired["distance_m"], 0.0)
        self.assertEqual(expired["platform_commission"], 0.0)
        for key in ("charging_cost", "maintenance_cost", "pad_fee_cost",
                    "insurance_cost", "labor_cost"):
            self.assertEqual(expired[key], 0.0)
        self.assertAlmostEqual(expired["owner_net"], -5.0)
        self.assertAlmostEqual(expired["overall_profit"], -5.0)

        result = engine.result()
        self.assertEqual(result["revenue"], 100.0)
        self.assertEqual(result["penalties"], 5.0)
        self.assertEqual(result["net_profit"], 95.0)
        self.assertAlmostEqual(
            result["overall_profit"],
            result["revenue"] - result["penalties"] - result["direct_cost"])
        self.assertAlmostEqual(
            result["owner_net"] + result["platform_profit"],
            result["overall_profit"])
        self.assertAlmostEqual(result["owner_net"],
                               completed["owner_net"] + expired["owner_net"])
        self.assertAlmostEqual(result["platform_profit"],
                               completed["platform_profit"])

        # A cancelled order settles with zero revenue and zero costs.
        cancelled_engine = self.engine(settlement_model="basic")
        cancelled_engine.add_order(PICKUP, DESTINATION, reward=30.0)
        cancelled_engine.cancel_order(0)
        cancelled_engine.step(return_snapshot=False)
        record = cancelled_engine.settlement_ledger()["records"][0]
        self.assertEqual(record["status"], "cancelled")
        self.assertEqual(record["quoted_reward"], 30.0)
        self.assertEqual(record["reward"], 0.0)
        self.assertEqual(record["overall_profit"], 0.0)
        self.assertEqual(record["platform_commission"], 0.0)
        self.assertNotIn("settled_tasks", self.engine().result())

    def test_fingerprint_options_planner_and_snapshot_metadata(self):
        base = self.engine()
        explicit = self.engine(settlement_model="none")
        basic = self.engine(settlement_model="basic")
        tuned = self.engine(settlement_model="basic",
                            settlement_energy_per_meter=0.01)
        self.assertEqual(base.config_fingerprint, explicit.config_fingerprint)
        self.assertNotEqual(base.config_fingerprint, basic.config_fingerprint)
        self.assertNotEqual(basic.config_fingerprint, tuned.config_fingerprint)
        self.assertEqual(basic.config_fingerprint,
                         self.engine(settlement_model="basic").config_fingerprint)
        before = basic.config_fingerprint
        basic.step(return_snapshot=False)
        self.assertEqual(basic.config_fingerprint, before)

        options = basic.session_log["options"]
        self.assertEqual(options["settlement_model"], "basic")
        for name in SETTLEMENT_RATE_NAMES:
            self.assertEqual(options["settlement_" + name],
                             DEFAULT_SETTLEMENT_RATES[name])
        snapshot = basic.snapshot()
        self.assertEqual(snapshot["settlement_model"], "basic")
        self.assertEqual(snapshot["planner"]["settlement_model"], "basic")
        for name in SETTLEMENT_RATE_NAMES:
            self.assertEqual(snapshot["planner"]["settlement_" + name],
                             DEFAULT_SETTLEMENT_RATES[name])
        none_snapshot = base.snapshot()
        self.assertEqual(none_snapshot["settlement_model"], "none")
        self.assertEqual(none_snapshot["planner"]["settlement_model"], "none")
        self.assertNotIn("settled_tasks", none_snapshot["summary"])
        self.assertIn("settlement_ledger", base.ledger())
        self.assertEqual(base.ledger()["settlement_ledger"]["model"], "none")

    def test_replay_determinism_and_old_log_defaults_to_none(self):
        engine = self.engine(settlement_model="basic",
                             settlement_energy_per_meter=0.5,
                             settlement_commission_rate=0.25)
        engine.add_order(PICKUP, DESTINATION, reward=100.0, task_id=0)
        engine.add_order(PICKUP, (2.37, 0.41, 1.13), reward=12.0, task_id=1)
        self._run_until(engine, lambda: engine.result()["completed_tasks"] == 2)
        ledger = engine.settlement_ledger()
        self.assertEqual(len(ledger["records"]), 2)
        result = engine.result()
        log = json.loads(json.dumps(engine.session_log))

        replay = ContinuousUrbanSimulationEngine.from_session_log(log)
        self.assertEqual(replay.config_fingerprint, engine.config_fingerprint)
        self.assertEqual(replay.settlement_ledger(), ledger)
        self.assertEqual(replay.result(), result)
        self.assertEqual(replay.event_log, engine.event_log)
        self.assertEqual(replay.session_log["options"],
                         engine.session_log["options"])
        self.assertEqual(replay.session_log["options"]["settlement_model"],
                         "basic")
        self.assertEqual(replay.session_log["options"]
                         ["settlement_energy_per_meter"], 0.5)
        self.assertEqual(replay.settlement_energy_per_meter, 0.5)
        self.assertEqual(replay.settlement_commission_rate, 0.25)

        # An older log without settlement options replays as model "none".
        old_log = deepcopy(log)
        for key in list(old_log["options"]):
            if key.startswith("settlement_"):
                del old_log["options"][key]
        old = ContinuousUrbanSimulationEngine.from_session_log(old_log)
        self.assertEqual(old.settlement_model_name, "none")
        self.assertFalse(old.settlement_ledger()["enabled"])
        self.assertEqual(old.settlement_ledger()["records"], [])
        self.assertEqual(old.result()["completed_tasks"], 2)
        for key in ("settled_tasks", "total_cost", "owner_net",
                    "overall_profit", "settlement_model"):
            self.assertNotIn(key, old.result())
        self.assertEqual(old.config_fingerprint,
                         self.engine().config_fingerprint)
        self.assertEqual(old.event_log, engine.event_log)

    def test_constructor_validates_settlement_settings(self):
        for overrides in (
                {"settlement_model": "bogus"},
                {"settlement_model": None},
                {"settlement_energy_per_meter": -0.1},
                {"settlement_battery_depreciation_per_meter": float("nan")},
                {"settlement_charging_fee_per_order": float("inf")},
                {"settlement_maintenance_fee_per_order": True},
                {"settlement_pad_fee_per_order": "1"},
                {"settlement_insurance_fee_per_order": -1.0},
                {"settlement_labor_fee_per_order": float("nan")},
                {"settlement_commission_rate": 1.5},
                {"settlement_commission_rate": -0.1}):
            with self.subTest(overrides=overrides):
                with self.assertRaises(ValueError):
                    self.engine(**overrides)
        # Valid explicit zero rates construct and yield zero costs.
        engine = self.engine(settlement_model="basic",
                             settlement_energy_per_meter=0.0,
                             settlement_commission_rate=0.0)
        self.assertEqual(engine.settlement_rates["energy_per_meter"], 0.0)
        self.assertEqual(engine.settlement_rates["commission_rate"], 0.0)


class SettlementServiceTests(unittest.TestCase):
    def setUp(self):
        self.servers = []
        self.base = None

    def tearDown(self):
        for server, thread in self.servers:
            server.shutdown()
            server.server_close()
            thread.join(2)
        self.servers.clear()

    def start_server(self, **options):
        options.setdefault("mode", "3d")
        options.setdefault("map_mode", "continuous")
        options.setdefault("urban_scene", UrbanScene(10, 6))
        options.setdefault("clock_hz", 30)
        options.setdefault("starts", [START])
        options.setdefault("max_altitude_m", 5)
        options.setdefault("planner_sample_count", 32)
        server = create_server(
            SimulationConfig(drone_count=1, queue_limit=8), **options)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        self.servers.append((server, thread))
        self.base = f"http://127.0.0.1:{server.server_port}"
        return server

    def request(self, path, body=None):
        request = Request(self.base + path,
                          data=None if body is None else json.dumps(body).encode(),
                          headers={"Content-Type": "application/json"})
        with urlopen(request, timeout=10) as response:
            return json.loads(response.read())

    def test_service_passes_settlement_options_and_exposes_ledger(self):
        server = self.start_server(
            settlement_model="basic", settlement_energy_per_meter=0.5,
            settlement_commission_rate=0.25)
        engine = server.engine
        self.assertEqual(engine.settlement_model_name, "basic")
        self.assertEqual(engine.settlement_rates["energy_per_meter"], 0.5)
        self.assertEqual(engine.settlement_rates["commission_rate"], 0.25)
        state = self.request("/api/state?include_scene=0")
        self.assertEqual(state["planner"]["settlement_model"], "basic")
        self.assertEqual(state["planner"]["settlement_energy_per_meter"], 0.5)
        self.assertEqual(state["planner"]["settlement_commission_rate"], 0.25)
        self.assertEqual(state["settlement_model"], "basic")
        ledger = self.request("/api/ledger")
        self.assertEqual(ledger["settlement_ledger"]["model"], "basic")
        self.assertTrue(ledger["settlement_ledger"]["enabled"])
        self.assertEqual(ledger["settlement_ledger"]["records"], [])
        for key in ("order_ledger", "decision_ledger", "safety_ledger",
                    "lifecycle_ledger", "config_fingerprint", "tick"):
            self.assertIn(key, ledger)

    def test_service_defaults_keep_none(self):
        server = self.start_server()
        self.assertEqual(server.engine.settlement_model_name, "none")
        ledger = self.request("/api/ledger")
        self.assertFalse(ledger["settlement_ledger"]["enabled"])
        self.assertEqual(ledger["settlement_ledger"]["records"], [])
        state = self.request("/api/state?include_scene=0")
        self.assertEqual(state["planner"]["settlement_model"], "none")
        self.assertNotIn("settled_tasks", state["summary"])
        for key in ("order_ledger", "decision_ledger", "safety_ledger"):
            self.assertIn(key, ledger)

    def test_service_rejects_settlement_in_legacy_modes_and_bad_values(self):
        plain = dict(mode="3d", map_mode="continuous", urban_scene=UrbanScene(10, 6),
                     starts=[START], max_altitude_m=5, planner_sample_count=8)
        for kwargs in (
                dict(plain, settlement_model="bogus"),
                dict(plain, settlement_energy_per_meter=-1.0),
                dict(plain, settlement_commission_rate=float("nan")),
                dict(plain, settlement_commission_rate=1.2)):
            with self.subTest(kwargs=kwargs):
                with self.assertRaises(ValueError):
                    create_server(SimulationConfig(drone_count=1), **kwargs)
        with self.assertRaises(ValueError):
            create_server(SimulationConfig(drone_count=1), mode="3d",
                          map_mode="voxel", urban_scene=UrbanScene(8, 6),
                          starts=[(0, 0, 0)], max_altitude_m=5,
                          voxel_size_m=1, settlement_model="basic")
        with self.assertRaises(ValueError):
            create_server(SimulationConfig(drone_count=1), mode="2d",
                          map_mode="voxel", grid=Grid(5, 5),
                          settlement_model="basic")
        with self.assertRaises(ValueError):
            create_server(SimulationConfig(drone_count=1), mode="3d",
                          map_mode="voxel", urban_scene=UrbanScene(8, 6),
                          starts=[(0, 0, 0)], max_altitude_m=5,
                          settlement_energy_per_meter=0.5)


class SettlementCliTests(unittest.TestCase):
    class FakeServer:
        server_port = 1

        def serve_forever(self):
            raise KeyboardInterrupt

        def server_close(self):
            pass

    def run_main(self, argv):
        stderr = io.StringIO()
        with patch.object(sys, "argv", ["run_session_server.py", *argv]):
            with contextlib.redirect_stderr(stderr):
                with self.assertRaises(SystemExit) as error:
                    run_session_server.main()
        return error.exception.code, stderr.getvalue()

    def capture(self, argv):
        captured = {}

        def fake_create(config, **options):
            captured.update(options)
            return self.FakeServer()

        stdout = io.StringIO()
        with patch.object(run_session_server, "create_server", fake_create):
            with patch.object(sys, "argv", ["run_session_server.py", *argv]):
                with contextlib.redirect_stdout(stdout):
                    run_session_server.main()
        return captured

    def test_cli_passes_settlement_flags_and_keeps_defaults(self):
        captured = self.capture([
            "--scene", "", "--settlement-model", "basic",
            "--settlement-energy-per-meter", "0.5",
            "--settlement-battery-depreciation-per-meter", "0.4",
            "--settlement-charging-fee-per-order", "0.3",
            "--settlement-maintenance-fee-per-order", "0.2",
            "--settlement-pad-fee-per-order", "0.1",
            "--settlement-insurance-fee-per-order", "0.05",
            "--settlement-labor-fee-per-order", "0.7",
            "--settlement-commission-rate", "0.25"])
        self.assertEqual(captured["settlement_model"], "basic")
        self.assertEqual(captured["settlement_energy_per_meter"], 0.5)
        self.assertEqual(captured["settlement_battery_depreciation_per_meter"], 0.4)
        self.assertEqual(captured["settlement_charging_fee_per_order"], 0.3)
        self.assertEqual(captured["settlement_maintenance_fee_per_order"], 0.2)
        self.assertEqual(captured["settlement_pad_fee_per_order"], 0.1)
        self.assertEqual(captured["settlement_insurance_fee_per_order"], 0.05)
        self.assertEqual(captured["settlement_labor_fee_per_order"], 0.7)
        self.assertEqual(captured["settlement_commission_rate"], 0.25)
        self.assertEqual(captured["map_mode"], "continuous")
        defaults = self.capture(["--scene", ""])
        self.assertEqual(defaults["settlement_model"], "none")
        for name, value in DEFAULT_SETTLEMENT_RATES.items():
            self.assertEqual(defaults["settlement_" + name], value)

    def test_cli_rejects_unsupported_modes_and_invalid_settlement_values(self):
        code, stderr = self.run_main([
            "--settlement-model", "basic", "--map-mode", "voxel",
            "--scene", ""])
        self.assertEqual(code, 2)
        self.assertIn("--settlement-model", stderr)
        code, stderr = self.run_main([
            "--settlement-model", "basic", "--mode", "2d", "--scene", ""])
        self.assertEqual(code, 2)
        self.assertIn("--settlement-model", stderr)
        code, stderr = self.run_main([
            "--settlement-model", "bogus", "--scene", ""])
        self.assertEqual(code, 2)
        self.assertIn("--settlement-model", stderr)
        for flag, value in (
                ("--settlement-commission-rate", "1.5"),
                ("--settlement-commission-rate", "-0.1"),
                ("--settlement-energy-per-meter", "-0.1"),
                ("--settlement-energy-per-meter", "nan")):
            code, stderr = self.run_main([
                "--scene", "", "--settlement-model", "basic", flag, value])
            self.assertEqual(code, 2, (flag, value))
            self.assertIn(flag, stderr)
        code, stderr = self.run_main([
            "--scene", "", "--map-mode", "voxel",
            "--settlement-energy-per-meter", "0.5"])
        self.assertEqual(code, 2)
        self.assertIn("--settlement-energy-per-meter", stderr)

    def test_cli_help_lists_settlement_options(self):
        stdout = io.StringIO()
        with patch.object(sys, "argv", ["run_session_server.py", "--help"]):
            with contextlib.redirect_stdout(stdout):
                with self.assertRaises(SystemExit) as error:
                    run_session_server.main()
        self.assertEqual(error.exception.code, 0)
        text = stdout.getvalue()
        for flag in ("--settlement-model", "--settlement-energy-per-meter",
                     "--settlement-battery-depreciation-per-meter",
                     "--settlement-charging-fee-per-order",
                     "--settlement-maintenance-fee-per-order",
                     "--settlement-pad-fee-per-order",
                     "--settlement-insurance-fee-per-order",
                     "--settlement-labor-fee-per-order",
                     "--settlement-commission-rate"):
            self.assertIn(flag, text)


if __name__ == "__main__":
    unittest.main()
