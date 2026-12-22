"""Fast checks for the P0 observability foundation.

Covers order/decision/safety ledgers, dispatch/planning decision events,
config fingerprints and replay compatibility, the metric dictionary and the
read-only ``GET /api/ledger`` service endpoint.
"""
import copy
import json
import threading
import unittest
from unittest.mock import patch
from urllib.request import Request, urlopen

from drone_swarm_sim.continuous_session import (
    ENGINE_VERSION,
    ContinuousUrbanSimulationEngine,
)
from drone_swarm_sim.ledger import (
    build_decision_ledger,
    build_order_ledger,
    build_safety_ledger,
    LEDGER_SCHEMA_VERSION,
)
from drone_swarm_sim.metrics import (
    METRIC_DICTIONARY,
    get_metric,
    metric_names,
    validate_metric_dictionary,
)
from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.service import create_server
from drone_swarm_sim.session import SimulationEngine
from drone_swarm_sim.urban import UrbanScene
from drone_swarm_sim.urban_session import UrbanSimulationEngine


START = (0.37, 0.41, 1.13)
DESTINATION = (2.37, 0.41, 1.13)


def _engine(*, count=1, scene=None, starts=None, solver="python", **options):
    if scene is None:
        scene = UrbanScene(10, 6)
    config = SimulationConfig(
        drone_count=count, arrival_rate=0,
        queue_limit=options.pop("queue_limit", 8),
        max_wait=options.pop("max_wait", None),
        solver=solver)
    defaults = dict(max_altitude_m=4.0, radius_m=0.15, tick_seconds=1.0,
                    max_speed_m_s=2.0, planner_sample_count=24)
    defaults.update(options)
    return ContinuousUrbanSimulationEngine(
        scene, config, starts=starts, **defaults)


def _order_events():
    return [
        {"seq": 1, "tick": 0, "type": "order_created", "task_id": 1},
        {"seq": 2, "tick": 0, "type": "order_admitted", "task_id": 1},
        {"seq": 3, "tick": 0, "type": "order_assigned", "task_id": 1,
         "drone_id": 0},
        {"seq": 4, "tick": 1, "type": "order_picked_up", "task_id": 1,
         "drone_id": 0},
        {"seq": 5, "tick": 2, "type": "order_completed", "task_id": 1,
         "drone_id": 0},
        {"seq": 6, "tick": 2, "type": "order_penalized", "task_id": 1,
         "amount": 2.0, "reason": "late_completion"},
        {"seq": 7, "tick": 0, "type": "order_created", "task_id": 2},
        {"seq": 8, "tick": 0, "type": "order_rejected", "task_id": 2,
         "reason": "queue_capacity"},
        {"seq": 9, "tick": 0, "type": "order_created", "task_id": 3},
        {"seq": 10, "tick": 0, "type": "order_admitted", "task_id": 3},
        {"seq": 11, "tick": 1, "type": "order_cancelled", "task_id": 3,
         "reason": "user"},
        {"seq": 12, "tick": 0, "type": "order_created", "task_id": 4},
        {"seq": 13, "tick": 0, "type": "order_admitted", "task_id": 4},
        {"seq": 14, "tick": 1, "type": "order_expired", "task_id": 4},
        {"seq": 15, "tick": 1, "type": "order_penalized", "task_id": 4,
         "amount": 1.0, "reason": "expired"},
        {"seq": 16, "tick": 0, "type": "order_created", "task_id": 5},
        {"seq": 17, "tick": 0, "type": "order_admitted", "task_id": 5},
        {"seq": 18, "tick": 1, "type": "order_assigned", "task_id": 5,
         "drone_id": 0},
        {"seq": 19, "tick": 2, "type": "commitment_expired", "task_id": 5},
        {"seq": 20, "tick": 2, "type": "order_requeued", "task_id": 5},
        {"seq": 21, "tick": 2, "type": "order_assigned", "task_id": 5,
         "drone_id": 1},
        {"seq": 22, "tick": 2, "type": "order_reassigned", "task_id": 5,
         "old_drone_id": 0, "new_drone_id": 1},
    ]


class OrderLedgerTests(unittest.TestCase):
    def test_event_chains_funnel_and_conservation(self):
        events = _order_events()
        snapshot = copy.deepcopy(events)
        ledger = build_order_ledger(events, ticks=3)
        self.assertEqual(ledger["schema_version"], LEDGER_SCHEMA_VERSION)
        self.assertEqual(events, snapshot, "builder must not mutate events")
        self.assertEqual([order["task_id"] for order in ledger["orders"]],
                         [1, 2, 3, 4, 5])
        self.assertEqual(ledger["funnel"], {
            "created": 5, "admitted": 4, "assigned": 2, "picked_up": 1,
            "completed": 1, "cancelled": 1, "expired": 1, "rejected": 1,
        })
        self.assertEqual(ledger["raw_event_counts"]["order_created"], 5)
        self.assertEqual(ledger["raw_event_counts"]["order_assigned"], 3)
        self.assertEqual(ledger["conservation"]["terminal_by_state"], {
            "completed": 1, "cancelled": 1, "expired": 1, "rejected": 1,
        })
        self.assertEqual(ledger["conservation"]["active_orders"], 1)
        self.assertTrue(ledger["conservation"]["balanced"])
        self.assertEqual(ledger["conservation"]["issues"], [])
        by_id = {order["task_id"]: order for order in ledger["orders"]}
        # Event chain order follows input/log order.
        self.assertEqual(
            [row["type"] for row in by_id[1]["events"]],
            ["order_created", "order_admitted", "order_assigned",
             "order_picked_up", "order_completed", "order_penalized"])
        self.assertEqual(by_id[1]["state"], "completed")
        self.assertFalse(by_id[1]["active"])
        self.assertEqual(by_id[2]["state"], "rejected")
        self.assertEqual(by_id[3]["state"], "cancelled")
        self.assertEqual(by_id[4]["state"], "expired")
        # Reassignment is legitimate and repeated assignment is not a
        # duplicate single-occurrence event.
        self.assertEqual(by_id[5]["state"], "active")
        self.assertTrue(by_id[5]["active"])
        self.assertEqual(by_id[5]["event_counts"]["assigned"], 2)
        self.assertEqual(by_id[5]["event_counts"]["reassigned"], 1)
        self.assertEqual(by_id[5]["flags"], [])

    def test_duplicate_missing_and_malformed_events_are_flagged(self):
        events = [
            {"seq": 1, "tick": 0, "type": "order_created", "task_id": 10},
            {"seq": 2, "tick": 0, "type": "order_created", "task_id": 10},
            {"seq": 3, "tick": 0, "type": "order_admitted", "task_id": 10},
            {"seq": 4, "tick": 1, "type": "order_picked_up", "task_id": 10},
            {"seq": 5, "tick": 2, "type": "order_completed", "task_id": 10},
            {"seq": 6, "tick": 2, "type": "order_penalized", "task_id": 10,
             "amount": 1.0, "reason": "late_completion"},
            {"seq": 7, "tick": 0, "type": "order_admitted", "task_id": 11},
            {"seq": 8, "tick": 0, "type": "order_created", "task_id": 12},
            {"seq": 9, "tick": 0, "type": "order_admitted", "task_id": 12},
            {"seq": 10, "tick": 1, "type": "order_completed", "task_id": 12},
            {"seq": 11, "tick": 0, "type": "order_assigned", "task_id": 13},
            "not an event mapping",
            {"seq": 12, "tick": 0, "type": "order_created"},
            {"seq": 13, "tick": 0, "type": "order_created", "task_id": 14},
            {"seq": 14, "tick": 0, "type": "order_unrelated",
             "task_id": 14},
        ]
        frozen = copy.deepcopy(events)
        ledger = build_order_ledger(events, ticks=3)
        self.assertEqual(events, frozen)
        issues = ledger["conservation"]["issues"]
        kinds = {issue["kind"] for issue in issues}
        for expected in (
                "duplicate_event", "picked_up_without_assignment",
                "missing_created_event", "completed_without_pickup",
                "event_missing_task_id", "malformed_event",
                "missing_admission_outcome"):
            self.assertIn(expected, kinds)
        self.assertFalse(ledger["conservation"]["balanced"])
        by_id = {order["task_id"]: order for order in ledger["orders"]}
        self.assertIn("duplicate_event", by_id[10]["flags"])
        # Pickup without assignment and completion without pickup.
        self.assertIn("picked_up_without_assignment", by_id[10]["flags"])
        self.assertIn("completed_without_pickup", by_id[12]["flags"])
        self.assertIn("missing_created_event", by_id[11]["flags"])
        self.assertIn("missing_admission_outcome", by_id[14]["flags"])
        checks = {check["name"]: check
                  for check in ledger["conservation"]["checks"]}
        self.assertFalse(checks["no_duplicate_single_occurrence_events"]["ok"])
        self.assertFalse(checks["events_well_formed"]["ok"])
        self.assertIn(10, checks["no_duplicate_single_occurrence_events"]
                      ["violations"])
        self.assertFalse(ledger["conservation"]["created"]["ok"])
        # A penalty after completion is allowed and not reported as an event
        # after terminal.
        self.assertNotIn("event_after_terminal", by_id[10]["flags"])

    def test_optional_task_records_detect_missing_events_and_state_mismatch(self):
        events = [
            {"seq": 1, "tick": 0, "type": "order_created", "task_id": 1},
            {"seq": 2, "tick": 0, "type": "order_admitted", "task_id": 1},
            {"seq": 3, "tick": 1, "type": "order_completed", "task_id": 1},
        ]
        tasks = [
            {"task_id": 1, "status": "completed"},
            {"task_id": 2, "status": "waiting"},
        ]
        ledger = build_order_ledger(events, tasks=tasks, ticks=2)
        by_id = {order["task_id"]: order for order in ledger["orders"]}
        self.assertEqual(by_id[1]["state"], "completed")
        self.assertIn("completed_without_pickup", by_id[1]["flags"])
        self.assertIn("missing_events", by_id[2]["flags"])
        self.assertEqual(by_id[2]["state"], "active")
        mismatched = build_order_ledger(
            events, tasks=[{"task_id": 1, "status": "cancelled"}])
        self.assertIn("state_mismatch",
                      mismatched["orders"][0]["flags"])
        self.assertFalse(mismatched["conservation"]["balanced"])

    def test_empty_and_malformed_inputs_do_not_raise(self):
        empty = build_order_ledger([], ticks=0)
        self.assertEqual(empty["order_count"], 0)
        self.assertTrue(empty["conservation"]["balanced"])
        self.assertTrue(all(value == 0 for value in empty["funnel"].values()))
        self.assertEqual(build_order_ledger(None)["order_count"], 0)


class DecisionAndSafetyLedgerTests(unittest.TestCase):
    def test_decision_ledger_aggregation_and_malformed_payloads(self):
        events = [
            {"type": "dispatch_decided", "seq": 1, "tick": 0,
             "solver": "python", "idle_count": 2, "waiting_count": 2,
             "candidate_rows": 2, "candidate_columns": 2,
             "candidate_pairs": 4, "selected_count": 2,
             "selected_pairs": [[0, 1], [1, 2]], "infeasible_pairs": 0,
             "outcome": "assigned", "decision_ms": 1.5},
            {"type": "planning_decided", "seq": 2, "tick": 0,
             "fleet_planner": "continuous_sequential", "horizon": 10,
             "request_count": 2, "planned_count": 2, "failed_count": 0,
             "held": False, "decision_ms": 0.5},
            {"type": "dispatch_decided", "seq": 3, "tick": 1,
             "solver": "python", "idle_count": 0, "waiting_count": 1,
             "candidate_rows": 0, "candidate_columns": 1,
             "candidate_pairs": 0, "selected_count": 0,
             "selected_pairs": [], "infeasible_pairs": 0,
             "outcome": "no_assignment", "reason": "no_idle_drones",
             "decision_ms": 0.25},
            {"type": "planning_decided", "seq": 4, "tick": 1,
             "fleet_planner": "continuous_sequential", "horizon": 10,
             "planned_count": 1, "failed_count": 1, "held": True,
             "decision_ms": None},
            "malformed row",
            {"type": "dispatch_decided", "decision_ms": "slow"},
        ]
        ledger = build_decision_ledger(events)
        aggregate = ledger["aggregate"]
        self.assertEqual(aggregate["calls"], 5)
        self.assertEqual(aggregate["dispatch_calls"], 3)
        self.assertEqual(aggregate["planning_calls"], 2)
        self.assertEqual(aggregate["selected_count"], 2)
        self.assertEqual(aggregate["failed_count"], 1)
        self.assertEqual(aggregate["held_count"], 1)
        latency = aggregate["latency_ms"]
        self.assertEqual(latency["samples"], 3)
        self.assertAlmostEqual(latency["avg"], 0.75)
        self.assertAlmostEqual(latency["p95"], 1.5)
        self.assertEqual(aggregate["by_policy"]["python"]["calls"], 2)
        self.assertEqual(aggregate["by_policy"]["unknown"]["calls"], 1)
        self.assertEqual(
            aggregate["by_policy"]["continuous_sequential"]["failed_count"], 1)
        self.assertEqual(
            [entry["tick"] for entry in aggregate["per_tick"]],
            [0, 1, None])
        self.assertEqual(aggregate["per_tick"][0]["calls"], 2)
        self.assertEqual(aggregate["per_tick"][1]["held_count"], 1)
        kinds = {issue["kind"] for issue in ledger["issues"]}
        self.assertIn("decision_missing_latency", kinds)
        self.assertIn("malformed_event", kinds)

    def test_safety_ledger_counts_rates_and_explicit_denominators(self):
        events = [
            {"type": "fleet_held", "reason": "continuous_separation_guard",
             "tick": 0},
            {"type": "fleet_held", "reason": "resource_guard", "tick": 1},
            {"type": "route_blocked", "drone_id": 0, "task_id": 1,
             "tick": 1},
            {"type": "order_penalized", "task_id": 1, "amount": 2.5,
             "reason": "late_completion", "tick": 2},
            {"type": "planning_decided", "failed_count": 2,
             "planned_count": 0, "tick": 1},
            {"type": "order_completed", "task_id": 1},
            {"type": "order_completed", "task_id": 2},
        ]
        ledger = build_safety_ledger(events, ticks=100)
        counts = ledger["counts"]
        self.assertEqual(counts["fleet_held"], 2)
        self.assertEqual(counts["safety_holds"], 1)
        self.assertEqual(counts["continuous_occupancy_holds"], 1)
        self.assertEqual(counts["resource_holds"], 1)
        self.assertEqual(counts["route_blocked"], 1)
        self.assertEqual(counts["order_penalized"], 1)
        self.assertEqual(counts["planning_failures"], 2)
        self.assertAlmostEqual(ledger["penalty_amount"], 2.5)
        self.assertEqual(ledger["by_reason"]["fleet_held"], {
            "continuous_separation_guard": 1, "resource_guard": 1})
        self.assertEqual(ledger["completed_orders"], 2)
        self.assertEqual(ledger["rates"]["denominators"], {
            "ticks": 100, "completed_orders": 2})
        self.assertAlmostEqual(
            ledger["rates"]["per_1000_ticks"]["safety_holds"], 10.0)
        self.assertAlmostEqual(
            ledger["rates"]["per_1000_completed_orders"]["safety_holds"],
            500.0)
        self.assertEqual(ledger["rates"]["per_1000_ticks"]["resource_holds"],
                         10.0)

        # Missing denominators are explicit None rather than zero.
        safety_only = [row for row in events
                       if not str(row.get("type", "")).startswith("order_")]
        missing = build_safety_ledger(safety_only)
        self.assertIsNone(missing["completed_orders"])
        self.assertIsNone(missing["rates"]["denominators"]["ticks"])
        self.assertTrue(all(
            value is None
            for value in missing["rates"]["per_1000_ticks"].values()))
        self.assertTrue(all(
            value is None
            for value in missing["rates"]["per_1000_completed_orders"].values()))
        zero = build_safety_ledger(events, ticks=0, completed_orders=0)
        self.assertIsNone(zero["rates"]["denominators"]["ticks"])
        self.assertIsNone(zero["rates"]["denominators"]["completed_orders"])
        self.assertTrue(all(
            value is None
            for value in zero["rates"]["per_1000_completed_orders"].values()))

    def test_safety_ledger_tolerates_malformed_amounts_and_stats(self):
        ledger = build_safety_ledger(
            [
                {"type": "order_penalized", "amount": "oops"},
                {"type": "order_penalized", "amount": float("nan")},
                {"type": "fleet_held"},
                "not a mapping",
            ],
            ticks=10, stats={"safety_holds": 0, "route_failures": 3},
            completed_orders=1)
        self.assertEqual(ledger["counts"]["order_penalized"], 2)
        self.assertAlmostEqual(ledger["penalty_amount"], 0.0)
        self.assertEqual(ledger["counts"]["safety_holds"], 1)
        self.assertEqual(ledger["engine_stats"],
                         {"safety_holds": 0, "route_failures": 3})
        self.assertIn("malformed_event",
                      {issue["kind"] for issue in ledger["issues"]})


class ContinuousEngineObservabilityTests(unittest.TestCase):
    def test_dispatch_and_planning_events_for_every_step(self):
        engine = _engine(starts=[START])
        for _ in range(2):
            engine.step()
        events = engine.session_log["engine_events"]
        # The public event_log projection omits wall-clock timing so
        # independently constructed equivalent runs compare deterministically;
        # session logs/streams/ledgers retain it.
        self.assertTrue(engine.event_log)
        self.assertTrue(all("decision_ms" not in row
                            for row in engine.event_log))
        dispatches = [row for row in events
                      if row["type"] == "dispatch_decided"]
        planning = [row for row in events
                    if row["type"] == "planning_decided"]
        self.assertEqual(len(dispatches), 2)
        self.assertEqual(len(planning), 2)
        # Zero-candidate (no waiting orders) dispatch outcome is still logged.
        for row in dispatches:
            self.assertEqual(row["solver"], "python")
            self.assertEqual(row["selected_count"], 0)
            self.assertEqual(row["selected_pairs"], [])
            self.assertEqual(row["outcome"], "no_assignment")
            self.assertEqual(row["reason"], "no_waiting_orders")
            self.assertEqual(row["candidate_rows"], 1)
            self.assertEqual(row["candidate_columns"], 0)
            self.assertEqual(row["candidate_pairs"], 0)
            self.assertIsInstance(row["decision_ms"], float)
            self.assertGreaterEqual(row["decision_ms"], 0.0)
        for row in planning:
            self.assertEqual(row["fleet_planner"], "continuous_sequential")
            self.assertEqual(row["request_count"], 1)
            self.assertEqual(row["planned_count"], 1)
            self.assertEqual(row["failed_count"], 0)
            self.assertFalse(row["held"])
            self.assertGreaterEqual(row["decision_ms"], 0.0)

    def test_dispatch_no_idle_case_is_recorded(self):
        engine = _engine(starts=[START])
        engine.add_order(START, (5.37, 0.41, 1.13))
        engine.add_order((5.37, 1.41, 1.13), (8.37, 1.41, 1.13))
        engine.step()
        first = [row for row in engine.session_log["engine_events"]
                 if row["type"] == "dispatch_decided"][-1]
        self.assertEqual(first["selected_count"], 1)
        self.assertEqual(first["outcome"], "assigned")
        self.assertEqual(first["candidate_rows"], 1)
        self.assertEqual(first["candidate_columns"], 2)
        self.assertEqual(first["candidate_pairs"], 2)
        self.assertIsNone(first["reason"])
        engine.step()
        second = [row for row in engine.session_log["engine_events"]
                  if row["type"] == "dispatch_decided"][-1]
        self.assertEqual(second["idle_count"], 0)
        self.assertEqual(second["waiting_count"], 1)
        self.assertEqual(second["candidate_rows"], 0)
        self.assertEqual(second["candidate_columns"], 1)
        self.assertEqual(second["candidate_pairs"], 0)
        self.assertEqual(second["selected_count"], 0)
        self.assertEqual(second["outcome"], "no_assignment")
        self.assertEqual(second["reason"], "no_idle_drones")
        self.assertGreaterEqual(second["decision_ms"], 0.0)

    def test_real_run_ledgers_from_engine(self):
        engine = _engine(starts=[START])
        engine.add_order(START, DESTINATION, reward=5.0, deadline_ticks=60)
        for _ in range(30):
            if engine.result()["completed_tasks"]:
                break
            engine.step()
        result = engine.result()
        self.assertEqual(result["completed_tasks"], 1)
        self.assertGreater(engine.tick, 0)

        order_ledger = engine.order_ledger()
        self.assertEqual(order_ledger["funnel"], {
            "created": 1, "admitted": 1, "assigned": 1, "picked_up": 1,
            "completed": 1, "cancelled": 0, "expired": 0, "rejected": 0,
        })
        self.assertTrue(order_ledger["conservation"]["balanced"])
        self.assertEqual(order_ledger["orders"][0]["state"], "completed")

        decision_ledger = engine.decision_ledger()
        aggregate = decision_ledger["aggregate"]
        self.assertEqual(aggregate["dispatch_calls"], engine.tick)
        self.assertEqual(aggregate["planning_calls"], engine.tick)
        self.assertGreaterEqual(aggregate["selected_count"], 1)
        self.assertEqual(aggregate["latency_ms"]["samples"],
                         2 * engine.tick)
        self.assertIsNotNone(aggregate["latency_ms"]["avg"])
        self.assertEqual(aggregate["by_policy"]["python"]["calls"],
                         engine.tick)
        self.assertIn("continuous_sequential", aggregate["by_policy"])
        self.assertEqual(len(aggregate["per_tick"]), engine.tick)

        safety_ledger = engine.safety_ledger()
        self.assertEqual(safety_ledger["ticks"], engine.tick)
        self.assertEqual(safety_ledger["completed_orders"], 1)
        self.assertEqual(safety_ledger["rates"]["denominators"],
                         {"ticks": engine.tick, "completed_orders": 1})
        self.assertEqual(
            safety_ledger["rates"]["per_1000_completed_orders"]
            ["safety_holds"], 0.0)
        self.assertIsNotNone(safety_ledger["engine_stats"])
        self.assertIn("safety_holds", safety_ledger["engine_stats"])

        combined = engine.ledger()
        self.assertEqual(combined["schema_version"], LEDGER_SCHEMA_VERSION)
        self.assertEqual(combined["mode"], "continuous_3d")
        self.assertEqual(combined["engine"], ENGINE_VERSION)
        self.assertEqual(combined["tick"], engine.tick)
        self.assertEqual(combined["config_fingerprint"],
                         engine.config_fingerprint)
        for key in ("order_ledger", "decision_ledger", "safety_ledger"):
            self.assertIn(key, combined)

    def test_real_safety_hold_is_reflected_in_events_and_ledger(self):
        engine = _engine(
            count=2, scene=UrbanScene(8, 6),
            starts=[(0.37, 0.41, 1.13), (3.63, 2.17, 1.6)])
        engine.add_order((0.37, 0.41, 1.13), (5.37, 0.41, 1.13))
        engine.add_order((3.63, 2.17, 1.6), (5.37, 4.17, 1.6))

        def unsafe(requests, **kwargs):
            return [[requests[0][0], requests[0][0]],
                    [requests[1][0], requests[0][0]]]

        with patch.object(engine.planner, "plan_fleet", side_effect=unsafe):
            engine.step()
        held = [row for row in engine.event_log if row["type"] == "fleet_held"]
        self.assertEqual([row["reason"] for row in held],
                         ["continuous_separation_guard"])
        planning = [row for row in engine.event_log
                    if row["type"] == "planning_decided"][-1]
        self.assertTrue(planning["held"])
        safety = engine.safety_ledger()
        self.assertEqual(safety["counts"]["fleet_held"], 1)
        self.assertEqual(safety["counts"]["safety_holds"], 1)
        self.assertEqual(safety["counts"]["continuous_occupancy_holds"], 1)
        self.assertEqual(safety["engine_stats"]["safety_holds"], 1)
        self.assertEqual(safety["by_reason"]["fleet_held"],
                         {"continuous_separation_guard": 1})


class ConfigFingerprintTests(unittest.TestCase):
    def test_fingerprint_determinism_stability_and_sensitivity(self):
        base = _engine(starts=[START])
        same = _engine(starts=[START])
        self.assertTrue(base.config_fingerprint.startswith("sha256:"))
        self.assertEqual(len(base.config_fingerprint), len("sha256:") + 64)
        self.assertEqual(base.config_fingerprint, same.config_fingerprint)
        # Stepping and event/timing growth do not change the fingerprint.
        same.step()
        self.assertEqual(base.config_fingerprint, same.config_fingerprint)

        variants = {
            "config": _engine(starts=[START], queue_limit=4),
            "solver": _engine(starts=[START], solver="greedy"),
            "option": _engine(starts=[START], max_speed_m_s=3.0),
            "scene": _engine(scene=UrbanScene(11, 6), starts=[START]),
            "resource": _engine(starts=[START], resource_model="basic"),
            "pricing": _engine(starts=[START], pricing_model="ride_hailing"),
        }
        for label, variant in variants.items():
            with self.subTest(label=label):
                self.assertNotEqual(base.config_fingerprint,
                                    variant.config_fingerprint)

        snapshot = base.snapshot()
        self.assertEqual(snapshot["config_fingerprint"],
                         base.config_fingerprint)
        self.assertEqual(snapshot["planner"]["config_fingerprint"],
                         base.config_fingerprint)
        self.assertEqual(snapshot["planner"]["engine_version"],
                         ENGINE_VERSION)
        self.assertEqual(base.session_log["config_fingerprint"],
                         base.config_fingerprint)
        self.assertEqual(base.session_log["engine_version"], ENGINE_VERSION)
        self.assertEqual(base.ledger()["config_fingerprint"],
                         base.config_fingerprint)

    def test_old_log_replay_without_fingerprint_or_decision_events(self):
        engine = _engine(starts=[START])
        engine.add_order(START, (4.37, 0.41, 1.13), reward=5.0)
        for _ in range(4):
            engine.step()
        log = json.loads(json.dumps(engine.session_log))

        without_fingerprint = {
            key: value for key, value in log.items()
            if key not in ("config_fingerprint", "engine_version")}
        clone = ContinuousUrbanSimulationEngine.from_session_log(
            without_fingerprint)
        self.assertEqual(clone.config_fingerprint,
                         engine.config_fingerprint)
        # Recorded decision_ms values are reused, so full event logs match.
        self.assertEqual(clone.event_log, engine.event_log)
        self.assertEqual(clone.session_log["engine_events"],
                         engine.session_log["engine_events"])
        self.assertEqual(clone.snapshot(), engine.snapshot())

        # Logs predating decision events (and even engine_events) still replay;
        # the fingerprint is recomputed and state results are unchanged.
        without_decisions = dict(without_fingerprint)
        without_decisions["engine_events"] = [
            row for row in log["engine_events"]
            if row["type"] not in ("dispatch_decided", "planning_decided")]
        clone_without = ContinuousUrbanSimulationEngine.from_session_log(
            without_decisions)
        self.assertEqual(clone_without.tick, engine.tick)
        self.assertEqual(clone_without.result(), engine.result())
        self.assertEqual(clone_without.config_fingerprint,
                         engine.config_fingerprint)
        self.assertEqual(
            clone_without.order_ledger()["funnel"],
            engine.order_ledger()["funnel"])
        self.assertTrue(clone_without.decision_ledger()["decisions"])

        no_events = {key: value for key, value in without_fingerprint.items()
                     if key != "engine_events"}
        clone_no_events = ContinuousUrbanSimulationEngine.from_session_log(
            no_events)
        self.assertEqual(clone_no_events.tick, engine.tick)
        self.assertEqual(clone_no_events.result(), engine.result())


class MetricDictionaryTests(unittest.TestCase):
    def test_schema_required_metrics_and_helpers(self):
        self.assertEqual(validate_metric_dictionary(), [])
        self.assertEqual(metric_names(), sorted(METRIC_DICTIONARY))
        metric = get_metric("completion_rate")
        self.assertIsNot(metric, METRIC_DICTIONARY["completion_rate"])
        for key in (
                "completion_rate", "admission_rate", "response_time_avg",
                "response_time_p95", "busy_utilization", "path_efficiency",
                "revenue", "penalties", "net_profit", "safety_holds",
                "route_failures", "decision_ms", "decision_latency_ms_avg",
                "battery_wh", "battery_capacity_wh",
                "order_funnel_created", "order_funnel_admitted",
                "order_funnel_assigned", "order_funnel_picked_up",
                "order_funnel_completed", "order_funnel_cancelled",
                "order_funnel_expired", "order_funnel_rejected"):
            self.assertIn(key, METRIC_DICTIONARY)
        self.assertTrue(METRIC_DICTIONARY["decision_ms"]["wall_clock"])
        self.assertTrue(
            METRIC_DICTIONARY["decision_latency_ms_avg"]["wall_clock"])
        self.assertFalse(METRIC_DICTIONARY["completion_rate"]["wall_clock"])
        self.assertEqual(
            METRIC_DICTIONARY["completion_rate"]["formula"],
            "completed_tasks / admissions")
        self.assertEqual(METRIC_DICTIONARY["completion_rate"]["numerator"],
                         "completed_tasks")
        self.assertEqual(METRIC_DICTIONARY["completion_rate"]["denominator"],
                         "admissions")
        self.assertEqual(METRIC_DICTIONARY["net_profit"]["formula"],
                         "revenue - penalties")
        self.assertEqual(
            METRIC_DICTIONARY["safety_holds_per_1000_ticks"]["denominator"],
            "ticks")

    def _resolve_sources(self, continuous, legacy_3d, two_d):
        continuous_result = continuous.result()
        continuous_snapshot = continuous.snapshot()
        legacy_result = legacy_3d.result()
        legacy_snapshot = legacy_3d.snapshot()
        two_d_result = two_d.result()
        ledgers = {
            "order_ledger": continuous.order_ledger(),
            "decision_ledger": continuous.decision_ledger(),
            "safety_ledger": continuous.safety_ledger(),
        }
        events_by_type = {}
        for event in continuous.session_log["engine_events"]:
            events_by_type.setdefault(event["type"], event)

        def container(scope, name, event_type=None):
            if name == "result":
                return {"continuous": continuous_result,
                        "3d": legacy_result, "2d": two_d_result}[scope]
            if name == "summary":
                return {"continuous": continuous_snapshot["summary"],
                        "3d": legacy_snapshot["summary"]}[scope]
            if name == "drone_snapshot":
                return {"continuous": continuous_snapshot["drones"][0],
                        "3d": legacy_snapshot["drones"][0]}[scope]
            if name in ledgers:
                return ledgers[name]
            if name == "event":
                return events_by_type[event_type]
            raise AssertionError(f"unknown container {name!r}")

        def lookup(value, path):
            current = value
            for part in path.split("."):
                if not isinstance(current, dict) or part not in current:
                    raise KeyError(part)
                current = current[part]
            return current

        return container, lookup

    def test_declared_sources_exist_in_engine_results_and_ledgers(self):
        continuous = _engine(starts=[START])
        continuous.step()
        legacy_3d = UrbanSimulationEngine(
            UrbanScene(8, 6),
            SimulationConfig(drone_count=1, arrival_rate=0, queue_limit=4),
            starts=[(0, 0, 0)], max_altitude_m=5)
        two_d = SimulationEngine(
            SimulationConfig(drone_count=1, arrival_rate=0, queue_limit=4))
        container, lookup = self._resolve_sources(
            continuous, legacy_3d, two_d)
        checked = 0
        for name, metric in METRIC_DICTIONARY.items():
            for source in metric["sources"]:
                value = container(source["scope"], source["container"],
                                  source.get("event_type"))
                try:
                    lookup(value, source["field"])
                except KeyError:
                    if source["optional"]:
                        continue
                    self.fail(
                        f"metric {name!r} references missing field "
                        f"{source['scope']}:{source['container']}:"
                        f"{source['field']}")
                checked += 1
        self.assertGreater(checked, 50)

    def test_optional_battery_sources_only_present_with_resource_layer(self):
        plain = _engine(starts=[START])
        plain.step()
        self.assertNotIn("battery_wh", plain.snapshot()["drones"][0])
        battery_sources = [
            source for metric in METRIC_DICTIONARY.values()
            for source in metric["sources"]
            if source["container"] == "drone_snapshot"
            and source["field"] == "battery_wh"]
        self.assertEqual(len(battery_sources), 2)
        self.assertTrue(all(source["optional"] for source in battery_sources))
        with_resource = _engine(starts=[START], resource_model="basic")
        with_resource.step()
        drone = with_resource.snapshot()["drones"][0]
        self.assertIn("battery_wh", drone)
        self.assertIn("battery_capacity_wh", drone)


class ServiceLedgerEndpointTests(unittest.TestCase):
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
        map_mode = options.setdefault("map_mode", "continuous")
        options.setdefault("urban_scene", UrbanScene(10, 6))
        options.setdefault("clock_hz", 30)
        if map_mode == "continuous":
            options.setdefault("starts", [START])
            options.setdefault("max_altitude_m", 5)
            options.setdefault("planner_sample_count", 24)
        config = SimulationConfig(drone_count=1, queue_limit=8, solver="python")
        server = create_server(config, **options)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        self.servers.append((server, thread))
        self.base = f"http://127.0.0.1:{server.server_port}"
        return server

    def request(self, path, body=None):
        request = Request(
            self.base + path,
            data=None if body is None else json.dumps(body).encode(),
            headers={"Content-Type": "application/json"})
        with urlopen(request, timeout=10) as response:
            return json.loads(response.read())

    def test_continuous_ledger_endpoint_contract(self):
        server = self.start_server()
        empty = self.request("/api/ledger")
        self.assertEqual(empty["schema_version"], LEDGER_SCHEMA_VERSION)
        self.assertEqual(empty["mode"], "continuous_3d")
        self.assertEqual(empty["engine"], ENGINE_VERSION)
        self.assertEqual(empty["tick"], 0)
        self.assertTrue(empty["config_fingerprint"].startswith("sha256:"))
        self.assertEqual(empty["config_fingerprint"],
                         server.engine.config_fingerprint)
        for key in ("order_ledger", "decision_ledger", "safety_ledger"):
            self.assertIn(key, empty)
        self.assertEqual(empty["order_ledger"]["funnel"]["created"], 0)
        self.assertEqual(empty["decision_ledger"]["aggregate"]["calls"], 0)

        self.request("/api/orders", {
            "origin": list(START), "destination": list(DESTINATION),
            "reward": 5.0})
        state = self.request("/api/control",
                             {"action": "step", "ticks": 1})["state"]
        ledger = self.request("/api/ledger")
        self.assertEqual(ledger["tick"], state["tick"])
        self.assertEqual(ledger["config_fingerprint"],
                         state["config_fingerprint"])
        self.assertEqual(ledger["order_ledger"]["funnel"]["created"], 1)
        self.assertEqual(ledger["order_ledger"]["funnel"]["admitted"], 1)
        self.assertGreaterEqual(
            ledger["decision_ledger"]["aggregate"]["dispatch_calls"], 1)
        self.assertGreaterEqual(
            ledger["decision_ledger"]["aggregate"]["planning_calls"], 1)
        self.assertEqual(ledger["safety_ledger"]["ticks"], state["tick"])
        self.assertIn("counts", ledger["safety_ledger"])

    def test_legacy_voxel_ledger_endpoint_is_minimal_compatible(self):
        self.start_server(map_mode="voxel", starts=[(0, 0, 0)],
                          max_altitude_m=5)
        ledger = self.request("/api/ledger")
        self.assertEqual(ledger["mode"], "3d_legacy")
        self.assertEqual(ledger["engine_mode"], "voxel")
        self.assertIsNone(ledger["config_fingerprint"])
        self.assertEqual(ledger["ledger_source"], "event_log")
        for key in ("order_ledger", "decision_ledger", "safety_ledger"):
            self.assertIn(key, ledger)
        self.assertEqual(
            ledger["decision_ledger"]["aggregate"]["calls"], 0)


if __name__ == "__main__":
    unittest.main()
