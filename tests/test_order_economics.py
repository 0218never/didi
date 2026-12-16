import json
import threading
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from drone_swarm_sim.models import (
    SimulationConfig,
    Task,
    apply_timeout_penalty,
    validate_deadline,
    validate_economics,
    validate_penalty,
)
from drone_swarm_sim.service import create_server
from drone_swarm_sim.session import SimulationEngine, replay_session, replay_session_log
from drone_swarm_sim.urban import UrbanScene
from drone_swarm_sim.urban_session import UrbanSimulationEngine


class OrderEconomicsValidatorTests(unittest.TestCase):
    def test_deadline_validator(self):
        self.assertIsNone(validate_deadline(None))
        self.assertEqual(validate_deadline(0), 0)
        self.assertEqual(validate_deadline(7), 7)
        for value in (True, False, 1.0, 2.5, -1, "3"):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    validate_deadline(value)

    def test_penalty_validator(self):
        self.assertEqual(validate_penalty(0), 0.0)
        self.assertEqual(validate_penalty(0.0), 0.0)
        self.assertEqual(validate_penalty(3), 3.0)
        self.assertEqual(validate_penalty(2.5), 2.5)
        for value in (True, False, -1, -0.5, float("nan"), float("inf"),
                      float("-inf"), "1"):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    validate_penalty(value)

    def test_penalty_requires_deadline_and_defaults_remain_valid(self):
        self.assertEqual(validate_economics(), (None, 0.0))
        self.assertEqual(validate_economics(4, 0), (4, 0.0))
        self.assertEqual(validate_economics(0, 2.5), (0, 2.5))
        with self.assertRaises(ValueError) as error:
            validate_economics(None, 1.0)
        self.assertIn("deadline", str(error.exception).lower())
        with self.assertRaises(ValueError):
            validate_economics(None, -1.0)

    def test_task_defaults_and_one_time_penalty_helper(self):
        task = Task(1, 0, (0, 0), (1, 0))
        self.assertIsNone(task.deadline_ticks)
        self.assertEqual(task.late_penalty, 0.0)
        self.assertEqual(task.penalty_applied, 0.0)
        self.assertIsNone(task.penalty_reason)
        self.assertIn("deadline_ticks", task.__dataclass_fields__)

        late = Task(2, 0, (0, 0), (1, 0), deadline_ticks=0, late_penalty=2.5)
        self.assertEqual(apply_timeout_penalty(late, 0, "late_completion"), 0.0)
        self.assertEqual(apply_timeout_penalty(late, 1, "late_completion"), 2.5)
        self.assertEqual(late.penalty_reason, "late_completion")
        self.assertEqual(apply_timeout_penalty(late, 2, "expired"), 0.0)
        self.assertEqual(late.penalty_applied, 2.5)
        self.assertEqual(late.penalty_reason, "late_completion")

        no_penalty = Task(3, 0, (0, 0), (1, 0), deadline_ticks=0, late_penalty=0.0)
        self.assertEqual(apply_timeout_penalty(no_penalty, 5, "expired"), 0.0)
        self.assertIsNone(no_penalty.penalty_reason)


class UrbanOrderEconomicsTests(unittest.TestCase):
    def engine(self, max_wait=40, **options):
        config = SimulationConfig(drone_count=1, arrival_rate=0, planning_horizon=24,
                                  queue_limit=4, max_wait=max_wait)
        return UrbanSimulationEngine(UrbanScene(8, 6), config, starts=[(0, 0, 0)],
                                     max_altitude_m=3, **options)

    def test_on_time_completion_has_revenue_and_no_penalty(self):
        engine = self.engine()
        task_id = engine.add_order((0, 0, 0), (1, 0, 0), reward=10.0,
                                   deadline_ticks=1, late_penalty=2.5)
        engine.step()
        task = engine._tasks[task_id]
        self.assertEqual(task.status, "completed")
        self.assertEqual(task.completion_time, 1)
        self.assertEqual(task.penalty_applied, 0.0)
        self.assertIsNone(task.penalty_reason)
        result = engine.result()
        self.assertEqual(result["revenue"], 10.0)
        self.assertEqual(result["penalties"], 0.0)
        self.assertEqual(result["net_profit"], 10.0)
        self.assertEqual(result["late_completed_tasks"], 0)
        self.assertEqual(result["penalized_tasks"], 0)
        self.assertFalse(any(event["type"] == "order_penalized"
                             for event in engine.event_log))
        order = engine.snapshot()["orders"][0]
        self.assertEqual(order["deadline_ticks"], 1)
        self.assertEqual(order["late_penalty"], 2.5)
        self.assertEqual(order["penalty_applied"], 0.0)
        self.assertIsNone(order["penalty_reason"])

    def test_late_completion_charges_once_and_reports_net_profit(self):
        engine = self.engine()
        task_id = engine.add_order((0, 0, 0), (1, 0, 0), reward=10.0,
                                   deadline_ticks=0, late_penalty=2.5)
        engine.step()
        engine.step()
        task = engine._tasks[task_id]
        self.assertEqual(task.status, "completed")
        self.assertEqual(task.completion_time, 1)
        self.assertEqual(task.penalty_applied, 2.5)
        self.assertEqual(task.penalty_reason, "late_completion")
        events = [event for event in engine.event_log
                  if event["type"] == "order_penalized"]
        self.assertEqual(len(events), 1)
        self.assertEqual(events[0]["task_id"], task_id)
        self.assertEqual(events[0]["amount"], 2.5)
        self.assertEqual(events[0]["reason"], "late_completion")
        result = engine.result()
        self.assertEqual(result["revenue"], 10.0)
        self.assertEqual(result["penalties"], 2.5)
        self.assertEqual(result["net_profit"], 7.5)
        self.assertEqual(result["late_completed_tasks"], 1)
        self.assertEqual(result["penalized_tasks"], 1)

    def test_expiry_after_deadline_is_penalized_but_before_is_not(self):
        for deadline, expected in ((0, 4.0), (1, 0.0)):
            with self.subTest(deadline=deadline):
                engine = self.engine(max_wait=1)
                engine.add_order((0, 0, 0), (7, 0, 0), priority=10)
                task_id = engine.add_order((1, 0, 0), (2, 0, 0), priority=0,
                                           deadline_ticks=deadline, late_penalty=4.0)
                engine.step()
                engine.step()
                task = engine._tasks[task_id]
                self.assertEqual(task.status, "expired")
                self.assertEqual(task.expired_time, 1)
                self.assertEqual(task.penalty_applied, expected)
                self.assertEqual(task.penalty_reason,
                                 "expired" if expected else None)
                events = [event for event in engine.event_log
                          if event["type"] == "order_penalized"]
                if expected:
                    self.assertEqual(len(events), 1)
                    self.assertEqual(events[0]["reason"], "expired")
                    self.assertEqual(events[0]["amount"], expected)
                else:
                    self.assertEqual(events, [])
                self.assertEqual(engine.result()["penalties"], expected)
                self.assertEqual(engine.result()["penalized_tasks"],
                                 1 if expected else 0)

    def test_default_order_metrics_and_cancel_have_no_penalty(self):
        engine = self.engine()
        task_id = engine.add_order((0, 0, 0), (1, 0, 0), reward=5.0)
        engine.step()
        result = engine.result()
        self.assertEqual(result["revenue"], 5.0)
        self.assertEqual(result["penalties"], 0.0)
        self.assertEqual(result["net_profit"], 5.0)
        self.assertEqual(result["late_completed_tasks"], 0)
        self.assertEqual(result["penalized_tasks"], 0)
        task = engine._tasks[task_id]
        self.assertIsNone(task.deadline_ticks)
        self.assertEqual(task.late_penalty, 0.0)
        self.assertEqual(task.penalty_applied, 0.0)
        self.assertIsNone(task.penalty_reason)

        engine = self.engine()
        cancelled = engine.add_order((1, 0, 0), (2, 0, 0),
                                     deadline_ticks=0, late_penalty=3.0)
        engine.cancel_order(cancelled)
        engine.step()
        self.assertEqual(engine._tasks[cancelled].status, "cancelled")
        self.assertEqual(engine._tasks[cancelled].penalty_applied, 0.0)
        self.assertEqual(engine.result()["penalties"], 0.0)

    def test_session_log_round_trip_and_old_log_defaults(self):
        engine = self.engine()
        task_id = engine.add_order((0, 0, 0), (1, 0, 0), reward=10.0,
                                   deadline_ticks=0, late_penalty=2.5)
        engine.step()
        log = json.loads(json.dumps(engine.session_log))
        clone = UrbanSimulationEngine.from_session_log(log)
        self.assertEqual(engine.snapshot(), clone.snapshot())
        self.assertEqual(engine.event_log, clone.event_log)
        self.assertEqual(engine.result(), clone.result())
        task = clone._tasks[task_id]
        self.assertEqual(task.deadline_ticks, 0)
        self.assertEqual(task.late_penalty, 2.5)
        self.assertEqual(task.penalty_applied, 2.5)
        self.assertEqual(task.penalty_reason, "late_completion")

        old = json.loads(json.dumps(log))
        for row in old["inputs"]:
            if row["type"] == "order":
                row.pop("deadline_ticks", None)
                row.pop("late_penalty", None)
        for event in old["engine_events"]:
            event.pop("deadline_ticks", None)
            event.pop("late_penalty", None)
        replay = UrbanSimulationEngine.from_session_log(old)
        old_task = replay._tasks[task_id]
        self.assertIsNone(old_task.deadline_ticks)
        self.assertEqual(old_task.late_penalty, 0.0)
        self.assertEqual(old_task.penalty_applied, 0.0)
        self.assertIsNone(old_task.penalty_reason)
        self.assertEqual(replay.result()["revenue"], 10.0)
        self.assertEqual(replay.result()["penalties"], 0.0)
        self.assertEqual(replay.result()["net_profit"], 10.0)
        self.assertFalse(any(event["type"] == "order_penalized"
                             for event in replay.event_log))

    def test_dispatch_context_exposes_deadline_and_penalty(self):
        captured = {}
        engine = self.engine()
        task_id = engine.add_order((1, 0, 0), (2, 0, 0), reward=3.0,
                                   deadline_ticks=5, late_penalty=1.5)
        engine._apply()

        from unittest.mock import patch
        from drone_swarm_sim import urban_session
        real_solve = urban_session._solve
        def capture(costs, solver, context=None):
            captured.update(context)
            return real_solve(costs, solver, context)
        with patch("drone_swarm_sim.urban_session._solve", side_effect=capture):
            engine._dispatch()
        self.assertEqual(captured["deadline_ticks"], [5])
        self.assertEqual(captured["deadlines"], [5])
        self.assertEqual(captured["remaining_ticks"], [5])
        self.assertEqual(captured["late_penalties"], [1.5])
        for key in ("mode", "engine", "tick", "planner", "idle_drones", "orders",
                    "unreachable", "urgency_weight", "distances", "rewards",
                    "priorities"):
            self.assertIn(key, captured)
        self.assertIsNotNone(engine._tasks[task_id])


class SessionOrderEconomicsTests(unittest.TestCase):
    def engine(self, max_wait=None, **options):
        config = SimulationConfig(width=4, height=4, drone_count=1, arrival_rate=0,
                                  max_wait=max_wait)
        return SimulationEngine(config, starts=[(0, 0)], **options)

    def test_on_time_and_late_completion(self):
        for deadline, expected in ((2, 0.0), (1, 3.0)):
            with self.subTest(deadline=deadline):
                engine = self.engine()
                task_id = engine.add_order((0, 0), (1, 0), reward=8.0,
                                           deadline_ticks=deadline, late_penalty=3.0)
                engine.step()
                engine.step()
                engine.step()
                task = engine._tasks[task_id]
                self.assertEqual(task.status, "completed")
                self.assertEqual(task.completion_time, 2)
                self.assertEqual(task.penalty_applied, expected)
                self.assertEqual(task.penalty_reason,
                                 "late_completion" if expected else None)
                events = [event for event in engine.event_log
                          if event["type"] == "order_penalized"]
                self.assertEqual(len(events), 1 if expected else 0)
                if expected:
                    self.assertEqual(events[0]["amount"], expected)
                    self.assertEqual(events[0]["reason"], "late_completion")
                result = engine.result()
                self.assertEqual(result["revenue"], 8.0)
                self.assertEqual(result["penalties"], expected)
                self.assertEqual(result["net_profit"], 8.0 - expected)
                self.assertEqual(result["late_completed_tasks"],
                                 1 if expected else 0)
                self.assertEqual(result["penalized_tasks"],
                                 1 if expected else 0)

    def test_expiry_after_deadline_is_penalized_but_before_is_not(self):
        for deadline, expected in ((0, 4.0), (1, 0.0)):
            with self.subTest(deadline=deadline):
                engine = self.engine(max_wait=1)
                engine.add_order((0, 0), (3, 3), priority=10)
                task_id = engine.add_order((3, 3), (2, 3), priority=0,
                                           deadline_ticks=deadline, late_penalty=4.0)
                engine.step()
                engine.step()
                task = engine._tasks[task_id]
                self.assertEqual(task.status, "expired")
                self.assertEqual(task.expired_time, 1)
                self.assertEqual(task.penalty_applied, expected)
                self.assertEqual(task.penalty_reason,
                                 "expired" if expected else None)
                events = [event for event in engine.event_log
                          if event["type"] == "order_penalized"]
                self.assertEqual(len(events), 1 if expected else 0)
                if expected:
                    self.assertEqual(events[0]["reason"], "expired")
                self.assertEqual(engine.result()["penalties"], expected)

    def test_default_metrics_and_cancel_no_penalty(self):
        engine = self.engine()
        task_id = engine.add_order((0, 0), (1, 0), reward=6.0)
        engine.step()
        engine.step()
        result = engine.result()
        self.assertEqual(result["revenue"], 6.0)
        self.assertEqual(result["penalties"], 0.0)
        self.assertEqual(result["net_profit"], 6.0)
        self.assertEqual(result["late_completed_tasks"], 0)
        self.assertEqual(result["penalized_tasks"], 0)
        task = engine._tasks[task_id]
        self.assertIsNone(task.deadline_ticks)
        self.assertEqual(task.late_penalty, 0.0)
        self.assertEqual(task.penalty_applied, 0.0)
        self.assertIsNone(task.penalty_reason)

        engine = self.engine()
        cancelled = engine.add_order((3, 3), (2, 3), deadline_ticks=0,
                                     late_penalty=3.0)
        engine.cancel_order(cancelled)
        engine.step()
        self.assertEqual(engine._tasks[cancelled].status, "cancelled")
        self.assertEqual(engine._tasks[cancelled].penalty_applied, 0.0)
        self.assertEqual(engine.result()["penalties"], 0.0)

    def test_session_and_event_log_replay_preserve_or_default_fields(self):
        engine = self.engine()
        task_id = engine.add_order((0, 0), (1, 0), reward=8.0,
                                   deadline_ticks=1, late_penalty=3.0)
        for _ in range(3):
            engine.step()
        log = json.loads(json.dumps(engine.session_log))
        clone = replay_session_log(log)
        self.assertEqual(engine.snapshot(), clone.snapshot())
        self.assertEqual(engine.event_log, clone.event_log)
        self.assertEqual(engine.result(), clone.result())
        task = clone._tasks[task_id]
        self.assertEqual(task.deadline_ticks, 1)
        self.assertEqual(task.late_penalty, 3.0)
        self.assertEqual(task.penalty_applied, 3.0)
        self.assertEqual(task.penalty_reason, "late_completion")

        event_clone = replay_session(self.engine().config, engine.event_log,
                                     starts=[(0, 0)], ticks=engine.tick)
        self.assertEqual(engine.result(), event_clone.result())
        self.assertEqual(event_clone._tasks[task_id].penalty_applied, 3.0)

        old = json.loads(json.dumps(log))
        for row in old["inputs"]:
            if row["type"] == "order":
                row.pop("deadline_ticks", None)
                row.pop("late_penalty", None)
        old_clone = replay_session_log(old)
        old_task = old_clone._tasks[task_id]
        self.assertIsNone(old_task.deadline_ticks)
        self.assertEqual(old_task.late_penalty, 0.0)
        self.assertEqual(old_task.penalty_applied, 0.0)
        self.assertIsNone(old_task.penalty_reason)
        self.assertEqual(old_clone.result()["penalties"], 0.0)
        self.assertEqual(old_clone.result()["revenue"], 8.0)

        old_events = json.loads(json.dumps(engine.event_log))
        for event in old_events:
            if event["type"] == "order_created":
                event.pop("deadline_ticks", None)
                event.pop("late_penalty", None)
        old_event_clone = replay_session(self.engine().config, old_events,
                                         starts=[(0, 0)], ticks=engine.tick)
        old_event_task = old_event_clone._tasks[task_id]
        self.assertIsNone(old_event_task.deadline_ticks)
        self.assertEqual(old_event_task.penalty_applied, 0.0)
        self.assertFalse(any(event["type"] == "order_penalized"
                             for event in old_event_clone.event_log))
        self.assertEqual(old_event_clone.result()["revenue"], 8.0)

    def test_dispatch_context_exposes_deadline_and_penalty(self):
        from unittest.mock import patch
        from drone_swarm_sim import dispatch
        captured = {}
        engine = self.engine()
        engine.add_order((1, 0), (2, 0), reward=3.0, deadline_ticks=5,
                         late_penalty=1.5)
        real_solve = dispatch._solve
        def capture(costs, solver, context=None):
            captured.update(context)
            return real_solve(costs, solver, context)
        with patch("drone_swarm_sim.dispatch._solve", side_effect=capture):
            engine.step()
        self.assertEqual(captured["deadline_ticks"], [5])
        self.assertEqual(captured["deadlines"], [5])
        self.assertEqual(captured["remaining_ticks"], [5])
        self.assertEqual(captured["late_penalties"], [1.5])
        for key in ("mode", "grid", "now", "idle_drones", "waiting_tasks",
                    "unreachable", "discounts", "distances", "rewards",
                    "priorities"):
            self.assertIn(key, captured)


class OrderEconomicsApiTests(unittest.TestCase):
    def setUp(self):
        self.server = create_server(SimulationConfig(drone_count=1, queue_limit=4),
                                    mode="3d", urban_scene=UrbanScene(7, 6),
                                    starts=[(0, 0, 0)], clock_hz=30,
                                    max_altitude_m=5)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.base = f"http://127.0.0.1:{self.server.server_port}"

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(2)

    def request(self, path, body=None):
        request = Request(self.base + path,
                          data=None if body is None else json.dumps(body).encode(),
                          headers={"Content-Type": "application/json"})
        with urlopen(request, timeout=5) as response:
            return json.loads(response.read())

    def test_orders_accept_and_report_deadline_and_penalty(self):
        queued = self.request("/api/orders", {
            "origin": [0, 0, 0], "destination": [1, 0, 0], "reward": 5.0,
            "deadline_ticks": 0, "late_penalty": 2.0})
        self.assertEqual(queued["status"], "queued")
        self.assertEqual(queued["deadline_ticks"], 0)
        self.assertEqual(queued["late_penalty"], 2.0)
        self.request("/api/control", {"action": "step"})
        state = self.request("/api/state")
        order = state["orders"][0]
        self.assertEqual(order["deadline_ticks"], 0)
        self.assertEqual(order["late_penalty"], 2.0)
        self.assertEqual(order["penalty_applied"], 2.0)
        self.assertEqual(order["penalty_reason"], "late_completion")
        self.assertEqual(state["summary"]["revenue"], 5.0)
        self.assertEqual(state["summary"]["penalties"], 2.0)
        self.assertEqual(state["summary"]["net_profit"], 3.0)
        self.assertEqual(state["summary"]["late_completed_tasks"], 1)
        self.assertEqual(state["summary"]["penalized_tasks"], 1)
        inputs = self.request("/api/session")["inputs"]
        self.assertEqual(inputs[0]["deadline_ticks"], 0)
        self.assertEqual(inputs[0]["late_penalty"], 2.0)

    def test_orders_reject_invalid_economics_and_keep_old_body_behavior(self):
        invalid = (
            {"deadline_ticks": True},
            {"deadline_ticks": 1.5},
            {"deadline_ticks": -1},
            {"deadline_ticks": "1"},
            {"late_penalty": True},
            {"late_penalty": -1},
            {"late_penalty": 2.0},
            {"deadline_ticks": None, "late_penalty": 2.0},
            {"deadline_ticks": 0, "late_penalty": "x"},
        )
        for fields in invalid:
            with self.subTest(fields=fields):
                with self.assertRaises(HTTPError) as error:
                    self.request("/api/orders", {
                        "origin": [0, 0, 0], "destination": [1, 0, 0], **fields})
                self.assertEqual(error.exception.code, 400)
        self.assertEqual(self.request("/api/state")["summary"]["generated_tasks"], 0)
        queued = self.request("/api/orders", {
            "origin": [0, 0, 0], "destination": [1, 0, 0]})
        self.assertEqual(queued["status"], "queued")
        self.assertNotIn("deadline_ticks", queued)
        self.assertNotIn("late_penalty", queued)
        self.request("/api/control", {"action": "step"})
        state = self.request("/api/state")
        order = state["orders"][0]
        self.assertIsNone(order["deadline_ticks"])
        self.assertEqual(order["late_penalty"], 0.0)
        self.assertEqual(order["penalty_applied"], 0.0)
        self.assertEqual(state["summary"]["penalties"], 0.0)
        self.assertEqual(state["summary"]["revenue"], 0.0)
        self.assertEqual(state["summary"]["net_profit"], 0.0)


if __name__ == "__main__":
    unittest.main()
