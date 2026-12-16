import unittest

from drone_swarm_sim.models import SimulationConfig
from drone_swarm_sim.session import SimulationEngine, replay_session, replay_session_log


def make_config(**kwargs):
    return SimulationConfig(width=4, height=4, drone_count=1, arrival_rate=0, **kwargs)


class SessionEngineTests(unittest.TestCase):
    def test_input_applies_on_next_step_and_completes(self):
        engine = SimulationEngine(make_config(), starts=[(0, 0)])
        task_id = engine.add_order((0, 0), (1, 0))
        self.assertFalse(engine.snapshot()["orders"])
        engine.step()
        self.assertEqual(engine._tasks[task_id].pickup_time, 0)
        engine.step()
        self.assertEqual(engine._tasks[task_id].status, "completed")

    def test_cancel_before_pickup_is_terminal(self):
        engine = SimulationEngine(make_config(), starts=[(0, 0)])
        task_id = engine.add_order((3, 3), (2, 3))
        engine.step()
        engine.cancel_order(task_id)
        engine.step()
        self.assertEqual(engine._tasks[task_id].status, "cancelled")

    def test_invalid_coordinates_and_duplicate_ids(self):
        engine = SimulationEngine(make_config())
        with self.assertRaises(ValueError):
            engine.add_order((-1, 0), (0, 0))
        engine.add_order((0, 0), (1, 0), task_id=9)
        with self.assertRaises(ValueError):
            engine.add_order((0, 0), (1, 0), task_id=9)

    def test_replay_external_events_is_deterministic(self):
        engine = SimulationEngine(make_config(), starts=[(0, 0)])
        engine.add_order((0, 0), (1, 0), task_id=5)
        for _ in range(3):
            engine.step()
        replay = replay_session(make_config(), engine.event_log, starts=[(0, 0)], ticks=3)
        self.assertEqual(replay.result(), engine.result())
        self.assertEqual(replay._tasks[5].status, engine._tasks[5].status)

    def test_event_sequence_monotonic(self):
        engine = SimulationEngine(make_config())
        engine.add_order((0, 0), (1, 0))
        engine.step()
        sequences = [event["seq"] for event in engine.event_log]
        self.assertEqual(sequences, sorted(sequences))

    def test_same_boundary_order_then_cancel_is_cancelled(self):
        engine = SimulationEngine(make_config(), starts=[(0, 0)])
        task_id = engine.add_order((3, 3), (2, 3), task_id=11)
        engine.cancel_order(task_id)
        engine.step()
        self.assertEqual(engine.snapshot()["orders"][0]["status"], "cancelled")
        self.assertEqual(engine.result()["cancelled_tasks"], 1)

    def test_commitment_timeout_requeues_then_reassigns_after_cooldown(self):
        engine = SimulationEngine(make_config(), starts=[(0, 0)], commitment_ticks=1, cooldown_ticks=2)
        task_id = engine.add_order((3, 3), (2, 3), task_id=12)
        engine.step()
        engine.step()
        self.assertEqual(engine.result()["waiting_tasks"], 1)
        self.assertTrue(any(e["type"] == "commitment_expired" for e in engine.event_log))
        engine.step()
        self.assertEqual(engine.result()["reassigned_tasks"], 0)
        engine.step()
        self.assertEqual(engine.result()["reassigned_tasks"], 1)
        self.assertEqual(engine._tasks[task_id].reassignment_count, 1)

    def test_session_log_replays_full_state(self):
        engine = SimulationEngine(make_config(), starts=[(0, 0)], commitment_ticks=1, cooldown_ticks=2)
        engine.add_order((3, 3), (2, 3), task_id=18)
        for _ in range(7):
            engine.step()
        replay = replay_session_log(engine.session_log)
        self.assertEqual(engine.snapshot(), replay.snapshot())
        self.assertEqual(engine.event_log, replay.event_log)

    def test_cancelled_orders_are_not_rejected(self):
        engine = SimulationEngine(make_config(), starts=[(0, 0)])
        task_id = engine.add_order((3, 3), (2, 3))
        engine.cancel_order(task_id)
        engine.step()
        self.assertEqual(engine.result()["cancelled_tasks"], 1)
        self.assertEqual(engine.result()["rejected_tasks"], 0)


if __name__ == "__main__":
    unittest.main()
